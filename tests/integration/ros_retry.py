"""Full ROS rehearsal from synthetic Livox packets. No robot, no map writes outside temp."""
import json
import multiprocessing
import os
from pathlib import Path
import socket
import threading
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from br_bringup.geometry import digest, pose
from br_bringup.selector import matrix
import yaml

assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
assert int(os.environ.get('ROS_DOMAIN_ID','0')) >= 100


def room():
    # Fixed intersecting walls, ceiling and one short wall. Static IMU. The
    # second capture is taken after a known 0.8 m lateral carry to station B.
    rng = np.random.default_rng(130)
    walls = []
    for axis,value in [(1,-1.9),(0,-2.3),(1,2.1),(0,3.2),(2,1.85)]:
        xyz = rng.uniform([-2.,-1.7,.15],[2.8,1.9,1.7],(1250,3))
        xyz[:,axis] = value
        walls.append(xyz)
    return np.vstack(walls)


def packet(xyz, x, yaw=0.):
    samples = (xyz - [x,0,.60]) @ pose([0.,0.,0.,0.,0.,yaw])[:3,:3]
    points = [CustomPoint(x=float(px),y=float(py),z=float(pz),offset_time=i*90000000//len(samples))
              for i,(px,py,pz) in enumerate(samples)]
    return CustomMsg(points=points,point_num=len(points))


def prepare(root, mapped):
    field = root/'field'
    field.mkdir()
    robot = yaml.safe_load((Path(os.environ['UP_WS'])/'field/robot.yaml').read_text())
    robot['base_from_lidar'] = [0.,0.,.6,0.,0.,0.]
    (field/'robot.yaml').write_text(yaml.safe_dump(robot))
    (field/'start_poses.yaml').write_text('blue_ground1: [0,0,0,0,0,0]\nblue_ground2: [0.8,0,0,0,0,0]\n')
    nodes = {k:dict(position=dict(x=x,y=0,z=0),orientation=dict(x=0,y=0,z=0,w=1))
             for k,x in [('A',0.),('B',.8),('C',1.6)]}
    edges = [{'from':a,'to':b,'verified':True} for a,b in [('A','B'),('B','C')]]
    (field/'topology_map.json').write_text(json.dumps(dict(nodes=nodes,edges=edges)))
    xyz = room()
    if mapped:
        site = root/'maps/school'
        site.mkdir(parents=True)
        pcl = site/'map.pcd'
        header = ('VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
                  f'WIDTH {len(xyz)}\nHEIGHT 1\nPOINTS {len(xyz)}\nDATA ascii')
        np.savetxt(pcl,np.column_stack((xyz,np.ones(len(xyz)))),header=header,comments='')
        (site/'alignment.yaml').write_text(yaml.safe_dump(dict(field_from_map=[0]*6,
                    map_sha256=digest(pcl),fit_max_m=.001,check_max_m=.002)))



def sensors(which,shift):
    # A real sensor does not stop generating IMU samples during DDS discovery,
    # keyboard handling, stop acknowledgements or checks in the test observer.
    from rclpy.serialization import serialize_message, deserialize_message
    import struct
    xyz=room()
    packets=[packet(xyz,0.),packet(xyz,.8+shift[0],shift[1]),packet(xyz[:1250],0.)]
    data=[bytearray(serialize_message(msg)) for msg in packets]
    # Both ROS messages start with a standard Header. Patch only sec/nsec after
    # the CDR encapsulation to avoid serializing thousands of static points.
    for blob in data:
        struct.pack_into('<iI',blob,4,123,456)
        test=deserialize_message(bytes(blob),CustomMsg)
        assert (test.header.stamp.sec,test.header.stamp.nanosec)==(123,456)
    rclpy.init()
    n=rclpy.create_node('synthetic_livox')
    raw=n.create_publisher(CustomMsg,'/livox/lidar',5)
    imu=n.create_publisher(Imu,'/livox/imu',100)
    acc=Imu()
    acc.linear_acceleration.z=1.
    start_ns=n.get_clock().now().nanoseconds
    start=time.monotonic()
    step=0
    peak=0.
    matched_at=None
    peak_call={'imu':0.,'raw':0.}
    try:
        while which.value>=0:
            # Let sensor DDS discovery settle separately from the measured
            # stream. Keep the sensor process alive across acquisitions.
            if not raw.get_subscription_count() or not imu.get_subscription_count():
                matched_at=None
                time.sleep(.02)
                continue
            if matched_at is None:
                matched_at=time.monotonic()
                start=matched_at+4.
                start_ns=n.get_clock().now().nanoseconds+4_000_000_000
                step=0
            dt=(time.monotonic()-start)*1000-step
            if dt<0.:
                time.sleep(min(.02,-dt*.001))
                continue
            peak=max(peak,dt)
            acc.header.stamp=rclpy.time.Time(nanoseconds=start_ns+step*1000000).to_msg()
            begin=time.monotonic()
            imu.publish(acc)
            peak_call['imu']=max(peak_call['imu'],time.monotonic()-begin)
            if step>=200 and step%100==0:
                i=which.value
                if i<0:
                    break
                blob=data[i]
                struct.pack_into('<iI',blob,4,*divmod(start_ns+(step-95)*1000000,10**9))
                begin=time.monotonic()
                raw.publish(bytes(blob))
                peak_call['raw']=max(peak_call['raw'],time.monotonic()-begin)
            step+=5
    finally:
        print('synthetic sensor peak schedule lag ms',round(peak,2),'slowest publish s',peak_call,flush=True)
        n.destroy_node()
        rclpy.try_shutdown()



def run(root,mode):
    mapped = mode in ('auto','wide')
    use_console = mode=='odom'
    shift = (.06,np.deg2rad(3.)) if mode!='slam' else (0.,0.)
    if mode=='wide':
        shift=(.30,np.deg2rad(20.))
    prepare(root,mapped)
    n = rclpy.create_node('retry_test')
    speeds, status, sessions = [], {}, {}
    goal = n.create_publisher(String,'/nav_goal_name',1)
    n.create_subscription(Twist,'/br/preview/cmd_vel',
                          lambda m:speeds.append((time.monotonic(),m.linear.x,m.linear.y,m.angular.z)),50)

    def transform(msg,store):
        for t in msg.transforms:
            store[t.child_frame_id] = matrix(t.transform.translation,t.transform.rotation)

    def on_status(msg):
        status.update(json.loads(msg.data))
        name = status['session']
        if name not in sessions:
            prefix = '/br/retry/'+name
            transforms = sessions[name] = {}
            n.create_subscription(TFMessage,prefix+'/tf',lambda m:transform(m,transforms),10)
            from rclpy.qos import QoSProfile,DurabilityPolicy
            n.create_subscription(TFMessage,prefix+'/tf_static',lambda m:transform(m,transforms),
                                  QoSProfile(depth=5,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    n.create_subscription(String,'/br/retry/status',on_status,10)
    cmd = [sys.executable,'-m','br_bringup.retry','--return-to','ground2']
    if mode=='wide':
        cmd.append('--wide-retry')
    if not mapped:
        cmd.extend(['--mode',mode,'--fixture'])
    # The laptop is a separate participant. Its heartbeat must not be tied
    # to DDS discovery, TF messages, or scan availability.
    console=None
    remote=b'-'
    disconnect=threading.Event()
    errors=[]

    def laptop():
        nonlocal remote
        sock=root/'log/retry/console.sock'
        try:
            with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as client:
                client.connect(str(sock))
                client.settimeout(1.)
                with client.makefile('rb') as f:
                    while not disconnect.is_set():
                        line=f.readline()
                        if disconnect.is_set():
                            break
                        assert len(line)>=19
                        client.sendall(line[:16]+remote+b'\n')
                        remote=b'-'
                # Keep the channel open but stop returning challenges.
                client.settimeout(1.)
                while client.recv(512):
                    pass
        except (ConnectionResetError,BrokenPipeError,AssertionError,TimeoutError) as exc:
            if not disconnect.is_set():
                errors.append(repr(exc))

    def connect():
        nonlocal console
        disconnect.clear()
        console=threading.Thread(target=laptop,daemon=True)
        console.start()
    if use_console:
        cmd.append('--ssh-console')
    proc = subprocess.Popen(cmd,env=dict(os.environ,UP_WS=str(root)),stdin=subprocess.PIPE)
    ctx=multiprocessing.get_context('spawn')
    which=ctx.Value('i',0)
    sensor_proc=ctx.Process(target=sensors,args=(which,shift))
    sensor_proc.start()

    def key(code):
        proc.stdin.write(code.encode())
        proc.stdin.flush()

    def pump():
        assert not errors,errors
        assert proc.poll() is None, proc.returncode
        assert sensor_proc.is_alive(),sensor_proc.exitcode
        rclpy.spin_once(n,timeout_sec=.003)

    def until(cond, timeout=8.):
        end = time.monotonic()+timeout
        while not cond() and time.monotonic()<end:
            pump()
        assert cond(),(status,speeds[-3:],sessions.keys())

    def quiet(duration):
        since = time.monotonic()
        until(lambda:time.monotonic()>since+duration, duration+1.)
        values = [max(map(abs,v)) for t,*v in speeds if t>=since+.06]
        assert values and max(values)==0.,values[-10:]

    def pose_check(x,yaw=0.):
        tf=sessions[status['session']]
        until(lambda:all(k in tf for k in ('map','odom','body','base_link')))
        measured = tf['map'] @ tf['odom'] @ tf['body'] @ tf['base_link']
        assert np.allclose(measured,pose([x,0,0,0,0,yaw]),atol=.015),measured
        true_x=.8+shift[0] if x else 0.
        true_heading=np.degrees(shift[1]) if x else 0.
        heading=np.degrees(np.arctan2(measured[1,0],measured[0,0]))
        print(mode,'field_from_base',measured[:3,3],'yaw deg',round(heading,3),
              'error mm/deg',round(np.linalg.norm(measured[:3,3]-[true_x,0,0])*1000,3),
              round(heading-true_heading,3),flush=True)

    def move():
        key('r')
        until(lambda:status.get('state')=='RUN')
        quiet(.24)
        start = time.monotonic()
        goal.publish(String(data='C'))
        until(lambda:any(t>start and x>0 for t,x,*_ in speeds),3.)
        assert n.count_publishers('/br/preview/cmd_vel') == 1
        assert n.count_publishers('/cmd_vel') == 0
        assert n.count_publishers('/tf') == 0

    try:
        if use_console:
            until(lambda:status.get('wait')=='waiting_for_console',13.)
            connect()
        until(lambda:status.get('can_start'),13.)
        assert status['source']==('localization' if mapped else mode)
        pose_check(0.)
        key('s')
        until(lambda:status['state']=='HOLD')
        goal.publish(String(data='C'))
        quiet(.5)
        until(lambda:status['can_start'])
        move()
        if use_console:
            remote=b's'
            until(lambda:status['reason']=='remote_pause' and status['can_start'])
            quiet(.3)
            remote=b'r'
            until(lambda:status['state']=='RUN')
            quiet(.25)
            goal.publish(String(data='C'))
            until(lambda:status['goal']=='C')
            disconnect.set()
            until(lambda:status['reason']=='console_lost',1.)
            quiet(.45)
            console.join(timeout=2.)
            assert not console.is_alive()
            connect()
            until(lambda:status['console_ok'] and status['can_start'])
            remote=b'r'
            quiet(.35)
            assert status['state']=='HOLD'
            print('PASS loss of laptop heartbeat locks until local r',flush=True)
            move()
        first_session = status['session']
        start = time.monotonic()
        key('s')
        until(lambda:status['state']=='HOLD' and not status['pending_stop'])
        print('pause to ACK observed ms',round((time.monotonic()-start)*1e3,1),flush=True)
        goal.publish(String(data='C'))
        quiet(.55)
        assert status['interrupted']=='C' and status['session']==first_session
        until(lambda:status['can_start'])
        move()
        if mapped:
            # A single wall can look like an excellent ICP fit but has weak geometry.
            which.value=2
            until(lambda:status['source']=='blocked',4.)
            which.value=0
            assert status['state']=='HOLD'
            start = time.monotonic()
            until(lambda:status['can_start'] and status['source']=='localization',9.)
            assert status['session']==first_session and status['state']=='HOLD'
            print('local reacquisition to manual-ready s',round(time.monotonic()-start,2),flush=True)
            quiet(.3)
            move()
        key('s')
        until(lambda:status['state']=='HOLD')
        key('b' if mapped else 'v')
        until(lambda:status['state']=='CARRY' and status['stopped_graph'],12.)
        if use_console:
            # Test a second deliberate link cut during handling. Even a new
            # connection must not grant the remote endpoint a restart action.
            disconnect.set()
            until(lambda:not status['console_ok'])
            console.join(timeout=2.)
            assert not console.is_alive()
        which.value=1
        before = status['remaining_s']
        start = time.monotonic()
        key('p')
        until(lambda:status['epoch']==2)
        assert status['session']!=first_session and not status['goal']
        goal.publish(String(data='C'))
        if mapped:
            until(lambda:status['wait']=='penalty',12.)
            key('r')
            quiet(.5)
            assert status['state']=='CHECK'
        if use_console:
            until(lambda:status['wait']=='waiting_for_console',12.)
            connect()
            until(lambda:status['can_start'])
            remote=b'r'
            quiet(.3)
            assert status['state']=='CHECK'
        until(lambda:status['can_start'],18.)
        delay=time.monotonic()-start
        assert not mapped or delay>=14.99
        assert status['remaining_s']<before and status['state']=='CHECK'
        print('placement to manual-ready s',round(delay,2),'forced',mapped,flush=True)
        pose_check(.8+shift[0],shift[1]) if mapped else pose_check(.8)
        move()
        # When sensing stops, watchdogs must cut the public preview.
        which.value=-1
        end=time.monotonic()+1.
        while time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.005)
        assert status['state'] in ('LOCKED','HOLD')
        assert not any(any(v) for t,*v in speeds if t>end-.4)
        print('PASS synthetic MID360', mode,
              'pause, carry, new goal, stale sensing stop',flush=True)
    except BaseException:
        for events in (root/'log'/'retry').glob('*/*.jsonl'):
            print(events.read_text()[-1450:],flush=True)
            print('diagnostics', [s for s in events.read_text().splitlines() if 'quality_fault' in s or 'bad_odometry' in s][:6],flush=True)
        for path in (root/'log'/'retry').glob('*/*.log'):
            print(path,path.read_text()[-2300:],flush=True)
        raise
    finally:
        which.value=-1
        sensor_proc.join(timeout=6.)
        if sensor_proc.is_alive():
            sensor_proc.terminate()
            sensor_proc.join(timeout=3.)
        if proc.poll() is None:
            key('q')
        disconnect.set()
        if console is not None:
            console.join(timeout=1.)
        code=proc.wait(timeout=15)
        n.destroy_node()
        assert code==0,code
        assert sensor_proc.exitcode==0,sensor_proc.exitcode


if __name__=='__main__':
    rclpy.init()
    try:
        for mode in (sys.argv[1:] or ['auto','odom','slam','wide']):
            with tempfile.TemporaryDirectory() as folder:
                run(Path(folder),mode)
    finally:
        rclpy.try_shutdown()
