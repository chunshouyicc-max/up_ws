"""No ROS daemon or robot needed. All times below are artificial."""
from types import SimpleNamespace
import json
import numpy as np
import pytest
import yaml
from br_bringup.geometry import digest, pose
from br_bringup.interlock import Interlock
from br_bringup.retry import preflight


def feed(lock, t, x=0., yaw=0., quality='', icp=True):
    ns = round(t*1e9)
    lock.source = 'localization' if lock.mapped else 'slam'
    lock.quality(ns,quality,t)
    lock.sample(ns,pose([x,0,0,0,0,yaw]),t)
    if lock.mapped and icp:
        lock.fix(ns,t)
    for part in ('planner','controller'):
        lock.signal(part,True,t)
    return lock.tick(t)


def start(mapped=True):
    s = Interlock(mapped)
    assert not s.start(0.)
    for i in range(11):
        feed(s,i*.1)
    assert s.start(1.)
    assert s.accept_goal('A',1.)
    assert not s.accept_goal('B',1.)
    assert s.result('A','ARRIVED',1.)
    assert s.accept_goal('B',1.)
    return s


@pytest.mark.parametrize('forced',[True,False])
@pytest.mark.parametrize('mapped',[True,False])
def test_retry_discards_motion_keeps_only_history_and_deadline(forced,mapped):
    s = start(mapped)
    assert not s.carry(forced)
    s.hold('s')
    assert s.pending_stop and s.goal == '' and s.interrupted == 'B'
    assert not s.result('B','ARRIVED',1.1)
    assert not s.start(1.1)
    assert s.carry(forced)
    assert not s.start(3.)
    assert s.placed(10.) and s.epoch == 2 and s.deadline == 181.
    assert s.earliest == (25. if forced else 10.)
    assert not s.start(10.)
    for i in range(150 if forced else 10):
        feed(s,10.+i*.1,x=1.0)
    if forced:
        assert not s.start(24.999)
    now = 25. if forced else 11.
    assert not feed(s,now,x=1.)
    assert s.state == 'CHECK' and s.goal == '' and s.completed == ['A']
    assert s.start(now)
    assert not s.result('B','ARRIVED',now)
    assert s.accept_goal('C',now)
    assert s.tick(181.) == 'END' and s.goal == ''
    assert not s.start(182.) and not s.placed(183.)


def test_motion_and_signal_loss_latches():
    s = start(False)
    s.hold('s')
    s.pending_stop = False
    for i in range(11,22):
        feed(s,i*.1,x=.051)
    assert s.state == 'LOCKED' and not s.start(2.2)
    s = start()
    assert s.tick(1.4) == 'stale_odom'
    assert s.state == 'LOCKED'
    s = start()
    feed(s,1.1,yaw=.5)
    assert s.needs_reset
    s = start()
    s.sample(1_000_000_000,np.eye(4),1.1)
    assert s.needs_reset
    s = start()
    s.sample(1_100_000_000,np.full((4,4),np.nan),1.1)
    assert s.needs_reset


def test_lost_map_never_falls_back_or_restarts():
    s = start()
    s.signal('icp',False,1.01)
    assert s.state == 'HOLD' and s.pending_stop
    s.pending_stop = False
    for i in range(11,21):
        feed(s,i*.1,icp=False)
    s.source = 'slam'
    assert not s.start(2.)
    feed(s,2.1)
    assert not s.start(2.1)
    for i in range(22,27):
        feed(s,i*.1)
    assert s.state == 'HOLD' and s.goal == '' and s.start(2.6)
    assert s.tick(2.6) == '' and not s.goal


def test_quality_and_icp_timestamps():
    for reason in ('invalid_update','degenerate_geometry','low_support','large_residual_or_correction'):
        s = start(False)
        feed(s,1.1,quality=reason)
        assert s.state == 'LOCKED' and s.pending_stop
    s = start()
    s.fix(1000000000,1.1)
    assert s.state == 'HOLD' and not s.fixes
    s = start()
    for i in range(11,29):
        feed(s,i*.1,icp=False)
    assert s.state == 'HOLD' and s.reason == 'stale_icp'
    s = start()
    s.quality(1_300_000_000,'',1.1)
    assert s.tick(1.1)=='scan_mismatch' and s.state == 'HOLD'


def test_preflight_blocks_unknown_reference_and_mismatched_maps(tmp_path):
    field = tmp_path/'field'
    site = tmp_path/'maps'/'test'
    field.mkdir()
    site.mkdir(parents=True)
    args = SimpleNamespace(mode='slam',fixture=False,start='ground1',team='red',
                           return_to='l1',l1_qualified=False,site='test',max_error=.03)
    with pytest.raises(ValueError,match='fixture'):
        preflight(tmp_path,args)
    args.fixture = True
    with pytest.raises(ValueError,match='L1'):
        preflight(tmp_path,args)
    args.l1_qualified = True
    (field/'start_poses.yaml').write_text('red_ground1: [0,0,0,0,0,0]')
    with pytest.raises(ValueError,match='red_l1'):
        preflight(tmp_path,args)
    (field/'start_poses.yaml').write_text(yaml.safe_dump({'red_ground1':[0]*6,'red_l1':[0,0,.6,0,0,0]}))
    (field/'topology_map.json').write_text(json.dumps(dict(nodes={'A':{}},edges=[{'verified':True}])))
    (field/'robot.yaml').write_text('base_from_lidar: [0,0,0,0,0,0]')
    assert preflight(tmp_path,args).shape == (4,4)
    args.mode='auto'
    cfg=dict(map_sha256='wrong',field_from_map=[0]*6,fit_max_m=.002,check_max_m=.04)
    (site/'map.pcd').write_text('test data')
    (site/'alignment.yaml').write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError,match='地图签名'):
        preflight(tmp_path,args)
    cfg['map_sha256'] = digest(site/'map.pcd')
    (site/'alignment.yaml').write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError,match='check_max_m'):
        preflight(tmp_path,args)


def test_console_late_and_duplicate_replies(tmp_path):
    import socket
    from br_bringup.pause_console import PauseConsole
    with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as client:
        server=PauseConsole(tmp_path)
        try:
            client.settimeout(.5)
            client.connect(str(server.path))
            assert not server.poll(0.,'RUN') and not server.alive
            token=client.recv(512)[:16]
            client.sendall(token+b's\n')
            assert server.poll(.025,'RUN')=='s' and server.alive
            client.sendall(token+b'r\n')
            assert not server.poll(.030,'HOLD') and not server.alive
        finally:
            server.close()
    with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as client:
        server=PauseConsole(tmp_path)
        try:
            client.settimeout(.5)
            client.connect(str(server.path))
            assert not server.poll(0.,'RUN')
            token=client.recv(512)[:16]
            client.sendall(token+b'r\n')
            assert not server.poll(.31,'RUN') and not server.alive
        finally:
            server.close()


def test_laptop_heartbeat_is_not_generated_by_car(tmp_path):
    # Run the client against the same local socat bridge used behind SSH.
    import importlib.util
    import os
    import subprocess
    import threading
    import time
    from pathlib import Path
    from br_bringup.pause_console import PauseConsole

    spec=importlib.util.spec_from_file_location('pause_client',Path(__file__).resolve().parents[2]/'pause_client.py')
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    server=PauseConsole(tmp_path)
    bridge=subprocess.Popen(['socat','STDIO','UNIX-CONNECT:'+str(server.path)],
                            stdin=subprocess.PIPE,stdout=subprocess.PIPE)
    rd,wr=os.pipe()
    events=[]
    def output(status,**kw):
        events.append(status)
    thread=threading.Thread(target=module.exchange,args=(bridge,rd,output),daemon=True)
    try:
        thread.start()
        def wait_for(condition):
            end=time.monotonic()+1.
            while time.monotonic()<end:
                key=server.poll(time.monotonic(),'RUN')
                if condition(key):
                    return
                time.sleep(.003)
            pytest.fail('no fresh response from laptop')
        wait_for(lambda key:server.alive)
        os.write(wr,b's')
        wait_for(lambda key:key=='s')
        os.write(wr,b'r')
        wait_for(lambda key:key=='r')
        os.write(wr,b'q')
        thread.join(timeout=1.)
        assert not thread.is_alive() and events==['RUN']
        # Leave the on-board bridge process alive, simulating a silent network cut.
        wait_for(lambda key:not server.alive)
    finally:
        bridge.terminate()
        bridge.wait(timeout=2.)
        os.close(rd)
        os.close(wr)
        server.close()


def test_replacement_cannot_shorten_penalty():
    s=start()
    s.hold('s')
    assert s.carry(True) and s.placed(10.)
    s.hold('reposition')
    assert s.carry(False) and s.placed(12.)
    assert s.earliest==27.
    for i in range(10):
        feed(s,20.+i*.1)
    assert not s.start(21.)


def test_ordinary_remote_pause_cannot_clear_an_intervening_fault():
    s=start()
    s.hold('remote_pause')
    s.pending_stop=False
    s.signal('icp',False,1.1)
    assert s.reason!='remote_pause'


def test_no_reuse_of_previous_run_health_during_cold_start():
    s=start(False)
    s.hold('s')
    assert s.carry(False) and s.placed(10.)
    assert s.deadline==181. and not s.armed_this_epoch
    s.quality(9_500_000_000,'invalid_diagnostic',10.)
    assert not s.start(10.) and not s.healthy_since
    for i in range(11):
        feed(s,10.+i*.1)
    assert s.start(11.)
    # Identical fault while armed must latch until a new epoch.
    s.quality(11_100_000_000,'invalid_diagnostic',11.1)
    assert s.state=='LOCKED'
    for i in range(11):
        feed(s,11.2+i*.1)
    assert not s.start(12.3)
