import json
import os
import re
from pathlib import Path
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from br_bringup.geometry import digest, extrinsics, pose, xyzrpy
from br_bringup.areas import profile
from br_bringup.survey import operation_table


def share(pkg):
    return Path(get_package_share_directory(pkg))


def load(path):
    return yaml.safe_load(path.read_text())


def static(parent, child, transform, remappings):
    args = []
    for key, value in zip(('x','y','z','roll','pitch','yaw'), xyzrpy(transform)):
        args.extend(['--'+key, str(value)])
    return Node(package='tf2_ros', executable='static_transform_publisher',
                name='tf_'+child, remappings=remappings, arguments=args+['--frame-id',parent,'--child-frame-id',child])


def start(ctx):
    a = ctx.launch_configurations
    root = Path(os.environ['UP_WS'])
    cfg = root/'field'
    mode = a['mode']
    session = a['retry_session']
    wide = a['wide_retry']=='true'
    if wide and (not session or mode!='auto'):
        raise ValueError('Wide matching requires a managed map session')
    if session and (not re.fullmatch(r'e[0-9a-f]{12}', session) or mode not in ('auto','slam','odom')):
        raise ValueError('Invalid retry session or mode')
    if mode == 'odom' and not session:
        raise ValueError('Fixed-anchor odometry is for managed rehearsals only')
    # The preview supervisor alone owns the public command topic in this mode.
    def scoped(topic):
        return '/br/retry/' + session + topic if session else topic

    def isolate(*topics):
        return [(topic, scoped(topic)) for topic in topics] if session else []
    # Only raw sensors cross a retry boundary. Isolate TF (including cached
    # static transforms), match messages, plans and commands per acquisition.
    tf = isolate('/tf', '/tf_static')
    samples = isolate('/fastlio2/lio_odom', '/fastlio2/body_cloud', '/fastlio2/navigation_cloud')
    icp = isolate('/localizer/match_status', '/localizer/matched_pose', '/localizer/relocalize',
                  '/localizer/relocalize_check')
    site = root/'maps'/a['site']
    ready = a['process_on_input'] == 'true'
    lio_file = share('fastlio2')/'config'/a['lio_config']
    robot = load(cfg/'robot.yaml')
    i_b, i_l = extrinsics(robot, load(lio_file))
    nav = mode in ('auto','slam','control','odom')
    camera = None
    if nav and a['camera']=='true' and robot.get('base_from_depth_optical') is not None:
        camera = dict(frame=robot['depth_optical_frame'],topic=robot['depth_points_topic'],
                      matrix=pose(robot['base_from_depth_optical']).tolist())
    nodes = [static('body','base_link',i_b,tf), static('body','livox_frame',i_l,tf)]
    if a['sensor'] == 'true':
        nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(share('livox_ros_driver2')/'launch_ROS2/msg_MID360_launch.py'))))
    if a['camera'] == 'true':
        nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(share('realsense2_camera')/'launch/rs_launch.py')),
            launch_arguments={'align_depth.enable':'true',
                                        'pointcloud.enable':'true' if camera else 'false'}.items()))
    if os.getenv('BR_FILTER_REPLAY')=='1':
        from br_bringup.mechanism import validate_config
        mechanism=load(cfg/'mechanism.yaml')
        validate_config(mechanism)
        if mode!='mapping' or a['sensor']!='false' or mechanism['sensor_carriage']!='fixed':
            raise ValueError('仅限固定传感器、离线建图。动态车架只使用独立 TF 观测')
        samples=samples+[('/livox/lidar','/br/lidar/lio_input')]
    nodes.append(Node(package='fastlio2', executable='lio_node',namespace='fastlio2',
                      additional_env={'OMP_WAIT_POLICY':'PASSIVE'} if ready else {},
                      remappings=tf + samples + isolate('/fastlio2/quality'),
                      parameters=[{'config_path':str(lio_file), 'process_on_input':ready}]))
    if mode not in ('localization','odom') and not (session and mode == 'auto'):
        # During automatic selection neither candidate may publish /tf directly.
        nodes.append(Node(package='pgo', executable='pgo_node', namespace='pgo',
            parameters=[{'config_path':str(share('pgo')/'config/pgo.yaml'),
                         'process_on_input':ready, 'loop_z_sigma_deg':float(a['loop_z_sigma_deg']),
                         'body_from_base':i_b.flatten().tolist()}],
            remappings=[] if mode == 'mapping' else samples + [('/tf',scoped('/br/slam_tf'))]))
    if mode == 'mapping':
        if os.getenv('BR_RECORD_MAP') == '1':
            from br_bringup.recording import command
            nodes.insert(0, ExecuteProcess(cmd=command(root,a['site']),output='screen',
                                           sigterm_timeout='30',sigkill_timeout='10'))
        return nodes

    key = a['team']+'_'+a['start']
    starts = load(cfg/'start_poses.yaml') or {}
    route_goal = os.getenv('BR_ROUTE_GOAL')
    if route_goal:
        from br_bringup.compile_field import approved
        from br_bringup.mission_route import plan
        if mode != 'auto' or session or a['payload'] != 'empty' or a['guard'] != 'true' or os.getenv('BR_NAV_UART'):
            raise ValueError('仅支持独立空载预览')
        routes, build = approved(root,a['site'],a['team'])
        source = next((i for i,v in routes['nodes'].items() if v['name']==key),None)
        if not source or not plan(routes,source,route_goal):
            raise ValueError('起点或目标无效')
        if key not in starts:
            starts[key] = xyzrpy(np.asarray(routes['nodes'][source]['field_from_base']))
    if key not in starts:
        raise ValueError('Missing measured field pose: '+key)
    start_pose = xyzrpy(pose(starts[key]))
    pcd = site/'map.pcd'
    candidate = ''
    alignment = [0.0]*6
    if mode not in ('slam','odom'):
        try:
            data = routes['calibration'] if route_goal else load(site/'alignment.yaml')
            if not isinstance(data,dict) or data['map_sha256'] != digest(pcd):
                raise ValueError('Map and alignment do not match')
            alignment = xyzrpy(pose(data['field_from_map']))
            candidate = str(pcd)
        except (ValueError,TypeError,KeyError,OSError,yaml.YAMLError) as exc:
            if mode == 'localization' or session:
                raise
            print('No usable calibrated map; using fixed-start SLAM:',exc,flush=True)
    if candidate:
        nodes.append(Node(package='localizer', executable='localizer_node', namespace='localizer',
            parameters=[{'config_path':str(share('localizer')/'config/localizer.yaml'),
                         'require_support':bool(session), 'wide_retry':wide,
                         'body_from_base':i_b.flatten().tolist()}],
            remappings=samples + icp + [('/tf',scoped('/br/localization_tf'))]))
    timeout = float(a['timeout'])
    if not np.isfinite(timeout) or timeout <= 0:
        raise ValueError('Expected positive timeout')
    nodes.append(Node(package='br_bringup', executable='selector',
        remappings=tf + samples + icp + isolate('/br/position_source','/br/slam_tf','/br/localization_tf'),
        parameters=[{'mode':'localization' if session and candidate else mode,
                     'managed':bool(session), 'wide_retry':wide, 'pcd':candidate, 'alignment':alignment,
                     'start_pose':start_pose,'body_from_base':xyzrpy(i_b),'timeout':timeout}]))
    if route_goal:
        nodes.append(Node(package='br_bringup',executable='route_preview',output='screen',
            arguments=[source,route_goal,a['site'],a['team']]))
        return nodes
    if nav:
        graph = cfg/'topology_map.json'
        topo = json.loads(graph.read_text())
        if not topo['nodes'] or not topo['edges']:
            raise ValueError('No commissioned field routes')
        operations = operation_table(topo, load(cfg/'robot.yaml').get('tools', {}))
        for name, item in topo['nodes'].items():
            if item.get('transit', 'auto') not in ('auto', 'pass', 'stop'):
                raise ValueError(f'Invalid transit policy at {name}')
        for e in topo['edges']:
            cost = float(e.get('cost',1.0))
            if not np.isfinite(cost) or cost <= 0 or any(e[k] not in topo['nodes'] for k in ('from','to')):
                raise ValueError('Invalid topology edge')
            if e.get('verified') is not True:
                raise ValueError('Only verified edges may enter control')
        area = profile(root,site.name,a['team'],a['payload'])
        if area and a['guard'] != 'true':
            raise ValueError('已核验场地要求开启稠密点云及碰撞保护')
        if not area:
            print('未加载场地实测边界，仅沿已核验拓扑边预览，不允许局部绕行',flush=True)
        nodes.append(Node(package='multi_robot_navigation',executable='br_perception',
            remappings=tf + samples + isolate('/br/nav_cloud'),
            additional_env={'BR_DEPTH_CLOUD':json.dumps(camera),'OPENBLAS_NUM_THREADS':'1',
                            'BR_SELF_MASKS':json.dumps(robot.get('self_masks',{}).get(a['payload'],[]))},
            parameters=[{'base_from_imu':np.linalg.inv(i_b).flatten().tolist()}]))
        for exe in ('nav_scheduler','nav_controller'):
            nodes.append(Node(package='multi_robot_navigation', executable=exe,
                additional_env={'BR_TOPOLOGY':str(graph), 'BR_OPERATIONS':json.dumps(operations),
                                'BR_MOTION_LOG':str(root/'log'/'motion'),
                                'BR_ARENA':json.dumps(area),'OPENBLAS_NUM_THREADS':'1'},
                parameters=[{'omni':True,'dense_cloud':True,'global_frame':'field','tf_timeout':0.35,
                             'cloud_guard':a['guard']=='true','payload':a['payload'],
                             'base_from_imu':np.linalg.inv(i_b).flatten().tolist()}],
                remappings=tf + samples + [('/cmd_vel',scoped(('/br/serial/cmd_vel' if os.getenv('BR_NAV_UART') == '1' else '/br/preview/cmd_vel')))] + isolate(
                    '/br/nav_cloud','/global_plan','/br/local_costmap',
                    '/nav_goal_name','/nav_path','/nav_cancel','/nav_pause','/nav_resume',
                    '/nav_stopped','/nav_complete','/navigation_complete','/br/navigation_result',
                    '/br/route_blocked','/br/controller_ready','/br/planner_ready')))
    return nodes


def generate_launch_description():
    choices = dict(wide_retry=['false','true'],process_on_input=['false','true'], mode=['mapping','localization','control','auto','slam','odom'],site=['school','test','match'],
                   team=['blue','red'],payload=['empty','earth','sky'],start=['ground1','ground2','l1'],
                   lio_config=['lio.yaml','mid360_03.yaml','mid360_03_xy.yaml','mid360_03_xyz.yaml','mid360_03_single.yaml','mid360_03_front.yaml','mid360_03_seed.yaml'],
                   sensor=['false','true'],guard=['true','false'],camera=['false','true'])
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v[0],choices=v)
                              for k,v in choices.items()]+[DeclareLaunchArgument('retry_session', default_value=''),
                              DeclareLaunchArgument('timeout', default_value='5.0'),
                              DeclareLaunchArgument('loop_z_sigma_deg', default_value='0.0'),OpaqueFunction(function=start)])
