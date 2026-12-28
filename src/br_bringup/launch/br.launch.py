import json
import os
from pathlib import Path
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from br_bringup.geometry import digest, extrinsics, pose, xyzrpy
from br_bringup.survey import operation_table


def share(pkg):
    return Path(get_package_share_directory(pkg))


def load(path):
    return yaml.safe_load(path.read_text())


def static(parent, child, transform):
    args = []
    for key, value in zip(('x','y','z','roll','pitch','yaw'), xyzrpy(transform)):
        args.extend(['--'+key, str(value)])
    return Node(package='tf2_ros', executable='static_transform_publisher',
                name='tf_'+child, arguments=args+['--frame-id',parent,'--child-frame-id',child])


def start(ctx):
    a = ctx.launch_configurations
    root = Path(os.environ['UP_WS'])
    cfg = root/'field'
    mode = a['mode']
    site = root/'maps'/a['site']
    lio_file = share('fastlio2')/'config/lio.yaml'
    i_b, i_l = extrinsics(load(cfg/'robot.yaml'), load(lio_file))
    nodes = [static('body','base_link',i_b), static('body','livox_frame',i_l)]
    if a['sensor'] == 'true':
        nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(share('livox_ros_driver2')/'launch_ROS2/msg_MID360_launch.py'))))
    if a['camera'] == 'true':
        nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(share('realsense2_camera')/'launch/rs_launch.py')),
            launch_arguments={'align_depth.enable':'true'}.items()))
    nodes.append(Node(package='fastlio2', executable='lio_node',namespace='fastlio2',
                      parameters=[{'config_path':str(lio_file)}]))
    if mode != 'localization':
        # During automatic selection neither candidate may publish /tf directly.
        nodes.append(Node(package='pgo', executable='pgo_node', namespace='pgo',
            parameters=[{'config_path':str(share('pgo')/'config/pgo.yaml'),
                         'body_from_base':i_b.flatten().tolist()}],
            remappings=[] if mode == 'mapping' else [('/tf','/br/slam_tf')]))
    if mode == 'mapping':
        return nodes

    key = a['team']+'_'+a['start']
    starts = load(cfg/'start_poses.yaml') or {}
    if key not in starts:
        raise ValueError('Missing measured field pose: '+key)
    start_pose = xyzrpy(pose(starts[key]))
    pcd = site/'map.pcd'
    candidate = ''
    alignment = [0.0]*6
    if mode != 'slam':
        try:
            data = load(site/'alignment.yaml')
            if not isinstance(data,dict) or data['map_sha256'] != digest(pcd):
                raise ValueError('Map and alignment do not match')
            alignment = xyzrpy(pose(data['field_from_map']))
            candidate = str(pcd)
        except (ValueError,TypeError,KeyError,OSError,yaml.YAMLError) as exc:
            if mode == 'localization':
                raise
            print('No usable calibrated map; using fixed-start SLAM:',exc,flush=True)
    if candidate:
        nodes.append(Node(package='localizer', executable='localizer_node', namespace='localizer',
            parameters=[{'config_path':str(share('localizer')/'config/localizer.yaml')}],
            remappings=[('/tf','/br/localization_tf')]))
    timeout = float(a['timeout'])
    if not np.isfinite(timeout) or timeout <= 0:
        raise ValueError('Expected positive timeout')
    nodes.append(Node(package='br_bringup', executable='selector',
        parameters=[{'mode':mode, 'pcd':candidate, 'alignment':alignment,
                     'start_pose':start_pose,'body_from_base':xyzrpy(i_b),'timeout':timeout}]))
    if mode in ('auto','slam','control'):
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
        for exe in ('nav_scheduler','nav_controller'):
            nodes.append(Node(package='multi_robot_navigation', executable=exe,
                additional_env={'BR_TOPOLOGY':str(graph), 'BR_OPERATIONS':json.dumps(operations),
                                'BR_MOTION_LOG':str(root/'log'/'motion')},
                parameters=[{'omni':True,'global_frame':'field','tf_timeout':0.35,
                             'cloud_guard':a['guard']=='true','payload':a['payload'],
                             'base_from_imu':np.linalg.inv(i_b).flatten().tolist()}],
                remappings=[('/cmd_vel','/br/preview/cmd_vel')]))
    return nodes


def generate_launch_description():
    choices = dict(mode=['mapping','localization','control','auto','slam'],site=['school','test','match'],
                   team=['red','blue'],payload=['empty','earth','sky'],start=['ground1','ground2','l1'],
                   sensor=['false','true'],guard=['true','false'],camera=['false','true'])
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v[0],choices=v)
                              for k,v in choices.items()]+[DeclareLaunchArgument('timeout', default_value='5.0'),OpaqueFunction(function=start)])
