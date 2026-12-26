
python /home/cxy/nav_ws/src/multi_robot_navigation/scripts/main.py
python /home/cxy/nav2_ws/src/multi_robot_navigation/multi_robot_navigation/test/topology_editor.py


./slam/start_loc.sh loc
# 终端 1：发布目标点位
ros2 topic pub /goal_pose geometry_msgs/msg/PoseStamped \
"{header: {stamp: {sec: 0, nanosec: 0}, frame_id: 'map'}, pose: {position: {x: 2.0, y: 0.0, z: 0.0}, orientation: {x: 0, y: 0, z: 0, w: 1}}}" --once

# 终端 2：发布目标名称
ros2 topic pub /nav_goal_name std_msgs/msg/String "{data: '0'}" --once

# 终端 3：暂停导航
ros2 topic pub /nav_pause std_msgs/msg/String "data: 'pause'" -1

# 终端 4：恢复导航
ros2 topic pub /nav_resume std_msgs/msg/String "data: 'resume'" -1
# 终端 ：取消导航
ros2 topic pub /nav_cancel std_msgs/msg/String "data: 'cancel'" -1 

# 终端 5：查看完成通知
ros2 topic echo /navigation_complete

self.nav_complete_pub = self.create_publisher(String, '/navigation_complete', 10)


# 记录点位
ros2 topic pub /record_point std_msgs/msg/String "data: '0'" -1

# 发布目标名称
ros2 topic pub /nav_goal_name std_msgs/msg/String "data: '0'" -1

#  删除点位测试
ros2 topic pub /delete_point std_msgs/msg/String "data: '0'" -1


# 连边
ros2 topic pub /add_edge std_msgs/msg/String "data: '0,1'" -1

# 删除边
ros2 topic pub /remove_edge std_msgs/msg/String "data: '1,0'" -1

ros2 topic pub /test_goal std_msgs/msg/String "data: '180'" -1
# 180°测试
ros2 topic pub  /nav_path nav_msgs/msg/Path "
header: {frame_id: 'map'}
poses:
- header: {frame_id: 'map'}
  pose:
    position: {x: 0.0, y: 0.0, z: 0.0}
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
- header: {frame_id: 'map'}
  pose:
    position: {x: 0.0, y: 0.0, z: 0.0}
    orientation: {x: 0.0, y: 0.0, z: 1.0, w: 0.0}
" -1
# 45°
ros2 topic pub --once /nav_path nav_msgs/msg/Path "
header: {frame_id: 'map'}
poses:
- {header: {frame_id: 'map'}, pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}
- {header: {frame_id: 'map'}, pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.3827, w: 0.9239}}}
"
# 90°
ros2 topic pub  /nav_path nav_msgs/msg/Path "
header: {frame_id: 'map'}
poses:
- header: {frame_id: 'map'}
  pose:
    position: {x: 0.0, y: 0.0, z: 0.0}
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
- header: {frame_id: 'map'}
  pose:
    position: {x: 1.0, y: 0.0, z: 0.0}
    orientation: {x: 0.0, y: 0.0, z: -0.7071, w: 0.7071}
" -1
## 导航中换目标

调度器和控制器需一起升级。上层仍向 /nav_goal_name 发目标名称，整项完成仍由
/navigation_complete 返回目标名称。调度器是 /nav_path 的唯一任务发布者。
每个段以 Path.header.stamp 的发送时间为标识，/nav_complete 回传同一标识
（秒.九位纳秒）。旧版空字符串不能推进调度。

抢占期间，同一 /nav_path 发布者发送带非零时间戳的空路径。控制器退出旧段，
发零速度后从 /nav_stopped 回传标识。这只确认控制程序已停止旧段，未测量底盘
是否静止。调度器等待最新停止确认，再查询 TF 并重新规划。无确认时不下发新段，
恢复通信后可重发目标。请勿在执行任务时使用其他发布者手动发送路径。
