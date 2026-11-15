"""L21+ SLAM 启动文件

用法：
  ros2 launch px4_practice slam.launch.py                      # 建图模式
  ros2 launch px4_practice slam.launch.py mode:=localization   # 定位模式（默认读 room1）
  ros2 launch px4_practice slam.launch.py mode:=localization map_file:=/home/zhang/px4_ws/maps/room2

注意：
  1. 建图和定位都要求 TF 树上 local_origin 只有一个父节点。
     所以启动前必须关掉 world -> local_origin 那个静态广播：
         pkill -f tf_world_origin
     否则 map -> local_origin 和 world -> local_origin 打架，TF 树会裂。
  2. 定位模式下不要传 map_start_pose，这个版本的 slam_toolbox 会直接
     在 Ceres 里崩（Parameter block not found）。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    mode = LaunchConfiguration('mode')
    map_file = LaunchConfiguration('map_file')

    is_mapping = IfCondition(
        PythonExpression(["'", mode, "' == 'mapping'"]))
    is_localization = IfCondition(
        PythonExpression(["'", mode, "' == 'localization'"]))

    common_params = {
        'use_sim_time': True,
        'map_frame': 'map',
        'odom_frame': 'local_origin',
        'base_frame': 'base_link',
        'scan_topic': '/scan',
        'resolution': 0.05,
    }

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping',
                              description='mapping 或 localization'),
        DeclareLaunchArgument('map_file',
                              default_value='/home/zhang/px4_ws/maps/room1',
                              description='定位模式下要加载的位姿图（不带扩展名）'),

        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[dict(common_params, mode='mapping')],
            condition=is_mapping,
        ),

        Node(
            package='slam_toolbox',
            executable='localization_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[dict(common_params,
                             mode='localization',
                             map_file_name=map_file)],
            condition=is_localization,
        ),
    ])
