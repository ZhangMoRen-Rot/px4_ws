from launch import LaunchDescription
from launch_ros.actions import Node

RVIZ_CFG = '/home/zhang/px4_ws/scan.rviz'


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz',
            arguments=['-d', RVIZ_CFG],
            parameters=[{'use_sim_time': True}],
            output='screen',
        )
    ])
