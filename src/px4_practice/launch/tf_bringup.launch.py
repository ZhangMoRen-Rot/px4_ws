from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    world_x = LaunchConfiguration('world_x')
    world_y = LaunchConfiguration('world_y')
    world_z = LaunchConfiguration('world_z')

    return LaunchDescription([
        DeclareLaunchArgument('world_x', default_value = '1.01'),
        DeclareLaunchArgument('world_y', default_value = '0.98'),
        DeclareLaunchArgument('world_z', default_value = '0.04'),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_world_origin',
            arguments=[world_x, world_y, world_z, '0','0','0','world','local_origin'],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_rplidar',
            arguments=['0','0','0.1','0','0','0','base_link','rplidar_link'],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_camera',
            arguments=['-0.159','-0.044','0.045',
                       '0','0','0','base_link','camera_link'],
            output='screen',
        ),
        # L22：朝下相机。pitch 90 度让 +X（前）变成 -Z（下）。
        # 参数顺序是 x y z yaw pitch roll parent child。
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_camera_down',
            arguments=['0.108','0','-0.01',
                       '0','1.5708','0','base_link','camera_down_link'],
            output='screen',
        ),
        Node(
            package='px4_practice',
            executable='tf_broadcaster',
            name='tf_broadcaster',
            parameters=[{'use_sim_time': True}],
            output='screen',
            respawn =True,
            respawn_delay = 2.0,

        ),
    ])