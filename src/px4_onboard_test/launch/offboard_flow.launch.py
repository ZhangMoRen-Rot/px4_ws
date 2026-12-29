from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    takeoff_height = LaunchConfiguration('takeoff_height')
    hover_time = LaunchConfiguration('hover_time')
    takeoff_timeout = LaunchConfiguration('takeoff_timeout')
    position_loss_timeout = LaunchConfiguration('position_loss_timeout')
    mode_loss_timeout = LaunchConfiguration('mode_loss_timeout')
    max_altitude = LaunchConfiguration('max_altitude')
    landed_max_alt = LaunchConfiguration('landed_max_alt')
    pos_stale_timeout = LaunchConfiguration('pos_stale_timeout')
    status_stale_timeout = LaunchConfiguration('status_stale_timeout')

    return LaunchDescription([
        DeclareLaunchArgument('takeoff_height', default_value='1.5',
                              description='Offboard 爬升目标高度 (m)'),
        DeclareLaunchArgument('hover_time', default_value='5.0',
                              description='到高度后悬停时间 (s)'),
        DeclareLaunchArgument('takeoff_timeout', default_value='20.0',
                              description='爬升超时 (s), 超时直接切 LAND'),
        DeclareLaunchArgument('position_loss_timeout', default_value='0.5',
                              description='定位连续失效多久触发保护 (s)'),
        DeclareLaunchArgument('mode_loss_timeout', default_value='0.5',
                              description='空中 OFFBOARD 模式连续丢失多久触发保护 (s)'),
        DeclareLaunchArgument('max_altitude', default_value='3.0',
                              description='相对起飞点最大允许高度 (m), 超限切 LAND'),
        DeclareLaunchArgument('landed_max_alt', default_value='0.5',
                              description='判定落地成功时的最大高度 (m), 需配合已上锁'),
        DeclareLaunchArgument('pos_stale_timeout', default_value='0.3',
                              description='vehicle_local_position 消息新鲜度阈值 (s)'),
        DeclareLaunchArgument('status_stale_timeout', default_value='1.5',
                              description='vehicle_status 消息新鲜度阈值 (s)，PX4 稳态 2Hz 需 >0.5s'),
        Node(
            package='px4_onboard_test',
            executable='offboard_flow',
            name='offboard_flow',
            output='screen',
            parameters=[{
                'takeoff_height': ParameterValue(takeoff_height, value_type=float),
                'hover_time': ParameterValue(hover_time, value_type=float),
                'takeoff_timeout': ParameterValue(takeoff_timeout, value_type=float),
                'position_loss_timeout': ParameterValue(position_loss_timeout, value_type=float),
                'mode_loss_timeout': ParameterValue(mode_loss_timeout, value_type=float),
                'max_altitude': ParameterValue(max_altitude, value_type=float),
                'landed_max_alt': ParameterValue(landed_max_alt, value_type=float),
                'pos_stale_timeout': ParameterValue(pos_stale_timeout, value_type=float),
                'status_stale_timeout': ParameterValue(status_stale_timeout, value_type=float),
            }],
        ),
    ])
