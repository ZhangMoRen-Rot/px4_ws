import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import LaunchConfiguration
from launch.actions import EmitEvent
from launch.events import Shutdown


def generate_launch_description():
    rviz_config = os.path.join(
        get_package_share_directory("px4_try"), "rviz", "mini_circle.rviz"
    )
    altitude_arg = DeclareLaunchArgument(
        "takeoff_height",
        default_value='3.0',
        description="飞行高度"
    )
    altitude = LaunchConfiguration('takeoff_height')
    arrive_dist_arg = DeclareLaunchArgument(
        "arrive_dist",
        default_value='0.1',
        description="到达目标点的距离阈值"
    )
    arrive_dist = LaunchConfiguration('arrive_dist')
    marker_stale_timeout_arg = DeclareLaunchArgument(
        "marker_stale_timeout",
        default_value='0.5',
        description="标记丢失超时时间"
    )
    marker_stale_timeout = LaunchConfiguration('marker_stale_timeout')
    odom_stale_timeout_arg = DeclareLaunchArgument(
        "odom_stale_timeout",
        default_value='0.5',
        description="里程计断流判定阈值(s),超过则冻结任务决策"
    )
    odom_stale_timeout = LaunchConfiguration('odom_stale_timeout')
    odom_lost_land_timeout_arg = DeclareLaunchArgument(
        "odom_lost_land_timeout",
        default_value='3.0',
        description="里程计断流超过该时长(s)就放弃等待,强制降落"
    )
    odom_lost_land_timeout = LaunchConfiguration('odom_lost_land_timeout')

    # 是否启动 RViz。默认开,用 rviz:=false 可以关掉(比如纯录包时省资源)
    rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value='true',
        description="是否启动 RViz2 可视化"
    )
    use_rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        altitude_arg,
        arrive_dist_arg,
        marker_stale_timeout_arg,
        odom_stale_timeout_arg,
        odom_lost_land_timeout_arg,
        rviz_arg,

        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=['0', '0', '0', '0', '0', '0', 'world', 'local_origin'],
        ),

        Node(
            package="px4_practice",
            executable="tf_broadcaster",
            parameters=[{"use_sim_time": ParameterValue(True, value_type=bool)}],
            output="log",
        ),

        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=['0.108', '0', '-0.01', '0', '1.5708', '0',
                       'base_link', 'camera_down_link'],
            output="log",
        ),
        Node(
            package="px4_try",
            executable="aruco_detector",
            parameters=[{
                "image_topic": "/down_camera/image_raw",
                "frame_id": "camera_down_link",
                # 内参对标亚博 IMX219 摄像头(对角 FOV 77 度,4:3 传感器)。
                # 水平 FOV 64.94 度 -> f = 320/tan(32.47) = 502.87 px (640x480)
                # 主点在图像中心。
                # 注意:这是仿真用的理论值,换到实物相机必须重新标定。
                "fx": 502.869,
                "cx": 320.5,
                "cy": 240.5,
            }],
            output="log",
        ),
        Node(
            package="px4_try",
            executable="mini_circle",
            parameters=[{
                "takeoff_height": ParameterValue(altitude, value_type=float),
                "arrive_dist": ParameterValue(arrive_dist, value_type=float),
                "marker_stale_timeout": ParameterValue(marker_stale_timeout, value_type=float),
                "odom_stale_timeout": ParameterValue(odom_stale_timeout, value_type=float),
                "odom_lost_land_timeout": ParameterValue(odom_lost_land_timeout, value_type=float),
            }],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            parameters=[{"use_sim_time": ParameterValue(True, value_type=bool)}],
            output="log",
        ),
    ])
