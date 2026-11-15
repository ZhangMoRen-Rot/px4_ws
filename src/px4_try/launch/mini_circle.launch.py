import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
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
        default_value = '3.0',
        description = "飞行高度"
    )
    altitude = LaunchConfiguration('takeoff_height')
    arrive_dist_arg = DeclareLaunchArgument(
        "arrive_dist",
        default_value = '0.1',
        description = "到达目标点的距离阈值"
    )
    arrive_dist = LaunchConfiguration('arrive_dist')
    marker_stale_timeout_arg = DeclareLaunchArgument(
        "marker_stale_timeout",
        default_value = '0.5',
        description = "标记丢失超时时间"
    )
    marker_stale_timeout = LaunchConfiguration('marker_stale_timeout')
    return LaunchDescription([
        altitude_arg,
        arrive_dist_arg,
        marker_stale_timeout_arg,
        Node(
            package="tf2_ros",
            executable = "static_transform_publisher",
            arguments = ['0','0','0','0','0','0','world','local_origin'],
        ),
        Node(
            package="px4_practice",
            executable = "tf_broadcaster",
            parameters=[{"use_sim_time": True}],
            output="screen",
        ),
        Node(
            package="tf2_ros",
            executable = "static_transform_publisher",
            arguments = ['0.108','0','-0.01','0','1.5708','0','base_link','camera_down_link'],  #给launch文件本身的参数
            #启动参数,只在启动的时候有用        
        ),
        Node(
            package="px4_try",
            executable = "aruco_detector",
            parameters=[{
                "image_topic": "/down_camera/image_raw",
                "frame_id": "camera_down_link",
                "fx": 554.256,
                "cx": 320.5,
                "cy": 240.5,
            }],
            output="screen",
        ),
        Node(
            package="px4_try",
            executable = "mini_circle",
            parameters=[{"takeoff_height": ParameterValue(altitude, value_type=float),
                          "arrive_dist": ParameterValue(arrive_dist, value_type=float), 
                          "marker_stale_timeout": ParameterValue(marker_stale_timeout, value_type=float)}],
            output="screen",
            on_exit = EmitEvent(event=Shutdown(reason="降落完成,退出launch文件")),
        ),
        Node(
            package="rviz2",
            executable = "rviz2",
            arguments = ["-d", rviz_config],
            parameters=[{"use_sim_time": True}],
            output="screen",
        ),
        Node(
            package="rqt_graph",
            executable = "rqt_graph",
            output="screen",
        ),
        Node(
            package="rqt_console",
            executable = "rqt_console",
            output="screen",
        )
    ])