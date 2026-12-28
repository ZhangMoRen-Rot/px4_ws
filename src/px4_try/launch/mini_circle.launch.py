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
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value='true',
        description="是否使用仿真时钟(/clock)；真机运行时传 false"
    )
    use_sim_time = LaunchConfiguration('use_sim_time')
    servo_params_file_arg = DeclareLaunchArgument(
        "servo_params_file",
        default_value=os.path.join(
            get_package_share_directory("px4_try"), "config", "servo_params.yaml"
        ),
        description="视觉伺服参数 YAML 文件；做单变量实验时可复制修改后传入"
    )
    servo_params_file = LaunchConfiguration('servo_params_file')
    altitude_arg = DeclareLaunchArgument(
        "takeoff_height",
        default_value='3.0',
        description="飞行高度"
    )
    altitude = LaunchConfiguration('takeoff_height')
    search_timeout_arg = DeclareLaunchArgument(
        "search_timeout",
        default_value='5.0',
        description="搜索超时时间(s),超时后升高重试"
    )
    search_timeout = LaunchConfiguration('search_timeout')
    search_climb_timeout_arg = DeclareLaunchArgument(
        "search_climb_timeout",
        default_value='5.0',
        description="重试爬升等待超时(s),超时直接降落"
    )
    search_climb_timeout = LaunchConfiguration('search_climb_timeout')
    retry_height_arg = DeclareLaunchArgument(
        "retry_height",
        default_value='0.5',
        description="每次搜索重试升高高度(m)"
    )
    retry_height = LaunchConfiguration('retry_height')
    max_retries_arg = DeclareLaunchArgument(
        "max_retries",
        default_value='3',
        description="搜索重试最大次数"
    )
    max_retries = LaunchConfiguration('max_retries')
    research_timeout_arg = DeclareLaunchArgument(
        "research_timeout",
        default_value='1.0',
        description="到达重试高度后重新搜索的超时时间(s)"
    )
    research_timeout = LaunchConfiguration('research_timeout')
    capture_confirm_frames_arg = DeclareLaunchArgument(
        "capture_confirm_frames",
        default_value='3',
        description="首次捕获需要连续确认的帧数"
    )
    capture_confirm_frames = LaunchConfiguration('capture_confirm_frames')
    arrive_dist_arg = DeclareLaunchArgument(
        "arrive_dist",
        default_value='0.1',
        description="到达目标点的距离阈值"
    )
    arrive_dist = LaunchConfiguration('arrive_dist')
    align_hold_time_arg = DeclareLaunchArgument(
        "align_hold_time",
        default_value='2.0',
        description="连续稳定对准多久后才开始下降(s)"
    )
    align_hold_time = LaunchConfiguration('align_hold_time')
    align_timeout_arg = DeclareLaunchArgument(
        "align_timeout",
        default_value='20.0',
        description="对准总超时(s),超时仍误差大于阈值则降落"
    )
    align_timeout = LaunchConfiguration('align_timeout')
    descend_rate_arg = DeclareLaunchArgument(
        "descend_rate",
        default_value='0.3',
        description="下降速度(m/s),下降时仍保持视觉跟踪"
    )
    descend_rate = LaunchConfiguration('descend_rate')
    land_alt_arg = DeclareLaunchArgument(
        "land_alt",
        default_value='1.2',
        description="下降到该可见高度后停止下降并保持低空跟踪(m)"
    )
    land_alt = LaunchConfiguration('land_alt')
    descent_timeout_arg = DeclareLaunchArgument(
        "descent_timeout",
        default_value='20.0',
        description="下降阶段超时(s)"
    )
    descent_timeout = LaunchConfiguration('descent_timeout')
    hold_duration_arg = DeclareLaunchArgument(
        "hold_duration",
        default_value='2.0',
        description="低空保持跟踪多久后开始末段下降(s);0表示一直保持跟踪"
    )
    hold_duration = LaunchConfiguration('hold_duration')
    hold_timeout_arg = DeclareLaunchArgument(
        "hold_timeout",
        default_value='20.0',
        description="低空保持等待末段下降的超时(s),仅在 final_descent 且 hold_duration>0 时生效"
    )
    hold_timeout = LaunchConfiguration('hold_timeout')
    final_descent_arg = DeclareLaunchArgument(
        "final_descent",
        default_value='true',
        description="是否在低空保持后继续末段下降到近板面"
    )
    final_descent = LaunchConfiguration('final_descent')
    final_descend_rate_arg = DeclareLaunchArgument(
        "final_descend_rate",
        default_value='0.2',
        description="末段下降速度(m/s)"
    )
    final_descend_rate = LaunchConfiguration('final_descend_rate')
    touchdown_alt_arg = DeclareLaunchArgument(
        "touchdown_alt",
        default_value='0.20',
        description="末段下降到该高度后转 PX4 LAND(m,相对起飞地面)"
    )
    touchdown_alt = LaunchConfiguration('touchdown_alt')
    final_lost_timeout_arg = DeclareLaunchArgument(
        "final_lost_timeout",
        default_value='0.5',
        description="末段丢视觉后继续盲降的容忍时间(s)"
    )
    final_lost_timeout = LaunchConfiguration('final_lost_timeout')
    final_descent_timeout_arg = DeclareLaunchArgument(
        "final_descent_timeout",
        default_value='15.0',
        description="末段下降超时(s)"
    )
    final_descent_timeout = LaunchConfiguration('final_descent_timeout')
    lost_hold_time_arg = DeclareLaunchArgument(
        "lost_hold_time",
        default_value='0.5',
        description="短时丢帧冻结等待时间(s)"
    )
    lost_hold_time = LaunchConfiguration('lost_hold_time')
    lost_retry_timeout_arg = DeclareLaunchArgument(
        "lost_retry_timeout",
        default_value='3.0',
        description="丢失超过此时间后爬升/安全兜底(s)"
    )
    lost_retry_timeout = LaunchConfiguration('lost_retry_timeout')
    reacquire_total_timeout_arg = DeclareLaunchArgument(
        "reacquire_total_timeout",
        default_value='15.0',
        description="重捕状态总超时(s),防止间歇检测导致无限悬停"
    )
    reacquire_total_timeout = LaunchConfiguration('reacquire_total_timeout')
    reacquire_climb_timeout_arg = DeclareLaunchArgument(
        "reacquire_climb_timeout",
        default_value='5.0',
        description="重捕爬升到安全高度的超时(s)"
    )
    reacquire_climb_timeout = LaunchConfiguration('reacquire_climb_timeout')
    close_land_dist_arg = DeclareLaunchArgument(
        "close_land_dist",
        default_value='0.4',
        description="末段最后视觉距离小于此值才允许就近转LAND(m)"
    )
    close_land_dist = LaunchConfiguration('close_land_dist')
    reacquire_confirm_frames_arg = DeclareLaunchArgument(
        "reacquire_confirm_frames",
        default_value='3',
        description="重捕需要连续确认的帧数"
    )
    reacquire_confirm_frames = LaunchConfiguration('reacquire_confirm_frames')
    retry_alt_arg = DeclareLaunchArgument(
        "retry_alt",
        default_value='2.0',
        description="重捕安全高度(m,相对起飞地面)"
    )
    retry_alt = LaunchConfiguration('retry_alt')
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

    rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value='true',
        description="是否启动 RViz2 可视化"
    )
    use_rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        use_sim_time_arg,
        servo_params_file_arg,
        altitude_arg,
        search_timeout_arg,
        search_climb_timeout_arg,
        retry_height_arg,
        max_retries_arg,
        research_timeout_arg,
        capture_confirm_frames_arg,
        arrive_dist_arg,
        align_hold_time_arg,
        align_timeout_arg,
        descend_rate_arg,
        land_alt_arg,
        descent_timeout_arg,
        hold_duration_arg,
        hold_timeout_arg,
        final_descent_arg,
        final_descend_rate_arg,
        touchdown_alt_arg,
        final_lost_timeout_arg,
        final_descent_timeout_arg,
        lost_hold_time_arg,
        lost_retry_timeout_arg,
        reacquire_total_timeout_arg,
        reacquire_climb_timeout_arg,
        close_land_dist_arg,
        reacquire_confirm_frames_arg,
        retry_alt_arg,
        marker_stale_timeout_arg,
        odom_stale_timeout_arg,
        odom_lost_land_timeout_arg,
        rviz_arg,

        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=['1.01', '0.98', '0.04', '0', '0', '0', 'world', 'local_origin'],
            parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
        ),

        Node(
            package="px4_practice",
            executable="tf_broadcaster",
            parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
            output="log",
        ),

        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=['0.108', '0', '-0.01', '0', '1.5708', '0',
                       'base_link', 'camera_down_link'],
            parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
            output="log",
        ),
        Node(
            package="px4_try",
            executable="aruco_detector",
            parameters=[{
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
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
            parameters=[servo_params_file, {
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "takeoff_height": ParameterValue(altitude, value_type=float),
                "search_timeout": ParameterValue(search_timeout, value_type=float),
                "search_climb_timeout": ParameterValue(search_climb_timeout, value_type=float),
                "retry_height": ParameterValue(retry_height, value_type=float),
                "max_retries": ParameterValue(max_retries, value_type=int),
                "research_timeout": ParameterValue(research_timeout, value_type=float),
                "capture_confirm_frames": ParameterValue(capture_confirm_frames, value_type=int),
                "arrive_dist": ParameterValue(arrive_dist, value_type=float),
                "align_hold_time": ParameterValue(align_hold_time, value_type=float),
                "align_timeout": ParameterValue(align_timeout, value_type=float),
                "descend_rate": ParameterValue(descend_rate, value_type=float),
                "land_alt": ParameterValue(land_alt, value_type=float),
                "descent_timeout": ParameterValue(descent_timeout, value_type=float),
                "hold_duration": ParameterValue(hold_duration, value_type=float),
                "hold_timeout": ParameterValue(hold_timeout, value_type=float),
                "final_descent": ParameterValue(final_descent, value_type=bool),
                "final_descend_rate": ParameterValue(final_descend_rate, value_type=float),
                "touchdown_alt": ParameterValue(touchdown_alt, value_type=float),
                "final_lost_timeout": ParameterValue(final_lost_timeout, value_type=float),
                "final_descent_timeout": ParameterValue(final_descent_timeout, value_type=float),
                "lost_hold_time": ParameterValue(lost_hold_time, value_type=float),
                "lost_retry_timeout": ParameterValue(lost_retry_timeout, value_type=float),
                "reacquire_total_timeout": ParameterValue(reacquire_total_timeout, value_type=float),
                "reacquire_climb_timeout": ParameterValue(reacquire_climb_timeout, value_type=float),
                "close_land_dist": ParameterValue(close_land_dist, value_type=float),
                "reacquire_confirm_frames": ParameterValue(reacquire_confirm_frames, value_type=int),
                "retry_alt": ParameterValue(retry_alt, value_type=float),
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
            parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
            condition=IfCondition(use_rviz),
            output="log",
        ),
        Node(
            package="rqt_console",
            executable="rqt_console",
        ),
    ])
