#pragma once

#include <chrono>
#include <deque>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

#include "px4_msgs/msg/vehicle_odometry.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/vehicle_status.hpp"
#include "px4_msgs/msg/vehicle_land_detected.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"

#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "px4_try/flight_state_machine.hpp"
#include "px4_try/mission_state_machine.hpp"
#include "px4_try/vision_servo.hpp"

// 节点层:只管"怎么收发"——订阅、发布、TF、节流、定时器。
// "怎么决策"全部在三个纯逻辑类里,两边通过纯 C++ 结构体对话。
class MiniCircleNode : public rclcpp::Node
{
public:
    MiniCircleNode();

private:
    // tick 流水线:心跳 -> 标记获取 -> 视觉推进 -> 目标更新 -> 飞行状态机 -> 周期指令 -> 发轨迹点
    void tick();

    void marker_get();          // 按最近成功处理帧的时间戳做新鲜度判定
    void handle_marker_pose(const geometry_msgs::msg::PoseStamped & msg);  // 图像回调: 只入队,不阻塞
    void drain_pose_queue(double now_sec);  // tick 内非阻塞消费队列: TF + 逐帧喂 KF
    bool odom_fresh() const;    // 里程计看门狗:距上一帧超过 odom_stale_timeout_ 就返回 false
    void report_landing_error();
    px4_try::Pose2D pose2d() const;

    void publish_setpoint();
    void publish_offboard_mode();
    void publish_command(px4_msgs::msg::VehicleCommand& cmd);
    void send_mode_offboard();
    void send_land();
    void send_arm(bool arm);

    rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_pub_;
    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_pub_;
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr setpoint_pub_;

    rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_detected_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr aruco_sub_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    geometry_msgs::msg::PoseStamped aruco_pose_;
    rclcpp::TimerBase::SharedPtr timer_;

    px4_msgs::msg::VehicleStatus status_;
    px4_msgs::msg::VehicleLandDetected land_detected_;
    px4_msgs::msg::VehicleOdometry odom_;

    // 纯逻辑:状态机与伺服,零 ROS 依赖
    px4_try::FlightStateMachine fsm_;
    px4_try::MissionStateMachine msm_;
    px4_try::VisionServo servo_;
    px4_try::MissionConfig mission_cfg_;

    bool has_odom_ = false, has_status_ = false, ground_set_ = false, marker_detected_ = false;
    bool has_land_detected_ = false;
    bool has_processed_pose_ = false;                                                          // 是否至少成功处理过一帧视觉
    bool mission_done_ = false, mission_failed_ = false;
    double ground_z_ = 0.0, start_x_ = 0.0, start_y_ = 0.0;                                     // 任务开始时的起点位置
    double tx_ = 0.0, ty_ = 0.0, tz_ = 0.0, t_vx_ = 0.0, t_vy_ = 0.0, t_ax_ = 0.0, t_ay_ = 0.0;  // 目标位置/速度/加速度,由视觉伺服输出
    double marker_dx_ = 0.0, marker_dy_ = 0.0;                                                  // base_link 下标记偏移(FRD:y 朝右)  机体系下的偏移
    double marker_wx_ = 0.0, marker_wy_ = 0.0;                                                  // 世界系下的位置坐标
    bool has_marker_ = false, landing_reported_ = false;
    double handoff_error_m_ = -1.0;                                                             // 转 PX4 LAND 时的水平误差,用于落点校验
    bool handoff_captured_ = false;
    double land_close_time_ = -1.0;
    double last_marker_dist_ = 1e9;                                                            // 最近一次视觉看到板的三维距离(m),用于末段近距判断                                                             // LAND 前/过程中最近一次看到板在近距离(<0.20m)的时刻
    double marker_stale_timeout_ = 0.5;                                                         // 标记超过这么久没新消息就认为丢失
    double odom_stale_timeout_ = 0.5;                                                           // 里程计断流阈值(s),超过就冻结任务决策(见 tick 里的看门狗)
    double odom_lost_land_timeout_ = 3.0;                                                       // 断流超过这么久就放弃等待,强制降落
    bool odom_lost_ = false;                                                                    // 当前是否处于断流中;只用于"恢复的第一拍"做一次 rebase
    double target_altitude_ = 3.0;                                                              // 目标高度
    double target_yaw_ = 0.0;                                                                   // 期望偏航角(NED, 优先跟板 +x 姿态)
    double target_yawspeed_ = 0.0;                                                              // 期望偏航角速度前馈(NED z, rad/s)
    bool has_target_yaw_ = false;                                                               // 是否已经开始输出偏航目标
    bool board_yaw_valid_ = false;                                                              // 当前帧板姿态是否可信(法向接近竖直)
    double board_yaw_ned_ = 0.0;                                                                // 板 +x 方向换算到 NED 的偏航角
    double board_yaw_rate_ = 0.0;                                                               // 板偏航角速度(低通), 作为 yawspeed 前馈
    double board_yaw_prev_ = 0.0;                                                               // 上一帧板偏航角, 用于差分
    double board_yaw_prev_stamp_ = 0.0;                                                         // 上一帧板偏航角对应时间戳
    bool has_board_yaw_prev_ = false;
    double last_board_yaw_time_ = -1.0;                                                         // 最近一次板姿态可信的时刻
    bool servo_started_ = false;                                                                // 本次任务是否已进入伺服
    double servo_start_time_ = 0.0;                                                             // 首次进入伺服的时刻
    double servo_start_x_ = 0.0, servo_start_y_ = 0.0;                                           // 启动平滑的起始水平位置
    uint32_t detection_seq_ = 0;                                                                // 检测帧序号(每帧有效视觉+1)
    std::deque<geometry_msgs::msg::PoseStamped> pose_queue_;                                    // 待处理的视觉帧队列(回调只入队)
    double last_enqueued_stamp_ = -1.0;                                                         // 最近入队帧的图像时间戳,防重复/回跳
    double last_consumed_stamp_ = -1.0;                                                         // 最近成功消费帧的图像时间戳

    double last_cmd_sec_ = 0.0;          // 周期指令节流
    double last_disarm_sec_ = 0.0;       // 触地上锁指令节流
    double last_tick_sec_ = 0.0;         // 上一拍 tick 的时刻,用来算真实周期(下降速度按它积分)
    int last_try_cout_ = 0;            // 上次打印的尝试次数,避免重复打印
    bool alt_reached_ = false;        // 当前高度是否达到目标高度,用于升高后再给一段时间来捕获标记
    rclcpp::Time last_odom_time_{0, 0, RCL_ROS_TIME};                                           // 上一帧里程计的时间,判里程计断流
    double marker_stamp = 0.0;                                                                  // 最近成功处理帧的图像时间戳(仿真/系统时钟,与节点时钟同源)
};
