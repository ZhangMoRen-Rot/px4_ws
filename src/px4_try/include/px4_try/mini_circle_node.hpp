#pragma once

#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

#include "px4_msgs/msg/vehicle_odometry.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/vehicle_status.hpp"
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

    void marker_get();          // TF 转换 + 新鲜度判定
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
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr aruco_sub_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    geometry_msgs::msg::PoseStamped aruco_pose_;
    rclcpp::TimerBase::SharedPtr timer_;

    px4_msgs::msg::VehicleStatus status_;
    px4_msgs::msg::VehicleOdometry odom_;

    // 纯逻辑:状态机与伺服,零 ROS 依赖
    px4_try::FlightStateMachine fsm_;
    px4_try::MissionStateMachine msm_;
    px4_try::VisionServo servo_;
    px4_try::MissionConfig mission_cfg_;

    bool has_odom_ = false, has_status_ = false, ground_set_ = false, marker_detected_ = false;
    bool mission_done_ = false, mission_failed_ = false;
    double ground_z_ = 0.0, start_x_ = 0.0, start_y_ = 0.0;
    double tx_ = 0.0, ty_ = 0.0, tz_ = 0.0;
    double marker_dx_ = 0.0, marker_dy_ = 0.0;   // base_link 下标记偏移(FRD:y 朝右)
    double marker_wx_ = 0.0, marker_wy_ = 0.0;
    bool has_marker_ = false, landing_reported_ = false;
    double marker_stale_timeout_ = 0.5;
    double target_altitude_ = 3.0;
    uint32_t detection_seq_ = 0;

    double last_cmd_sec_ = 0.0;          // 周期指令节流
    int last_try_cout_ = 0;            // 上次打印的尝试次数,避免重复打印
    bool alt_reached_ = false;        // 当前高度是否达到目标高度,用于升高后再给一段时间来捕获标记
    rclcpp::Time last_marker_time_{0, 0, RCL_ROS_TIME};
};
