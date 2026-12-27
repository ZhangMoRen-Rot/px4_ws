#pragma once

#include <chrono>      //管理时间
#include <deque>       //双端队列 
#include <memory>      //智能指针
#include <vector>      //动态数组 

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

#include "px4_try/mission_controller.hpp"

// 节点层只做 ROS 适配：
//   - 订阅与发布、TF 打包 VisualSample、采集 ControllerInput 事实；
//   - 执行 ControllerOutput 中的日志、心跳、指令、setpoint 和 shutdown；
//   - 不再保存任务/视觉/偏航/高度等业务状态（全部归 MissionController）。
class MiniCircleNode : public rclcpp::Node
{
public:
    MiniCircleNode();

private:
    // 10Hz 主循环：采集事实 -> ctrl_.tick(in) -> 执行输出
    void tick();

    void handle_marker_pose(const geometry_msgs::msg::PoseStamped & msg);               // 图像回调: 只入队,不阻塞
    void drain_pose_queue(double now_sec, std::vector<px4_try::VisualSample> & samples);// 从队列中取出最新的图像帧,并打包成 VisualSample
    bool odom_fresh() const;                                                            // 里程计是否断流
    double yaw_from_odom() const;                                                       // 里程计偏航角(ENU->NED)
    void report_landing_error(const px4_try::ControllerOutput & out);                   // 进入 DONE 时报告转 LAND 那一刻误差
    //常规操作
    void publish_setpoint(const px4_try::SetpointCmd & cmd);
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
    rclcpp::TimerBase::SharedPtr timer_;

    px4_msgs::msg::VehicleStatus status_;
    px4_msgs::msg::VehicleLandDetected land_detected_;
    px4_msgs::msg::VehicleOdometry odom_;

    // 唯一任务/控制所有权：节点只通过 tick() 驱动它。
    px4_try::MissionController ctrl_;

    // ROS 适配层仅保留收发所需的最小状态
    bool has_odom_ = false;
    bool has_status_ = false;
    bool has_land_detected_ = false;
    double ground_z_ = 0.0;                    // 第一帧里程计的 z，作为高度零点
    double odom_stale_timeout_ = 0.5;          // 节点层看门狗阈值：超过则上报断流事实
    std::deque<geometry_msgs::msg::PoseStamped> pose_queue_;  // 回调只入队，tick 内非阻塞消费
    double last_enqueued_stamp_ = -1.0;        // 最近入队帧的图像时间戳，防重复/回跳
    double last_consumed_stamp_ = -1.0;        // 最近成功打包帧的图像时间戳
    rclcpp::Time last_odom_time_{0, 0, RCL_ROS_TIME};  // 上一帧里程计时间，判断流

    // 四类指令各自独立的节流时间戳（旧实现共用 last_cmd_sec_ 会互相压制）
    double last_offboard_cmd_sec_ = -1e9;
    double last_arm_cmd_sec_ = -1e9;
    double last_land_cmd_sec_ = -1e9;
    double last_disarm_sec_ = -1e9;
};
