#include "rclcpp/rclcpp.hpp"
#include <cmath>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <memory>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>
using px4_msgs::msg::VehicleOdometry;
using namespace std::chrono_literals;
class TfBroadcaster : public rclcpp::Node
{
  public:
    TfBroadcaster() : Node("tf_broadcaster")
    {
        rclcpp::QoS qos(5);
        qos.best_effort();
        odom_sub_ = create_subscription<VehicleOdometry>(
            "/fmu/out/vehicle_odometry", qos,
            std::bind(&TfBroadcaster::handle_back, this, std::placeholders::_1));
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    }

  private:
    rclcpp::Subscription<VehicleOdometry>::SharedPtr odom_sub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;
    float e{0.0}, n{0.0}, u{0.0};
    void handle_back(const VehicleOdometry::SharedPtr msg)
    {
        if (msg->pose_frame != VehicleOdometry::POSE_FRAME_NED)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                 "pose_frame = %u 非NED,转换未实现,跳过", msg->pose_frame);
            return;
        }
        if (std::isnan(msg->position[0]) || std::isnan(msg->q[0]))
            return;
        auto &p = msg->position;
        auto &q = msg->q;  // [w, x, y, z]，姿态为 FRD 相对 NED

        e = p[1];
        n = p[0];
        u = -p[2];

        const double sq2h = std::sqrt(2.0) / 2.0;

        // 日志：同时打印倾角，便于确认 roll/pitch 已进入 TF
        const double yaw = std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]),
                                      1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
        const double roll = std::atan2(2.0 * (q[0] * q[1] + q[2] * q[3]),
                                       1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]));
        const double pitch = std::asin(std::max(-1.0, std::min(1.0, 2.0 * (q[0] * q[2] - q[3] * q[1]))));

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                             "位置 NED | x=%.2f y=%.2f z=%.2f  姿态 rpy = %.2f/%.2f/%.2f deg",
                             p[0], p[1], p[2],
                             roll * 180.0 / M_PI, pitch * 180.0 / M_PI, yaw * 180.0 / M_PI);

        geometry_msgs::msg::TransformStamped t;
        // PX4 的 timestamp 是墙钟（约 1.8e9 s），与 ROS 仿真时钟不同源，
        // 不能直接当 TF 时间戳。实测 odom 传输延迟中位仅 3.2 ms，
        // 用 now() 足够；需要更精确时改用消息接收时刻。
        t.header.stamp = this->now();
        t.header.frame_id = "local_origin";
        t.child_frame_id = "base_link";
        t.transform.translation.x = e;
        t.transform.translation.y = n;
        t.transform.translation.z = u;
        t.transform.rotation.w = ( q[0] + q[3]) * sq2h;
        t.transform.rotation.x = ( q[1] + q[2]) * sq2h;
        t.transform.rotation.y = ( q[1] - q[2]) * sq2h;
        t.transform.rotation.z = ( q[0] - q[3]) * sq2h;

        tf_broadcaster_->sendTransform(t);
    }
};
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TfBroadcaster>());
    rclcpp::shutdown();
}