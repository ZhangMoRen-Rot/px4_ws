// L11 · 只听不飞：订阅 /fmu/out/vehicle_odometry
// 关键点只有一个：QoS 必须是 BEST_EFFORT，否则一条消息都收不到，而且不报错。
#include "px4_msgs/msg/vehicle_odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include <cmath>

using VehicleOdometry = px4_msgs::msg::VehicleOdometry;

class Try1 : public rclcpp::Node
{
  public:
    Try1() : Node("drone_reader")
    {
        rclcpp::QoS qos(5); // ROS2 的服务质量配置类 ，队列深度5
        qos.best_effort();  //配置可靠性策略
        subscription_ = this->create_subscription<VehicleOdometry>(
            "/fmu/out/vehicle_odometry", qos,
            std::bind(&Try1::handle_back, this, std::placeholders::_1));
    }

  private:
    rclcpp::Subscription<VehicleOdometry>::SharedPtr subscription_;
    void handle_back(const VehicleOdometry::SharedPtr msg)
    {
        auto &p = msg->position;
        auto &v = msg->velocity;
        auto &q = msg->q;
        double yaw =
            std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]), 1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
        double yaw_deg = yaw * 180.0 / M_PI;

        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "位置 NED | x=%.2f y=%.2f z=%.2f yaw = %.2f 速度|vx = %.2f vy = %.2f vz = %.2f", p[0],
            p[1], p[2], yaw_deg, v[0], v[1], v[2]);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Try1>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}