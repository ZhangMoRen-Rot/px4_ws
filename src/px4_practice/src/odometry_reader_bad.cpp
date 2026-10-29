// 临时对照实验：默认 QoS（RELIABLE）订阅 PX4 的 BEST_EFFORT 话题
#include <chrono>
#include <thread>

#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <rclcpp/rclcpp.hpp>

using px4_msgs::msg::VehicleOdometry;

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("bad_reader");
    int count = 0;
    auto sub = node->create_subscription<VehicleOdometry>(
        "/fmu/out/vehicle_odometry", 10, // ← 默认 QoS：RELIABLE，这里故意不写 best_effort
        [&count](const VehicleOdometry::SharedPtr) { ++count; });
    auto t0 = std::chrono::steady_clock::now();
    while (rclcpp::ok() && std::chrono::steady_clock::now() - t0 < std::chrono::seconds(4))
    {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    RCLCPP_INFO(node->get_logger(), "4 秒内收到 %d 帧（0 = 黑屏陷阱成立）", count);
    rclcpp::shutdown();
    return 0;
}
