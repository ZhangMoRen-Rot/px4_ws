#include "px4_try/mini_circle_node.hpp"

#include <memory>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MiniCircleNode>());
    rclcpp::shutdown();
    return 0;
}
