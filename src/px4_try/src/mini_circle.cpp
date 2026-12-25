#include "px4_try/mini_circle_node.hpp"

#include <exception>
#include <memory>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    int rc = 0;
    try
    {
        rclcpp::spin(std::make_shared<MiniCircleNode>());
    }
    catch(const std::exception & e)
    {
        RCLCPP_FATAL(rclcpp::get_logger("mini_circle"), "参数/初始化失败，退出: %s", e.what());
        rc = 1;
    }
    rclcpp::shutdown();
    return rc;
}
