#include "rclcpp/rclcpp.hpp"

#include <fstream>
#include <sensor_msgs/msg/image.hpp>

using sensor_msgs::msg::Image;
class CameraSensor : public rclcpp::Node
{

  public:
    CameraSensor() : Node("camera_sensor")
    {
        sub_ = create_subscription<Image>(
            "/camera/image_raw", rclcpp::SensorDataQoS(),
            std::bind(&CameraSensor::on_image, this, std::placeholders::_1));
        RCLCPP_INFO(get_logger(), "等待 /camera/image_raw 话题数据中");
    }

  private:
    void on_image(const Image::SharedPtr msg)
    {
        ++count_;
        if (count_ == 1)
        {
            std::ofstream f("/tmp/frame.ppm", std::ios::binary);
            f << "P6\n" << msg->width << " " << msg->height << "\n255\n";
            f.write(reinterpret_cast<const char *>(msg->data.data()), msg->data.size());
            RCLCPP_INFO(get_logger(), "已保存 /tmp/frame.ppm");
        }
        int64_t now_ns = now().nanoseconds();
        if (now_ns - last_print_ns_ > 1e9)
        {
            last_print_ns_ = now_ns;
            RCLCPP_INFO(get_logger(), "帧数 %zu | %u x %u | %s | frame=%s", count_, msg->width,
                        msg->height, msg->encoding.c_str(), msg->header.frame_id.c_str());
        }
    }
    rclcpp::Subscription<Image>::SharedPtr sub_;
    std::size_t count_ = 0;
    int64_t last_print_ns_ = 0;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CameraSensor>());
    rclcpp::shutdown();
    return 0;
}