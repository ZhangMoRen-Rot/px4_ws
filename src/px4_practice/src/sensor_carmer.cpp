#include "rclcpp/rclcpp.hpp"
#include <chrono>  // std::chrono::steady_clock：真实流逝时间，不受仿真时间影响
#include <cmath>   // std::isfinite, M_PI
#include <cstddef> // std::size_t  用来做数组下标
#include <cstdint> // int64_t 存纳秒的时间戳

#include <sensor_msgs/msg/laser_scan.hpp>

using namespace std::chrono_literals;
using sensor_msgs::msg::LaserScan;
using Clock = std::chrono::steady_clock; //单调时钟

class Sensor : public rclcpp::Node
{
  public:
    Sensor() : Node("sensor_ty")
    {
        sub_ = create_subscription<LaserScan>(
            "/scan", rclcpp::SensorDataQoS(),
            std::bind(&Sensor::on_scan, this, std::placeholders::_1));

        last_rx_ = Clock::now(); // 还没收到数据时，从这里开始算"数据有多旧"
        last_print_ = Clock::now();
        RCLCPP_INFO(get_logger(), "等待 /scan 话题数据中");

        // ---- 看门狗 ----------------------------------------------------
        // 判定标准是"最后一条数据的年龄"，不是"计数有没有变"：
        //   * 阈值和定时器周期解耦（定时器 500ms，断流阈值 0.5s，互不影响）
        //   * 掉频（比如 10Hz 掉到 1Hz）也能发现，而不是只发现完全断流
        //   * 边沿触发：断流只报一次，恢复也只报一次，不刷屏
        watch_dog_ = create_wall_timer(500ms, [this]() {
            const double age = std::chrono::duration<double>(Clock::now() - last_rx_).count();
            if (age > STALE_S)
            {
                if (!stale_) // 刚断流：记下时刻，报一次
                {
                    stale_ = true;
                    stale_begin_ = Clock::now();
                    RCLCPP_WARN(get_logger(), "%.1f s 没收到 /scan 数据", age);
                    // 真正要"咬人"的话，在这里置 sensor_ok_ = false，
                    // 让下游（速度指令/状态机）据此降级或急停
                }
            }
            else if (stale_) // 数据回来了：报一次并清标志
            {
                stale_ = false;
                const double gap =
                    std::chrono::duration<double>(Clock::now() - stale_begin_).count();
                RCLCPP_INFO(get_logger(), "/scan 数据恢复，中断约 %.1f s", gap);
            }
        });
    }

  private:
    // 断流阈值：取期望周期的 2~3 倍。10Hz 雷达 -> 0.2~0.3s，这里留余量用 0.5s
    static constexpr double STALE_S = 0.5;

    void on_scan(const LaserScan::SharedPtr msg)
    {
        ++count_;
        last_rx_ = Clock::now(); // 看门狗就是看这个时刻

        float best_r = msg->range_max + 1.0f;
        int best_i = -1;
        for (std::size_t i = 0; i < msg->ranges.size(); ++i) //遍历找最近有效回波
        {
            float r = msg->ranges[i];
            // 过滤无效值：NaN/inf 是"没测到"，小于 range_min 的是近距离自检/噪声
            if (std::isfinite(r) && r >= msg->range_min && r < best_r)
            {
                best_r = r;
                best_i =
                    static_cast<int>(i); //把i转成int类型,因为i是size_t类型,可能是64位,而int是32位
            }
        }

        if (Clock::now() - last_print_ > 1s)
        {
            last_print_ = Clock::now();
            if (best_i < 0)
            {
                RCLCPP_DEBUG(get_logger(), "帧数 %zu | 无有效回波", count_);
            }
            else
            {
                float deg = (msg->angle_min + best_i * msg->angle_increment) * 180.0f / M_PI;
                RCLCPP_DEBUG(get_logger(), "帧数 %zu |最近 %.2f m, @ %.1f度", count_, best_r, deg);
            }
        }
    }

    rclcpp::Subscription<LaserScan>::SharedPtr sub_;
    rclcpp::TimerBase::SharedPtr watch_dog_;
    std::size_t count_ = 0;

    Clock::time_point last_rx_{};     // 最后收到 /scan 的时刻
    Clock::time_point stale_begin_{}; // 断流开始的时刻（恢复时算中断时长）
    bool stale_ = false;
    Clock::time_point last_print_{}; // 打印节流
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Sensor>());
    rclcpp::shutdown();
    return 0;
}
