#include "rclcpp/rclcpp.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

// L18 抖动测量：定时器到底稳不稳
//
// 参数：
//   period_ms  定时器周期，默认 50（20Hz，Offboard 心跳要求的最低频率）
//   sleep_ms   回调里故意睡眠的时长，默认 0（用来模拟"回调太慢"）
//   samples    统计多少帧后输出一次，默认 200（20Hz 下约 10 秒）
class JitterProbe : public rclcpp::Node
{
  public:
    JitterProbe() : Node("jitter_probe")
    {
        period_ms_ = declare_parameter<int>("period_ms", 50);
        sleep_ms_ = declare_parameter<int>("sleep_ms", 0);
        samples_ = declare_parameter<int>("samples", 200);
        use_ros_timer_ = declare_parameter<bool>("use_ros_timer", false);

        dts_.reserve(samples_);
        last_ = Clock::now();

        RCLCPP_INFO(get_logger(),
                    "启动：周期 %d ms（%.1f Hz），回调睡眠 %d ms，每 %d 帧统计一次，定时器=%s",
                    period_ms_, 1000.0 / period_ms_, sleep_ms_, samples_,
                    use_ros_timer_ ? "ROS 时间(create_timer)" : "墙钟(create_wall_timer)");

        // 两种定时器的区别：
        //   create_wall_timer → 永远用 steady_clock，仿真暂停/加速都不影响
        //   create_timer      → 用节点时钟；use_sim_time=true 时跟随 /clock
        if (use_ros_timer_)
        {
            // Foxy 里 create_timer 是自由函数，不是 Node 成员
            timer_ = rclcpp::create_timer(this, get_clock(), std::chrono::milliseconds(period_ms_),
                                          [this]() { on_tick(); });
        }
        else
        {
            timer_ =
                create_wall_timer(std::chrono::milliseconds(period_ms_), [this]() { on_tick(); });
        }
    }

  private:
    void on_tick()
    {
        const auto now = Clock::now();
        const double dt_ms = std::chrono::duration<double, std::milli>(now - last_).count();
        last_ = now;

        // 第一帧不算（last_ 是构造时刻，间隔没意义）
        if (first_)
        {
            first_ = false;
        }
        else
        {
            dts_.push_back(dt_ms);
        }

        if (sleep_ms_ > 0)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms_));
        }

        if (static_cast<int>(dts_.size()) >= samples_)
        {
            report();
            dts_.clear();
        }
    }

    void report()
    {
        std::vector<double> v = dts_;
        std::sort(v.begin(), v.end());

        double sum = 0.0;
        for (double x : v)
            sum += x;
        const double mean = sum / v.size();

        double var = 0.0;
        for (double x : v)
            var += (x - mean) * (x - mean);
        const double sd = std::sqrt(var / v.size());

        const double p50 = v[v.size() * 50 / 100];
        const double p99 = v[v.size() * 99 / 100];
        const double worst = v.back();
        const double best = v.front();

        RCLCPP_INFO(get_logger(),
                    "样本 %zu | 均值 %.3f ms | 标准差 %.3f | P50 %.3f | P99 %.3f | 最大 %.3f | "
                    "最小 %.3f | 抖动(P99-均值) %.3f",
                    v.size(), mean, sd, p50, p99, worst, best, p99 - mean);
    }

    rclcpp::TimerBase::SharedPtr timer_;
    std::vector<double> dts_;
    Clock::time_point last_;
    bool first_ = true;
    int period_ms_ = 50;
    int sleep_ms_ = 0;
    int samples_ = 200;
    bool use_ros_timer_ = false;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<JitterProbe>());
    rclcpp::shutdown();
    return 0;
}
