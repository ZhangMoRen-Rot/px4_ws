// L13 练习版 · 方形航线状态机
//
// 与 L12 的唯一本质区别：目标点从"写死 2 米"变成"查航点表"。
// 结构已搭好，你只填 5 个 TODO；TODO 以外的地方不要动。
//
// 跑法：colcon build --packages-select px4_practice
//       source install/setup.bash
//       ros2 run px4_practice square_route
//
// 参考实现：卡住 20 分钟以上再找我要，别提前看。

#include <chrono> //时间函数
#include <cmath>  //数学库
#include <memory> //智能指针
#include <vector> //动态数组

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleLandDetected;
using px4_msgs::msg::VehicleOdometry;
using px4_msgs::msg::VehicleStatus;

// 任务参数：先别改，验收通过后再玩
constexpr float TOL_M = 0.3f;       // 到点容差（米）
constexpr double HOLD_S = 2.0;      // 容差内连续待多久才算到点（秒）
constexpr double WP_TIMEOUT = 30.0; // 单个航点最长允许时间（秒）

class SquareRoute : public rclcpp::Node
{
  public:
    SquareRoute() : Node("square_route")
    {
        rclcpp::QoS qos(5);
        qos.best_effort();

        offboard_pub_ = create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", qos);
        setpoint_pub_ = create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", qos);
        command_pub_ = create_publisher<VehicleCommand>("/fmu/in/vehicle_command", qos);

        odom_sub_ = create_subscription<VehicleOdometry>(
            "/fmu/out/vehicle_odometry", qos, [this](const VehicleOdometry::SharedPtr msg) {
                odom_ = *msg;
                if (!ground_set_)
                {
                    ground_z_ = msg->position[2];
                    start_x_ = msg->position[0];
                    start_y_ = msg->position[1];
                    ground_set_ = true;
                    RCLCPP_INFO(get_logger(), "起飞点: x=%.2f y=%.2f z=%.2f", start_x_, start_y_,
                                ground_z_);
                }
                has_odom_ = true;
            });
        land_sub_ = create_subscription<VehicleLandDetected>(
            "/fmu/out/vehicle_land_detected", qos,
            [this](const VehicleLandDetected::SharedPtr msg) { land_ = msg->landed; });
        status_sub_ = create_subscription<VehicleStatus>(
            "/fmu/out/vehicle_status", qos, [this](const VehicleStatus::SharedPtr msg) {
                status_ = *msg;
                has_status_ = true;
            });

        build_route(); //确定航表

        timer_ = create_wall_timer(20ms, std::bind(&SquareRoute::tick, this));
        RCLCPP_INFO(get_logger(), "等待 /fmu/out/vehicle_odometry ...");
    }

  private:
    enum State
    {
        WAIT,
        STREAM,
        OFFBOARD_REQ,
        ARM_REQ,
        TAKEOFF,
        WP_FLY,
        LAND,
        DONE
    };

    // 相对起飞点的航点：n=北, e=东, up=上升高度（正数，米）
    struct Waypoint
    {
        float n;
        float e;
        float up;
    };

    // ---- TODO 1：填航点表（相对坐标）-----------------------------------
    // 航线：起飞点 → 北 5m → 东北 5m → 东 5m → 回起飞点
    // 即 (n,e) = (5,0) → (5,5) → (0,5) → (0,0)，up 全是 2.0
    // 注意：这里只存相对值，不要加 start_x_ / ground_z_

    void build_route()
    {
        // route_.push_back({5.0f, 0.0f, 2.0f});
        // ...
        route_.push_back({5.0f, 0.0f, 2.0f});
        route_.push_back({5.0f, 5.0f, 2.0f});
        route_.push_back({0.0f, 5.0f, 2.0f});
        route_.push_back({0.0f, 0.0f, 2.0f});
    }

    // ---- TODO 2：当前航点 → 绝对 NED -----------------------------------
    // 提示：绝对 x = start_x_ + n
    //       绝对 y = start_y_ + e
    //       绝对 z = ground_z_ - up   （NED 向下为正）
    void current_target(float &x, float &y, float &z) const
    {
        // 防越界：表空或下标越界时退回起飞点
        if (route_.empty() || wp_idx_ >= route_.size())
        {
            x = start_x_;
            y = start_y_;
            z = ground_z_ - 2.0f;
            return;
        }
        const Waypoint &wp = route_[wp_idx_];
        x = start_x_ + wp.n;
        y = start_y_ + wp.e;
        z = ground_z_ - wp.up;
    }

    void enter(State s, const char *name)
    {
        state_ = s;
        state_start_ = now();
        RCLCPP_INFO(get_logger(), "==> %s", name);
    }

    double elapsed() const
    {
        return (now() - state_start_).seconds();
    }

    void tick()
    {
        if (!has_odom_ || !has_status_)
            return;

        // 心跳流：任何状态都必须发
        OffboardControlMode mode;
        mode.timestamp = now().nanoseconds() / 1000;
        mode.position = true;
        offboard_pub_->publish(mode);

        // 目标点选择：这里已经把每个状态的目标算好了，你只改 TODO 2
        float tx = start_x_, ty = start_y_, tz = odom_.position[2];
        switch (state_)
        {
        case WAIT:
        case STREAM:
        case OFFBOARD_REQ:
        case ARM_REQ:
            break;
        case TAKEOFF:
            tz = ground_z_ - 2.0f;
            break;
        case WP_FLY:
            current_target(tx, ty, tz);
            break;
        case LAND:
            tx = odom_.position[0];
            ty = odom_.position[1];
            tz = ground_z_;
            break;
        case DONE:
            tx = odom_.position[0];
            ty = odom_.position[1];
            tz = odom_.position[2];
            break;
        }

        TrajectorySetpoint sp;
        sp.timestamp = now().nanoseconds() / 1000;
        sp.position[0] = tx;
        sp.position[1] = ty;
        sp.position[2] = tz;
        sp.velocity = {NAN, NAN, NAN};
        sp.acceleration = {NAN, NAN, NAN};
        sp.jerk = {NAN, NAN, NAN};
        sp.yaw = NAN;
        setpoint_pub_->publish(sp);

        switch (state_)
        {
        case WAIT:
            if (ground_set_)
                enter(STREAM, "起流 1s");
            break;

        case STREAM:
            if (elapsed() > 1.0)
                enter(OFFBOARD_REQ, "请求切 offboard");
            break;

        case OFFBOARD_REQ:
            if (now() - last_time_ > 200ms)
            {
                last_time_ = now();
                send_mode_offboard();
            }
            if (status_.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD)
            {
                enter(ARM_REQ, "已进入 offboard");
            }
            else if (elapsed() > 6.0)
            {
                RCLCPP_ERROR(get_logger(), "切 offboard 超时，检查心跳流");
                enter(DONE, "放弃");
            }
            break;

        case ARM_REQ:
            if (now() - last_time_ > 200ms)
            {
                last_time_ = now();
                send_arm(true);
            }
            if (status_.arming_state == VehicleStatus::ARMING_STATE_ARMED)
            {
                wp_idx_ = 0;
                wp_start_ = now();
                in_tol_ = false;
                enter(TAKEOFF, "已解锁，爬升到 2m");
            }
            else if (elapsed() > 8.0)
            {
                RCLCPP_ERROR(get_logger(), "解锁超时（SITL 预检查未过）");
                enter(DONE, "放弃");
            }
            break;

        case TAKEOFF:
            if (odom_.position[2] <= ground_z_ - 1.85f)
            {
                wp_start_ = now();
                in_tol_ = false;
                enter(WP_FLY, "到达 2m，开始航线");
            }
            else if (elapsed() > 20.0)
            {
                enter(LAND, "起飞超时，直接降落");
            }
            break;

        case WP_FLY:
            // ---- TODO 3：到点判断 ----------------------------------------
            // 只看水平距离（x/y），算出来和 TOL_M 比
            // 进容差：开始计时；出容差：计时清零（这就是"连续"的含义）
            //
            // ---- TODO 4：推进 ---------------------------------------------
            // 连续在容差内满 HOLD_S 秒 → wp_idx_++，重置计时
            // 若已经飞完最后一个点 → enter(LAND, ...)
            // 每换一个点，都要把 wp_start_ 重置为 now()
            //
            // ---- TODO 5：超时兜底 ----------------------------------------
            // now() - wp_start_ > WP_TIMEOUT 秒 → 打日志（第几个点卡住）+ enter(LAND, ...)
            {
                const float dx = odom_.position[0] - tx;
                const float dy = odom_.position[1] - ty;
                const float dist_xy = std::sqrt(dx * dx + dy * dy);
                const bool in_tol_now = (dist_xy < TOL_M);

                if (in_tol_now)
                {
                    if (!in_tol_) //刚进容差:开始计时
                    {
                        in_tol_ = true;
                        in_tol_since_ = now();
                    } //出容差,计时作废(连续)
                }
                else
                    in_tol_ = false;
                if (in_tol_ && (now() - in_tol_since_).seconds() >= HOLD_S)
                {
                    wp_idx_++;
                    wp_start_ = now();
                    in_tol_ = false;
                    if (wp_idx_ >= route_.size())
                    {
                        enter(LAND, "航线飞完,降落");
                    }
                    else
                        RCLCPP_INFO(get_logger(), "到达航点%zu,前往下一个", wp_idx_);
                }
                if ((now() - wp_start_).seconds() > WP_TIMEOUT)
                {
                    RCLCPP_WARN(get_logger(), "航点 %zu 超时 %.0fs,转降落", wp_idx_, WP_TIMEOUT);
                    enter(LAND, "航点超时");
                }
                break;
            }

        case LAND:
            if (status_.nav_state != VehicleStatus::NAVIGATION_STATE_AUTO_LAND)
            {
                if (now() - last_time_ > 1000ms)
                {
                    last_time_ = now();
                    send_land();
                }
            }
            if (status_.arming_state != VehicleStatus::ARMING_STATE_ARMED)
            {
                enter(DONE, "已落地并上锁");
            }
            else if (elapsed() > 60.0)
            {
                // 兜底：可能已经贴地，但 land detector 还没确认
                // 补发上锁（空中会被飞控拒绝，是安全的），但绝不退出
                if (now() - last_time_ > 1000ms)
                {
                    last_time_ = now();
                    send_arm(false);
                }
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                     "降落超时，补发上锁并继续等待（不退出）");
            }
            break;

        case DONE:
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "任务结束");
            if (elapsed() > 2.0)
                rclcpp::shutdown();
            break;
        }
    }

    void send_mode_offboard()
    {
        VehicleCommand cmd{};
        cmd.command = VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
        cmd.param1 = 1;
        cmd.param2 = 6;
        publish_command(cmd);
    }

    void send_land()
    {
        VehicleCommand cmd{};
        cmd.command = VehicleCommand::VEHICLE_CMD_NAV_LAND;
        publish_command(cmd);
    }

    void send_arm(bool arm)
    {
        VehicleCommand cmd{};
        cmd.command = VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
        cmd.param1 = arm ? 1.0f : 0.0f;
        publish_command(cmd);
    }

    void publish_command(VehicleCommand &cmd)
    {
        cmd.timestamp = now().nanoseconds() / 1000;
        cmd.target_system = 1;
        cmd.target_component = 1;
        cmd.source_system = 1;
        cmd.source_component = 1;
        cmd.from_external = true;
        command_pub_->publish(cmd);
    }

    rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_pub_;
    rclcpp::Publisher<TrajectorySetpoint>::SharedPtr setpoint_pub_;
    rclcpp::Publisher<VehicleCommand>::SharedPtr command_pub_;
    rclcpp::Subscription<VehicleOdometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<VehicleStatus>::SharedPtr status_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<VehicleLandDetected>::SharedPtr land_sub_;

    VehicleOdometry odom_{};
    VehicleStatus status_{};
    bool has_odom_ = false, has_status_ = false, ground_set_ = false;
    bool land_ = false;
    float ground_z_ = 0.0f, start_x_ = 0.0f, start_y_ = 0.0f;

    std::vector<Waypoint> route_;
    size_t wp_idx_ = 0;

    bool in_tol_ = false;                           // 当前是否在容差内
    rclcpp::Time wp_start_{0, 0, RCL_ROS_TIME};     // 进入当前航点的时刻（超时用）
    rclcpp::Time in_tol_since_{0, 0, RCL_ROS_TIME}; // 进入容差的时刻（防抖用）

    State state_ = WAIT;
    rclcpp::Time state_start_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_time_{0, 0, RCL_ROS_TIME};
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SquareRoute>());
    rclcpp::shutdown();
    return 0;
}

