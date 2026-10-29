// L12 练习版 · Offboard 起飞 → 悬停 → 降落
//
// 骨架已搭好（发布器/订阅器/QoS/成员变量），你只需要填 5 个 TODO。
// 写完后：colcon build --packages-select px4_practice && ros2 run px4_practice offboard_takeoff
//
// 参考实现放在 ~/px4_ws/reference/offboard_takeoff_reference.cpp
// —— 卡住超过 20 分钟再看，别一上来就抄。
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>

#include <px4_msgs/msg/offboard_control_mode.hpp> //Offboard模式的心跳信号
#include <px4_msgs/msg/trajectory_setpoint.hpp>   //具体的轨迹设定点
#include <px4_msgs/msg/vehicle_command.hpp>       //车辆控制
#include <px4_msgs/msg/vehicle_odometry.hpp>      //里程计反馈
#include <px4_msgs/msg/vehicle_status.hpp>        //状态反馈
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleOdometry;
using px4_msgs::msg::VehicleStatus;

// fmu 默认话题命名空间 ，是一个前缀，用来区分数据流向
// fmu/out/ 飞控发给ROS2的数据 ，是输出状态
// fmu/in/ ROS 发给飞控的指令

class OffboardTakeoff : public rclcpp::Node
{
  public:
    OffboardTakeoff() : Node("offboard_takeoff")
    {
        rclcpp::QoS qos(5);
        qos.best_effort();

        offboard_pub_ = create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", qos);
        setpoint_pub_ = create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", qos);
        command_pub_ = create_publisher<VehicleCommand>("/fmu/in/vehicle_command", qos);

        odom_sub_ = create_subscription<VehicleOdometry>(
            "/fmu/out/vehicle_odometry", qos, [this](const VehicleOdometry::SharedPtr msg) {
                odom_ = *msg; //解引用，相当于VehicleOdometry
                if (!ground_set_)
                {
                    // SITL 里"地面"不是 z=0，先记下来当基准
                    ground_z_ = msg->position[2];
                    start_x_ = msg->position[0];
                    start_y_ = msg->position[1];
                    ground_set_ = true;
                    RCLCPP_INFO(get_logger(), "地面参考: x=%.2f y=%.2f z=%.2f", start_x_, start_y_,
                                ground_z_);
                }
                has_odom_ = true;
            });

        status_sub_ = create_subscription<VehicleStatus>(
            "/fmu/out/vehicle_status", qos, [this](const VehicleStatus::SharedPtr msg) {
                status_ = *msg;
                has_status_ = true;
            });

        timer_ = create_wall_timer(20ms, std::bind(&OffboardTakeoff::tick, this)); // 50Hz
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
        HOLD,
        LAND,
        DONE
    };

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
        if(state_ != DONE)
        {
            OffboardControlMode mode; //先发送心跳
            mode.timestamp = now().nanoseconds() / 1000;
            mode.position = true;
            offboard_pub_->publish(mode);

            const bool flying = (state_ == TAKEOFF || state_ == HOLD);
            TrajectorySetpoint sp; //再设置飞行点位
            sp.timestamp = now().nanoseconds() / 1000;
            sp.position[0] = start_x_;
            sp.position[1] = start_y_;
            sp.position[2] =
                flying ? (ground_z_ - 2.0f) : (state_ == LAND ? ground_z_ : odom_.position[2]);
            sp.velocity = {NAN, NAN, NAN};
            sp.acceleration = {NAN, NAN, NAN};
            sp.jerk = {NAN, NAN, NAN};
            sp.yaw = NAN;
            setpoint_pub_->publish(sp);
        }

        switch (state_)
        {
        case WAIT:
            if (ground_set_)
                enter(STREAM, "起流１s");
            break;
        case STREAM:
            if (elapsed() > 1.0)
                enter(OFFBOARD_REQ, "请求切offboard");
            break;
        case OFFBOARD_REQ:
            if (now() - last_time_ > 200ms)
            {
                last_time_ = now();
                send_mode_offboard();
            }
            if (status_.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD)
            {
                enter(ARM_REQ, "已经进入offboard");
            }
            else if (elapsed() > 6.0)
            {
                RCLCPP_ERROR(this->get_logger(), "切offboard超时，检查心跳");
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
                enter(TAKEOFF, "已解锁，开始爬升至２.0m");
            }
            else if (elapsed() > 8.0)
            {
                RCLCPP_ERROR(this->get_logger(), "解锁超时（ＳＴＩＬ，预检验未过");
                enter(DONE, "放弃");
            }
            break;
        case TAKEOFF:
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                                 "爬升中：高度%.2f m (NED z=%.2f)", ground_z_ - odom_.position[2],
                                 odom_.position[2]);
            if (odom_.position[2] <= ground_z_ - 1.85)
            {
                enter(HOLD, "达到２米，悬停５秒");
            }
            else if (elapsed() > 20.0)
                enter(LAND, "起飞超时，直接降落");
            break;
        case HOLD:
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "悬停中：高度%.2f m ,剩余%.1f s",
                                 ground_z_ - odom_.position[2], 5.0 - elapsed());
            if (elapsed() > 5.0)
                enter(LAND, "悬停结束，降落");
            break;
        case LAND:
            if(elapsed() < 0.1)
            {
                VehicleCommand cmd{};
                cmd.command = VehicleCommand::VEHICLE_CMD_NAV_LAND;
                publish_command(cmd);
                RCLCPP_INFO(get_logger(), "已经移交给PX4 LAND模式");
            }
            if(status_.arming_state == VehicleStatus::ARMING_STATE_STANDBY)
                enter(DONE, "已经落地并自动上锁");
            else if (elapsed() > 25.0)
                enter(DONE, "load overtime");
            break;
        case DONE:
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "work over");
            if (elapsed() > 2.0)
                rclcpp::shutdown();
            break;
        }
    }

    void send_mode_offboard()
    {
        VehicleCommand cmd{}; //新构造一个，内部所有字段清零
        cmd.command = VehicleCommand::VEHICLE_CMD_DO_SET_MODE; //切换模式
        cmd.param1 = 1;
        cmd.param2 = 6;
        publish_command(cmd);
    }

    void send_arm(bool arm)
    {
        VehicleCommand cmd{}; //又新构造一个，上一个清零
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

    VehicleOdometry odom_{};
    VehicleStatus status_{};
    bool has_odom_ = false, has_status_ = false, ground_set_ = false;
    float ground_z_ = 0.0f, start_x_ = 0.0f, start_y_ = 0.0f;
    State state_ = WAIT;
    rclcpp::Time state_start_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_time_{0, 0, RCL_ROS_TIME};
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OffboardTakeoff>());
    rclcpp::shutdown();
    return 0;
}
