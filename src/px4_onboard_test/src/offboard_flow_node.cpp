// px4_onboard_test: 最小 Offboard 流程 (光流/测距定位, 无 GPS/无相机)
// 等光流+测距融合出本地位置 -> OFFBOARD -> ARM -> 爬升 -> 悬停 -> NAV_LAND
#include <cmath>
#include <memory>
#include <stdexcept>

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>

#include "px4_onboard_test/offboard_logic.hpp"

using namespace std::chrono_literals;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::VehicleStatus;

namespace px4_onboard_test {

class OffboardFlowNode : public rclcpp::Node
{
public:
    OffboardFlowNode() : Node("offboard_flow")
    {
        OffboardLogic::Config cfg;
        cfg.takeoff_height = declare_parameter("takeoff_height", 1.5);
        cfg.hover_time = declare_parameter("hover_time", 5.0);
        cfg.stream_time = declare_parameter("stream_time", 1.0);
        cfg.offboard_timeout = declare_parameter("offboard_timeout", 6.0);
        cfg.arm_timeout = declare_parameter("arm_timeout", 8.0);
        cfg.takeoff_timeout = declare_parameter("takeoff_timeout", 20.0);
        cfg.land_timeout = declare_parameter("land_timeout", 25.0);
        cfg.done_hold = declare_parameter("done_hold", 2.0);
        cfg.position_loss_timeout = declare_parameter("position_loss_timeout", 0.5);
        cfg.mode_loss_timeout = declare_parameter("mode_loss_timeout", 0.5);
        cfg.max_altitude = declare_parameter("max_altitude", 3.0);
        cfg.landed_max_alt = declare_parameter("landed_max_alt", 0.5);
        pos_stale_timeout_ = declare_parameter("pos_stale_timeout", 0.3);
        status_stale_timeout_ = declare_parameter("status_stale_timeout", 1.5);
        if (cfg.takeoff_height <= 0.0 || cfg.max_altitude <= cfg.takeoff_height ||
            cfg.hover_time < 0.0 || cfg.position_loss_timeout <= 0.0 ||
            cfg.mode_loss_timeout <= 0.0 || cfg.stream_time < 0.0 ||
            cfg.offboard_timeout <= 0.0 || cfg.arm_timeout <= 0.0 ||
            cfg.takeoff_timeout <= 0.0 || cfg.land_timeout <= 0.0 ||
            cfg.done_hold < 0.0 || cfg.landed_max_alt <= 0.0 ||
            pos_stale_timeout_ <= 0.0 || status_stale_timeout_ <= 0.0) {
            throw std::invalid_argument(
                "参数非法: 需满足 takeoff_height>0, max_altitude>takeoff_height, 各超时/阈值>0");
        }
        logic_.reset(make_input(), cfg);

        rclcpp::QoS qos(5);
        qos.best_effort();

        offboard_pub_ = create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", qos);
        setpoint_pub_ = create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", qos);
        command_pub_ = create_publisher<VehicleCommand>("/fmu/in/vehicle_command", qos);

        local_pos_sub_ = create_subscription<VehicleLocalPosition>(
            "/fmu/out/vehicle_local_position", qos,
            [this](const VehicleLocalPosition::SharedPtr msg) {
                local_pos_ = *msg;
                has_local_pos_ = true;
                last_pos_rx_sec_ = now_sec();
                // 起飞点作为地面基准 (NED z 向下)
                if (!ground_set_ && msg->xy_valid && msg->z_valid) {
                    ground_z_ = msg->z;
                    ground_x_ = msg->x;
                    ground_y_ = msg->y;
                    ground_set_ = true;
                    RCLCPP_INFO(get_logger(), "地面参考: x=%.2f y=%.2f z=%.2f", ground_x_, ground_y_,
                                ground_z_);
                }
            });

        status_sub_ = create_subscription<VehicleStatus>(
            "/fmu/out/vehicle_status", qos, [this](const VehicleStatus::SharedPtr msg) {
                status_ = *msg;
                has_status_ = true;
                last_status_rx_sec_ = now_sec();
            });

        // 三个命令节流时间戳用同一时钟源初始化, 且首次命令立即发出.
        last_mode_cmd_ = last_arm_cmd_ = last_land_cmd_ =
            now_time() - rclcpp::Duration(1, 0);

        timer_ = create_wall_timer(20ms, std::bind(&OffboardFlowNode::tick, this));
        RCLCPP_INFO(get_logger(), "offboard_flow 已启动, 等待光流/测距定位 ...");
    }

private:
public:
    int exit_code() const { return exit_code_; }
private:

    LogicInput make_input()
    {
        LogicInput in;
        const double t = now_sec();
        in.now_sec = t;
        const bool pos_fresh =
            has_local_pos_ && (t - last_pos_rx_sec_ <= pos_stale_timeout_);
        const bool status_fresh =
            has_status_ && (t - last_status_rx_sec_ <= status_stale_timeout_);
        in.status_fresh = status_fresh;
        if (has_local_pos_ && has_status_ && ground_set_) {
            in.has_position = pos_fresh && local_pos_.xy_valid && local_pos_.z_valid;
            in.heading_ok = pos_fresh && local_pos_.heading_good_for_control;
            in.alt = ground_z_ - local_pos_.z;  // NED: z 向下, 高度向上为正
            if (status_fresh) {
                const uint8_t ns = status_.nav_state;
                in.offboard_active = ns == VehicleStatus::NAVIGATION_STATE_OFFBOARD;
                in.land_mode_active = ns == VehicleStatus::NAVIGATION_STATE_AUTO_LAND;
                in.armed = status_.arming_state == VehicleStatus::ARMING_STATE_ARMED;
                const bool manual_mode =
                    ns == VehicleStatus::NAVIGATION_STATE_MANUAL ||
                    ns == VehicleStatus::NAVIGATION_STATE_ALTCTL ||
                    ns == VehicleStatus::NAVIGATION_STATE_POSCTL ||
                    ns == VehicleStatus::NAVIGATION_STATE_STAB ||
                    ns == VehicleStatus::NAVIGATION_STATE_ACRO;
                // PX4 自身 failsafe 也可能切到 ALTCTL/POSCTL, 不能当成飞手接管;
                // 只有非 failsafe 的手动模式, 或 failsafe 中飞手已主动接管才算.
                in.pilot_override =
                    manual_mode && (!status_.failsafe || status_.failsafe_and_user_took_over);
            }
        }
        return in;
    }

    double now_sec()
    {
        return this->get_clock()->now().seconds();
    }

    rclcpp::Time now_time()
    {
        return this->get_clock()->now();
    }

    void tick()
    {
        if (!has_local_pos_ || !has_status_ || !ground_set_) {
            return;  // 定位还没就绪, 连心跳都不发
        }
        const LogicInput in = make_input();
        const LogicOutput out = logic_.tick(in);

        if (out.publish_heartbeat) {
            publish_heartbeat();
        }
        if (out.publish_setpoint) {
            // 目标高度: 地面 NED z - 相对高度
            publish_setpoint(ground_z_ - static_cast<float>(out.setpoint_alt));
        }
        // 切模式/解锁命令用 best_effort 发, 丢了就重发: 每题 200ms 发一次直到状态确认
        const rclcpp::Time now_t = now_time();
        if (logic_.request_offboard()) {
            send_mode_offboard();
            last_mode_cmd_ = now_t;
        }
        if (logic_.state() == LogicState::OFFBOARD_REQ &&
            (now_t - last_mode_cmd_).seconds() >= 0.2) {
            send_mode_offboard();
            last_mode_cmd_ = now_t;
        }
        if (logic_.request_arm()) {
            send_arm(true);
            last_arm_cmd_ = now_t;
        }
        if (logic_.state() == LogicState::ARM_REQ &&
            (now_t - last_arm_cmd_).seconds() >= 0.2) {
            send_arm(true);
            last_arm_cmd_ = now_t;
        }
        // LAND 命令用 best_effort 发, 丢了/被拒就重发: 200ms 一次直到进入 AUTO_LAND 或上锁
        if (out.send_land && (now_t - last_land_cmd_).seconds() >= 0.2) {
            send_land();
            last_land_cmd_ = now_t;
        }
        if (logic_.state() != last_state_) {
            last_state_ = logic_.state();
            RCLCPP_INFO(get_logger(), "==> %s (alt=%.2f m)", state_name(last_state_), in.alt);
        }
        if (logic_.state() == LogicState::DONE && out.finished) {
            // 成功判据: LAND 中 status 新鲜且已上锁 && 高度接近地面; 其余都失败并非零退出
            if (logic_.success() && !logic_.failed()) {
                RCLCPP_INFO(get_logger(), "任务结束");
                exit_code_ = 0;
                rclcpp::shutdown();
            } else {
                RCLCPP_ERROR(get_logger(),
                             "任务失败(%s), 请使用遥控器接管/确认飞机状态",
                             logic_.failure_reason().c_str());
                exit_code_ = 1;
                rclcpp::shutdown();
            }
        }
    }

    static const char *state_name(LogicState s)
    {
        switch (s) {
        case LogicState::WAIT: return "WAIT";
        case LogicState::STREAM: return "STREAM";
        case LogicState::OFFBOARD_REQ: return "OFFBOARD_REQ";
        case LogicState::ARM_REQ: return "ARM_REQ";
        case LogicState::TAKEOFF: return "TAKEOFF";
        case LogicState::HOVER: return "HOVER";
        case LogicState::LAND: return "LAND";
        case LogicState::DONE: return "DONE";
        }
        return "?";
    }

    void publish_heartbeat()
    {
        OffboardControlMode mode{};
        mode.timestamp = now_time().nanoseconds() / 1000;
        mode.position = true;
        offboard_pub_->publish(mode);
    }

    void publish_setpoint(float ned_z)
    {
        TrajectorySetpoint sp{};
        sp.timestamp = now_time().nanoseconds() / 1000;
        sp.position[0] = ground_x_;
        sp.position[1] = ground_y_;
        sp.position[2] = ned_z;
        sp.velocity = {NAN, NAN, NAN};
        sp.acceleration = {NAN, NAN, NAN};
        sp.jerk = {NAN, NAN, NAN};
        sp.yaw = NAN;
        setpoint_pub_->publish(sp);
    }

    void send_mode_offboard()
    {
        VehicleCommand cmd{};
        cmd.command = VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
        cmd.param1 = 1;
        cmd.param2 = 6;
        publish_command(cmd);
    }

    void send_arm(bool arm)
    {
        VehicleCommand cmd{};
        cmd.command = VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
        cmd.param1 = arm ? 1.0f : 0.0f;
        cmd.param2 = 0.0f;
        publish_command(cmd);
    }

    void send_land()
    {
        VehicleCommand cmd{};
        cmd.command = VehicleCommand::VEHICLE_CMD_NAV_LAND;
        cmd.target_system = 1;
        cmd.target_component = 1;
        cmd.source_system = 1;
        cmd.source_component = 1;
        cmd.from_external = true;
        cmd.timestamp = now_time().nanoseconds() / 1000;
        command_pub_->publish(cmd);
    }

    void publish_command(VehicleCommand &cmd)
    {
        cmd.timestamp = now_time().nanoseconds() / 1000;
        cmd.target_system = 1;
        cmd.target_component = 1;
        cmd.source_system = 1;
        cmd.source_component = 1;
        cmd.from_external = true;
        command_pub_->publish(cmd);
    }

    OffboardLogic logic_;

    rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_pub_;
    rclcpp::Publisher<TrajectorySetpoint>::SharedPtr setpoint_pub_;
    rclcpp::Publisher<VehicleCommand>::SharedPtr command_pub_;
    rclcpp::Subscription<VehicleLocalPosition>::SharedPtr local_pos_sub_;
    rclcpp::Subscription<VehicleStatus>::SharedPtr status_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    VehicleLocalPosition local_pos_{};
    VehicleStatus status_{};
    bool has_local_pos_ = false;
    bool has_status_ = false;
    bool ground_set_ = false;
    float ground_z_ = 0.0f;
    float ground_x_ = 0.0f;
    float ground_y_ = 0.0f;
    double last_pos_rx_sec_ = -1e9;
    double last_status_rx_sec_ = -1e9;
    double pos_stale_timeout_ = 0.3;
    double status_stale_timeout_ = 1.5;
    LogicState last_state_ = LogicState::WAIT;

    rclcpp::Time last_mode_cmd_;
    rclcpp::Time last_arm_cmd_;
    rclcpp::Time last_land_cmd_;
    int exit_code_ = 1;  // 只有确认正常成功才置 0; 异常/信号中断保持非零
};

}  // namespace px4_onboard_test

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    std::shared_ptr<px4_onboard_test::OffboardFlowNode> node;
    try {
        node = std::make_shared<px4_onboard_test::OffboardFlowNode>();
    } catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("offboard_flow"), "启动失败: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::spin(node);
    const int rc = node->exit_code();
    rclcpp::shutdown();
    return rc;
}
