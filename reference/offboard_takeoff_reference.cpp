// L12 · Offboard 起飞 → 悬停 5s → 降落 → 上锁
//
// 三条纪律：
//   1. 心跳流：OffboardControlMode 必须 ≥20Hz 连续发（本节点 50Hz）
//   2. 先流后切：先发 1 秒流，再切 Offboard，再解锁，最后才发目标点
//   3. NED：z 向下为正，所以"上升 2 米"= ground_z - 2.0
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

using namespace std::chrono_literals;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleOdometry;
using px4_msgs::msg::VehicleStatus;

class OffboardTakeoff : public rclcpp::Node
{
public:
  OffboardTakeoff() : Node("offboard_takeoff")
  {
    rclcpp::QoS qos(5);
    qos.best_effort();

    offboard_pub_ = create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", qos);
    setpoint_pub_ = create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", qos);
    command_pub_  = create_publisher<VehicleCommand>("/fmu/in/vehicle_command", qos);

    odom_sub_ = create_subscription<VehicleOdometry>(
      "/fmu/out/vehicle_odometry", qos,
      [this](const VehicleOdometry::SharedPtr msg) {
        odom_ = *msg;
        if (!ground_set_) {
          ground_z_ = msg->position[2];   // 记录起飞前的地面高度（SITL 里不是 0！）
          start_x_ = msg->position[0];
          start_y_ = msg->position[1];
          ground_set_ = true;
          RCLCPP_INFO(get_logger(), "地面参考点: x=%.2f y=%.2f z=%.2f", start_x_, start_y_, ground_z_);
        }
        has_odom_ = true;
      });

    status_sub_ = create_subscription<VehicleStatus>(
      "/fmu/out/vehicle_status", qos,
      [this](const VehicleStatus::SharedPtr msg) { status_ = *msg; has_status_ = true; });

    timer_ = create_wall_timer(20ms, std::bind(&OffboardTakeoff::tick, this));  // 50Hz
    RCLCPP_INFO(get_logger(), "等待 /fmu/out/vehicle_odometry ...");
  }

private:
  enum State { WAIT, STREAM, OFFBOARD_REQ, ARM_REQ, TAKEOFF, HOLD, LAND, DONE };

  void enter(State s, const char * name)
  {
    state_ = s;
    state_start_ = now();
    RCLCPP_INFO(get_logger(), "==> %s", name);
  }

  double elapsed() const { return (now() - state_start_).seconds(); }

  void tick()
  {
    if (!has_odom_ || !has_status_) return;

    // ① 心跳流：每个 tick 都发，绝不能省
    OffboardControlMode mode;
    mode.timestamp = now().nanoseconds() / 1000;
    mode.position = true;      // 位置控制
    mode.velocity = false;
    mode.acceleration = false;
    mode.attitude = false;
    mode.body_rate = false;
    mode.actuator = false;
    offboard_pub_->publish(mode);

    // ② 目标点：按状态给出
    const bool flying = (state_ == TAKEOFF || state_ == HOLD);
    TrajectorySetpoint sp;
    sp.timestamp = now().nanoseconds() / 1000;
    sp.position[0] = start_x_;
    sp.position[1] = start_y_;
    sp.position[2] = flying ? (ground_z_ - 2.0f) : (state_ == LAND ? ground_z_ : odom_.position[2]);
    sp.velocity = {NAN, NAN, NAN};
    sp.acceleration = {NAN, NAN, NAN};
    sp.jerk = {NAN, NAN, NAN};
    sp.yaw = NAN;              // NaN = 不控制偏航，保持机头朝向
    sp.yawspeed = NAN;
    setpoint_pub_->publish(sp);

    // ③ 状态机
    switch (state_) {
      case WAIT:
        if (ground_set_) enter(STREAM, "STREAM 起流（1 秒）");
        break;

      case STREAM:
        if (elapsed() > 1.0) enter(OFFBOARD_REQ, "请求切 Offboard");
        break;

      case OFFBOARD_REQ:
        if (now() - last_cmd_ > 200ms) { send_mode_offboard(); last_cmd_ = now(); }
        if (status_.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
          enter(ARM_REQ, "已进入 OFFBOARD，请求解锁");
        } else if (elapsed() > 6.0) {
          RCLCPP_ERROR(get_logger(), "切 Offboard 超时（检查心跳流）");
          enter(DONE, "放弃");
        }
        break;

      case ARM_REQ:
        if (now() - last_cmd_ > 200ms) { send_arm(true); last_cmd_ = now(); }
        if (status_.arming_state == VehicleStatus::ARMING_STATE_ARMED) {
          enter(TAKEOFF, "已解锁，开始爬升到 2 米");
        } else if (elapsed() > 8.0) {
          RCLCPP_ERROR(get_logger(), "解锁超时（SITL 预检未过？）");
          enter(DONE, "放弃");
        }
        break;

      case TAKEOFF:
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
          "爬升中：高度 %.2f m（NED z=%.2f）", ground_z_ - odom_.position[2], odom_.position[2]);
        if (odom_.position[2] <= ground_z_ - 1.85f) enter(HOLD, "到达 2 米，悬停 5 秒");
        else if (elapsed() > 20.0) enter(LAND, "起飞超时，直接降落");
        break;

      case HOLD:
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
          "悬停中：高度 %.2f m，剩余 %.1f s", ground_z_ - odom_.position[2], 5.0 - elapsed());
        if (elapsed() > 5.0) enter(LAND, "悬停结束，降落");
        break;

      case LAND:
        if(elapsed() < 0.1) 
        {
          VehicleCommand cmd{};
          cmd.command = VehicleCommend::VEHICLE_CMD_NAV_LAND;
          publish_command(cmd);
        };
        if (odom_.position[2] >= ground_z_ - 0.12f)
        {
          send_arm(false);
          enter(DONE, "已落地并上锁");
        };
        else if(elapsed() > 25.0) enter(DONE, "降落超时，强制上锁");
        break;

      case DONE:
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "任务结束");
        if (elapsed() > 2.0) rclcpp::shutdown();
        break;
    }
  }

  void send_mode_offboard()
  {
    VehicleCommand cmd{};
    cmd.timestamp = now().nanoseconds() / 1000;
    cmd.command = VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
    cmd.param1 = 1;   // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
    cmd.param2 = 6;   // PX4_CUSTOM_MAIN_MODE_OFFBOARD
    publish_command(cmd);
  }

  void send_arm(bool arm)
  {
    VehicleCommand cmd{};
    cmd.timestamp = now().nanoseconds() / 1000;
    cmd.command = VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
    cmd.param1 = arm ? 1.0f : 0.0f;
    publish_command(cmd);
  }

  void publish_command(VehicleCommand & cmd)
  {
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
  rclcpp::Time last_cmd_{0, 0, RCL_ROS_TIME};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OffboardTakeoff>());
  rclcpp::shutdown();
  return 0;
}
