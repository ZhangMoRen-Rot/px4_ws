#include "px4_try/mini_circle_node.hpp"

#include <chrono>
#include <cmath>

#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

using namespace std::chrono_literals;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleStatus;
using px4_msgs::msg::VehicleOdometry;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::OffboardControlMode;
using geometry_msgs::msg::PoseStamped;

MiniCircleNode::MiniCircleNode() : Node("mini_circle")
{
    rclcpp::QoS qos(5);
    qos.best_effort();

    command_pub_ = create_publisher<VehicleCommand>("/fmu/in/vehicle_command", qos);
    offboard_pub_ = create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", qos);
    setpoint_pub_ = create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", qos);

    odom_sub_ = create_subscription<VehicleOdometry>(
        "/fmu/out/vehicle_odometry", qos, [this](const VehicleOdometry::SharedPtr msg) {
            odom_ = *msg;
            if(!ground_set_)
            {
                ground_z_ = msg->position[2];
                start_x_ = msg->position[0];
                start_y_ = msg->position[1];
                tx_ = start_x_;
                ty_ = start_y_;
                tz_ = ground_z_;
                ground_set_ = true;
                RCLCPP_INFO(get_logger(), "起飞点: x=%.2f y=%.2f z=%.2f", start_x_, start_y_, ground_z_);
            }
            has_odom_ = true;
        });
    status_sub_ = create_subscription<VehicleStatus>(
        "/fmu/out/vehicle_status", qos, [this](const VehicleStatus::SharedPtr msg) {
            status_ = *msg;
            has_status_ = true;
        });
    aruco_sub_ = create_subscription<PoseStamped>(
        "/aruco/pose", qos, [this](const PoseStamped::SharedPtr msg) {
            aruco_pose_ = *msg;
            last_marker_time_ = now();
            ++detection_seq_;
        });

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    timer_ = create_wall_timer(100ms, std::bind(&MiniCircleNode::tick, this));  // 10Hz

    this->declare_parameter("takeoff_height", 3.0);
    target_altitude_ = this->get_parameter("takeoff_height").as_double();

    declare_parameter("search_timeout", mission_cfg_.search_timeout);
    mission_cfg_.search_timeout = this->get_parameter("search_timeout").as_double();
    declare_parameter("arrive_dist", mission_cfg_.arrive_dist);
    mission_cfg_.arrive_dist = this->get_parameter("arrive_dist").as_double();
    declare_parameter("align_timeout", mission_cfg_.align_timeout);
    mission_cfg_.align_timeout = this->get_parameter("align_timeout").as_double();
    declare_parameter("lost_timeout", mission_cfg_.lost_timeout);
    mission_cfg_.lost_timeout = this->get_parameter("lost_timeout").as_double();
    declare_parameter("marker_stale_timeout", marker_stale_timeout_);
    marker_stale_timeout_ = this->get_parameter("marker_stale_timeout").as_double();
}

void MiniCircleNode::tick()
{
    if(!has_odom_ || !has_status_)
        return;
    const double now_sec = now().seconds();

    publish_offboard_mode();   // 持续发送心跳

    // 视觉状态机只在 MISSION 期间推进
    if (fsm_.state() == px4_try::FlightState::MISSION)
    {
        marker_get();              // 更新标记偏移与新鲜度
        const double dist = std::hypot(marker_dx_, marker_dy_);

        if(std::fabs(odom_.position[2] - (ground_z_ - target_altitude_)) < 0.15) alt_reached_ = true; //用以判断高度是否达到
        else alt_reached_ = false;

        const auto mo = msm_.tick(marker_detected_, dist, now_sec, detection_seq_, alt_reached_, mission_cfg_);
        if (mo.log)
        {
            if (mo.error) RCLCPP_ERROR(get_logger(), "%s", mo.log);
            else RCLCPP_INFO(get_logger(), "   [MISSION] %s", mo.log);
        }
        if(mo.raise)
        {
            target_altitude_ += mission_cfg_.retry_height;  //每次升高
            ++last_try_cout_;
            RCLCPP_INFO(get_logger(), "   [MISSION] 已尝试 %d 次", last_try_cout_);
        }
        else if (mo.servo)
        {
            const auto t = servo_.step(pose2d(), {marker_dx_, marker_dy_}, ground_z_, target_altitude_);
            tx_ = t.tx; ty_ = t.ty; tz_ = t.tz;
        }
        mission_done_ = (mo.result == px4_try::MissionResult::DONE);
        mission_failed_ = (mo.result == px4_try::MissionResult::FAILED);
        tz_ = ground_z_ - target_altitude_;   // 任务期间恒定高度
    }

    // 飞行状态机:把 px4 消息翻译成纯值喂进去
    px4_try::FlightInput in;
    in.offboard = (status_.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD);
    in.armed = (status_.arming_state == VehicleStatus::ARMING_STATE_ARMED);
    in.mission_done = mission_done_;
    in.mission_failed = mission_failed_;
    in.pos_z = odom_.position[2];
    in.ground_z = ground_z_;
    in.target_altitude = target_altitude_;
    in.now = now_sec;

    const auto fo = fsm_.tick(in);
    if (fo.log)
    {
        if (fo.error) RCLCPP_ERROR(get_logger(), "%s", fo.log);
        else RCLCPP_INFO(get_logger(), "==>%s", fo.log);
    }
    if (fo.start_mission)
    {
        msm_.set(px4_try::MissionStateMachine::State::SEARCHING, now_sec);
        RCLCPP_INFO(get_logger(), "   [MISSION] %s", fo.mission_log);
    }
    if (fo.end_mission)
    {
        msm_.set(px4_try::MissionStateMachine::State::LANDING, now_sec);
        RCLCPP_INFO(get_logger(), "   [MISSION] %s", fo.mission_log);
    }
    if (fo.shutdown)
    {
        rclcpp::shutdown();
        return;
    }
    if(fsm_.state() == px4_try::FlightState::DONE && !landing_reported_)
    {
        landing_reported_ = true;
        report_landing_error();
    }

    // 周期指令与提示:通信职责,留在节点层
    switch (fsm_.state())
    {
        case px4_try::FlightState::OFFBOARD_REQ:
            if (now_sec - last_cmd_sec_ > 0.2) { last_cmd_sec_ = now_sec; send_mode_offboard(); }
            break;
        case px4_try::FlightState::ARM_REQ:
            if (now_sec - last_cmd_sec_ > 0.2) { last_cmd_sec_ = now_sec; send_arm(true); }
            break;
        case px4_try::FlightState::TAKEOFF:
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                "爬升中：高度%.2f m (NED z=%.2f)", ground_z_ - odom_.position[2], odom_.position[2]);
            tz_ = ground_z_ - target_altitude_;
            break;
        case px4_try::FlightState::LAND:
            if (status_.nav_state != VehicleStatus::NAVIGATION_STATE_AUTO_LAND &&
                now_sec - last_cmd_sec_ > 1.0)
            {
                last_cmd_sec_ = now_sec;
                send_land();
                RCLCPP_INFO(get_logger(), "发送降落指令");
            }
            if (now_sec - fsm_.enter_time() > 30.0)
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "降落超时,继续等待(不退出)");
            break;
        case px4_try::FlightState::DONE:
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "任务结束");
            break;
        default:
            break;
    }

    publish_setpoint();
}

px4_try::Pose2D MiniCircleNode::pose2d() const
{
    const auto &q = odom_.q;   // [w, x, y, z]
    const double yaw = std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]),
                                  1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
    return {odom_.position[0], odom_.position[1], odom_.position[2], yaw};
}

void MiniCircleNode::marker_get()
{
    if(aruco_pose_.header.frame_id.empty()) return;      // 还没收到过标记
    if((now() - last_marker_time_).seconds() > marker_stale_timeout_)      // 超过 0.5 秒没新消息,认为丢失
    {
        marker_detected_ = false;
        return;
    }
    geometry_msgs::msg::PoseStamped marker_in_base;
    try{
        tf_buffer_->transform(aruco_pose_, marker_in_base, "base_link", tf2::durationFromSec(0.1));
        // base_link 是 FLU(y 朝左),VisionServo 里按 FRD(y 朝右)旋到 NED,所以 y 要取反
        marker_dx_ = marker_in_base.pose.position.x;
        marker_dy_ = -marker_in_base.pose.position.y;
        marker_detected_ = true;
    }catch (const tf2::TransformException &ex)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "TF 转换失败:%s", ex.what());
        marker_detected_ = false;
    }
    geometry_msgs::msg::PoseStamped marker_in_world;
    try{
        tf_buffer_->transform(aruco_pose_, marker_in_world, "world", tf2::durationFromSec(0.1));
        marker_wx_ = marker_in_world.pose.position.x;
        marker_wy_ = marker_in_world.pose.position.y;
        has_marker_ = true;
    }catch (const tf2::TransformException &ex)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "TF 查询失败:%s", ex.what());
    }
}
void MiniCircleNode::report_landing_error()
{
    if(!has_marker_)
    {
        RCLCPP_WARN(get_logger(), "落点校验:任务期间未捕获标记,无法计算");
        return;
    }
    geometry_msgs::msg::TransformStamped t;
    try{
        t = tf_buffer_->lookupTransform("world", "base_link", tf2::TimePointZero);
    }catch (const tf2::TransformException &ex)
    {
        RCLCPP_WARN(get_logger(), "落点校验:TF 查询失败:%s",ex.what());
        return;
    }
    const double dx = t.transform.translation.x - marker_wx_;
    const double dy = t.transform.translation.y - marker_wy_;
    RCLCPP_INFO(get_logger(), "落点误差:%.1f cm (dx=%.3f dy=%.3f) 最后目标(%.3f, %.3f)", std::hypot(dx,dy)*100.0, dx, dy, tx_, ty_);
}
void MiniCircleNode::publish_setpoint()
{
    if (fsm_.state() == px4_try::FlightState::LAND || fsm_.state() == px4_try::FlightState::DONE)
        return;   // 降落/任务结束不发轨迹点,否则 PX4 会报警
    if (status_.nav_state == VehicleStatus::NAVIGATION_STATE_AUTO_LAND)
        return;   // AUTO_LAND 由 PX4 接管,不抢话题
    TrajectorySetpoint sp;
    sp.timestamp = now().nanoseconds() / 1000;
    sp.position[0] = tx_;
    sp.position[1] = ty_;
    sp.position[2] = tz_;
    sp.velocity = {NAN, NAN, NAN};
    sp.acceleration = {NAN, NAN, NAN};
    sp.jerk = {NAN, NAN, NAN};
    sp.yaw = NAN;
    setpoint_pub_->publish(sp);
}

void MiniCircleNode::publish_offboard_mode()
{
    OffboardControlMode mode;
    mode.timestamp = now().nanoseconds() / 1000;
    mode.position = true;
    offboard_pub_->publish(mode);
}

void MiniCircleNode::publish_command(VehicleCommand &cmd)
{
    cmd.timestamp = now().nanoseconds() / 1000;
    cmd.target_system = 1;
    cmd.target_component = 1;
    cmd.source_system = 1;
    cmd.source_component = 1;
    cmd.from_external = true;
    command_pub_->publish(cmd);
}

void MiniCircleNode::send_mode_offboard()
{
    VehicleCommand cmd{};
    cmd.command = VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
    cmd.param1 = 1;
    cmd.param2 = 6;
    publish_command(cmd);
}

void MiniCircleNode::send_land()
{
    VehicleCommand cmd{};
    cmd.command = VehicleCommand::VEHICLE_CMD_NAV_LAND;
    publish_command(cmd);
}

void MiniCircleNode::send_arm(bool arm)
{
    VehicleCommand cmd{};
    cmd.command = VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
    cmd.param1 = arm ? 1.0f : 0.0f;   // 0 上锁,1 解锁
    publish_command(cmd);
}
