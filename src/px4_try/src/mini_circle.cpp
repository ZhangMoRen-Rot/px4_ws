#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

#include "px4_msgs/msg/vehicle_odometry.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include "px4_msgs/msg/vehicle_status.hpp"
#include "px4_msgs/msg/vehicle_control_mode.hpp"
#include <px4_msgs/msg/trajectory_setpoint.hpp>

#include "tf2_ros/buffer.h"
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include "tf2_ros/transform_listener.h"


#include <chrono>
#include <cmath>
#include <memory>

using namespace std::chrono_literals;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleStatus;
using px4_msgs::msg::VehicleOdometry;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::OffboardControlMode;
using geometry_msgs::msg::PoseStamped;

class MiniCircle : public rclcpp::Node
{
public:
    MiniCircle() : Node("mini_circle")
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
            });
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        timer_ = create_wall_timer(100ms, std::bind(&MiniCircle::tick, this));  //频率10HZ,

        this->declare_parameter("takeoff_height", 3.0);
        target_altitude = this->get_parameter("takeoff_height").as_double();

    }
private:
    enum State { WAIT, STREAM, OFFBOARD_REQ, ARM_REQ, TAKEOFF, MISSION, LAND, DONE };  //飞行状态
    enum State_M { SEARCHING, TRACKING, LOST, LANDING}; // 视觉状态机,只报告结果,不改飞行状态
    enum class MissionResult { RUNNING, DONE, FAILED };   // 视觉只报告,不改飞行状态
    void enter(State s, const char *name) //状态切换,打印日志,记录下一飞行状态启动时间,联动elapsed()
    {
        state_ = s;
        state_start_ = now();
        RCLCPP_INFO(get_logger(), "==>%s",name);
    }
    double elapsed()  //状态内经过时间,单位秒
    {
        return (now() - state_start_).seconds();
    }
    void enter_m(State_M s, const char *name) //视觉状态切换,打印日志,记录下一视觉状态启动时间,联动m_elapsed()
    {
        m_state_ = s;
        m_start_ = now();
        RCLCPP_INFO(get_logger(), "   [MISSION] %s", name);
    }
    double m_elapsed() //视觉状态内经过时间,单位秒
    {
        return (now() - m_start_).seconds();
    }
    // 机身系偏移 -> NED 目标点。每拍重算,且每次最多领跑 kMaxStep 米:
    // 距离远时目标只领先 0.25m,速度自然被压住;越靠近步子越小,平滑收敛。
    // 一次性跳到标记位置会让 PX4 全力加速再全力刹车,倾斜 20 度,标记被甩出 23.4 度的垂直半视场。
    void servo_step()
    {
        const auto &q = odom_.q;   // [w, x, y, z]
        const double yaw = std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]),
                                      1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
        const double d = std::hypot(marker_x_, marker_y_);
        const double k = (d > kMaxStep) ? (kMaxStep / d) : 1.0;   // 限幅系数
        const double mx = marker_x_ * k;
        const double my = marker_y_ * k;
        tx_ = odom_.position[0] + std::cos(yaw) * mx - std::sin(yaw) * my;
        ty_ = odom_.position[1] + std::sin(yaw) * mx + std::cos(yaw) * my;
        tz_ = ground_z_ - target_altitude;
    }
    MissionResult mission_tick() // 视觉状态机:只返回结果,不碰 state_
    {
        tz_ = ground_z_ - target_altitude;          // 任务期间恒定在 2m
        switch(m_state_)
        {
            case SEARCHING:
                if(marker_detected_)
                {
                    servo_step();
                    enter_m(TRACKING, "捕获标记,开始对准");
                }
                else if(m_elapsed() > 5.0)
                {
                    RCLCPP_ERROR(get_logger(), "搜索超时,画面里没有标记");
                    return MissionResult::FAILED;
                }
                break;
            case TRACKING:
                if(!marker_detected_)
                {
                    enter_m(LOST, "标记丢失");
                    break;
                }
                servo_step();               // 闭环:每拍按最新观测重算目标点
                if(std::hypot(marker_x_, marker_y_) < 0.1)
                {
                    return MissionResult::DONE;
                }
                if(m_elapsed() > 20.0)
                {
                    RCLCPP_ERROR(get_logger(), "对准超时,误差仍大于 0.1m");
                    return MissionResult::FAILED;
                }
                break;
            case LOST:
                if(marker_detected_)
                {
                    servo_step();              // 重新捕获,目标点重算
                    enter_m(TRACKING, "重新捕获标记");
                }
                else if(m_elapsed() > 3.0)
                {
                    RCLCPP_ERROR(get_logger(), "丢失超过 3 秒,放弃对准");
                    return MissionResult::FAILED;
                }
                break;
            case LANDING:
                break;
        }
        return MissionResult::RUNNING;
    }
    void marker_get()
    {
        if(aruco_pose_.header.frame_id.empty()) return;      // 还没收到过标记
        if((now() - last_marker_time_).seconds() > 0.5)      // 超过 0.5 秒没新消息,认为丢失
        {
            marker_detected_ = false;
            return;
        }
        geometry_msgs::msg::PoseStamped marker_in_base;
        try{
            tf_buffer_->transform(aruco_pose_, marker_in_base, "base_link", tf2::durationFromSec(0.1));
            // base_link 是 FLU(y 朝左),servo_step 里按 FRD(y 朝右)旋到 NED,所以 y 要取反
            marker_x_ = marker_in_base.pose.position.x;
            marker_y_ = -marker_in_base.pose.position.y;
            marker_z_ = marker_in_base.pose.position.z;
            marker_detected_ = true;
        }catch (const tf2::TransformException &ex)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "TF 转换失败:%s", ex.what());
            marker_detected_ = false;
        }
    }
    void tick()
    {
        if(!has_odom_ || !has_status_)
            return;
        publish_offboard_mode();  //持续发送心跳

        marker_get(); //获取标志位置坐标
        update_target(); //更新目标点

        publish_setpoint(); //发送轨迹点

        update_flight_state(); //飞行状态机
    }

    void send_mode_offboard() //请求切换到 offboard 模式
        {
            VehicleCommand cmd{};
            cmd.command = VehicleCommand::VEHICLE_CMD_DO_SET_MODE; //请求切换模式
            cmd.param1 = 1;
            cmd.param2 = 6;
            publish_command(cmd);
        }
    void send_land() //请求降落
        {
            VehicleCommand cmd{};
            cmd.command = VehicleCommand::VEHICLE_CMD_NAV_LAND; //请求降落
            publish_command(cmd);
        }
    void send_arm(bool arm) //解锁/上锁
        {
            VehicleCommand cmd{};
            cmd.command = VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM; //请求解锁/上锁
            cmd.param1 = arm ? 1.0f : 0.0f;  //0上锁,1解锁
            publish_command(cmd);
        }

    void publish_setpoint() //发送轨迹点,只在任务期间发送,否则 PX4会报警
        {
            if(state_ == LAND || state_ == DONE)
                return;  //降落/任务结束不发轨迹点,否则 PX4会报警
            if(status_.nav_state == VehicleStatus::NAVIGATION_STATE_AUTO_LAND)
                return;  //AUTO_LAND由PX4接管,不抢话题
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
        };
    void publish_offboard_mode()  //持续发送心跳,否则 PX4 会报警
        {
            OffboardControlMode mode;
            mode.timestamp = now().nanoseconds() /1000;
            mode.position = true;
            offboard_pub_->publish(mode);
        }
    void publish_command(VehicleCommand &cmd)  //发送指令(配件解锁/上锁,切 offboard,降落等)
        {
            cmd.timestamp = now().nanoseconds() / 1000;
            cmd.target_system = 1;
            cmd.target_component = 1;
            cmd.source_system = 1;
            cmd.source_component = 1;
            cmd.from_external = true;
            command_pub_->publish(cmd);
        }

    void update_flight_state()  //飞行状态机
        {
            switch(state_)
            {
                case WAIT:
                    if(elapsed() > 1.0)
                        enter(STREAM, "请求流");
                    break;
                case STREAM:
                    if(elapsed() > 1.0)
                        enter(OFFBOARD_REQ, "请求切 offboard");
                    break;
                case OFFBOARD_REQ: //请求切 offboard
                    if(now() - last_time_ > 200ms)
                    {
                        last_time_ = now();
                        send_mode_offboard();
                    }
                    if(status_.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD)  //状态切换成功的标志
                    {
                        enter(ARM_REQ, "切 offboard 成功,解锁");
                    }
                    else if(elapsed() > 5.0)
                    {
                        RCLCPP_ERROR(get_logger(), "切offboard超时,检查心跳流");
                        enter(DONE, "放弃");
                    }
                    break;
                case ARM_REQ: //请求解锁
                    if(now() - last_time_ > 200ms)
                    {
                        last_time_ = now();
                        send_arm(true);
                    }
                    if(status_.arming_state == VehicleStatus::ARMING_STATE_ARMED)
                    {
                        enter(TAKEOFF, "解锁成功,爬升至2m");
                    }
                    else if(elapsed() > 5.0)
                    {
                        RCLCPP_ERROR(get_logger(), "解锁超时,检查心跳流");
                        enter(DONE, "放弃");
                    }
                    break;
                case TAKEOFF:
                    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                                    "爬升中：高度%.2f m (NED z=%.2f)", ground_z_ - odom_.position[2],
                                    odom_.position[2]);
                    if(odom_.position[2] < ground_z_ - target_altitude + 0.1)
                    {
                        enter(MISSION, "已爬升至指定高度,开始任务");
                        enter_m(SEARCHING, "开始搜索标记");
                    }
                    else if(elapsed() > 20.0)
                    {
                        RCLCPP_ERROR(get_logger(), "爬升超时,直接降落");
                        enter(LAND, "降落");
                    }
                    break;
                case MISSION:   // 视觉只报告结果,去哪由飞行状态机决定
                    if(mission_result_ == MissionResult::DONE)
                    {
                        enter_m(LANDING, "对准完成");
                        enter(LAND, "开始降落");
                    }
                    else if(mission_result_ == MissionResult::FAILED)
                    {
                        enter_m(LANDING, "对准失败");
                        enter(LAND, "开始降落");
                    }
                    break;
                case LAND:
                    if (status_.nav_state != VehicleStatus::NAVIGATION_STATE_AUTO_LAND)
                    {
                        if (now() - last_time_ > 1000ms)
                        {
                            last_time_ = now();
                            send_land();
                            RCLCPP_INFO(get_logger(), "发送降落指令");
                        }
                    }
                    if (status_.arming_state != VehicleStatus::ARMING_STATE_ARMED)
                    {
                        enter(DONE, "已落地并上锁");
                    }
                    else if(elapsed() > 30.0)
                    {
                        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                            "降落超时,继续等待(不退出)");
                    }
                    break;
                case DONE:
                    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "任务结束");
                    if(elapsed() > 2.0)
                    {
                        rclcpp::shutdown();
                    }
                    break;
            }
        }
    void update_target() //更新目标点,只在任务期间更新,否则 PX4会报警
        {
            switch(state_)
            {
                case WAIT:
                case STREAM:
                case OFFBOARD_REQ:
                case ARM_REQ:
                    break;
                case TAKEOFF:
                    tz_ = ground_z_ - target_altitude;
                    break;
                case MISSION:
                    mission_result_ = mission_tick();   // 视觉状态机在这里推进
                    break;
                case LAND:
                    tz_ = odom_.position[2];   // 交接期间保持当前高度,不跟 PX4 抢
                    break;
                case DONE:
                    break;
            }
        }

        rclcpp::Publisher<VehicleCommand>::SharedPtr command_pub_;
        rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_pub_;
        rclcpp::Publisher<TrajectorySetpoint>::SharedPtr setpoint_pub_;

        rclcpp::Subscription<VehicleOdometry>::SharedPtr odom_sub_;
        rclcpp::Subscription<VehicleStatus>::SharedPtr status_sub_;
        rclcpp::Subscription<PoseStamped>::SharedPtr aruco_sub_;

        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
        geometry_msgs::msg::PoseStamped aruco_pose_;
        rclcpp::TimerBase::SharedPtr timer_;
        VehicleStatus status_;
        VehicleOdometry odom_;
        bool has_odom_ = false, has_status_ = false, ground_set_ = false, marker_detected_ = false;
        float ground_z_ = 0.0f, start_x_ = 0.0f, start_y_ = 0.0f, tx_ = 0.0f, ty_ = 0.0f, tz_ = 0.0f;
        State state_ = WAIT;
        State_M m_state_ = SEARCHING;
        MissionResult mission_result_ = MissionResult::RUNNING;
        rclcpp::Time state_start_{0, 0, RCL_ROS_TIME};
        rclcpp::Time last_time_{0, 0, RCL_ROS_TIME};
        rclcpp::Time last_marker_time_{0, 0, RCL_ROS_TIME};
        rclcpp::Time m_start_{0, 0, RCL_ROS_TIME};
        double marker_x_ = 0, marker_y_ = 0, marker_z_ = 0, target_altitude = 0.0f;
        static constexpr double kMaxStep = 0.25;   // 视觉伺服每次领跑的最大距离(m)

};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MiniCircle>());
    rclcpp::shutdown();
    return 0;
}