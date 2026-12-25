#include "px4_try/mini_circle_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <stdexcept>

#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

using namespace std::chrono_literals;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleStatus;
using px4_msgs::msg::VehicleLandDetected;
using px4_msgs::msg::VehicleOdometry;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::OffboardControlMode;
using geometry_msgs::msg::PoseStamped;

namespace
{
double wrapPi(double a)
{
    while (a > M_PI)  a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}
}  // namespace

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
            // 看门狗的心跳:每收到一帧就把断流计时清零。tick 里靠它和 now() 的差值
            // 判断"里程计还活着没有",所以必须放在回调最末尾、每帧都刷新。
            last_odom_time_ = now();
        });
    status_sub_ = create_subscription<VehicleStatus>(
        "/fmu/out/vehicle_status", qos, [this](const VehicleStatus::SharedPtr msg) {
            status_ = *msg;
            has_status_ = true;
        });
    land_detected_sub_ = create_subscription<VehicleLandDetected>(
        "/fmu/out/vehicle_land_detected", qos, [this](const VehicleLandDetected::SharedPtr msg) {
            land_detected_ = *msg;
            has_land_detected_ = true;
        });
    aruco_sub_ = create_subscription<PoseStamped>(
        "/aruco/pose", qos, [this](const PoseStamped::SharedPtr msg) {
            handle_marker_pose(*msg);
        });

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    // 10Hz，跟随节点时钟(仿真时走 /clock，真机走系统时钟)
    timer_ = rclcpp::create_timer(
        this, this->get_clock(), rclcpp::Duration::from_seconds(0.1),
        std::bind(&MiniCircleNode::tick, this));

    this->declare_parameter("takeoff_height", 3.0);
    target_altitude_ = this->get_parameter("takeoff_height").as_double();

    declare_parameter("search_timeout", mission_cfg_.search_timeout);
    mission_cfg_.search_timeout = this->get_parameter("search_timeout").as_double();
    declare_parameter("arrive_dist", mission_cfg_.arrive_dist);
    mission_cfg_.arrive_dist = this->get_parameter("arrive_dist").as_double();
    declare_parameter("align_hold_time", mission_cfg_.align_hold_time);
    mission_cfg_.align_hold_time = this->get_parameter("align_hold_time").as_double();
    declare_parameter("align_timeout", mission_cfg_.align_timeout);
    mission_cfg_.align_timeout = this->get_parameter("align_timeout").as_double();
    declare_parameter("lost_timeout", mission_cfg_.lost_timeout);
    mission_cfg_.lost_timeout = this->get_parameter("lost_timeout").as_double();
    declare_parameter("descend_rate", mission_cfg_.descend_rate);
    mission_cfg_.descend_rate = this->get_parameter("descend_rate").as_double();
    declare_parameter("land_alt", mission_cfg_.land_alt);
    mission_cfg_.land_alt = this->get_parameter("land_alt").as_double();
    declare_parameter("descent_timeout", mission_cfg_.descent_timeout);
    mission_cfg_.descent_timeout = this->get_parameter("descent_timeout").as_double();
    declare_parameter("hold_duration", mission_cfg_.hold_duration);
    mission_cfg_.hold_duration = this->get_parameter("hold_duration").as_double();
    declare_parameter("hold_timeout", mission_cfg_.hold_timeout);
    mission_cfg_.hold_timeout = this->get_parameter("hold_timeout").as_double();
    declare_parameter("final_descent", mission_cfg_.final_descent);
    mission_cfg_.final_descent = this->get_parameter("final_descent").as_bool();
    declare_parameter("final_descend_rate", mission_cfg_.final_descend_rate);
    mission_cfg_.final_descend_rate = this->get_parameter("final_descend_rate").as_double();
    declare_parameter("touchdown_alt", mission_cfg_.touchdown_alt);
    mission_cfg_.touchdown_alt = this->get_parameter("touchdown_alt").as_double();
    declare_parameter("final_lost_timeout", mission_cfg_.final_lost_timeout);
    mission_cfg_.final_lost_timeout = this->get_parameter("final_lost_timeout").as_double();
    declare_parameter("final_descent_timeout", mission_cfg_.final_descent_timeout);
    mission_cfg_.final_descent_timeout = this->get_parameter("final_descent_timeout").as_double();
    declare_parameter("lost_hold_time", mission_cfg_.lost_hold_time);
    mission_cfg_.lost_hold_time = this->get_parameter("lost_hold_time").as_double();
    declare_parameter("lost_retry_timeout", mission_cfg_.lost_retry_timeout);
    mission_cfg_.lost_retry_timeout = this->get_parameter("lost_retry_timeout").as_double();
    declare_parameter("reacquire_total_timeout", mission_cfg_.reacquire_total_timeout);
    mission_cfg_.reacquire_total_timeout = this->get_parameter("reacquire_total_timeout").as_double();
    declare_parameter("reacquire_climb_timeout", mission_cfg_.reacquire_climb_timeout);
    mission_cfg_.reacquire_climb_timeout = this->get_parameter("reacquire_climb_timeout").as_double();
    declare_parameter("close_land_dist", mission_cfg_.close_land_dist);
    mission_cfg_.close_land_dist = this->get_parameter("close_land_dist").as_double();
    declare_parameter("reacquire_confirm_frames", mission_cfg_.reacquire_confirm_frames);
    mission_cfg_.reacquire_confirm_frames = static_cast<int>(this->get_parameter("reacquire_confirm_frames").as_int());
    declare_parameter("retry_alt", mission_cfg_.retry_alt);
    mission_cfg_.retry_alt = this->get_parameter("retry_alt").as_double();
    declare_parameter("marker_stale_timeout", marker_stale_timeout_);
    marker_stale_timeout_ = this->get_parameter("marker_stale_timeout").as_double();
    // 里程计连续这么多秒没有新消息就判定断流。默认 0.5s 的取法:
    // PX4 里程计一般是 30~50Hz,0.5s 等于连丢十几帧,已经不可能只是通信抖动;
    // 同时又远小于 PX4 自己的 offboard 丢失超时(COM_OF_LOSS_T,默认 1s),
    // 所以先由这个看门狗接管,不会反过来去误触发 PX4 的 failsafe。
    declare_parameter("odom_stale_timeout", odom_stale_timeout_);
    odom_stale_timeout_ = this->get_parameter("odom_stale_timeout").as_double();
    // 断流后先悬停等恢复,超过这个时长还等不到就强制降落。
    // 3s 的取法:比 odom_stale_timeout_(0.5s)大得多,不会把一次网络抖动当成永久故障;
    // 又远小于一块电池的续航,不至于因为一段长断流把电耗在悬停上。
    declare_parameter("odom_lost_land_timeout", odom_lost_land_timeout_);
    odom_lost_land_timeout_ = this->get_parameter("odom_lost_land_timeout").as_double();

    // ---------- 视觉伺服参数：启动时读取一次并设为只读 ----------
    // 纯逻辑类 VisionServo 不依赖 ROS，这里把 ROS 参数组装成 VisionServoParams 传入。
    {
        rcl_interfaces::msg::ParameterDescriptor desc;
        desc.read_only = true;
        const px4_try::VisionServoParams defaults;
        px4_try::VisionServoParams vp = defaults;
        const double no_upper = 1e9;

        auto get_bool = [&](const char* name, bool def) {
            declare_parameter(name, def, desc);
            return get_parameter(name).as_bool();
        };
        auto get_double = [&](const char* name, double def, double lo, double hi) {
            declare_parameter(name, def, desc);
            const double v = get_parameter(name).as_double();
            if(!std::isfinite(v) || v < lo || v > hi)
            {
                std::ostringstream oss;
                oss << "参数 " << name << "=" << v << " 非法(允许范围 [" << lo << ", " << hi << "])";
                throw std::runtime_error(oss.str());
            }
            return v;
        };
        auto get_int = [&](const char* name, int def, int lo) {
            declare_parameter(name, def, desc);
            const int v = static_cast<int>(get_parameter(name).as_int());
            if(v < lo)
            {
                std::ostringstream oss;
                oss << "参数 " << name << "=" << v << " 非法(必须 >= " << lo << ")";
                throw std::runtime_error(oss.str());
            }
            return v;
        };

        vp.predict_time = get_double("vision.predict_time", defaults.predict_time, 0.0, no_upper);
        vp.use_kalman = get_bool("vision.use_kalman", defaults.use_kalman);
        vp.use_kf_position = get_bool("vision.use_kf_position", defaults.use_kf_position);
        vp.use_alpha_beta = get_bool("vision.use_alpha_beta", defaults.use_alpha_beta);
        vp.alpha = get_double("vision.alpha", defaults.alpha, 0.0, 1.0);
        vp.ab_alpha = get_double("vision.ab_alpha", defaults.ab_alpha, 0.0, 1.0);
        vp.ab_beta = get_double("vision.ab_beta", defaults.ab_beta, 0.0, 1.0);
        vp.ab_gamma = get_double("vision.ab_gamma", defaults.ab_gamma, 0.0, no_upper);
        vp.kf_q_jerk = get_double("vision.kf_q_jerk", defaults.kf_q_jerk, 0.0, no_upper);
        vp.kf_r_std = get_double("vision.kf_r_std", defaults.kf_r_std, 1e-6, no_upper);
        vp.kf_gate = get_double("vision.kf_gate", defaults.kf_gate, 1e-6, no_upper);
        vp.kf_recover = get_int("vision.kf_recover", defaults.kf_recover, 1);
        vp.kf_init_vel_p = get_double("vision.kf_init_vel_p", defaults.kf_init_vel_p, 0.0, no_upper);
        vp.kf_init_acc_p = get_double("vision.kf_init_acc_p", defaults.kf_init_acc_p, 0.0, no_upper);
        vp.acc_phase_lead = get_double("vision.acc_phase_lead", defaults.acc_phase_lead, 0.0, no_upper);
        vp.max_vel = get_double("vision.max_vel", defaults.max_vel, 1e-6, no_upper);
        vp.max_acc = get_double("vision.max_acc", defaults.max_acc, 0.0, no_upper);
        servo_.set_params(vp);

        RCLCPP_INFO(get_logger(),
            "VisionServo参数: predict_time=%.3f use_kalman=%s use_kf_position=%s use_alpha_beta=%s "
            "alpha=%.3f ab_alpha=%.3f ab_beta=%.3f ab_gamma=%.4f kf_q_jerk=%.4g kf_r_std=%.4g "
            "kf_gate=%.4g kf_recover=%d kf_init_vel_p=%.4g kf_init_acc_p=%.4g "
            "acc_phase_lead=%.3f max_vel=%.3f max_acc=%.3f",
            vp.predict_time, vp.use_kalman ? "true" : "false",
            vp.use_kf_position ? "true" : "false", vp.use_alpha_beta ? "true" : "false",
            vp.alpha, vp.ab_alpha, vp.ab_beta, vp.ab_gamma, vp.kf_q_jerk, vp.kf_r_std,
            vp.kf_gate, vp.kf_recover, vp.kf_init_vel_p, vp.kf_init_acc_p,
            vp.acc_phase_lead, vp.max_vel, vp.max_acc);
    }
}

void MiniCircleNode::tick()
{
    if(!has_odom_ || !has_status_)
        return;
    const double now_sec = now().seconds();                //当前时间

    // 本次 tick 与上一拍的真实间隔。下降阶段要靠它积分高度(见下面的 descend 分支),
    // 所以放在看门狗之前就更新:断流期间 tick 会提前 return,但时间照样在走,
    // 恢复后的第一拍不能拿着几秒钟前的 old 值去积分,否则高度会一步掉一大截。
    // 上限 0.5s 是兜底:万一某一拍被长时间阻塞,也不让积分量失控。
    const double dt = std::min(std::max(now_sec - last_tick_sec_, 0.0), 0.5);
    last_tick_sec_ = now_sec;

    auto make_flight_input = [&](double stale_sec) {
        px4_try::FlightInput in;
        in.offboard = (status_.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD);
        in.armed = (status_.arming_state == VehicleStatus::ARMING_STATE_ARMED);
        in.mission_done = mission_done_;
        in.mission_failed = mission_failed_;
        in.pos_z = odom_.position[2];
        in.ground_z = ground_z_;
        in.target_altitude = target_altitude_;
        in.now = now_sec;
        in.odom_stale_sec = stale_sec;
        in.odom_lost_land_timeout = odom_lost_land_timeout_;
        return in;
    };

    px4_try::FlightOutput fo;
    const bool odom_paused = !odom_fresh();

    // ---------- 里程计看门狗 ----------
    // 里程计是这个节点的唯一位置来源。它一旦断流,odom_ 就永远停在最后一帧,
    // 之后每一拍算出来的高度、水平误差、伺服目标,全是在用过期数据外推,
    // 而状态机和日志却会显示"一切正常"——这是最危险的一类故障,因为它不报错。
    //
    // 处理原则是"冻结而不是继续跑":
    //   1. tick 直接 return,两个状态机都不推进,避免拿旧位置做决策;
    //   2. 不发 setpoint——用过期位置算出来的目标点绝对不能发给飞控;
    //   3. 但心跳必须继续发。PX4 的 offboard 丢失 failsafe 只监测
    //      OffboardControlMode 的频率(约 2Hz 以上),它不检查 setpoint 有没有更新。
    //      所以停掉 setpoint 时,PX4 会保持最后一条 setpoint 原地悬停;
    //      反倒是停掉心跳,才会在 COM_OF_LOSS_T(默认 1s)之后触发 failsafe。
    //      短时间断流下,悬停比触发 failsafe 安全得多。
    //   4. 但"悬停"只是短期策略:如果一直等不到恢复(超过 odom_lost_land_timeout_),
    //      就放弃等待、强制降落,见下面 if 里的处理。
    if(odom_paused)
    {
        const double lost_sec = (now() - last_odom_time_).seconds();

        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "里程计断流 %.1f s,任务决策已冻结,仅保持 offboard 心跳", lost_sec);
        odom_lost_ = true;                 // 记下"这次断过流",恢复时要补一步 rebase
        publish_offboard_mode();

        // 把断流事实交给飞行状态机:它统一决定是冻结等待还是强降(LAND)。
        // 节点只做执行器:打印日志、按 1Hz 重发 LAND、继续心跳;不发 setpoint。
        fo = fsm_.tick(make_flight_input(lost_sec));
        if (fo.force_land_event)
        {
            last_cmd_sec_ = 0.0;   // 清掉节流,让第一发降落指令这一拍就发出去
        }
        // 断流期间 PX4 可能刚好处在模式切换,第一发指令会被丢掉,所以按 1Hz 重发。
        if (fsm_.state() == px4_try::FlightState::LAND &&
            status_.arming_state == VehicleStatus::ARMING_STATE_ARMED &&
            now_sec - last_cmd_sec_ > 1.0)
        {
            last_cmd_sec_ = now_sec;
            send_land();
        }
        // 仍在空中/任务中时冻结返回;若已进入 LAND/DONE,继续走公共的日志、
        // 周期指令和上锁/shutdown 处理(否则断流不恢复会永远卡在 LAND)。
        if (fsm_.state() != px4_try::FlightState::LAND &&
            fsm_.state() != px4_try::FlightState::DONE)
        {
            return;
        }
    }
    else
    {
    // 断流恢复后的第一拍。两个状态机的超时都是 (now - enter_time_) 算出来的,
    // 断流那几秒如果默认留在 enter_time_ 里,恢复后会一次性"跳表":
    // 搜索窗口(5s)立刻判超时去升高、对准窗口(20s)凭空少掉一大截。
    // 可断流期间飞机本来就不受控,这段时间不该算进任务预算,
    // 所以统一把起点挪到恢复时刻,让每个窗口从此刻重新计时。
    if(odom_lost_)
    {
        odom_lost_ = false;
        fsm_.rebase(now_sec);
        msm_.rebase(now_sec);
        RCLCPP_WARN(get_logger(), "里程计恢复,任务继续;断流时长不计入各状态超时");
    }

    // 所有状态都消费视觉队列,防止未进入 MISSION 时积压;TF 未就绪时留到下一拍。
    drain_pose_queue(now_sec);

    const double alt = ground_z_ - odom_.position[2];      //当前高度
    publish_offboard_mode();                               // 持续发送心跳

    // 视觉状态机只在 MISSION 期间推进
    if (fsm_.state() == px4_try::FlightState::MISSION)
    {
        marker_get();                                               // 更新标记偏移与新鲜度
        const double dist = std::hypot(marker_dx_, marker_dy_);     // 计算水平误差
        // 记录近距离看到板的时刻: 用于 LAND 阶段 PX4 land_detected 迟迟不触发时的主动上锁兜底.
        if (marker_detected_ && last_marker_dist_ < mission_cfg_.close_land_dist)
        {
            land_close_time_ = now_sec;
        }

        if(std::fabs(odom_.position[2] - (ground_z_ - target_altitude_)) < 0.15) alt_reached_ = true; //用以判断高度是否达到
        else alt_reached_ = false;
        if(marker_detected_) 
        {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500, "跟踪误差:%.1f cm", dist * 100.0);
        }
        const bool contact = has_land_detected_ &&
            (land_detected_.ground_contact || land_detected_.maybe_landed || land_detected_.landed);
        const auto mo = msm_.tick(marker_detected_, dist, alt, now_sec, detection_seq_, alt_reached_, contact, last_marker_dist_, mission_cfg_);
        if(!mo.servo) //非伺服拍(搜索/重捕/丢失等待)清零前馈,避免沿用旧速度/加速度
        {
            t_vx_ = 0.0;
            t_vy_ = 0.0;
            t_ax_ = 0.0;
            t_ay_ = 0.0;
        }
        if (mo.log)
        {
            if (mo.error) RCLCPP_ERROR(get_logger(), "%s", mo.log);
            else RCLCPP_INFO(get_logger(), "   [MISSION] %s", mo.log);
        }
        if(mo.climb_to_safe)
        {
            if(target_altitude_ < mission_cfg_.retry_alt)
            {
                target_altitude_ = mission_cfg_.retry_alt;
                RCLCPP_INFO(get_logger(), "重捕: 目标高度提升到安全高度 %.2f m", target_altitude_);
            }
        }
        if(mo.raise)
        {
            target_altitude_ += mission_cfg_.retry_height;  //每次升高
            ++last_try_cout_;
            RCLCPP_INFO(get_logger(), "   [MISSION] 已尝试 %d 次", last_try_cout_);
        }
        else if (mo.servo)
        {
            if (mo.reset_filter)
            {
                servo_.reset();
                pose_queue_.clear();
                servo_started_ = false;
                has_target_yaw_ = false;
                target_yawspeed_ = 0.0;
                has_board_yaw_prev_ = false;
                board_yaw_rate_ = 0.0;
                last_board_yaw_time_ = -1.0;
                RCLCPP_INFO(get_logger(), "重捕成功: 重置滤波器并平滑接入");
            }
            // 视觉帧已经按图像时间戳逐帧更新 KF；这里把最近状态从图像时刻外推到当前 tick。
            // 节点时钟与图像时间戳同源(仿真用 /clock，真机用系统时钟)。
            const double age = has_processed_pose_ ? std::max(0.0, now_sec - marker_stamp) : 0.0;
            const auto t = servo_.predict(pose2d(), age, ground_z_, target_altitude_);
            if (!servo_started_)
            {
                servo_started_ = true;
                servo_start_time_ = now_sec;
                servo_start_x_ = odom_.position[0];
                servo_start_y_ = odom_.position[1];
                // 启动时先明确保持当前机头朝向,避免 yaw=NAN 期间发生不必要偏转
                target_yaw_ = pose2d().yaw;
                has_target_yaw_ = true;
            }
            const double el = now_sec - servo_start_time_;
            // 启动 1s 平滑: 位置从当前机体位置平滑过渡到视觉目标,同时前馈速度/加速度
            // 从 0 逐渐放开. 用 smoothstep 保证起点斜率为 0,且 1s 后完全等于原输出.
            double s = 1.0;
            if (el < 1.0)
            {
                const double u = std::max(0.0, std::min(1.0, el / 1.0));
                s = u * u * (3.0 - 2.0 * u);
            }
            tx_ = servo_start_x_ + (t.tx - servo_start_x_) * s;
            ty_ = servo_start_y_ + (t.ty - servo_start_y_) * s;
            tz_ = t.tz;
            t_vx_ = t.t_vx * s; t_vy_ = t.t_vy * s;
            t_ax_ = t.t_ax * s; t_ay_ = t.t_ay * s;
            // 偏航目标: 优先直接取板 +x 姿态(板固定在小车上, +x 就是车头方向).
            // 板姿态来自多 marker 联合 PnP, 高空/启动阶段比 atan2(KF 速度)稳定得多.
            // 板姿态短时不可信时保持上一目标; 长时间不可信才退回速度方向.
            const double t_speed = std::hypot(t_vx_, t_vy_);
            const bool board_ok = marker_detected_ && board_yaw_valid_;
            if (board_ok)
            {
                last_board_yaw_time_ = now_sec;
                if (!has_target_yaw_)
                {
                    // 第一帧从当前机头朝向开始平滑过渡,避免直接跳到目标造成阶跃
                    target_yaw_ = pose2d().yaw;
                    has_target_yaw_ = true;
                }
                // 对板偏航角做轻量低通, 并限制最大转动速率, 启动时不会猛甩
                const double alpha = 1.0 - std::exp(-dt / 0.12);
                double dyaw = alpha * wrapPi(board_yaw_ned_ - target_yaw_);
                const double max_dyaw = 1.0 * dt;
                dyaw = std::max(-max_dyaw, std::min(max_dyaw, dyaw));
                target_yaw_ = wrapPi(target_yaw_ + dyaw);

                // yawspeed 前馈直接取板偏航角速度(已低通), 不再依赖 KF 的 v×a
                const double beta = 1.0 - std::exp(-dt / 0.20);
                target_yawspeed_ += beta * (board_yaw_rate_ - target_yawspeed_);

                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                    "偏航跟随(板姿态): cmd=%.1f° actual=%.1f° err=%.1f° yawrate=%.3f",
                    target_yaw_ * 180.0 / M_PI, pose2d().yaw * 180.0 / M_PI,
                    wrapPi(target_yaw_ - pose2d().yaw) * 180.0 / M_PI, target_yawspeed_);
            }
            else if (marker_detected_ && has_target_yaw_ && last_board_yaw_time_ > 0.0 &&
                     (now_sec - last_board_yaw_time_) < 0.5)
            {
                // 板姿态短时不可信(法向倾斜/单帧野值): 保持当前目标, 只把前馈衰减
                const double beta = 1.0 - std::exp(-dt / 0.25);
                target_yawspeed_ += beta * (0.0 - target_yawspeed_);
            }
            else if (el > 1.0 && marker_detected_ && t_speed > 0.05)
            {
                // 兜底: 板姿态持续不可用时, 才退回 KF 速度方向
                const double yaw_raw = std::atan2(t_vy_, t_vx_);
                if (!has_target_yaw_)
                {
                    target_yaw_ = pose2d().yaw;
                    has_target_yaw_ = true;
                }
                const double alpha = 1.0 - std::exp(-dt / 0.3);
                target_yaw_ = wrapPi(target_yaw_ + alpha * wrapPi(yaw_raw - target_yaw_));
                const double v2 = t_vx_ * t_vx_ + t_vy_ * t_vy_;
                double omega_raw = (t_vx_ * t_ay_ - t_vy_ * t_ax_) / v2;
                omega_raw = std::max(-1.0, std::min(1.0, omega_raw));
                const double beta = 1.0 - std::exp(-dt / 0.25);
                target_yawspeed_ += beta * (omega_raw - target_yawspeed_);
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                    "偏航跟随(速度兜底): cmd=%.1f° actual=%.1f° err=%.1f° speed=%.2f yawrate=%.3f",
                    target_yaw_ * 180.0 / M_PI, pose2d().yaw * 180.0 / M_PI,
                    wrapPi(target_yaw_ - pose2d().yaw) * 180.0 / M_PI, t_speed, target_yawspeed_);
            }
            else if (has_target_yaw_)
            {
                // 目标丢失或速度太小: 不再继续给偏航角速度前馈, 缓慢衰减到 0.
                const double beta = 1.0 - std::exp(-dt / 0.25);
                target_yawspeed_ += beta * (0.0 - target_yawspeed_);
            }
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
                "  [SERVO] sp=(%.2f,%.2f) odom=(%.2f,%.2f) lead=%.3f",
                t.tx, t.ty, odom_.position[0], odom_.position[1],
                std::hypot(t.tx - odom_.position[0], t.ty - odom_.position[1]));
        }
        if(mo.descend)
        {
            // 按真实周期积分,而不是假设定时器一定 100ms。
            // 高空下降钳在 land_alt;末段下降用更慢速度并钳在 touchdown_alt。
            const bool final_phase =
                (msm_.state() == px4_try::MissionStateMachine::State::FINAL_DESCENT);
            const double rate = final_phase ? mission_cfg_.final_descend_rate
                                            : mission_cfg_.descend_rate;
            const double floor_alt = final_phase ? mission_cfg_.touchdown_alt
                                                 : mission_cfg_.land_alt;
            target_altitude_ = std::max(target_altitude_ - rate * dt, floor_alt);
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                "%s: 当前高度 %.2f m, 目标高度 %.2f m, 跟踪误差 %.1f cm",
                final_phase ? "末段下降" : "下降中",
                alt, target_altitude_, dist * 100.0);
        }
        mission_done_ = (mo.result == px4_try::MissionResult::DONE);
        mission_failed_ = (mo.result == px4_try::MissionResult::FAILED);
        if (mission_done_ && !handoff_captured_ && has_marker_)
        {
            handoff_captured_ = true;
            handoff_error_m_ = std::hypot(odom_.position[0] - marker_wx_,
                                         odom_.position[1] - marker_wy_);
        }
        tz_ = ground_z_ - target_altitude_;   // 任务期间恒定高度
    }

    // 飞行状态机:把 px4 消息翻译成纯值喂进去(正常路径 stale_sec=0)
    fo = fsm_.tick(make_flight_input(0.0));
    }
    if (fo.log)
    {
        if (fo.error) RCLCPP_ERROR(get_logger(), "%s", fo.log);
        else RCLCPP_INFO(get_logger(), "==>%s", fo.log);
    }
    if (fo.start_mission)
    {
        msm_.start_search(now_sec);
        RCLCPP_INFO(get_logger(), "   [MISSION] %s", fo.mission_log);
    }
    if (fo.end_mission)
    {
        // 进入 LAND 后任务状态机不再 tick(由 fsm.state()==MISSION 门控),
        // 任务状态机只在 fsm 处于 MISSION 时 tick,进入 LAND 后自然停止。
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
            // PX4 着陆检测确认 landed 后再补一手上锁兜底;
            // 正常情况下 PX4 在 LAND 模式会自动上锁,这里的重复指令无害。
            if (has_land_detected_ && land_detected_.landed &&
                status_.arming_state == VehicleStatus::ARMING_STATE_ARMED &&
                now_sec - last_disarm_sec_ > 1.0)
            {
                last_disarm_sec_ = now_sec;
                send_arm(false);
                RCLCPP_INFO(get_logger(), "着陆检测 landed,发送上锁指令");
            }
            // PX4 land_detector 依赖 odom 速度; 在移动/接触板时仿真里 odom 可能发散,
            // 即使物理已压在板上 landed 也不触发. 若 LAND 前/中近距离看到过板,
            // 且转 LAND 已超过 3.5s 仍 armed, 主动 disarm 兜底(避免无限等待).
            if (status_.arming_state == VehicleStatus::ARMING_STATE_ARMED &&
                land_close_time_ > 0.0 &&
                now_sec - fsm_.enter_time() > 3.5 &&
                now_sec - land_close_time_ > 2.0 &&
                now_sec - last_disarm_sec_ > 1.0)
            {
                send_arm(false);
                last_disarm_sec_ = now_sec;
                RCLCPP_WARN(get_logger(), "近距视觉确认后 3.5s 未收到 landed,主动上锁兜底");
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

    if (fo.publish_setpoint)
        publish_setpoint();
}

px4_try::Pose2D MiniCircleNode::pose2d() const                 //四元数换算成偏航角
{
    const auto &q = odom_.q;   // [w, x, y, z]
    const double yaw = std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]),
                                  1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
    return {odom_.position[0], odom_.position[1], odom_.position[2], yaw};
}

bool MiniCircleNode::odom_fresh() const                 //里程计是否还在更新
{
    // 两级判断,缺一不可:
    //   has_odom_      —— 起过流没有。首帧到来之前 ground_set_ 还是 false,
    //                     tx_/ty_/tz_ 全是 0,这时候绝不能发轨迹点(会把飞机往原点拽);
    //   last_odom_time_ —— 最近还活着没有。回调里每帧刷新,断流后差值会一直涨。
    // 比较用的是节点自己的时钟,和 tick 里的 now() 同一时基;
    // PX4 消息 timestamp 为 epoch 微秒,这里不混用消息时钟计算断流时长。
    return has_odom_ && (now() - last_odom_time_).seconds() <= odom_stale_timeout_;
}

void MiniCircleNode::marker_get()                        // 只做新鲜度判定;TF 与滤波更新在 tick 的队列消费里
{
    const double now_sec = now().seconds();
    marker_detected_ = has_processed_pose_ && (now_sec - marker_stamp <= marker_stale_timeout_);
    if (!marker_detected_)
    {
        board_yaw_valid_ = false;
    }
}

void MiniCircleNode::handle_marker_pose(const geometry_msgs::msg::PoseStamped & msg)
{
    // 图像回调(~15Hz):只入队,不做 TF/滤波,避免阻塞单线程 executor。
    if (msg.header.frame_id.empty())
        return;

    const double st = rclcpp::Time(msg.header.stamp).seconds();
    if (!std::isfinite(st) || st <= 0.0)
        return;

    // 时间戳大幅回跳(例如仿真重置):丢弃旧队列并重置依赖时间戳的状态。
    if (last_enqueued_stamp_ >= 0.0 && st + 1.0 < last_enqueued_stamp_)
    {
        pose_queue_.clear();
        last_consumed_stamp_ = -1.0;
        has_processed_pose_ = false;
        has_board_yaw_prev_ = false;
        board_yaw_rate_ = 0.0;
        board_yaw_valid_ = false;
        servo_.reset();
        last_enqueued_stamp_ = st;
    }
    else
    {
        if (last_enqueued_stamp_ >= 0.0 && st <= last_enqueued_stamp_ + 1e-9)
            return;   // 重复/乱序旧帧
        last_enqueued_stamp_ = st;
    }

    while (pose_queue_.size() >= 15)
        pose_queue_.pop_front();
    pose_queue_.push_back(msg);
}

void MiniCircleNode::drain_pose_queue(double now_sec)
{
    constexpr double kMaxBacklogAge = 0.25;
    while (!pose_queue_.empty())
    {
        const auto & msg = pose_queue_.front();
        const double st = rclcpp::Time(msg.header.stamp).seconds();

        // 过期或已处理过的帧直接丢弃,避免队列追不上实时数据。
        if (st <= last_consumed_stamp_ + 1e-9 || now_sec - st > kMaxBacklogAge)
        {
            pose_queue_.pop_front();
            continue;
        }

        const std::string frame = msg.header.frame_id;
        if (frame.empty())
        {
            pose_queue_.pop_front();
            continue;
        }

        // 先非阻塞检查 TF 是否就绪;未就绪留在队列里,下一拍再试,绝不等待。
        const rclcpp::Time stamp(msg.header.stamp);
        if (!tf_buffer_->canTransform("base_link", frame, stamp, tf2::durationFromSec(0.0)) ||
            !tf_buffer_->canTransform("local_origin", frame, stamp, tf2::durationFromSec(0.0)))
        {
            break;
        }

        geometry_msgs::msg::PoseStamped marker_in_base;
        geometry_msgs::msg::PoseStamped marker_in_world;
        try
        {
            tf_buffer_->transform(msg, marker_in_base, "base_link", tf2::durationFromSec(0.0));
            tf_buffer_->transform(msg, marker_in_world, "local_origin", tf2::durationFromSec(0.0));
        }
        catch (const tf2::TransformException & ex)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "TF 转换失败(丢弃该帧):%s", ex.what());
            pose_queue_.pop_front();
            continue;
        }

        // base_link 是 FLU(y 朝左),VisionServo 里按 FRD(y 朝右)旋到 NED,所以 y 要取反
        marker_dx_ = marker_in_base.pose.position.x;
        marker_dy_ = -marker_in_base.pose.position.y;

        // 必须查 local_origin 而不是 world。
        // world = Gazebo 世界原点，local_origin = PX4 起飞点原点(与 odom.position 同系)。
        // local_origin 是 ENU(x东 y北 z天)，VisionServo 与 odom 都在 NED(x北 y东 z地)。
        marker_wx_ = marker_in_world.pose.position.y;   // NED x = ENU y
        marker_wy_ = marker_in_world.pose.position.x;   // NED y = ENU x

        const auto & pp = msg.pose.position;
        last_marker_dist_ = std::sqrt(pp.x * pp.x + pp.y * pp.y + pp.z * pp.z);
        aruco_pose_ = msg;
        board_yaw_valid_ = false;

        // 板子固定在小车上，板 +x 方向就是小车车头方向；直接用板姿态求偏航，比速度方向稳。
        const auto & q = marker_in_world.pose.orientation;
        const double qn = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        if (std::isfinite(qn) && qn > 1e-9)
        {
            const double qx = q.x / qn, qy = q.y / qn, qz = q.z / qn, qw = q.w / qn;
            const double xx = qx * qx, yy = qy * qy, zz = qz * qz;
            const double xy = qx * qy, zw = qz * qw;
            // 旋转矩阵第一列 = 板 +x 轴在 local_origin(ENU) 下的方向
            const double x_axis_x = 1.0 - 2.0 * (yy + zz);
            const double x_axis_y = 2.0 * (xy + zw);
            // 旋转矩阵第三列 z 分量 = 板法向在 ENU 下的 z 分量；倾斜/平面歧义时剔除
            const double normal_z = 1.0 - 2.0 * (xx + yy);
            if (std::isfinite(x_axis_x) && std::isfinite(x_axis_y) &&
                std::isfinite(normal_z) && normal_z > 0.85)
            {
                const double yaw_enu = std::atan2(x_axis_y, x_axis_x);
                const double yaw_ned = wrapPi(M_PI_2 - yaw_enu);
                board_yaw_ned_ = yaw_ned;
                board_yaw_valid_ = true;

                if (has_board_yaw_prev_ && st > board_yaw_prev_stamp_ + 1e-6)
                {
                    const double dt_b = st - board_yaw_prev_stamp_;
                    if (dt_b > 0.02 && dt_b < 0.5)
                    {
                        double omega_raw = wrapPi(yaw_ned - board_yaw_prev_) / dt_b;
                        omega_raw = std::max(-1.5, std::min(1.5, omega_raw));
                        const double beta = 1.0 - std::exp(-dt_b / 0.25);
                        board_yaw_rate_ += beta * (omega_raw - board_yaw_rate_);
                    }
                    else if (dt_b >= 0.5)
                    {
                        board_yaw_rate_ = 0.0;
                    }
                }
                if (!has_board_yaw_prev_ || st != board_yaw_prev_stamp_)
                {
                    board_yaw_prev_ = yaw_ned;
                    board_yaw_prev_stamp_ = st;
                    has_board_yaw_prev_ = true;
                }
            }
        }

        marker_stamp = st;
        has_marker_ = true;
        has_processed_pose_ = true;
        last_consumed_stamp_ = st;
        ++detection_seq_;

        // 每帧都喂给 KF(用图像时间戳),tick 只负责外推和发布。
        servo_.update_measurement({marker_wx_, marker_wy_}, st);
        pose_queue_.pop_front();
    }
}

void MiniCircleNode::report_landing_error()
{
    // 注意:不能等到 DONE 后再用当前机体位置和最后视觉位置相减。
    // 小车是移动的,无人机触板后会被小车带着走;等自动上锁完成时,
    // 那个差值主要是小车走过的距离,不是落点精度。
    // 所以这里报告"转 PX4 LAND 那一刻"的跟踪误差。
    if (handoff_error_m_ < 0.0)
    {
        RCLCPP_WARN(get_logger(), "落点校验:转 LAND 时没有有效标记位置,无法计算");
        return;
    }
    RCLCPP_INFO(get_logger(), "落点校验: 转 PX4 LAND 时水平误差 %.1f cm, 最后目标(%.3f, %.3f)",
                handoff_error_m_ * 100.0, tx_, ty_);
}

void MiniCircleNode::publish_setpoint()                    //发布轨迹点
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
    // x/y 给前馈速度,z 留 NAN 表示仍由 position[2] 控制。
    // PX4 的 PositionControl 逐分量处理 NaN(addIfNotNanVector3f),
    // 所以「位置 + 前馈速度」可以同时生效:vel_sp = v_ff + Kp*(pos_sp - pos)。
    sp.velocity = {static_cast<float>(t_vx_), static_cast<float>(t_vy_), NAN};
    // x/y 前馈加速度(默认 CA-KF 估计 + 相位超前); z 留 NAN,高度仍由 position[2] 控制
    sp.acceleration = {static_cast<float>(t_ax_), static_cast<float>(t_ay_), NAN};
    sp.jerk = {NAN, NAN, NAN};
    sp.yaw = has_target_yaw_ ? static_cast<float>(target_yaw_) : NAN;
    sp.yawspeed = has_target_yaw_ ? static_cast<float>(target_yawspeed_) : NAN;
    setpoint_pub_->publish(sp);
}

void MiniCircleNode::publish_offboard_mode()  //发送心跳,告诉 PX4 我们要用 offboard 模式
{
    OffboardControlMode mode;
    mode.timestamp = now().nanoseconds() / 1000;
    mode.position = true;
    offboard_pub_->publish(mode);
}

void MiniCircleNode::publish_command(VehicleCommand &cmd)   //发送指令,如切 offboard,解锁,降落等
{
    cmd.timestamp = now().nanoseconds() / 1000;
    cmd.target_system = 1;
    cmd.target_component = 1;
    cmd.source_system = 1;
    cmd.source_component = 1;
    cmd.from_external = true;
    command_pub_->publish(cmd);
}

void MiniCircleNode::send_mode_offboard()      //请求切换心跳模式
{
    VehicleCommand cmd{};
    cmd.command = VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
    cmd.param1 = 1;
    cmd.param2 = 6;
    publish_command(cmd);
}

void MiniCircleNode::send_land()              //发送降落指令
{
    VehicleCommand cmd{};
    cmd.command = VehicleCommand::VEHICLE_CMD_NAV_LAND;
    publish_command(cmd);
}

void MiniCircleNode::send_arm(bool arm)       //发送解锁/上锁指令
{
    VehicleCommand cmd{};
    cmd.command = VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
    cmd.param1 = arm ? 1.0f : 0.0f;   // 0 上锁,1 解锁
    publish_command(cmd);
}
