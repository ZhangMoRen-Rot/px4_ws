#include "px4_try/mini_circle_node.hpp"

#include <algorithm>   //算法操作
#include <chrono>   
#include <cmath>    
#include <sstream>     //字符串流
#include <stdexcept>   //异常处理

#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

using namespace std::chrono_literals;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleStatus;
using px4_msgs::msg::VehicleOdometry;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::OffboardControlMode;
using geometry_msgs::msg::PoseStamped;

namespace
{
double wrapPi(double a)                             //把角度限制在[-pi, pi]范围内
{
    while (a > M_PI)  a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

bool is_mission_state(px4_try::State s)             //判断飞行状态
{
    return s == px4_try::State::SEARCH || s == px4_try::State::SEARCH_CLIMB ||
           s == px4_try::State::TRACK || s == px4_try::State::DESCEND ||
           s == px4_try::State::HOLD || s == px4_try::State::FINAL_DESCENT;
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
            if(msg->pose_frame != VehicleOdometry::POSE_FRAME_NED)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                     "里程计 pose_frame=%u 非NED,忽略该帧", msg->pose_frame);
                return;
            }
            bool finite = true;
            for(int i = 0; i < 3; ++i)
                finite = finite && std::isfinite(msg->position[i]);
            for(int i = 0; i < 4; ++i)
                finite = finite && std::isfinite(msg->q[i]);
            if(!finite)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                     "里程计包含非有限值,忽略该帧");
                return;
            }
            odom_ = *msg;
            if(!has_odom_)
            {
                ground_z_ = msg->position[2];
                RCLCPP_INFO(get_logger(), "起飞点: x=%.2f y=%.2f z=%.2f",
                            msg->position[0], msg->position[1], ground_z_);
                has_odom_ = true;
            }
            // 看门狗心跳：每收到一帧就刷新，tick 用 now() 与它的差值判断断流。
            last_odom_time_ = now();
        });
    status_sub_ = create_subscription<VehicleStatus>(
        "/fmu/out/vehicle_status", qos, [this](const VehicleStatus::SharedPtr msg) {
            status_ = *msg;
            has_status_ = true;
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

    // ---------- 任务/控制参数：全部映射进 ControllerConfig ----------
    px4_try::ControllerConfig cfg;
    declare_parameter("takeoff_height", cfg.takeoff_height);
    cfg.takeoff_height = this->get_parameter("takeoff_height").as_double();
    declare_parameter("search_timeout", cfg.search_timeout);
    cfg.search_timeout = this->get_parameter("search_timeout").as_double();
    declare_parameter("search_climb_timeout", cfg.search_climb_timeout);
    cfg.search_climb_timeout = this->get_parameter("search_climb_timeout").as_double();
    declare_parameter("retry_height", cfg.retry_height);
    cfg.retry_height = this->get_parameter("retry_height").as_double();
    declare_parameter("max_retries", cfg.max_retries);
    cfg.max_retries = static_cast<int>(this->get_parameter("max_retries").as_int());
    declare_parameter("research_timeout", cfg.research_timeout);
    cfg.research_timeout = this->get_parameter("research_timeout").as_double();
    declare_parameter("capture_confirm_frames", cfg.capture_confirm_frames);
    cfg.capture_confirm_frames = static_cast<int>(this->get_parameter("capture_confirm_frames").as_int());
    declare_parameter("arrive_dist", cfg.arrive_dist);
    cfg.arrive_dist = this->get_parameter("arrive_dist").as_double();
    declare_parameter("align_hold_time", cfg.align_hold_time);
    cfg.align_hold_time = this->get_parameter("align_hold_time").as_double();
    declare_parameter("align_timeout", cfg.align_timeout);
    cfg.align_timeout = this->get_parameter("align_timeout").as_double();
    declare_parameter("descend_rate", cfg.descend_rate);
    cfg.descend_rate = this->get_parameter("descend_rate").as_double();
    declare_parameter("land_alt", cfg.land_alt);
    cfg.land_alt = this->get_parameter("land_alt").as_double();
    declare_parameter("descent_timeout", cfg.descent_timeout);
    cfg.descent_timeout = this->get_parameter("descent_timeout").as_double();
    declare_parameter("hold_duration", cfg.hold_duration);
    cfg.hold_duration = this->get_parameter("hold_duration").as_double();
    declare_parameter("hold_timeout", cfg.hold_timeout);
    cfg.hold_timeout = this->get_parameter("hold_timeout").as_double();
    declare_parameter("final_descent", cfg.final_descent);
    cfg.final_descent = this->get_parameter("final_descent").as_bool();
    declare_parameter("final_descend_rate", cfg.final_descend_rate);
    cfg.final_descend_rate = this->get_parameter("final_descend_rate").as_double();
    declare_parameter("touchdown_alt", cfg.touchdown_alt);
    cfg.touchdown_alt = this->get_parameter("touchdown_alt").as_double();
    declare_parameter("final_lost_timeout", cfg.final_lost_timeout);
    cfg.final_lost_timeout = this->get_parameter("final_lost_timeout").as_double();
    declare_parameter("final_descent_timeout", cfg.final_descent_timeout);
    cfg.final_descent_timeout = this->get_parameter("final_descent_timeout").as_double();
    declare_parameter("lost_hold_time", cfg.lost_hold_time);
    cfg.lost_hold_time = this->get_parameter("lost_hold_time").as_double();
    declare_parameter("lost_retry_timeout", cfg.lost_retry_timeout);
    cfg.lost_retry_timeout = this->get_parameter("lost_retry_timeout").as_double();
    declare_parameter("reacquire_total_timeout", cfg.reacquire_total_timeout);
    cfg.reacquire_total_timeout = this->get_parameter("reacquire_total_timeout").as_double();
    declare_parameter("reacquire_climb_timeout", cfg.reacquire_climb_timeout);
    cfg.reacquire_climb_timeout = this->get_parameter("reacquire_climb_timeout").as_double();
    declare_parameter("close_land_dist", cfg.close_land_dist);
    cfg.close_land_dist = this->get_parameter("close_land_dist").as_double();
    declare_parameter("reacquire_confirm_frames", cfg.reacquire_confirm_frames);
    cfg.reacquire_confirm_frames = static_cast<int>(this->get_parameter("reacquire_confirm_frames").as_int());
    declare_parameter("retry_alt", cfg.retry_alt);
    cfg.retry_alt = this->get_parameter("retry_alt").as_double();
    declare_parameter("marker_stale_timeout", cfg.marker_stale_timeout);
    cfg.marker_stale_timeout = this->get_parameter("marker_stale_timeout").as_double();
    // 里程计连续这么多秒没有新消息就判定断流。默认 0.5s 的取法:
    // PX4 里程计一般是 30~50Hz,0.5s 等于连丢十几帧,已经不可能只是通信抖动;
    // 同时又远小于 PX4 自己的 offboard 丢失超时(COM_OF_LOSS_T,默认 1s),
    // 所以先由这个看门狗接管,不会反过来去误触发 PX4 的 failsafe。
    declare_parameter("odom_stale_timeout", cfg.odom_stale_timeout);
    cfg.odom_stale_timeout = this->get_parameter("odom_stale_timeout").as_double();
    odom_stale_timeout_ = cfg.odom_stale_timeout;
    // 断流后先悬停等恢复,超过这个时长还等不到就强制降落。
    // 3s 的取法:比 odom_stale_timeout_(0.5s)大得多,不会把一次网络抖动当成永久故障;
    // 又远小于一块电池的续航,不至于因为一段长断流把电耗在悬停上。
    declare_parameter("odom_lost_land_timeout", cfg.odom_lost_land_timeout);
    cfg.odom_lost_land_timeout = this->get_parameter("odom_lost_land_timeout").as_double();

    // ---------- 视觉伺服参数：启动时读取一次并设为只读 ----------
    // 纯逻辑类 VisionServo 不依赖 ROS，这里把 ROS 参数组装成 VisionServoParams 传入。
    px4_try::VisionServoParams vp;
    {
        rcl_interfaces::msg::ParameterDescriptor desc;
        desc.read_only = true;
        const px4_try::VisionServoParams defaults;
        vp = defaults;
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
        vp.kf_q_jerk = get_double("vision.kf_q_jerk", defaults.kf_q_jerk, 0.0, no_upper);
        vp.kf_r_std = get_double("vision.kf_r_std", defaults.kf_r_std, 1e-6, no_upper);
        vp.kf_gate = get_double("vision.kf_gate", defaults.kf_gate, 1e-6, no_upper);
        vp.kf_recover = get_int("vision.kf_recover", defaults.kf_recover, 1);
        vp.kf_init_vel_p = get_double("vision.kf_init_vel_p", defaults.kf_init_vel_p, 0.0, no_upper);
        vp.kf_init_acc_p = get_double("vision.kf_init_acc_p", defaults.kf_init_acc_p, 0.0, no_upper);
        vp.acc_phase_lead = get_double("vision.acc_phase_lead", defaults.acc_phase_lead, 0.0, no_upper);
        vp.max_vel = get_double("vision.max_vel", defaults.max_vel, 1e-6, no_upper);
        vp.max_acc = get_double("vision.max_acc", defaults.max_acc, 0.0, no_upper);

        RCLCPP_INFO(get_logger(),
            "VisionServo参数: predict_time=%.3f use_kalman=%s use_kf_position=%s "
            "kf_q_jerk=%.4g kf_r_std=%.4g "
            "kf_gate=%.4g kf_recover=%d kf_init_vel_p=%.4g kf_init_acc_p=%.4g "
            "acc_phase_lead=%.3f max_vel=%.3f max_acc=%.3f",
            vp.predict_time, vp.use_kalman ? "true" : "false",
            vp.use_kf_position ? "true" : "false",
            vp.kf_q_jerk, vp.kf_r_std,
            vp.kf_gate, vp.kf_recover, vp.kf_init_vel_p, vp.kf_init_acc_p,
            vp.acc_phase_lead, vp.max_vel, vp.max_acc);
    }

    ctrl_ = px4_try::MissionController(cfg, vp);
}

void MiniCircleNode::tick()
{
    if(!has_odom_ || !has_status_)
        return;
    const double now_sec = now().seconds();

    // 首帧 odom 可能早于 /clock 就绪，此时 last_odom_time_ 为 0；时钟就绪后先对齐基准，
    // 避免把 now()-0 误算成“里程计断流几十秒”。
    if(last_odom_time_.nanoseconds() == 0 || now() < last_odom_time_)
        last_odom_time_ = now();

    // 采集纯事实：断流时长、PX4 状态、里程计、高度、当前帧视觉观测。
    px4_try::ControllerInput in;
    in.now_sec = now_sec;
    in.odom_stale_sec = odom_fresh() ? 0.0
                                     : std::max(0.0, (now() - last_odom_time_).seconds());
    in.offboard = (status_.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD);
    in.armed = (status_.arming_state == VehicleStatus::ARMING_STATE_ARMED);
    // 正常落地由 PX4 内部 land detector 在 COM_DISARM_LAND 后自动上锁，
    // 本节点靠上方 in.armed 变为 false 感知已上锁并进入 DONE。
    in.auto_land_mode = (status_.nav_state == VehicleStatus::NAVIGATION_STATE_AUTO_LAND);
    in.odom_x = odom_.position[0];
    in.odom_y = odom_.position[1];
    in.odom_z = odom_.position[2];
    in.yaw = yaw_from_odom();
    in.ground_z = ground_z_;
    in.alt = ground_z_ - odom_.position[2];

    // 断流时不消费视觉队列（保持旧语义：断流期间冻结，恢复后丢弃过期帧）。
    // 恢复边沿先清空断流前残留的队列，避免用跨 TF 空洞的旧帧污染刚恢复的 KF。
    const bool odom_stale = (in.odom_stale_sec > 0.0);
    if(odom_was_stale_ && !odom_stale)
    {
        pose_queue_.clear();
        last_consumed_stamp_ = -1.0;
        odom_resume_min_stamp_ = now_sec;
    }
    odom_was_stale_ = odom_stale;
    if(!odom_stale)
        drain_pose_queue(now_sec, in.observations);

    // 唯一决策点：控制器内部完成状态机、恢复、偏航、高度积分、LAND 意图。
    const px4_try::ControllerOutput out = ctrl_.tick(in);

    // 重捕成功并先 reset 后喂入本拍观测后，丢弃队列里尚未完成 TF 的在途旧帧
    // （与旧 reset_filter 清队列语义一致；不影响已进入 in.observations 的本拍帧）。
    if(out.filter_reset)
        pose_queue_.clear();

    // ---------- 执行输出 ----------
    // 1) 心跳恒发：PX4 offboard failsafe 只看 OffboardControlMode 频率。
    if(out.publish_offboard_mode)
        publish_offboard_mode();

    // 2) 日志：正常路径一律 INFO（含 "==>已落地并上锁"）；只有 log_error 走 ERROR。
    if(!out.log_text.empty())
    {
        if(out.log_error)
            RCLCPP_ERROR(get_logger(), "%s", out.log_text.c_str());
        else if(out.event == px4_try::Event::WARN_ODOM_PAUSE)
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s", out.log_text.c_str());
        else if(out.event == px4_try::Event::RECOVER_ODOM_PAUSE)
            RCLCPP_WARN(get_logger(), "%s", out.log_text.c_str());
        else if(out.event == px4_try::Event::WARN_LAND_TIMEOUT)
            RCLCPP_WARN(get_logger(), "%s", out.log_text.c_str());
        else if(out.event == px4_try::Event::WARN_CLOCK_JUMP)
            RCLCPP_WARN(get_logger(), "%s", out.log_text.c_str());
        else if(out.event == px4_try::Event::WARN_DONE_ARMED)
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s", out.log_text.c_str());
        else if(out.event == px4_try::Event::LANDED_AND_DISARMED)
            RCLCPP_INFO(get_logger(), "==>%s", out.log_text.c_str());
        else if(out.event == px4_try::Event::LOG_TRANSITION)
        {
            // 与旧节点文案层级一致：任务状态相关转移带 [MISSION]，准备/LAND 带 ==>。
            if(is_mission_state(out.from_state))
                RCLCPP_INFO(get_logger(), "   [MISSION] %s", out.log_text.c_str());
            else
                RCLCPP_INFO(get_logger(), "==>%s", out.log_text.c_str());
        }
        else
            RCLCPP_INFO(get_logger(), "%s", out.log_text.c_str());  // 周期日志无前缀
    }

    // 3) 落点校验只在首次进入 DONE 时输出一次。
    if(out.report_handoff)
        report_landing_error(out);

    // 4) 指令执行：每类指令独立节流，避免互相压制。
    if(out.request_offboard && now_sec - last_offboard_cmd_sec_ > 0.2)
    {
        last_offboard_cmd_sec_ = now_sec;
        send_mode_offboard();
    }
    if(out.request_arm && now_sec - last_arm_cmd_sec_ > 0.2)
    {
        last_arm_cmd_sec_ = now_sec;
        send_arm(true);
    }
    if(out.request_land && now_sec - last_land_cmd_sec_ > 1.0)
    {
        last_land_cmd_sec_ = now_sec;
        send_land();
        RCLCPP_INFO(get_logger(), "发送降落指令");
    }
    if(out.request_disarm && in.armed && now_sec - last_disarm_sec_ > 1.0)
    {
        last_disarm_sec_ = now_sec;
        send_arm(false);
        RCLCPP_WARN(get_logger(), "近距视觉确认后超时未自动上锁,主动发送上锁兜底");
    }

    // 5) 轨迹点：控制器返回 valid=false（LAND/DONE/AUTO_LAND/断流暂停）时不发，
    //    避免用过期或已交接的控制量抢 PX4 的话题。
    if(out.setpoint.valid)
        publish_setpoint(out.setpoint);

    // 6) 退出：控制器在 DONE 稳定 2s 后触发。
    if(out.shutdown_node)
        rclcpp::shutdown();
}

double MiniCircleNode::yaw_from_odom() const
{
    const auto & q = odom_.q;   // [w, x, y, z]
    return std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]),
                      1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
}

bool MiniCircleNode::odom_fresh() const
{
    // 只比较节点自己的时钟，不混用 PX4 消息里的 epoch 微秒时间戳。
    return has_odom_ && (now() - last_odom_time_).seconds() <= odom_stale_timeout_;
}

void MiniCircleNode::handle_marker_pose(const geometry_msgs::msg::PoseStamped & msg)
{
    // 图像回调(~15Hz):只入队,不做 TF/滤波,避免阻塞单线程 executor。
    if(msg.header.frame_id.empty())
        return;

    // 里程计断流期间不入队：此时 TF 已停止更新，恢复后这些帧会跨 TF 空洞插值出错。
    if(!odom_fresh())
        return;

    const double st = rclcpp::Time(msg.header.stamp).seconds();
    if(!std::isfinite(st) || st <= 0.0)
        return;

    // 时间戳大幅回跳(例如仿真重置):丢弃旧队列并重置控制器视觉流状态。
    if(last_enqueued_stamp_ >= 0.0 && st + 1.0 < last_enqueued_stamp_)
    {
        pose_queue_.clear();
        last_consumed_stamp_ = -1.0;
        ctrl_.reset_vision_stream();
        last_enqueued_stamp_ = st;
    }
    else
    {
        if(last_enqueued_stamp_ >= 0.0 && st <= last_enqueued_stamp_ + 1e-9)
            return;   // 重复/乱序旧帧
        last_enqueued_stamp_ = st;
    }

    while(pose_queue_.size() >= 15)
        pose_queue_.pop_front();
    pose_queue_.push_back(msg);
}

void MiniCircleNode::drain_pose_queue(double now_sec, std::vector<px4_try::VisualSample> & samples)
{
    constexpr double kMaxBacklogAge = 0.25;
    constexpr double kMaxFutureSkew = 0.05;
    while(!pose_queue_.empty())
    {
        const auto & msg = pose_queue_.front();
        const double st = rclcpp::Time(msg.header.stamp).seconds();

        // 过期、已处理过、断流期拍摄的迟到帧、未来时间戳或非有限时间戳的帧直接丢弃,
        // 避免队列追不上实时数据或污染新鲜度。
        if(!std::isfinite(st) || st <= last_consumed_stamp_ + 1e-9 ||
           now_sec - st > kMaxBacklogAge ||
           st > now_sec + kMaxFutureSkew || st < odom_resume_min_stamp_)
        {
            pose_queue_.pop_front();
            continue;
        }

        const std::string frame = msg.header.frame_id;
        if(frame.empty())
        {
            pose_queue_.pop_front();
            continue;
        }

        // 先非阻塞检查 TF 是否就绪;未就绪留在队列里,下一拍再试,绝不等待。
        const rclcpp::Time stamp(msg.header.stamp);
        if(!tf_buffer_->canTransform("base_link", frame, stamp, tf2::durationFromSec(0.0)) ||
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
        catch(const tf2::TransformException & ex)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "TF 转换失败(丢弃该帧):%s", ex.what());
            pose_queue_.pop_front();
            continue;
        }

        px4_try::VisualSample s;
        s.stamp_sec = st;
        // base_link 是 FLU(y 朝左),VisionServo 里按 FRD(y 朝右)旋到 NED,所以 y 要取反
        s.body_dx = marker_in_base.pose.position.x;
        s.body_dy_frd = -marker_in_base.pose.position.y;

        // 必须查 local_origin 而不是 world。
        // world = Gazebo 世界原点，local_origin = PX4 起飞点原点(与 odom.position 同系)。
        // local_origin 是 ENU(x东 y北 z天)，VisionServo 与 odom 都在 NED(x北 y东 z地)。
        s.world_x = marker_in_world.pose.position.y;   // NED x = ENU y
        s.world_y = marker_in_world.pose.position.x;   // NED y = ENU x

        const auto & pp = msg.pose.position;
        s.dist_3d = std::sqrt(pp.x * pp.x + pp.y * pp.y + pp.z * pp.z);

        // 板子固定在小车上，板 +x 方向就是小车车头方向；直接用板姿态求偏航，比速度方向稳。
        const auto & q = marker_in_world.pose.orientation;
        const double qn = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        if(std::isfinite(qn) && qn > 1e-9)
        {
            const double qx = q.x / qn, qy = q.y / qn, qz = q.z / qn, qw = q.w / qn;
            const double xx = qx * qx, yy = qy * qy, zz = qz * qz;
            const double xy = qx * qy, zw = qz * qw;
            // 旋转矩阵第一列 = 板 +x 轴在 local_origin(ENU) 下的方向
            const double x_axis_x = 1.0 - 2.0 * (yy + zz);
            const double x_axis_y = 2.0 * (xy + zw);
            // 旋转矩阵第三列 z 分量 = 板法向在 ENU 下的 z 分量；倾斜/平面歧义时剔除
            const double normal_z = 1.0 - 2.0 * (xx + yy);
            if(std::isfinite(x_axis_x) && std::isfinite(x_axis_y) &&
               std::isfinite(normal_z) && normal_z > 0.85)
            {
                const double yaw_enu = std::atan2(x_axis_y, x_axis_x);
                s.yaw_ned = wrapPi(M_PI_2 - yaw_enu);
                s.yaw_valid = true;
            }
        }

        const bool sample_finite =
            std::isfinite(s.body_dx) && std::isfinite(s.body_dy_frd) &&
            std::isfinite(s.world_x) && std::isfinite(s.world_y) &&
            std::isfinite(s.dist_3d) &&
            (!s.yaw_valid || std::isfinite(s.yaw_ned));
        if(!sample_finite)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                 "视觉观测包含非有限值,丢弃该帧");
            last_consumed_stamp_ = st;
            pose_queue_.pop_front();
            continue;
        }

        samples.push_back(s);
        last_consumed_stamp_ = st;
        pose_queue_.pop_front();
    }
}

void MiniCircleNode::report_landing_error(const px4_try::ControllerOutput & out)
{
    // 注意:不能等到 DONE 后再用当前机体位置和最后视觉位置相减。
    // 小车是移动的,无人机触板后会被小车带着走;等自动上锁完成时,
    // 那个差值主要是小车走过的距离,不是落点精度。
    // 所以控制器在转 PX4 LAND 那一刻捕获误差,这里只负责打印。
    if(out.handoff_error_m < 0.0)
    {
        RCLCPP_WARN(get_logger(), "落点校验:转 LAND 时没有有效标记位置,无法计算");
        return;
    }
    RCLCPP_INFO(get_logger(), "落点校验: 转 PX4 LAND 时水平误差 %.1f cm, 最后目标(%.3f, %.3f)",
                out.handoff_error_m * 100.0, out.handoff_target_x, out.handoff_target_y);
}

void MiniCircleNode::publish_setpoint(const px4_try::SetpointCmd & cmd)
{
    TrajectorySetpoint sp;
    sp.timestamp = now().nanoseconds() / 1000;
    sp.position[0] = cmd.x;
    sp.position[1] = cmd.y;
    sp.position[2] = cmd.z;
    // x/y 给前馈速度,z 留 NAN 表示仍由 position[2] 控制。
    sp.velocity = {static_cast<float>(cmd.vx), static_cast<float>(cmd.vy), NAN};
    // x/y 前馈加速度; z 留 NAN,高度仍由 position[2] 控制
    sp.acceleration = {static_cast<float>(cmd.ax), static_cast<float>(cmd.ay), NAN};
    sp.jerk = {NAN, NAN, NAN};
    sp.yaw = cmd.use_yaw ? static_cast<float>(cmd.yaw) : NAN;
    sp.yawspeed = cmd.use_yaw ? static_cast<float>(cmd.yawspeed) : NAN;
    setpoint_pub_->publish(sp);
}

void MiniCircleNode::publish_offboard_mode()
{
    OffboardControlMode mode;
    mode.timestamp = now().nanoseconds() / 1000;
    mode.position = true;
    offboard_pub_->publish(mode);
}

void MiniCircleNode::publish_command(VehicleCommand & cmd)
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
    // param2 保持 0（非强制上锁）：PX4 只在自身已判定 landed/maybe_landed 时才接受，
    // 否则拒绝。所以 LAND 阶段的“近距视觉兜底上锁”在 PX4 迟迟不认落地时实际不会生效，
    // 正常落地靠 PX4 的 COM_DISARM_LAND 自动上锁。暂不改成 param2=21196 强制上锁：
    // 断流时若用陈旧低高度判断贴地，可能在低空空中切电机，风险大；
    // 将来若启用，必须同时加 odom 新鲜度门控并补测试。
    publish_command(cmd);
}
