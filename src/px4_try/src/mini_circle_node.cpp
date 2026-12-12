#include "px4_try/mini_circle_node.hpp"

#include <algorithm>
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
            // 看门狗的心跳:每收到一帧就把断流计时清零。tick 里靠它和 now() 的差值
            // 判断"里程计还活着没有",所以必须放在回调最末尾、每帧都刷新。
            last_odom_time_ = now();
        });
    status_sub_ = create_subscription<VehicleStatus>(
        "/fmu/out/vehicle_status", qos, [this](const VehicleStatus::SharedPtr msg) {
            status_ = *msg;
            has_status_ = true;
        });
    aruco_sub_ = create_subscription<PoseStamped>(
        "/aruco/pose", qos, [this](const PoseStamped::SharedPtr msg) {
            aruco_pose_ = *msg;
            last_marker_time_ = now();                                                     //上一次获得标志信息的时间
            ++detection_seq_;                                                              // 更新获得标志的个数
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
    if(!odom_fresh())
    {
        const double lost_sec = (now() - last_odom_time_).seconds();

        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "里程计断流 %.1f s,任务决策已冻结,仅保持 offboard 心跳", lost_sec);
        odom_lost_ = true;                 // 记下"这次断过流",恢复时要补一步 rebase
        publish_offboard_mode();

        // 要不要强制降落,用"是否还解着锁"来判断:
        //   · 没解锁 —— 说明还在 WAIT/STREAM 阶段,压根没起飞,断流只是通信问题,
        //     这时候发降落没有意义,继续等就好;
        //   · 已解锁 —— 飞机在空中,继续悬停等一个可能永远不回来的里程计,
        //     唯一的结果就是把电量耗光。所以超过阈值就让它落地。
        if(lost_sec > odom_lost_land_timeout_ &&
           status_.arming_state == VehicleStatus::ARMING_STATE_ARMED)
        {
            if(fsm_.state() != px4_try::FlightState::LAND)     // 只在刚判定时切换一次
            {
                fsm_.force_land(now_sec);
                msm_.set(px4_try::MissionStateMachine::State::LANDING, now_sec);
                last_cmd_sec_ = 0.0;                           // 清掉节流,让第一发降落指令这一拍就发出去
                RCLCPP_ERROR(get_logger(),
                    "里程计断流 %.1f s 仍未恢复,放弃等待,强制降落", lost_sec);
            }
            // 断流期间 PX4 可能刚好处在模式切换,第一发指令会被丢掉,所以按 1Hz 重发。
            // 注意这里仍然不发 setpoint:没有位置反馈,发出去的目标点没有意义,
            // 交给 PX4 自己的降落控制器就够了。
            if(now_sec - last_cmd_sec_ > 1.0)
            {
                last_cmd_sec_ = now_sec;
                send_land();
            }
        }
        return;
    }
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

    const double alt = ground_z_ - odom_.position[2];      //当前高度
    publish_offboard_mode();                               // 持续发送心跳

    // 视觉状态机只在 MISSION 期间推进
    if (fsm_.state() == px4_try::FlightState::MISSION)
    {
        marker_get();                                               // 更新标记偏移与新鲜度
        const double dist = std::hypot(marker_dx_, marker_dy_);     // 计算水平误差

        if(std::fabs(odom_.position[2] - (ground_z_ - target_altitude_)) < 0.15) alt_reached_ = true; //用以判断高度是否达到
        else alt_reached_ = false;
        if(marker_detected_) 
        {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500, "跟踪误差:%.1f cm", dist * 100.0);
        }
        const auto mo = msm_.tick(marker_detected_, dist, alt, now_sec, detection_seq_, alt_reached_, mission_cfg_);
        if(!marker_detected_) //上一个tick没有检测到标记,则清零伺服输出,避免用过期数据外推
        {
            t_vx_ = 0.0;
            t_vy_ = 0.0;
        }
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
            const bool new_sample = (detection_seq_ != last_servo_seq_ );
            last_servo_seq_ = detection_seq_;
            const auto t = servo_.step(pose2d(), {marker_dx_, marker_dy_}, {marker_wx_, marker_wy_}, marker_stamp,now_sec, new_sample, ground_z_, target_altitude_);
            tx_ = t.tx; ty_ = t.ty; tz_ = t.tz; t_vx_ = t.t_vx; t_vy_ = t.t_vy;
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
                "  [SERVO] sp=(%.2f,%.2f) odom=(%.2f,%.2f) lead=%.3f",
                t.tx, t.ty, odom_.position[0], odom_.position[1],
                std::hypot(t.tx - odom_.position[0], t.ty - odom_.position[1]));
        }
        if(mo.descend)
        {
            // 按真实周期积分,而不是假设定时器一定 100ms。
            // 之前写死 * 0.1,tick 一旦被 TF 查询拖慢,实际下降速度就会低于 0.3 m/s。
            target_altitude_ -= mission_cfg_.descend_rate * dt;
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
    // 比较用的是节点自己的时钟,和 tick 里的 now() 同一时基,
    // 不去碰消息里那个 PX4 开机计时(单位 µs,跟 ROS 时间不同源)。
    return has_odom_ && (now() - last_odom_time_).seconds() <= odom_stale_timeout_;
}

void MiniCircleNode::marker_get()                        //对aruco_pose_传递来的数据进行TF转换,和处理,来得到我需要的偏移量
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
        // 必须查 local_origin 而不是 world。
        //   world        = Gazebo 世界原点
        //   local_origin = PX4 起飞点原点(与 odom.position 同一个系)
        // 而 marker_wx_/wy_ 要和 odom_.position 相减,两者必须同系。
        // 曾经查 world 导致目标与机体差一个 (1.01, 0.98) 的固定偏移,
        // 跟踪误差从 15.7cm 恶化到 127.9cm(2026-12-10 实测)。
        tf_buffer_->transform(aruco_pose_, marker_in_world, "local_origin", tf2::durationFromSec(0.1));
        // local_origin 是 ENU(x东 y北 z天),而 VisionServo 与 odom 都在 NED(x北 y东 z地)。
        // 在这里一次性换成 NED,调用处不再做 {wy, wx} 这种容易搞混的交换。
        marker_wx_ = marker_in_world.pose.position.y;   // NED x = ENU y
        marker_wy_ = marker_in_world.pose.position.x;   // NED y = ENU x
        has_marker_ = true;
        marker_stamp = rclcpp::Time(aruco_pose_.header.stamp).seconds();
    }catch (const tf2::TransformException &ex)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "TF 查询失败:%s", ex.what());
        // 世界坐标拿不到时不能沿用旧值继续喂伺服,否则速度差分会被过期位置污染。
        marker_detected_ = false;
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
        // 同样用 local_origin:marker_wx_/wy_ 是在这个系下存的,机体位置也必须同系。
        t = tf_buffer_->lookupTransform("local_origin", "base_link", tf2::TimePointZero);
    }catch (const tf2::TransformException &ex)
    {
        RCLCPP_WARN(get_logger(), "落点校验:TF 查询失败:%s",ex.what());
        return;
    }
    // lookupTransform 给的是 local_origin(ENU),而 marker_wx_/marker_wy_ 已统一存成 NED,
    // 比较前把机体位置也换成 NED,避免拿两套坐标相减。
    const double uav_n = t.transform.translation.y;   // NED x = ENU y
    const double uav_e = t.transform.translation.x;   // NED y = ENU x
    const double dx = uav_n - marker_wx_;
    const double dy = uav_e - marker_wy_;
    RCLCPP_INFO(get_logger(), "落点误差:%.1f cm (dx=%.3f dy=%.3f) 最后目标(%.3f, %.3f)", std::hypot(dx,dy)*100.0, dx, dy, tx_, ty_);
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
    sp.acceleration = {NAN, NAN, NAN};
    sp.jerk = {NAN, NAN, NAN};
    sp.yaw = NAN;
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
