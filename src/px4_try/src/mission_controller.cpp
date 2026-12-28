#include "px4_try/mission_controller.hpp"
#include "px4_try/safety_policy.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace px4_try {

namespace {
double wrapPi(double a)
{
    if(!std::isfinite(a)) return 0.0;
    while(a > M_PI)  a -= 2.0 * M_PI;
    while(a < -M_PI) a += 2.0 * M_PI;
    return a;
}

double smoothstep01(double u)
{
    u = std::max(0.0, std::min(1.0, u));
    return u * u * (3.0 - 2.0 * u);
}

std::string fmt(const char* f, double a)
{
    char buf[160];
    std::snprintf(buf, sizeof(buf), f, a);
    return std::string(buf);
}

std::string fmt2(const char* f, double a, double b)
{
    char buf[200];
    std::snprintf(buf, sizeof(buf), f, a, b);
    return std::string(buf);
}

std::string fmt3(const char* f, double a, double b, double c)
{
    char buf[240];
    std::snprintf(buf, sizeof(buf), f, a, b, c);
    return std::string(buf);
}
} // namespace

MissionController::MissionController(const ControllerConfig& cfg, const VisionServoParams& servo_params)
    : cfg_(cfg), servo_(servo_params), target_altitude_(cfg.takeoff_height)
{
}

void MissionController::reset_vision_stream()
{
    // 丢弃全部视觉/KF 派生状态，不改任务状态和任务级超时预算：
    //   - KF、最新观测、世界坐标/3D 距离记忆、中值窗口；
    //   - 追踪/对准进度（aligning_ 与 align_start_sec_，align_budget_start_sec_ 保留）；
    //   - 伺服 smoothstep 起点、目标偏航、板偏航角速度；
    //   - 近距视觉记忆（LAND 兜底许可）与恢复确认计数。
    servo_.reset();
    has_processed_pose_ = false;
    marker_detected_ = false;
    last_obs_stamp_ = -1.0;
    last_kf_stamp_ = -1.0;
    last_world_x_ = 0.0;
    last_world_y_ = 0.0;
    last_dist_3d_ = 1e9;
    land_close_sec_ = -1.0;
    reset_median();
    aligning_ = false;
    align_start_sec_ = -1.0;
    servo_started_ = false;
    has_target_yaw_ = false;
    target_yawspeed_ = 0.0;
    board_yaw_valid_ = false;
    board_yaw_rate_ = 0.0;
    board_yaw_prev_ = 0.0;
    board_yaw_prev_stamp_ = 0.0;
    has_board_yaw_prev_ = false;
    last_board_yaw_time_ = -1.0;
    recovery_confirm_ = 0;
    recovery_last_confirm_stamp_ = -1.0;
    capture_confirm_ = 0;
    capture_last_confirm_stamp_ = -1.0;
}

void MissionController::transition_to(State s, double now, ControllerOutput& out)
{
    const State prev = state_;
    out.from_state = prev;
    out.to_state = s;
    out.event = Event::LOG_TRANSITION;
    state_ = s;
    state_enter_sec_ = now;
    aligning_ = false;

    switch(s)
    {
        case State::SEARCH:
            retry_count_ = 0;
            target_altitude_ = cfg_.takeoff_height;
            climb_reached_ = false;
            recovery_ = Recovery::INACTIVE;
            capture_confirm_ = 0;
            capture_last_confirm_stamp_ = -1.0;
            reset_median();
            break;
        case State::SEARCH_CLIMB:
            climb_reached_ = false;
            recovery_ = Recovery::INACTIVE;
            capture_confirm_ = 0;
            capture_last_confirm_stamp_ = -1.0;
            break;
        case State::TRACK:
            recovery_ = Recovery::INACTIVE;
            reset_median();
            break;
        case State::DESCEND:
            recovery_ = Recovery::INACTIVE;
            reset_median();
            break;
        case State::HOLD:
            break;
        case State::FINAL_DESCENT:
            break;
        case State::LAND:
            recovery_ = Recovery::INACTIVE;
            break;
        case State::DONE:
            recovery_ = Recovery::INACTIVE;
            break;
        default:
            break;
    }
}

bool MissionController::in_mission_state() const
{
    return state_ == State::TRACK || state_ == State::DESCEND ||
           state_ == State::HOLD || state_ == State::FINAL_DESCENT;
}

bool MissionController::is_mission_phase() const
{
    return state_ == State::SEARCH || state_ == State::SEARCH_CLIMB ||
           in_mission_state();
}

bool MissionController::recovery_allowed() const
{
    return state_ == State::TRACK || state_ == State::DESCEND || state_ == State::HOLD;
}

void MissionController::reset_median()
{
    dist_buf_[0] = dist_buf_[1] = dist_buf_[2] = 0.0;
    dist_idx_ = 0;
    dist_n_ = 0;
}

void MissionController::push_median(double d)
{
    dist_buf_[dist_idx_] = d;
    dist_idx_ = (dist_idx_ + 1) % 3;
    if(dist_n_ < 3) ++dist_n_;
}

double MissionController::median_dist() const
{
    if(dist_n_ <= 0) return 1e9;
    if(dist_n_ == 1) return dist_buf_[0];
    if(dist_n_ == 2) return 0.5 * (dist_buf_[0] + dist_buf_[1]);
    double a = dist_buf_[0], b = dist_buf_[1], c = dist_buf_[2];
    if(a > b) std::swap(a, b);
    if(b > c) std::swap(b, c);
    if(a > b) std::swap(a, b);
    return b;
}

void MissionController::update_confirm_frames_(int &count, double &last_stamp,
                                               const std::vector<VisualSample>& new_obs,
                                               bool marker_fresh) const
{
    // 连续确认：只用本拍新到帧计数；目标不新鲜就清零，
    // 相邻确认帧间隔超过 0.2s（约 3 倍正常帧间隔）视为不连续，从当前帧重新计 1。
    constexpr double kConfirmMaxGapSec = 0.2;
    if(!marker_fresh)
    {
        count = 0;
        last_stamp = -1.0;
        return;
    }
    for(const auto & obs : new_obs)
    {
        if(last_stamp >= 0.0 && obs.stamp_sec - last_stamp > kConfirmMaxGapSec)
            count = 1;
        else
            ++count;
        last_stamp = obs.stamp_sec;
    }
}

bool MissionController::alt_reached(double alt, double target) const
{
    return std::fabs(alt - target) < 0.15;
}

void MissionController::capture_handoff(const ControllerInput& in)
{
    if(handoff_captured_ || !has_processed_pose_) return;
    handoff_captured_ = true;
    handoff_error_m_ = std::hypot(in.odom_x - last_world_x_, in.odom_y - last_world_y_);
    handoff_target_x_ = last_sp_x_;
    handoff_target_y_ = last_sp_y_;
}

void MissionController::start_recovery(Recovery r, double now, bool climbed)
{
    recovery_ = r;
    recovery_start_sec_ = now;
    recovery_phase_enter_sec_ = now;
    recovery_climbed_ = climbed;
    recovery_reached_safe_ = false;
    recovery_confirm_ = 0;
    recovery_last_confirm_stamp_ = -1.0;
}

void MissionController::finish_recovery(const ControllerInput& in, ControllerOutput& out)
{
    // R1(原地恢复)与 R2(爬升恢复)统一回 TRACK：
    // 必须在当前目标高度重新连续对准满 align_hold_time 后才允许再次下降。
    // 注意：不改 align_budget_start_sec_（不重置对准总预算，不白送超时）。
    // R2 的目标高度已由爬升逻辑抬到 retry_alt；R1 从 DESCEND 回来时原目标可能
    // 略低于实际高度，钳到当前高度以上，避免“重新对准期间继续下沉”。
    if(!recovery_climbed_)
        target_altitude_ = std::max(target_altitude_, in.alt);

    transition_to(State::TRACK, in.now_sec, out);  // 内部已清 recovery_/aligning_/中值窗口
    recovery_confirm_ = 0;
    recovery_last_confirm_stamp_ = -1.0;
    recovery_reached_safe_ = false;
    recovery_climbed_ = false;

    // 先 reset，后续 Step4 再喂本拍新观测；保证本拍目标是新起点，而不是旧 KF 外推。
    servo_.reset();
    last_kf_stamp_ = -1.0;
    servo_started_ = false;
    has_target_yaw_ = false;
    target_yawspeed_ = 0.0;
    has_board_yaw_prev_ = false;
    board_yaw_rate_ = 0.0;
    board_yaw_valid_ = false;
    last_board_yaw_time_ = -1.0;
    out.filter_reset = true;
}

double MissionController::update_clock_and_pause_(const ControllerInput& in, ControllerOutput& out)
{
    const double now = in.now_sec;
    const bool clock_jump_back = last_tick_sec_ > 0.0 && now < last_tick_sec_ - 0.5;
    if(clock_jump_back)
    {
        // 时钟/仿真时间大幅回跳：把当前状态的计时基准统一切到现在，
        // 避免旧时间基下 now - enter_time 变成负数导致超时保护失效。
        state_enter_sec_ = now;
        if(align_budget_start_sec_ > 0.0) align_budget_start_sec_ = now;
        last_detected_sec_ = now;
        recovery_start_sec_ = now;
        recovery_phase_enter_sec_ = now;
        if(was_paused_) pause_start_sec_ = now;
        reset_vision_stream();  // 内含清 align/servo/board 偏航/近距记忆/确认计数
        out.event = Event::WARN_CLOCK_JUMP;
        out.log_text = "检测到时间回跳,重置时间基准";
    }
    double dt = (last_tick_sec_ < 0.0 || clock_jump_back) ? 0.0
              : std::min(std::max(now - last_tick_sec_, 0.0), 0.5);
    last_tick_sec_ = now;

    if(!position_initialized_)
    {
        position_initialized_ = true;
        last_sp_x_ = in.odom_x;
        last_sp_y_ = in.odom_y;
    }

    // ===== Step 1: 断流暂停与恢复补偿（只平移暂停开始前已有的计时器） =====
    const bool paused = in.odom_stale_sec > 0.0;
    if(was_paused_ && !paused)
    {
        const double dt_pause = std::max(0.0, now - pause_start_sec_);
        // 暂停开始前已存在的计时起点才补平移；暂停期间新建的计时（如 G1 进 LAND）
        // 不再平移，否则会被推到恢复时刻之后，导致 elapsed 为负并推迟超时。
        if(state_enter_sec_ < pause_start_sec_) state_enter_sec_ += dt_pause;
        auto shift_pre_pause = [&](double &t) {
            if(t > 0.0 && t < pause_start_sec_) t += dt_pause;
        };
        shift_pre_pause(align_start_sec_);
        if(align_budget_start_sec_ > 0.0) shift_pre_pause(align_budget_start_sec_);
        shift_pre_pause(last_detected_sec_);
        shift_pre_pause(recovery_start_sec_);
        shift_pre_pause(recovery_phase_enter_sec_);
        if(land_close_sec_ > 0.0) shift_pre_pause(land_close_sec_);
        if(servo_started_) shift_pre_pause(servo_start_sec_);
        if(last_board_yaw_time_ > 0.0) shift_pre_pause(last_board_yaw_time_);
        // 断流期间视觉冻结，连续对准/连续确认必须重新累计，不能把暂停时间算进去。
        aligning_ = false;
        recovery_confirm_ = 0;
        recovery_last_confirm_stamp_ = -1.0;
        capture_confirm_ = 0;
        capture_last_confirm_stamp_ = -1.0;
        was_paused_ = false;
        if(out.event != Event::WARN_CLOCK_JUMP)
            out.event = Event::RECOVER_ODOM_PAUSE;
        out.log_text = "里程计恢复,任务继续;断流时长不计入各状态超时";
    }
    if(paused && !was_paused_)
    {
        was_paused_ = true;
        pause_start_sec_ = now;
    }
    return dt;
}

ControllerOutput MissionController::tick(const ControllerInput& in)
{
    ControllerOutput out;
    out.from_state = state_;
    out.to_state = state_;
    out.target_altitude = target_altitude_;

    const double now = in.now_sec;
    const double dt = update_clock_and_pause_(in, out);

    // ===== Step 2: 全局守卫（G1 强降优先；G2 冻结非 LAND/DONE，但不拦 LAND/DONE 的 disarm/shutdown） =====
    const OdomGuardAction odom_guard =
        SafetyPolicy::evaluate_odom_guard(state_, in.armed, in.odom_stale_sec, cfg_);
    if(odom_guard == OdomGuardAction::kForceLand)
    {
        out.log_text = "里程计断流超时,强制降落";
        out.log_error = true;
        transition_to(State::LAND, now, out);
        out.request_land = !in.auto_land_mode;
        out.setpoint.valid = false;
        out.target_altitude = target_altitude_;
        return out;
    }
    if(odom_guard == OdomGuardAction::kFreeze)
    {
        out.event = Event::WARN_ODOM_PAUSE;
        out.log_text = fmt("里程计断流 %.1f s,任务决策已冻结,仅保持 offboard 心跳", in.odom_stale_sec);
        out.setpoint.valid = false;
        out.target_altitude = target_altitude_;
        return out;
    }

    // ===== 准备本拍新观测（按图像时间戳去重）+ 新鲜度 =====
    std::vector<VisualSample> new_obs;
    new_obs.reserve(in.observations.size());
    for(const auto & obs : in.observations)
    {
        const bool obs_finite =
            std::isfinite(obs.stamp_sec) &&
            std::isfinite(obs.world_x) && std::isfinite(obs.world_y) &&
            std::isfinite(obs.body_dx) && std::isfinite(obs.body_dy_frd) &&
            std::isfinite(obs.dist_3d) &&
            (!obs.yaw_valid || std::isfinite(obs.yaw_ned));
        if(obs_finite && obs.stamp_sec > last_obs_stamp_ + 1e-9)
            new_obs.push_back(obs);
    }
    std::sort(new_obs.begin(), new_obs.end(),
              [](const VisualSample& a, const VisualSample& b) { return a.stamp_sec < b.stamp_sec; });
    const double newest_stamp = new_obs.empty() ? last_obs_stamp_ : new_obs.back().stamp_sec;
    marker_detected_ = (has_processed_pose_ || !new_obs.empty()) &&
                       (now - newest_stamp <= cfg_.marker_stale_timeout);
    if(marker_detected_)
        last_detected_sec_ = now;

    // ===== Step 3: 正交恢复仲裁 / 进入恢复 =====
    if(recovery_ != Recovery::INACTIVE)
    {
        if(cfg_.reacquire_total_timeout > 0.0 &&
           now - recovery_start_sec_ > cfg_.reacquire_total_timeout)
        {
            capture_handoff(in);
            out.log_text = "重捕总超时,转安全降落";
            out.log_error = true;
            transition_to(State::LAND, now, out);
        }
        else
        {
            update_confirm_frames_(recovery_confirm_, recovery_last_confirm_stamp_,
                                   new_obs, marker_detected_);

            if(recovery_confirm_ >= cfg_.reacquire_confirm_frames)
            {
                finish_recovery(in, out);
                out.log_text = "重新捕获标记,重置滤波器并平滑接入";
                out.log_error = false;
            }
            else if(recovery_ == Recovery::HOLD_WAIT)
            {
                if(now - last_detected_sec_ > cfg_.lost_retry_timeout)
                {
                    if(in.alt < cfg_.retry_alt - 0.05)
                    {
                        recovery_ = Recovery::CLIMBING;
                        recovery_climbed_ = true;
                        recovery_phase_enter_sec_ = now;
                        target_altitude_ = std::max(target_altitude_, cfg_.retry_alt);
                        out.event = Event::LOG_TRANSITION;
                        out.from_state = state_;
                        out.to_state = state_;
                        out.log_text = "重捕超时,爬升到安全高度继续搜索";
                        out.log_error = false;
                    }
                    else
                    {
                        capture_handoff(in);
                        out.log_text = "重捕超时,转安全降落";
                        out.log_error = true;
                        transition_to(State::LAND, now, out);
                    }
                }
            }
            else if(recovery_ == Recovery::CLIMBING)
            {
                if(std::fabs(in.alt - target_altitude_) < 0.15)
                {
                    recovery_ = Recovery::SAFE_SEARCH;
                    recovery_reached_safe_ = true;
                    recovery_phase_enter_sec_ = now;
                    out.event = Event::LOG_TRANSITION;
                    out.from_state = state_;
                    out.to_state = state_;
                    out.log_text = "到达安全高度,开始重捕搜索";
                }
                else if(now - recovery_phase_enter_sec_ > cfg_.reacquire_climb_timeout)
                {
                    capture_handoff(in);
                    out.log_text = "爬升重捕超时,转安全降落";
                    out.log_error = true;
                    transition_to(State::LAND, now, out);
                }
            }
            else if(recovery_ == Recovery::SAFE_SEARCH)
            {
                if(now - recovery_phase_enter_sec_ > cfg_.lost_retry_timeout)
                {
                    capture_handoff(in);
                    out.log_text = "重新捕获失败,转安全降落";
                    out.log_error = true;
                    transition_to(State::LAND, now, out);
                }
            }
        }
    }
    else if(in_mission_state() && !marker_detected_)
    {
        const double lost = now - last_detected_sec_;
        if(state_ == State::FINAL_DESCENT)
        {
            if(lost > cfg_.final_lost_timeout)
            {
                if(in.alt <= cfg_.touchdown_alt + 0.05)
                {
                    capture_handoff(in);
                    out.log_text = "末段丢失视觉但已贴近板面高度,转 PX4 LAND";
                    out.log_error = false;
                    transition_to(State::LAND, now, out);
                }
                else if(last_dist_3d_ > 0.0 && last_dist_3d_ < cfg_.close_land_dist)
                {
                    capture_handoff(in);
                    out.log_text = "末段丢失视觉且已接近板面,转 PX4 LAND";
                    out.log_error = false;
                    transition_to(State::LAND, now, out);
                }
                else
                {
                    start_recovery(Recovery::CLIMBING, now, true);
                    target_altitude_ = std::max(target_altitude_, cfg_.retry_alt);
                    out.event = Event::LOG_TRANSITION;
                    out.from_state = state_;
                    out.to_state = state_;
                    out.log_text = "末段丢失视觉且距离较远,爬升重捕";
                    out.log_error = false;
                }
            }
        }
        else if(lost > cfg_.lost_hold_time)
        {
            start_recovery(Recovery::HOLD_WAIT, now, false);
            out.event = Event::LOG_TRANSITION;
            out.from_state = state_;
            out.to_state = state_;
            if(state_ == State::TRACK) out.log_text = "追踪中丢失,保持高度等待重捕";
            else if(state_ == State::DESCEND) out.log_text = "下降中丢失,暂停下降等待重捕";
            else if(state_ == State::HOLD) out.log_text = "低空跟踪丢失,保持高度等待重捕";
            out.log_error = false;
        }
    }

    // ===== Step 4: reset 已在上一步完成；这里喂 KF、更新中值/新鲜度/板偏航/近距 marker =====
    for(const auto & obs : new_obs)
    {
        if(obs.stamp_sec > last_kf_stamp_ + 1e-9)
        {
            servo_.update_measurement({obs.world_x, obs.world_y}, obs.stamp_sec);
            last_kf_stamp_ = obs.stamp_sec;
        }
        last_obs_stamp_ = obs.stamp_sec;
        has_processed_pose_ = true;
        last_world_x_ = obs.world_x;
        last_world_y_ = obs.world_y;
        last_dist_3d_ = obs.dist_3d;

        if(obs.yaw_valid)
        {
            board_yaw_ned_ = wrapPi(obs.yaw_ned);
            board_yaw_valid_ = true;
            if(has_board_yaw_prev_ && obs.stamp_sec > board_yaw_prev_stamp_ + 1e-6)
            {
                const double dt_b = obs.stamp_sec - board_yaw_prev_stamp_;
                if(dt_b > 0.02 && dt_b < 0.5)
                {
                    double omega_raw = wrapPi(board_yaw_ned_ - board_yaw_prev_) / dt_b;
                    omega_raw = std::max(-1.5, std::min(1.5, omega_raw));
                    const double beta = 1.0 - std::exp(-dt_b / 0.25);
                    board_yaw_rate_ += beta * (omega_raw - board_yaw_rate_);
                }
                else if(dt_b >= 0.5)
                {
                    board_yaw_rate_ = 0.0;
                }
            }
            if(!has_board_yaw_prev_ || obs.stamp_sec != board_yaw_prev_stamp_)
            {
                board_yaw_prev_ = board_yaw_ned_;
                board_yaw_prev_stamp_ = obs.stamp_sec;
                has_board_yaw_prev_ = true;
            }
        }
        else
        {
            board_yaw_valid_ = false;
        }

        // 与旧节点一致：近距看到板只在任务阶段记录；进入 LAND 后停更，
        // 否则持续近距视觉会让“3.5s 未 landed 主动上锁兜底”永不触发。
        if(is_mission_phase() && obs.dist_3d > 0.0 && obs.dist_3d < cfg_.close_land_dist)
            land_close_sec_ = now;

        if(recovery_ == Recovery::INACTIVE &&
           (state_ == State::TRACK || state_ == State::DESCEND || state_ == State::HOLD))
        {
            push_median(std::hypot(obs.body_dx, obs.body_dy_frd));
        }
    }
    if(has_processed_pose_)
    {
        // 用最终时间戳再算一次新鲜度（初始化/处理新帧后保持一致）。
        marker_detected_ = (now - last_obs_stamp_ <= cfg_.marker_stale_timeout);
        if(marker_detected_ && board_yaw_valid_)
            last_board_yaw_time_ = now;
    }
    else
    {
        marker_detected_ = false;
    }

    // ===== Step 5: 主 switch（recovery 活跃时冻结高度/水平，不推进普通 switch） =====
    bool servo_on = false;
    bool descend = false;
    auto go_land = [&](const std::string& text, bool err) {
        capture_handoff(in);
        out.log_text = text;
        out.log_error = err;
        transition_to(State::LAND, now, out);
    };

    // 全局 offboard 守卫：与旧 FlightStateMachine 的 MISSION 分支一致，
    // 任务期间 PX4 掉出 OFFBOARD 立即转 LAND，不再继续对准/下降计时。
    if(is_mission_phase() && !in.offboard)
    {
        go_land("px4已经退出offboard,任务终止", true);
    }
    else if(recovery_ == Recovery::INACTIVE)
    {
        switch(state_)
        {
            case State::WAIT:
                if(now - state_enter_sec_ > 1.0)
                {
                    out.log_text = "请求流";
                    transition_to(State::STREAM, now, out);
                }
                break;
            case State::STREAM:
                if(now - state_enter_sec_ > 1.0)
                {
                    out.log_text = "请求切 offboard";
                    transition_to(State::OFFBOARD_REQ, now, out);
                }
                break;
            case State::OFFBOARD_REQ:
                if(in.offboard)
                {
                    out.log_text = "切 offboard 成功,解锁";
                    transition_to(State::ARM_REQ, now, out);
                }
                else if(now - state_enter_sec_ > 5.0)
                {
                    if(in.armed)
                    {
                        go_land("切 OFFBOARD 超时但已解锁,转 LAND 降落", true);
                    }
                    else
                    {
                        out.log_text = "切offboard超时,检查心跳流";
                        out.log_error = true;
                        transition_to(State::DONE, now, out);
                    }
                }
                break;
            case State::ARM_REQ:
                if(in.armed)
                {
                    out.log_text = "解锁成功,开始爬升";
                    transition_to(State::TAKEOFF, now, out);
                }
                else if(now - state_enter_sec_ > 5.0)
                {
                    out.log_text = "解锁超时,检查心跳流";
                    out.log_error = true;
                    transition_to(State::DONE, now, out);
                }
                break;
            case State::TAKEOFF:
                if(!in.offboard)
                {
                    go_land("爬升途中 px4 退出 offboard,任务终止", true);
                }
                else if(in.alt >= target_altitude_ - 0.1)
                {
                    out.log_text = "已爬升至指定高度,开始任务";
                    transition_to(State::SEARCH, now, out);
                }
                else if(now - state_enter_sec_ > 20.0)
                {
                    go_land("爬升超时,直接降落", true);
                }
                else if(out.log_text.empty() &&
                        (last_climb_log_sec_ < 0.0 || now - last_climb_log_sec_ >= 1.0))
                {
                    last_climb_log_sec_ = now;
                    out.log_text = fmt2("爬升中：高度 %.1f / %.1f m", in.alt, target_altitude_);
                }
                break;
            case State::SEARCH:
                update_confirm_frames_(capture_confirm_, capture_last_confirm_stamp_,
                                       new_obs, marker_detected_);
                if(marker_detected_ && capture_confirm_ >= cfg_.capture_confirm_frames)
                {
                    out.log_text = "捕获标记,开始对准";
                    transition_to(State::TRACK, now, out);
                    align_budget_start_sec_ = now;
                }
                else if(now - state_enter_sec_ > cfg_.search_timeout)
                {
                    if(retry_count_ < cfg_.max_retries)
                    {
                        ++retry_count_;
                        target_altitude_ += cfg_.retry_height;
                        out.log_text = "搜索超时,升高重试";
                        transition_to(State::SEARCH_CLIMB, now, out);
                    }
                    else
                    {
                        go_land("搜索超时,超过最大重试次数", true);
                    }
                }
                break;
            case State::SEARCH_CLIMB:
                update_confirm_frames_(capture_confirm_, capture_last_confirm_stamp_,
                                       new_obs, marker_detected_);
                if(marker_detected_ && capture_confirm_ >= cfg_.capture_confirm_frames)
                {
                    out.log_text = "捕获标记,开始对准";
                    transition_to(State::TRACK, now, out);
                    align_budget_start_sec_ = now;
                }
                else if(!climb_reached_)
                {
                    if(alt_reached(in.alt, target_altitude_))
                    {
                        climb_reached_ = true;
                        state_enter_sec_ = now;
                        out.log_text = "到达重试高度,重新搜索";
                        out.event = Event::LOG_TRANSITION;
                        out.from_state = state_;
                        out.to_state = state_;
                    }
                    else if(now - state_enter_sec_ > cfg_.search_climb_timeout)
                    {
                        go_land("重试爬升超时,直接降落", true);
                    }
                }
                else if(now - state_enter_sec_ > cfg_.research_timeout)
                {
                    if(retry_count_ < cfg_.max_retries)
                    {
                        ++retry_count_;
                        target_altitude_ += cfg_.retry_height;
                        climb_reached_ = false;
                        state_enter_sec_ = now;
                        out.log_text = "搜索超时,继续升高重试";
                        out.event = Event::LOG_TRANSITION;
                        out.from_state = state_;
                        out.to_state = state_;
                    }
                    else
                    {
                        go_land("搜索超时,超过最大重试次数", true);
                    }
                }
                break;
            case State::TRACK:
                if(marker_detected_)
                {
                    servo_on = true;
                    const double med = median_dist();
                    if(med < cfg_.arrive_dist)
                    {
                        if(!aligning_)
                        {
                            aligning_ = true;
                            align_start_sec_ = now;
                        }
                        if(now - align_start_sec_ >= cfg_.align_hold_time)
                        {
                            out.log_text = "跟踪稳定,开始下降并保持跟踪";
                            transition_to(State::DESCEND, now, out);
                            descend = true;
                        }
                    }
                    else
                    {
                        aligning_ = false;
                        if(cfg_.align_timeout > 0.0 &&
                           align_budget_start_sec_ > 0.0 &&
                           now - align_budget_start_sec_ > cfg_.align_timeout)
                        {
                            go_land("对准超时,误差仍大于阈值,任务失败", true);
                            servo_on = false;
                        }
                    }
                    if(out.log_text.empty() &&
                       (last_track_log_sec_ < 0.0 || now - last_track_log_sec_ >= 0.5))
                    {
                        last_track_log_sec_ = now;
                        out.log_text = fmt("跟踪误差:%.1f cm", med * 100.0);
                    }
                }
                else
                {
                    aligning_ = false;
                    servo_on = false;
                }
                break;
            case State::DESCEND:
                if(marker_detected_)
                {
                    servo_on = true;
                    if(in.alt <= cfg_.land_alt + 0.05)
                    {
                        out.log_text = "到达可见高度,保持低空跟踪";
                        transition_to(State::HOLD, now, out);
                        descend = false;
                    }
                    else if(now - state_enter_sec_ > cfg_.descent_timeout)
                    {
                        go_land("下降超时,就地落地", true);
                        servo_on = false;
                    }
                    else
                    {
                        descend = true;
                    }
                }
                else
                {
                    servo_on = false;
                }
                break;
            case State::HOLD:
                if(marker_detected_)
                {
                    servo_on = true;
                    if(cfg_.final_descent && cfg_.hold_duration > 0.0)
                    {
                        if(now - state_enter_sec_ > cfg_.hold_duration &&
                           median_dist() < cfg_.arrive_dist &&
                           in.alt <= cfg_.land_alt + 0.1)
                        {
                            out.log_text = "低空跟踪稳定,开始末段下降";
                            transition_to(State::FINAL_DESCENT, now, out);
                            descend = true;
                        }
                        else if(now - state_enter_sec_ > cfg_.hold_duration &&
                                cfg_.hold_timeout > 0.0 &&
                                now - state_enter_sec_ > cfg_.hold_timeout)
                        {
                            go_land("低空保持超时,误差仍未稳定,转安全降落", true);
                            servo_on = false;
                        }
                    }
                }
                else
                {
                    servo_on = false;
                }
                break;
            case State::FINAL_DESCENT:
                if(in.alt <= cfg_.touchdown_alt + 0.05)
                {
                    go_land("到达末段高度,转 PX4 LAND", false);
                    servo_on = false;
                }
                else if(now - state_enter_sec_ > cfg_.final_descent_timeout)
                {
                    go_land("末段下降超时,就地转 PX4 LAND", true);
                    servo_on = false;
                }
                else if(marker_detected_)
                {
                    servo_on = true;
                    descend = true;
                }
                else
                {
                    servo_on = false;
                }
                break;
            case State::LAND:
                if(!in.armed)
                {
                    out.log_text = "已落地并上锁";
                    out.log_error = false;
                    transition_to(State::DONE, now, out);
                    out.event = Event::LANDED_AND_DISARMED;
                    out.report_handoff = !handoff_reported_;
                    handoff_reported_ = true;
                }
                else if(now - state_enter_sec_ > 30.0 &&
                        (last_land_timeout_log_sec_ < 0.0 || now - last_land_timeout_log_sec_ >= 5.0))
                {
                    last_land_timeout_log_sec_ = now;
                    out.log_text = "降落超时,继续等待(不退出)";
                    out.event = Event::WARN_LAND_TIMEOUT;
                }
                break;
            case State::DONE:
                if(now - state_enter_sec_ > 2.0 && !in.armed)
                {
                    out.shutdown_node = true;
                    out.event = Event::TASK_SHUTDOWN;
                }
                else if(in.armed && now - state_enter_sec_ > 2.0 &&
                        (last_done_log_sec_ < 0.0 || now - last_done_log_sec_ >= 1.0))
                {
                    last_done_log_sec_ = now;
                    out.log_text = "任务结束但仍在解锁状态,等待上锁";
                    out.event = Event::WARN_DONE_ARMED;
                }
                else if(out.log_text.empty() &&
                        (last_done_log_sec_ < 0.0 || now - last_done_log_sec_ >= 1.0))
                {
                    last_done_log_sec_ = now;
                    out.log_text = "任务结束";
                }
                break;
        }
    }

    // 下降阶段高度积分：只在真正允许下降的拍更新目标高度。
    if(descend && recovery_ == Recovery::INACTIVE)
    {
        const bool final_phase = (state_ == State::FINAL_DESCENT);
        const double rate = final_phase ? cfg_.final_descend_rate : cfg_.descend_rate;
        const double floor_alt = final_phase ? cfg_.touchdown_alt : cfg_.land_alt;
        target_altitude_ = std::max(target_altitude_ - rate * dt, floor_alt);
        if(out.log_text.empty() &&
           (last_descend_log_sec_ < 0.0 || now - last_descend_log_sec_ >= 1.0))
        {
            last_descend_log_sec_ = now;
            const double err = has_processed_pose_ ?
                std::hypot(last_world_x_ - in.odom_x, last_world_y_ - in.odom_y) : 0.0;
            out.log_text = fmt3(final_phase ?
                "末段下降: 当前高度 %.2f, 目标高度 %.2f, 跟踪误差 %.1f cm" :
                "下降中: 当前高度 %.2f, 目标高度 %.2f, 跟踪误差 %.1f cm",
                in.alt, target_altitude_, err * 100.0);
        }
    }

    // ===== Step 6: 组装动作与 setpoint =====
    out.request_offboard = (state_ == State::OFFBOARD_REQ);
    out.request_arm = (state_ == State::ARM_REQ);
    out.request_land = (state_ == State::LAND && !in.auto_land_mode);
    out.request_disarm = false;
    out.disarm_visual_fallback = false;
    if(state_ == State::LAND && in.armed)
    {
        const bool close_fallback = SafetyPolicy::allow_land_close_fallback(
            now, state_enter_sec_, land_close_sec_, in.alt, cfg_);
        if(close_fallback)
        {
            out.request_disarm = true;
            out.disarm_visual_fallback = true;
        }
    }

    SetpointCmd sp;
    if(state_ == State::LAND || state_ == State::DONE || in.auto_land_mode)
    {
        sp.valid = false;
    }
    else if(servo_on)
    {
        if(!servo_started_)
        {
            servo_started_ = true;
            servo_start_sec_ = now;
            servo_start_x_ = in.odom_x;
            servo_start_y_ = in.odom_y;
            target_yaw_ = in.yaw;
            has_target_yaw_ = true;
        }
        const double el_ramp = now - servo_start_sec_;
        const double s = (el_ramp >= 1.0) ? 1.0 : smoothstep01(el_ramp);
        const double age = has_processed_pose_ ?
            std::max(0.0, now - last_obs_stamp_) : 0.0;
        const Target t = servo_.predict({in.odom_x, in.odom_y, in.odom_z, in.yaw},
                                        age, in.ground_z, target_altitude_);

        const double tx = servo_start_x_ + (t.tx - servo_start_x_) * s;
        const double ty = servo_start_y_ + (t.ty - servo_start_y_) * s;
        const double tvx = t.t_vx * s;
        const double tvy = t.t_vy * s;
        const double tax = t.t_ax * s;
        const double tay = t.t_ay * s;

        // 偏航：优先板姿态（板 +x = 车头方向），短时不可信时保持，超过 0.5s 才用速度方向兜底。
        const double t_speed = std::hypot(tvx, tvy);
        const bool board_ok = marker_detected_ && board_yaw_valid_;
        if(board_ok)
        {
            last_board_yaw_time_ = now;
            if(!has_target_yaw_)
            {
                target_yaw_ = in.yaw;
                has_target_yaw_ = true;
            }
            const double alpha = 1.0 - std::exp(-dt / 0.12);
            double dyaw = alpha * wrapPi(board_yaw_ned_ - target_yaw_);
            const double max_dyaw = 1.0 * dt;
            dyaw = std::max(-max_dyaw, std::min(max_dyaw, dyaw));
            target_yaw_ = wrapPi(target_yaw_ + dyaw);

            const double beta = 1.0 - std::exp(-dt / 0.20);
            target_yawspeed_ += beta * (board_yaw_rate_ - target_yawspeed_);
        }
        else if(marker_detected_ && has_target_yaw_ &&
                last_board_yaw_time_ > 0.0 && now - last_board_yaw_time_ < 0.5)
        {
            const double beta = 1.0 - std::exp(-dt / 0.25);
            target_yawspeed_ += beta * (0.0 - target_yawspeed_);
        }
        else if(el_ramp > 1.0 && marker_detected_ && t_speed > 0.05)
        {
            const double yaw_raw = std::atan2(tvy, tvx);
            if(!has_target_yaw_)
            {
                target_yaw_ = in.yaw;
                has_target_yaw_ = true;
            }
            const double alpha = 1.0 - std::exp(-dt / 0.30);
            target_yaw_ = wrapPi(target_yaw_ + alpha * wrapPi(yaw_raw - target_yaw_));
            const double v2 = tvx * tvx + tvy * tvy;
            double omega_raw = (tvx * tay - tvy * tax) / v2;
            omega_raw = std::max(-1.0, std::min(1.0, omega_raw));
            const double beta = 1.0 - std::exp(-dt / 0.25);
            target_yawspeed_ += beta * (omega_raw - target_yawspeed_);
        }
        else if(has_target_yaw_)
        {
            const double beta = 1.0 - std::exp(-dt / 0.25);
            target_yawspeed_ += beta * (0.0 - target_yawspeed_);
        }

        sp.valid = true;
        sp.x = tx;
        sp.y = ty;
        sp.z = in.ground_z - target_altitude_;
        sp.vx = tvx;
        sp.vy = tvy;
        sp.ax = tax;
        sp.ay = tay;
        sp.use_yaw = has_target_yaw_;
        if(has_target_yaw_)
        {
            sp.yaw = target_yaw_;
            sp.yawspeed = target_yawspeed_;
        }
        last_sp_x_ = tx;
        last_sp_y_ = ty;
    }
    else
    {
        // 搜索/重捕冻结/起飞等非伺服拍：保持上次水平目标，只更新高度目标，前馈清零。
        sp.valid = true;
        sp.x = last_sp_x_;
        sp.y = last_sp_y_;
        const bool grounded_pre_takeoff =
            state_ == State::WAIT || state_ == State::STREAM ||
            state_ == State::OFFBOARD_REQ || state_ == State::ARM_REQ;
        sp.z = grounded_pre_takeoff ? in.ground_z : (in.ground_z - target_altitude_);
        sp.vx = sp.vy = sp.ax = sp.ay = 0.0;
        if(recovery_ == Recovery::INACTIVE)
            target_yawspeed_ = 0.0;
        sp.use_yaw = has_target_yaw_ && !grounded_pre_takeoff;
        if(sp.use_yaw)
        {
            sp.yaw = target_yaw_;
            sp.yawspeed = 0.0;
        }
    }
    out.setpoint = sp;
    out.target_altitude = target_altitude_;
    out.handoff_error_m = handoff_error_m_;
    out.handoff_target_x = handoff_target_x_;
    out.handoff_target_y = handoff_target_y_;
    return out;
}

} // namespace px4_try
