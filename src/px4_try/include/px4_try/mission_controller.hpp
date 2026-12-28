#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "px4_try/vision_servo.hpp"

namespace px4_try {

// 单一所有权控制器：
//   - 主流程只有一个 state_（对外只通过 tick() 输入事实、输出动作）；
//   - 丢失恢复用正交的 recovery_ 子状态拦截，不把 REACQUIRE/LOST 混进主状态；
//   - 节点层只做 ROS 适配、TF 打包 VisualSample、执行输出，不再保存任务/控制业务状态。
enum class State {
    WAIT,
    STREAM,
    OFFBOARD_REQ,
    ARM_REQ,
    TAKEOFF,
    SEARCH,
    SEARCH_CLIMB,
    TRACK,
    DESCEND,
    HOLD,
    FINAL_DESCENT,
    LAND,
    DONE
};

enum class Recovery { INACTIVE, HOLD_WAIT, CLIMBING, SAFE_SEARCH };

// 节点层已经完成 TF/坐标转换的一帧视觉观测（纯 C++，不依赖 ROS 消息）。
struct VisualSample {
    double stamp_sec = 0.0;   // 图像时间戳（与节点时钟同源）
    double body_dx = 0.0;     // base_link FLU x
    double body_dy_frd = 0.0; // 机体系水平 y（FRD，右为正）
    double world_x = 0.0;     // local_origin ENU -> NED x
    double world_y = 0.0;     // local_origin ENU -> NED y
    double dist_3d = 0.0;     // 相机到板中心三维距离（m）
    double yaw_ned = 0.0;     // 板 +x 在 NED 下的偏航角
    bool yaw_valid = false;   // 板法向是否可信
};

// 控制器每拍需要的全部事实（不传“请切到某状态”这种指令）。
struct ControllerInput {
    double now_sec = 0.0;
    double odom_stale_sec = 0.0;   // 里程计连续断流秒数；0=正常
    bool offboard = false;
    bool armed = false;
    bool auto_land_mode = false;   // PX4 已处于 AUTO_LAND
    double odom_x = 0.0;
    double odom_y = 0.0;
    double odom_z = 0.0;
    double yaw = 0.0;              // 当前机体 NED yaw
    double ground_z = 0.0;         // 起飞点 NED z
    double alt = 0.0;              // 离起飞地面高度（m）
    std::vector<VisualSample> observations;   // 本拍新到、已就绪的视觉帧
};

enum class Event {
    NONE,
    LOG_TRANSITION,
    WARN_ODOM_PAUSE,
    RECOVER_ODOM_PAUSE,
    WARN_LAND_TIMEOUT,
    WARN_CLOCK_JUMP,
    WARN_DONE_ARMED,
    LANDED_AND_DISARMED,
    TASK_SHUTDOWN,
    REPORT_HANDOFF
};

struct SetpointCmd {
    bool valid = false;
    double x = 0.0, y = 0.0, z = 0.0;
    double vx = 0.0, vy = 0.0, ax = 0.0, ay = 0.0;
    bool use_yaw = false;
    double yaw = 0.0, yawspeed = 0.0;
};

struct ControllerOutput {
    bool publish_offboard_mode = true;   // 心跳始终发
    bool request_offboard = false;
    bool request_arm = false;
    bool request_land = false;
    bool request_disarm = false;
    bool disarm_visual_fallback = false; // true=近距视觉 3.5s 兜底上锁(打 WARN)
    bool shutdown_node = false;

    Event event = Event::NONE;
    State from_state = State::WAIT;
    State to_state = State::WAIT;
    std::string log_text;
    bool log_error = false;

    bool filter_reset = false;           // 本拍执行了 KF reset（先 reset 后喂观测）
    bool report_handoff = false;         // 进入 DONE 时报告转 LAND 那一刻误差
    double handoff_error_m = -1.0;
    double handoff_target_x = 0.0, handoff_target_y = 0.0;
    double target_altitude = 0.0;

    SetpointCmd setpoint;
};

// 控制器配置 = 原任务参数 + 起飞高度/断流阈值（后续仍由节点从 ROS 参数/YAML 映射）。
struct ControllerConfig {
    double takeoff_height = 3.0;
    double search_timeout = 5.0;
    double arrive_dist = 0.1;
    double align_hold_time = 2.0;
    double align_timeout = 20.0;
    double retry_height = 0.5;
    int max_retries = 3;
    double research_timeout = 1.0;
    int capture_confirm_frames = 3;
    double search_climb_timeout = 5.0;
    double descend_rate = 0.3;
    double land_alt = 1.2;
    double descent_timeout = 20.0;
    double hold_duration = 2.0;
    double hold_timeout = 20.0;
    bool final_descent = true;
    double final_descend_rate = 0.2;
    double touchdown_alt = 0.20;
    double final_lost_timeout = 0.5;
    double final_descent_timeout = 15.0;
    double lost_hold_time = 0.5;
    double lost_retry_timeout = 3.0;
    double reacquire_total_timeout = 15.0;
    double reacquire_climb_timeout = 5.0;
    double close_land_dist = 0.40;
    int reacquire_confirm_frames = 3;
    double retry_alt = 2.0;
    double marker_stale_timeout = 0.5;
    double odom_stale_timeout = 0.5;
    double odom_lost_land_timeout = 3.0;
};

class MissionController {
public:
    MissionController(const ControllerConfig& cfg = {}, const VisionServoParams& servo_params = {});

    // 唯一 tick 入口：先输入事实 → 输出动作；内部顺序固定，副作用集中。
    ControllerOutput tick(const ControllerInput& in);

    State state() const { return state_; }
    Recovery recovery() const { return recovery_; }
    double target_altitude() const { return target_altitude_; }
    double state_enter_time() const { return state_enter_sec_; }
    double align_budget_start_time() const { return align_budget_start_sec_; }

    void set_servo_params(const VisionServoParams& p) { servo_.set_params(p); }

    // 视觉时间戳大幅回跳（仿真重置/回放）：丢弃视觉流状态，不改变任务状态。
    void reset_vision_stream();

private:
    // 唯一修改 state_ 的入口：集中做 entry 初始化，避免散落在 switch 各分支。
    void transition_to(State s, double now, ControllerOutput& out);

    void reset_median();
    void push_median(double d);
    double median_dist() const;
    bool alt_reached(double alt, double target) const;
    bool in_mission_state() const;
    bool is_mission_phase() const;
    bool recovery_allowed() const;
    double update_clock_and_pause_(const ControllerInput& in, ControllerOutput& out);
    void capture_handoff(const ControllerInput& in);
    void update_confirm_frames_(int &count, double &last_stamp,
                                const std::vector<VisualSample>& new_obs,
                                bool marker_fresh) const;
    void start_recovery(Recovery r, double now, bool climbed);
    void finish_recovery(const ControllerInput& in, ControllerOutput& out);

    ControllerConfig cfg_;
    VisionServo servo_;

    State state_ = State::WAIT;
    Recovery recovery_ = Recovery::INACTIVE;
    double state_enter_sec_ = 0.0;
    double last_tick_sec_ = -1.0;

    double target_altitude_ = 3.0;
    int retry_count_ = 0;
    bool climb_reached_ = false;

    // 正交恢复状态
    double recovery_start_sec_ = 0.0;      // reacquire_total_timeout 起点（不因间歇帧刷新）
    double recovery_phase_enter_sec_ = 0.0;
    bool recovery_climbed_ = false;
    bool recovery_reached_safe_ = false;
    int recovery_confirm_ = 0;
    double recovery_last_confirm_stamp_ = -1.0;  // 上一确认帧时间戳，用于判断“连续帧”
    int capture_confirm_ = 0;                    // SEARCH/SEARCH_CLIMB 首次捕获连续确认计数
    double capture_last_confirm_stamp_ = -1.0;
    double last_detected_sec_ = 0.0;

    // 视觉/滤波状态
    bool has_processed_pose_ = false;
    bool marker_detected_ = false;
    double last_obs_stamp_ = -1.0;
    double last_kf_stamp_ = -1.0;
    double last_world_x_ = 0.0, last_world_y_ = 0.0;
    double last_dist_3d_ = 1e9;
    double land_close_sec_ = -1.0;

    // 中值窗口
    double dist_buf_[3] = {0.0, 0.0, 0.0};
    int dist_idx_ = 0;
    int dist_n_ = 0;

    double align_start_sec_ = 0.0;
    double align_budget_start_sec_ = 0.0;  // 对准总超时起点：仅首次捕获重置，恢复重入不重置
    bool aligning_ = false;

    // 断流暂停补偿
    bool was_paused_ = false;
    double pause_start_sec_ = 0.0;

    // 伺服输出/启动平滑
    bool servo_started_ = false;
    double servo_start_sec_ = 0.0;
    double servo_start_x_ = 0.0, servo_start_y_ = 0.0;
    double last_sp_x_ = 0.0, last_sp_y_ = 0.0;
    bool position_initialized_ = false;

    // 偏航跟踪
    bool has_target_yaw_ = false;
    double target_yaw_ = 0.0;
    double target_yawspeed_ = 0.0;
    bool board_yaw_valid_ = false;
    double board_yaw_ned_ = 0.0;
    double board_yaw_rate_ = 0.0;
    double board_yaw_prev_ = 0.0;
    double board_yaw_prev_stamp_ = 0.0;
    bool has_board_yaw_prev_ = false;
    double last_board_yaw_time_ = -1.0;

    // LAND / 落点报告
    bool handoff_captured_ = false;
    bool handoff_reported_ = false;
    double handoff_error_m_ = -1.0;
    double handoff_target_x_ = 0.0, handoff_target_y_ = 0.0;

    // 低频日志节流
    double last_climb_log_sec_ = -1.0;
    double last_descend_log_sec_ = -1.0;
    double last_track_log_sec_ = -1.0;
    double last_done_log_sec_ = -1.0;
    double last_land_timeout_log_sec_ = -1.0;
};

} // namespace px4_try
