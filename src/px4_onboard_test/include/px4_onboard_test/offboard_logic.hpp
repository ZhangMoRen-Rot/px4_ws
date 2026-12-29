#pragma once

// 纯逻辑 Offboard 测试状态机 (不依赖 ROS), 便于 gtest 单独测试.
// 实际节点只负责收发 ROS 话题, 每拍调用 tick() 拿动作.

#include <string>

namespace px4_onboard_test {

enum class LogicState {
    WAIT,          // 等定位(光流+测距)有效
    STREAM,        // 先发 1s offboard 心跳和 setpoint
    OFFBOARD_REQ,  // 请求切 OFFBOARD
    ARM_REQ,       // 请求解锁
    TAKEOFF,       // 爬升到 takeoff_height
    HOVER,         // 悬停 hover_time
    LAND,          // 发 PX4 LAND, 等触地上锁
    DONE           // 结束
};

struct LogicInput {
    double now_sec = 0.0;
    bool has_position = false;         // 收到新鲜里程计且 xy_valid && z_valid
    bool status_fresh = false;         // vehicle_status 仍在刷新 (未断流)
    bool heading_ok = false;           // heading_good_for_control (仅信息, 地面为 false 不能作门槛)
    bool offboard_active = false;      // status 新鲜且 nav_state == OFFBOARD
    bool land_mode_active = false;     // status 新鲜且 nav_state == AUTO_LAND
    bool pilot_override = false;       // status 新鲜且飞手切入手动类模式 (MANUAL/ALTCTL/POSCTL/STAB/ACRO)
    bool armed = false;                // status 新鲜且 arming_state == ARMED
    double alt = 0.0;                  // 离起飞点高度 (m, 向上为正)
};

struct LogicOutput {
    bool publish_heartbeat = false;    // 是否发 OffboardControlMode (offboard 要求 >=2Hz)
    bool publish_setpoint = false;     // 是否发 TrajectorySetpoint
    double setpoint_alt = 0.0;         // 目标相对地面高度 (m, 向上为正)
    bool send_land = false;            // 是否发 NAV_LAND (LAND 且未确认进入 AUTO_LAND 时每拍为 true, 节点按 200ms 节流)
    bool finished = false;             // DONE 且保持 done_hold 后节点退出
};

class OffboardLogic {
public:
    struct Config {
        double takeoff_height = 1.5;
        double hover_time = 5.0;
        double stream_time = 1.0;    // 从 WAIT->STREAM 进入后开始计
        double offboard_timeout = 6.0;
        double arm_timeout = 8.0;
        double takeoff_timeout = 20.0;
        double land_timeout = 25.0;
        double done_hold = 2.0;
        double position_loss_timeout = 0.5;  // 定位连续失效多久触发保护
        double mode_loss_timeout = 0.5;      // 空中 OFFBOARD 模式/状态遥测连续丢失多久触发保护
        double max_altitude = 3.0;           // 相对地面最大允许高度
        // PX4 v1.14.4 默认 uXRCE-DDS 不桥接 vehicle_land_detected, 用
        // "已上锁 && 高度接近地面" 作为落地判据; 高于此高度上锁视为异常.
        double landed_max_alt = 0.5;
    };

    OffboardLogic() = default;
    explicit OffboardLogic(const Config &cfg) : cfg_(cfg) {}

    LogicState state() const { return state_; }
    bool failed() const { return failed_; }
    bool success() const { return success_; }
    const std::string &failure_reason() const { return failure_reason_; }
    void reset(const LogicInput &in, const Config &cfg);

    // 每拍调用; 节点按返回值发布心跳/setpoint/NAV_LAND.
    LogicOutput tick(const LogicInput &in);

    // 进入新状态后的第一拍为 true, 节点据此发送一次性命令(切模式/解锁).
    // 进入时置位, 读取一次后清除.
    bool request_offboard() { return take(&pending_offboard_); }
    bool request_arm() { return take(&pending_arm_); }

private:
    Config cfg_{};
    LogicState state_ = LogicState::WAIT;
    double state_enter_ = 0.0;
    bool pending_offboard_ = false;
    bool pending_arm_ = false;
    bool failed_ = false;
    bool success_ = false;
    std::string failure_reason_;
    double last_pos_ok_sec_ = -1.0;
    double last_offboard_ok_sec_ = -1.0;
    double last_status_ok_sec_ = -1.0;

    void enter(LogicState s, double now);
    void fail(const char *reason, double now);
    void start_land(const char *reason, double now);
    static bool take(bool *flag) { const bool v = *flag; *flag = false; return v; }
};

}  // namespace px4_onboard_test
