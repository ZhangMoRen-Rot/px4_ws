#pragma once

namespace px4_try {

enum class FlightState { WAIT, STREAM, OFFBOARD_REQ, ARM_REQ, TAKEOFF, MISSION, LAND, DONE };

// 节点层把 px4 消息翻译成这组纯值,状态机不接触 px4_msgs
struct FlightInput {
    bool offboard;           // nav_state == NAVIGATION_STATE_OFFBOARD
    bool armed;              // arming_state == ARMING_STATE_ARMED
    bool mission_done;       // 视觉状态机本拍结果
    bool mission_failed;
    double pos_z;            // NED
    double ground_z;
    double target_altitude;
    double now;              // 秒
};

struct FlightOutput {
    FlightState state = FlightState::WAIT;
    bool entered = false;            // 本拍是否发生迁移
    const char* log = nullptr;       // 迁移日志,节点层打印
    bool error = false;
    bool start_mission = false;      // 视觉状态机应 reset 到 SEARCHING
    bool end_mission = false;        // 视觉状态机应切 LANDING
    const char* mission_log = nullptr;
    bool shutdown = false;
};

// 只做迁移判断。周期指令发送(offboard/arm/land)留在节点层,
// 因为节流和消息组装是通信职责,不是状态职责。
class FlightStateMachine {
public:
    FlightOutput tick(const FlightInput& in);
    FlightState state() const { return state_; }
    double enter_time() const { return enter_time_; }   // 节点层做超时告警用

private:
    void enter(FlightState s, double now);
    FlightState state_ = FlightState::WAIT;
    double enter_time_ = 0.0;
};

} // namespace px4_try
