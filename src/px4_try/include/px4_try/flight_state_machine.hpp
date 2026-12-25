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
    double odom_stale_sec = 0.0;          // 里程计已连续断流秒数;0 表示正常
    double odom_lost_land_timeout = 3.0;  // 断流超过该时长且已解锁则强制降落
};

struct FlightOutput {
    const char* log = nullptr;       // 迁移日志,节点层打印
    bool error = false;
    bool start_mission = false;      // 视觉状态机应 reset 到 SEARCHING
    bool end_mission = false;        // 任务结束事件;节点打印日志,视觉状态机不再单独切状态
    const char* mission_log = nullptr;
    bool shutdown = false;
    bool force_land_event = false;   // 由断流守卫触发强降的当拍事件(用于清节流/立即发 LAND)
    bool publish_setpoint = true;    // 本拍是否允许发布 setpoint;断流冻结时为 false
};

// 只做迁移判断。周期指令发送(offboard/arm/land)留在节点层,
// 因为节流和消息组装是通信职责,不是状态职责。
class FlightStateMachine {
public:
    FlightOutput tick(const FlightInput& in);
    FlightState state() const { return state_; }
    double enter_time() const { return enter_time_; }   // 节点层做超时告警用
    // 数据断流恢复后调用:把当前状态的超时预算从此刻重算。
    // 状态机的超时都是 (now - enter_time_) 算的。断流那几秒如果留在 enter_time_ 里,
    // 恢复后会一次性跳表——比如爬升的 20s 预算凭空少掉一半,可能误触发"爬升超时,直接降落"。
    // 断流期间飞机本来就不受控,这段时间不该算进状态机的账,所以把起点挪到恢复时刻。
    // 当前实现是重置当前窗口总预算;精确扣除断流时长留待方案2再评估。
    void rebase(double now) { enter_time_ = now; }

private:
    void enter(FlightState s, double now);
    FlightState state_ = FlightState::WAIT;
    double enter_time_ = 0.0;
};

} // namespace px4_try
