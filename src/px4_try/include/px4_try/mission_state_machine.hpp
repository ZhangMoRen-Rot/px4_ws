#pragma once
#include <cstdint>
namespace px4_try {

// 视觉状态机只报告结果,飞行状态去哪由飞行状态机决定
enum class MissionResult { RUNNING, DONE, FAILED };

struct MissionOutput {
    MissionResult result = MissionResult::RUNNING;
    bool servo = false;            // 本拍是否需要重算伺服目标点
    const char* log = nullptr;     // 状态切换/错误提示,由节点层打印
    bool error = false;            // log 按 ERROR 级打印
};
struct MissionConfig{
    double search_timeout = 5.0;
    double arrive_dist = 0.1;
    double align_timeout = 20.0;
    double lost_timeout = 3.0;
};
// SEARCHING -> TRACKING -> (LOST -> TRACKING)* -> 返回结果
// LANDING 由外部(飞行状态机)切入,本状态机不再推进
class MissionStateMachine {
public:
    enum class State { SEARCHING, TRACKING, LOST, LANDING };

    // 输入:本拍是否检测到标记、到标记的水平距离(m)、当前时间(秒)
    MissionOutput tick(bool detected, double dist, double now, 
        uint32_t sample_id,const MissionConfig& cfg);

    // 外部强制切状态(飞行状态机开始/结束任务时用)
    void set(State s, double now);
    State state() const { return state_; }

private:
    State state_ = State::SEARCHING;
    double median_dist() const; //中值滤波,来提高无人机降落的稳定性
    int dist_idx_ = 0;
    bool has_sample_ = false;
    uint32_t last_sample_ = 0;
    double dist_buf_[3] = {0.0, 0.0, 0.0}; //滤波3值
    int dist_n_ = 0;
    double enter_time_ = 0.0;

};

} // namespace px4_try
