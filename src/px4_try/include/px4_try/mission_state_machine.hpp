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
    bool raise = false;            // 本拍是否需要升高,由节点层决定升高高度
    bool descend = false;          // 本拍是否需要下降,由节点层决定下降高度
    bool climb_to_safe = false;    // 本拍是否需要爬到安全重捕高度
    bool reset_filter = false;     // 重捕成功,节点应重置滤波器并平滑接入
};
struct MissionConfig{
    double search_timeout = 5.0;    //每个高度的搜索窗口,超时则升高重试;重试用完仍没找到则任务失败
    double arrive_dist = 0.1;       // 对准误差小于arrive_dist时认为对准成功
    double align_hold_time = 2.0;   // 连续稳定对准这么久才开始下降,防止单帧偶然满足阈值
    double align_timeout = 20.0;    //进入TRACKING后的对准总预算(s),不因短暂达标重置;超时仍未稳定对准则FAILED并受控转LAND;<=0关闭
    double lost_timeout = 3.0;      //标记丢失后,在lost_timeout内重新捕获则继续任务,否则任务失败
    double retry_height = 0.5;      // 每次升高时的高度增量
    int max_retries = 3;            // 超过最大重试次数则任务失败
    double research_timeout = 1.0;  //到位后在这一高度上搜索的时长,不含爬升时间
    double descend_rate = 0.3;      //下降速度(m/s)
    double land_alt = 1.2;          // 下降到这个可见高度后停止下降,转入低空保持跟踪
    double descent_timeout = 20.0;  // 下降阶段兜底超时
    double hold_duration = 2.0;    // 低空保持跟踪多久后进入末段下降;0表示一直保持,不自动落地
    double hold_timeout = 20.0;    // 低空保持等待末段下降的超时(s),<=0 关闭；仅在 final_descent && hold_duration>0 时生效
    bool final_descent = true;     // 是否在低空保持后继续末段下降,一直跟到接近板面再交 PX4 LAND
    double final_descend_rate = 0.2;   // 末段下降速度(m/s),比高空下降更慢
    double touchdown_alt = 0.20;   // 末段降到这个高度(m,相对起飞地面)交给 PX4 LAND 触地
    double final_lost_timeout = 0.5;   // 末段丢失视觉后继续盲降的容忍时间(s)
    double final_descent_timeout = 15.0; // 末段下降兜底超时(s)
    double lost_hold_time = 0.5;       // 短时丢帧冻结等待时间(s)
    double lost_retry_timeout = 3.0;   // 丢失超过此时间后进入爬升/安全兜底(s);到达安全高度后也作为搜索窗口(s)
    double reacquire_total_timeout = 15.0; // REACQUIRE 总超时(s),不因间歇检测刷新,防止无限悬停
    double reacquire_climb_timeout = 5.0;  // 爬升到安全高度的超时(s)
    double close_land_dist = 0.4;      // 末段最后视觉距离小于此值才允许就近转LAND(m)
    int reacquire_confirm_frames = 3;  // 重捕需要连续确认的帧数
    double retry_alt = 2.0;            // 重捕安全高度(m,相对起飞地面)
};
// SEARCHING --搜索超时--> RESEARCH(升高) --到位--> 在 RESEARCH 里重新计满窗口
// TRACKING <-> LOST;DONE / FAILED 由本状态机返回
// 本状态机只在飞行状态机处于 MISSION 时被 tick;进入 LAND 后自然不再推进。
class MissionStateMachine {
public:
    enum class State { SEARCHING, TRACKING, DESCENDING, HOLD, FINAL_DESCENT, REACQUIRE, RESEARCH, LOST };

    // 输入:本拍是否检测到标记、到标记的水平距离(m)、离地高度(m),当前时间(秒)、
    //      检测序号、是否已到达目标高度(由节点层算好传入)
    MissionOutput tick(bool detected, double dist, double alt, double now,
        uint32_t sample_id, bool alt_reached, bool contact, double last_seen_dist, const MissionConfig& cfg);

    // 飞行状态机 start_mission 上升沿调用(节点层只触发一次开始)。
    void start_search(double now) { set(State::SEARCHING, now); }
    // 数据断流恢复后调用:当前观察窗口从此刻重算,断流时长不计入超时预算。
    // 没有这一步的话,断流 6 秒恢复后 el 直接跳 6 秒,搜索窗口(5s)会立刻
    // 判成"搜索超时"去升高,而那段时间画面根本没在推进,纯属误判。
    void rebase(double now) { enter_time_ = now; aligning_ = false; reacquire_count_ = 0; reacquire_start_time_ = now; }
    State state() const { return state_; };

private:
    // 内部唯一状态迁移入口;外部不再直接指定任务状态。
    void set(State s, double now);
    State state_ = State::SEARCHING;
    double median_dist() const;                 //中值滤波,来提高无人机降落的稳定性
    void update_dist_sample(double dist, uint32_t sample_id); // 用新检测样本更新中值窗口
    int dist_idx_ = 0;
    bool has_sample_ = false;
    uint32_t last_sample_ = 0;
    double dist_buf_[3] = {0.0, 0.0, 0.0};      //滤波3值
    int dist_n_ = 0;                            //
    double enter_time_ = 0.0;                   //当前观察窗口的起点
    double align_start_time_ = 0.0;             //连续满足对准误差阈值的起点
    bool aligning_ = false;                     //是否正在累计稳定对准时间
    int try_count_ = 0;                         //已升高次数,只在 SEARCHING / RESEARCH 的超时分支递增
    bool reached_edge_ = false;                 //上一拍是否已到位,用于检测上升沿
    double last_detected_time_ = 0.0;           //最后一次检测到标记的时刻
    int reacquire_count_ = 0;                   //重捕连续确认计数
    uint32_t last_reacquire_sample_ = 0;        //重捕计数对应的检测序号
    bool reacquire_climbed_ = false;            //本次重捕是否已经请求爬升
    bool reacquire_reached_safe_ = false;       //本次重捕是否已到达安全高度(到达后重新计搜索窗口)
    double reacquire_start_time_ = 0.0;         //进入 REACQUIRE 的总超时起点(不因间歇检测刷新)
};

} // namespace px4_try
