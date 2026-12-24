#include "px4_try/mission_state_machine.hpp"

namespace px4_try {

void MissionStateMachine::set(State s, double now)
{
    state_ = s;
    enter_time_ = now;
    aligning_ = false;
    if (s == State::REACQUIRE)
    {
        reacquire_count_ = 0;
        last_reacquire_sample_ = 0;
        reacquire_climbed_ = false;
        reacquire_reached_safe_ = false;
        reacquire_start_time_ = now;
    }
}
double MissionStateMachine::median_dist() const
{
    if(dist_n_ == 0)return 1e9;
    if(dist_n_ == 1)return dist_buf_[0];
    if(dist_n_ == 2)return 0.5 * (dist_buf_[0] + dist_buf_[1]);
    const double x = dist_buf_[0], y = dist_buf_[1], z = dist_buf_[2];
    if((x<=y && y<=z) || (z<=y && y <=x)) return y;
    if((y<=x && x<=z) || (z<=x && x <=y)) return x;
    return z;
}

void MissionStateMachine::update_dist_sample(double dist, uint32_t sample_id)
{
    if(!has_sample_ || sample_id != last_sample_) // 每个新检测帧只更新一次中值窗口
    {
        last_sample_ = sample_id;
        has_sample_ = true;
        dist_buf_[dist_idx_] = dist;
        dist_idx_ = (dist_idx_ + 1) % 3;
        if(dist_n_ < 3) ++dist_n_;
    }
}

MissionOutput MissionStateMachine::tick(bool detected, double dist, double alt, double now, uint32_t sample_id, bool alt_reached, bool contact, double last_seen_dist, const MissionConfig& cfg)
{
    MissionOutput out;
    if(state_ == State::RESEARCH && alt_reached && !reached_edge_) enter_time_ = now;  //上升沿触发
    reached_edge_ = alt_reached;
    if(detected) last_detected_time_ = now;                                            //如果检测到标记,更新最后一次检测到标记的时刻
    const double el = now - enter_time_;
    switch (state_)
    {
        case State::SEARCHING:
            if (detected)
            {
                set(State::TRACKING, now);
                out.servo = true;
                out.log = "捕获标记,开始对准";
            }
            else if (el > cfg.search_timeout)
            {
                if(try_count_ < cfg.max_retries)
                {
                    ++try_count_;
                    set(State::RESEARCH, now);
                    out.raise = true;
                    out.log = "搜索超时,画面里没有标记,准备升高";
                }
                else
                {
                    out.result = MissionResult::FAILED;
                    out.error = true;
                    out.log = "搜索超时,画面里没有标记,超过最大重试次数";
                }
            }
            break;
        case State::TRACKING:
            if (!detected)
            {
                aligning_ = false;
                if (now - last_detected_time_ > cfg.lost_hold_time)
                {
                    set(State::REACQUIRE, now);
                    out.log = "追踪中丢失,保持高度等待重捕";
                }
            }
            else                                              //设定中值滤波来提高无人机降落的稳定性,避免因为单帧误差过大而导致无人机频繁升高/下降
            {
                update_dist_sample(dist, sample_id);
                out.servo = true;
                if (median_dist() < cfg.arrive_dist)
                {
                    // 连续稳定在误差阈值内才下降:单帧/单次中值偶然满足阈值不触发,
                    // 避免跟踪目标还在摆动时过早降低高度。
                    if (!aligning_)
                    {
                        aligning_ = true;
                        align_start_time_ = now;
                    }
                    else if (now - align_start_time_ >= cfg.align_hold_time)
                    {
                        set(State::DESCENDING, now);
                        out.descend = true;
                        out.servo = true;
                        out.log = "跟踪稳定,开始下降并保持跟踪";
                    }
                }
                else
                {
                    aligning_ = false;
                    if (cfg.align_timeout > 0.0 && el > cfg.align_timeout)
                    {
                        out.result = MissionResult::FAILED;
                        out.error = true;
                        out.log = "对准超时,误差仍大于阈值,任务失败";
                    }
                }
            }
            break;
        case State::LOST:
            if (detected)
            {
                set(State::TRACKING, now);
                out.servo = true;
                out.log = "重新捕获标记";
            }
            else if (el > cfg.lost_timeout)
            {
                out.result = MissionResult::FAILED;
                out.error = true;
                out.log = "丢失超过 3 秒,放弃对准";
            }
            break;
        case State::REACQUIRE:
        {
            // REACQUIRE 总超时从进入该状态开始累计，不因间歇性检测帧刷新：
            // 否则“偶尔来一帧、但凑不满连续确认帧”会让飞机无限悬停。
            if (cfg.reacquire_total_timeout > 0.0 &&
                (now - reacquire_start_time_) > cfg.reacquire_total_timeout)
            {
                out.result = MissionResult::DONE;
                out.error = true;
                out.log = "重捕总超时,转安全降落";
                break;
            }

            // 到达安全高度的上升沿：把搜索窗口从这里重新计时，
            // 不能把爬升时间算进搜索时间，否则爬得慢一点刚到就判失败。
            if (reacquire_climbed_ && !reacquire_reached_safe_ && alt_reached)
            {
                reacquire_reached_safe_ = true;
                enter_time_ = now;
                out.log = "到达安全高度,开始重捕搜索";
            }

            if (detected)
            {
                if (sample_id != last_reacquire_sample_)
                {
                    last_reacquire_sample_ = sample_id;
                    ++reacquire_count_;
                }
                if (reacquire_count_ >= cfg.reacquire_confirm_frames)
                {
                    // 重捕成功:清掉旧中值滤波样本,回 TRACKING 重新对准;
                    // 节点收到 reset_filter 后会重置 KF 并做 1s 平滑接入.
                    has_sample_ = false;
                    dist_n_ = 0;
                    dist_idx_ = 0;
                    aligning_ = false;
                    set(State::TRACKING, now);
                    out.servo = true;
                    out.reset_filter = true;
                    out.log = "重新捕获标记,重置滤波器并平滑接入";
                }
                break;
            }
            reacquire_count_ = 0;

            if (!reacquire_climbed_)
            {
                if (now - last_detected_time_ > cfg.lost_retry_timeout)
                {
                    if (alt < cfg.retry_alt - 0.05)
                    {
                        reacquire_climbed_ = true;
                        reacquire_reached_safe_ = false;
                        enter_time_ = now;
                        out.climb_to_safe = true;
                        out.log = "重捕超时,爬升到安全高度继续搜索";
                    }
                    else
                    {
                        out.result = MissionResult::DONE;
                        out.error = true;
                        out.log = "重捕超时,转安全降落";
                    }
                }
            }
            else if (!reacquire_reached_safe_)
            {
                // 已请求爬升但还没到位：用独立爬升超时，不要求 alt_reached
                if (cfg.reacquire_climb_timeout > 0.0 &&
                    (now - enter_time_) > cfg.reacquire_climb_timeout)
                {
                    out.result = MissionResult::DONE;
                    out.error = true;
                    out.log = "爬升重捕超时,转安全降落";
                }
            }
            else
            {
                // 到达安全高度后固定搜索 lost_retry_timeout 秒；
                // 期间即使偶尔检测到但不满足连续确认帧，也按 enter_time_ 到期退出。
                if ((now - enter_time_) > cfg.lost_retry_timeout)
                {
                    out.result = MissionResult::DONE;
                    out.error = true;
                    out.log = "重新捕获失败,转安全降落";
                }
            }
            break;
        }
        case State::RESEARCH:
            if(detected)
            {
                set(State::TRACKING, now);
                out.log = "成功初次捕获标记,开始对准";
                out.servo = true;
            }
            else if(alt_reached && el > cfg.research_timeout)
            {
                if(try_count_ < cfg.max_retries)
                {
                    ++try_count_;
                    out.raise = true;
                }
                else
                {
                    out.result = MissionResult::FAILED;
                    out.error = true;
                    out.log = "升高后仍未捕获标记,失败";
                }
            }
            break;
        case State::DESCENDING:
            if (!detected)
            {
                if (now - last_detected_time_ > cfg.lost_hold_time)
                {
                    set(State::REACQUIRE, now);
                    out.log = "下降中丢失,暂停下降等待重捕";
                }
                break;
            }
            update_dist_sample(dist, sample_id);
            // 实际高度有少量稳态误差,允许到 land_alt 上方 5cm 就认为到位;
            // 节点层同时把目标高度钳在 land_alt,不会继续往下压。
            if(alt <= cfg.land_alt + 0.05)
            {
                set(State::HOLD, now);
                out.servo = true;
                out.log = "到达可见高度,保持低空跟踪";
            }
            else if(el > cfg.descent_timeout)
            {
                out.result = MissionResult::DONE;
                out.error = true;
                out.log = "下降超时,就地落地";
            }
            else
            {
                out.descend = true;
                out.servo = true;
            }
            break;
        case State::HOLD:
            if (!detected)
            {
                if (now - last_detected_time_ > cfg.lost_hold_time)
                {
                    set(State::REACQUIRE, now);
                    out.log = "低空跟踪丢失,保持高度等待重捕";
                }
                break;
            }
            update_dist_sample(dist, sample_id);
            // 先低空稳定保持一小段时间;到点且水平误差仍在阈值内才进入末段下降。
            // 这样末段下降前确认视觉稳定,而不是一进入 HOLD 就急着往板面压。
            // 中值窗口必须在 DESCENDING/HOLD 也持续更新，否则会用下降前的旧值
            // 误判低空误差；同时增加 hold_timeout，避免误差持续偏大时无限悬停。
            if(cfg.final_descent && cfg.hold_duration > 0.0)
            {
                if(el > cfg.hold_duration && median_dist() < cfg.arrive_dist)
                {
                    set(State::FINAL_DESCENT, now);
                    out.descend = true;
                    out.servo = true;
                    out.log = "低空跟踪稳定,开始末段下降";
                }
                else if(el > cfg.hold_duration && cfg.hold_timeout > 0.0 &&
                        el > cfg.hold_timeout)
                {
                    out.result = MissionResult::DONE;
                    out.error = true;
                    out.log = "低空保持超时,误差仍未稳定,转安全降落";
                }
                else
                {
                    out.servo = true;
                }
            }
            else
            {
                // hold_duration=0 或 final_descent=false 表示有意永久低空保持跟踪
                out.servo = true;
            }
            break;
        case State::FINAL_DESCENT:
            // 末段继续跟踪下降到接近板面;检测到触地或到达 touchdown_alt 后
            // 返回 DONE,由飞行状态机切 LAND 交给 PX4 完成触地上锁。
            if(contact)
            {
                out.result = MissionResult::DONE;
                out.servo = detected;
                out.log = "末段检测到触地,转 PX4 LAND";
            }
            else if(alt <= cfg.touchdown_alt + 0.05)
            {
                out.result = MissionResult::DONE;
                out.servo = true;
                out.log = "到达末段高度,转 PX4 LAND";
            }
            else if(!detected)
            {
                if(now - last_detected_time_ > cfg.final_lost_timeout)
                {
                    if(last_seen_dist > 0.0 && last_seen_dist < cfg.close_land_dist)
                    {
                        out.result = MissionResult::DONE;
                        out.log = "末段丢失视觉且已接近板面,转 PX4 LAND";
                    }
                    else
                    {
                        set(State::REACQUIRE, now);
                        reacquire_climbed_ = true;
                        out.climb_to_safe = true;
                        out.log = "末段丢失视觉且距离较远,爬升重捕";
                    }
                }
                // 短时丢帧:保持最后目标水平位置和高度,不继续下降
            }
            else if(el > cfg.final_descent_timeout)
            {
                out.result = MissionResult::DONE;
                out.error = true;
                out.log = "末段下降超时,就地转 PX4 LAND";
            }
            else
            {
                out.descend = true;
                out.servo = true;
            }
            break;
        case State::LANDING:
            break;
    }
    return out;
}

} // namespace px4_try
