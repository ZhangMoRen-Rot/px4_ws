#include "px4_try/mission_state_machine.hpp"

namespace px4_try {

void MissionStateMachine::set(State s, double now)
{
    state_ = s;
    enter_time_ = now;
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

MissionOutput MissionStateMachine::tick(bool detected, double dist, double alt, double now, uint32_t sample_id, bool alt_reached,const MissionConfig& cfg)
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
                set(State::LOST, now);
                out.log = "标记丢失";
            }
            else                                              //设定中值滤波来提高无人机降落的稳定性,避免因为单帧误差过大而导致无人机频繁升高/下降
            {
                if(!has_sample_ || sample_id != last_sample_) //如果没有样本或着样本序号不一样,就更新样本
                {
                    last_sample_ = sample_id;               
                    has_sample_ = true;
                    dist_buf_[dist_idx_] = dist;
                    dist_idx_ = (dist_idx_ + 1) % 3;
                    if(dist_n_ < 3) ++dist_n_;                //中值滤波,不断更新最新的3个误差样本,过滤掉单帧误差过大的情况
                }
                out.servo = true;
                if (median_dist() < cfg.arrive_dist)
                {
                    //set(State::DESCENDING, now);
                    //out.log = "已经对准,暂时不下降";
                    enter_time_ = now;                       //对准成功,但不下降,只是重置计时器,让对准窗口重新计时
                }
                else if (el > cfg.align_timeout)
                {
                    //out.result = MissionResult::FAILED;
                    //out.error = true;
                    out.log = "对准超时,误差仍大于 0.1m";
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
            if(alt < cfg.land_alt)
            {
                set(State::HOLD, now);
                out.servo = true;
                out.log = "到达保持高度,开始稳定跟踪";
            }
            else if(!detected)
            {
                if(now - last_detected_time_ > cfg.lost_timeout)
                {
                    out.result = MissionResult::DONE;
                    out.error = true;
                    out.log = "下降中丢失,就地落地";
                }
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
            if(el > cfg.hold_duration)
            {
                out.result = MissionResult::DONE;
                out.servo = true;
                out.log = "低空跟踪稳定,降落";
            }
            else if(!detected)
            {
                if(now - last_detected_time_ > cfg.lost_timeout)
                {
                    out.result = MissionResult::DONE;
                    out.error = true;
                    out.log = "低空跟踪丢失,就地落地";
                }
            }
            else
            {
                out.servo = true;
            }
            break;
        case State::LANDING:
            break;
    }
    return out;
}

} // namespace px4_try
