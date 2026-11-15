#include "px4_try/mission_state_machine.hpp"

namespace px4_try {

void MissionStateMachine::set(State s, double now)
{
    state_ = s;
    enter_time_ = now;
}

MissionOutput MissionStateMachine::tick(bool detected, double dist, double now, const MissionConfig& cfg)
{
    MissionOutput out;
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
                out.result = MissionResult::FAILED;
                out.error = true;
                out.log = "搜索超时,画面里没有标记";
            }
            break;
        case State::TRACKING:
            if (!detected)
            {
                set(State::LOST, now);
                out.log = "标记丢失";
            }
            else
            {
                out.servo = true;
                if (dist < cfg.arrive_dist)
                {
                    out.result = MissionResult::DONE;
                }
                else if (el > cfg.align_timeout)
                {
                    out.result = MissionResult::FAILED;
                    out.error = true;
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
        case State::LANDING:
            break;
    }
    return out;
}

} // namespace px4_try
