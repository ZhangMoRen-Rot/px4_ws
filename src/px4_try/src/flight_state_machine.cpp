#include "px4_try/flight_state_machine.hpp"

namespace px4_try {

void FlightStateMachine::enter(FlightState s, double now)
{
    state_ = s;
    enter_time_ = now;
}

FlightOutput FlightStateMachine::tick(const FlightInput& in)
{
    FlightOutput out;
    const double el = in.now - enter_time_;

    switch (state_)
    {
        case FlightState::WAIT:
            if (el > 1.0)
            {
                enter(FlightState::STREAM, in.now);
                out.entered = true;
                out.log = "请求流";
            }
            break;
        case FlightState::STREAM:
            if (el > 1.0)
            {
                enter(FlightState::OFFBOARD_REQ, in.now);
                out.entered = true;
                out.log = "请求切 offboard";
            }
            break;
        case FlightState::OFFBOARD_REQ:
            if (in.offboard)
            {
                enter(FlightState::ARM_REQ, in.now);
                out.entered = true;
                out.log = "切 offboard 成功,解锁";
            }
            else if (el > 5.0)
            {
                enter(FlightState::DONE, in.now);
                out.entered = true;
                out.error = true;
                out.log = "切offboard超时,检查心跳流";
            }
            break;
        case FlightState::ARM_REQ:
            if (in.armed)
            {
                enter(FlightState::TAKEOFF, in.now);
                out.entered = true;
                out.log = "解锁成功,爬升至2m";
            }
            else if (el > 5.0)
            {
                enter(FlightState::DONE, in.now);
                out.entered = true;
                out.error = true;
                out.log = "解锁超时,检查心跳流";
            }
            break;
        case FlightState::TAKEOFF:
            if (in.pos_z < in.ground_z - in.target_altitude + 0.1)
            {
                enter(FlightState::MISSION, in.now);
                out.entered = true;
                out.log = "已爬升至指定高度,开始任务";
                out.start_mission = true;
                out.mission_log = "开始搜索标记";
            }
            else if (el > 20.0)
            {
                enter(FlightState::LAND, in.now);
                out.entered = true;
                out.error = true;
                out.log = "爬升超时,直接降落";
            }
            break;
        case FlightState::MISSION:
            if (in.mission_done || in.mission_failed)
            {
                enter(FlightState::LAND, in.now);
                out.entered = true;
                out.log = "开始降落";
                out.end_mission = true;
                out.mission_log = in.mission_done ? "对准完成" : "对准失败";
            }
            break;
        case FlightState::LAND:
            if (!in.armed)
            {
                enter(FlightState::DONE, in.now);
                out.entered = true;
                out.log = "已落地并上锁";
            }
            break;
        case FlightState::DONE:
            if (el > 2.0)
            {
                out.shutdown = true;
            }
            break;
    }
    out.state = state_;
    return out;
}

} // namespace px4_try
