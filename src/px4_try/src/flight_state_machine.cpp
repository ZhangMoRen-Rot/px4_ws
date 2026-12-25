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

    // 全局断流守卫:事实(odom_stale_sec)由节点传入,状态机是唯一决定迁移的地方。
    // 已解锁且断流超过阈值时,无论当前处于哪个任务阶段,都只能是 LAND。
    if (state_ != FlightState::LAND && state_ != FlightState::DONE &&
        in.armed && in.odom_stale_sec > in.odom_lost_land_timeout)
    {
        enter(FlightState::LAND, in.now);
        out.error = true;
        out.log = "里程计断流超时,强制降落";
        out.force_land_event = true;
        return out;
    }

    // 已进入 LAND 后即使里程计仍断流,也要能响应 PX4 自动上锁进入 DONE;
    // 否则强降后 odom 一直不恢复,会永远卡在 LAND。
    if (state_ == FlightState::LAND && !in.armed)
    {
        enter(FlightState::DONE, in.now);
        FlightOutput done_out;
        done_out.log = "已落地并上锁";
        return done_out;
    }

    // 尚未达到强降阈值:冻结迁移(不推进超时窗口),本拍不允许发 setpoint。
    // DONE 状态仍需在断流时继续走 2s 计时以正常 shutdown。
    if (in.odom_stale_sec > 0.0 && state_ != FlightState::DONE)
    {
        out.publish_setpoint = false;
        return out;
    }

    const double el = in.now - enter_time_;

    switch (state_)
    {
        case FlightState::WAIT:
            if (el > 1.0)
            {
                enter(FlightState::STREAM, in.now);
                out.log = "请求流";
            }
            break;
        case FlightState::STREAM:
            if (el > 1.0)
            {
                enter(FlightState::OFFBOARD_REQ, in.now);
                out.log = "请求切 offboard";
            }
            break;
        case FlightState::OFFBOARD_REQ:
            if (in.offboard)
            {
                enter(FlightState::ARM_REQ, in.now);
                out.log = "切 offboard 成功,解锁";
            }
            else if (el > 5.0)
            {
                enter(FlightState::DONE, in.now);
                out.error = true;
                out.log = "切offboard超时,检查心跳流";
            }
            break;
        case FlightState::ARM_REQ:
            if (in.armed)
            {
                enter(FlightState::TAKEOFF, in.now);
                out.log = "解锁成功,开始爬升";
            }
            else if (el > 5.0)
            {
                enter(FlightState::DONE, in.now);
                out.error = true;
                out.log = "解锁超时,检查心跳流";
            }
            break;
        case FlightState::TAKEOFF:
            if(!in.offboard)                                   //爬升途中掉出 offboard,不能盲爬到 20s 超时
            {
                enter(FlightState::LAND, in.now);
                out.error = true;
                out.log = "爬升途中 px4 退出 offboard,任务终止";
                out.end_mission = true;
                out.mission_log = "offboard丢失,中止任务";
            }
            else if (in.pos_z < in.ground_z - in.target_altitude + 0.1)
            {
                enter(FlightState::MISSION, in.now);
                out.log = "已爬升至指定高度,开始任务";
                out.start_mission = true;
                out.mission_log = "开始搜索标记";
            }
            else if (el > 20.0)
            {
                enter(FlightState::LAND, in.now);
                out.error = true;
                out.log = "爬升超时,直接降落";
            }
            break;
        case FlightState::MISSION:
            if(!in.offboard)                                   //px4 自己掉出了 offboard
            {
                enter(FlightState::LAND, in.now);
                out.error = true;
                out.log = "px4已经退出offboard,任务终止";
                out.end_mission = true;
                out.mission_log = "offboard丢失,中止任务";
            }
            else if(in.mission_done || in.mission_failed)
            {
                enter(FlightState::LAND, in.now);
                out.log = "开始降落";
                out.end_mission = true;
                out.mission_log = in.mission_done ? "对准完成" : "对准失败";
            }
            break;
        case FlightState::LAND:
            break;
        case FlightState::DONE:
            if (el > 2.0)
            {
                out.shutdown = true;
            }
            break;
    }
    return out;
}

} // namespace px4_try
