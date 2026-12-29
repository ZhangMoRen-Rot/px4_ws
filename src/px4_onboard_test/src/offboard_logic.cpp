#include "px4_onboard_test/offboard_logic.hpp"

namespace px4_onboard_test {

void OffboardLogic::reset(const LogicInput &in, const Config &cfg)
{
    cfg_ = cfg;
    state_ = LogicState::WAIT;
    state_enter_ = in.now_sec;
    pending_offboard_ = false;
    pending_arm_ = false;
    failed_ = false;
    success_ = false;
    failure_reason_.clear();
    last_pos_ok_sec_ = in.has_position ? in.now_sec : -1.0;
    last_offboard_ok_sec_ = in.offboard_active ? in.now_sec : -1.0;
    last_status_ok_sec_ = in.status_fresh ? in.now_sec : -1.0;
}

void OffboardLogic::enter(LogicState s, double now)
{
    state_ = s;
    state_enter_ = now;
    if (s == LogicState::OFFBOARD_REQ) pending_offboard_ = true;
    if (s == LogicState::ARM_REQ) pending_arm_ = true;
}

void OffboardLogic::fail(const char *reason, double now)
{
    failed_ = true;
    if (failure_reason_.empty()) {
        failure_reason_ = reason;
    }
    enter(LogicState::DONE, now);
}

void OffboardLogic::start_land(const char *reason, double now)
{
    failed_ = true;
    if (failure_reason_.empty()) {
        failure_reason_ = reason;
    }
    enter(LogicState::LAND, now);
}

LogicOutput OffboardLogic::tick(const LogicInput &in)
{
    LogicOutput out;

    if (state_ == LogicState::DONE) {
        out.finished = (in.now_sec - state_enter_) >= cfg_.done_hold;
        return out;
    }

    // 飞手切入手动类模式视为外部接管: 立即停止节点输出, 不再抢控制权.
    // 仅在已进入 OFFBOARD 控制/降落阶段检查; 起飞前地面 PX4 本就处于 POSCTL,
    // STREAM/OFFBOARD_REQ/ARM_REQ 阶段不能误判.
    if ((state_ == LogicState::TAKEOFF || state_ == LogicState::HOVER ||
         state_ == LogicState::LAND) &&
        in.pilot_override) {
        fail("飞手接管", in.now_sec);
        return out;
    }

    // 记录最近一次定位/offboard/状态遥测正常的时间, 用于连续失效判断.
    if (in.has_position) {
        last_pos_ok_sec_ = in.now_sec;
    } else if (last_pos_ok_sec_ < 0.0) {
        last_pos_ok_sec_ = in.now_sec;
    }
    if (in.offboard_active) {
        last_offboard_ok_sec_ = in.now_sec;
    } else if (last_offboard_ok_sec_ < 0.0) {
        last_offboard_ok_sec_ = in.now_sec;
    }
    if (in.status_fresh) {
        last_status_ok_sec_ = in.now_sec;
    } else if (last_status_ok_sec_ < 0.0) {
        last_status_ok_sec_ = in.now_sec;
    }

    const bool pos_lost = (last_pos_ok_sec_ >= 0.0) &&
                          (in.now_sec - last_pos_ok_sec_ >= cfg_.position_loss_timeout);
    const bool mode_lost = (last_offboard_ok_sec_ >= 0.0) &&
                           (in.now_sec - last_offboard_ok_sec_ >= cfg_.mode_loss_timeout);
    const bool status_lost = (last_status_ok_sec_ >= 0.0) &&
                             (in.now_sec - last_status_ok_sec_ >= cfg_.mode_loss_timeout);

    // 心跳只在真正处于 offboard 控制的阶段发 (STREAM~HOVER). LAND 当拍和之后都不发.
    const bool hb_state = (state_ != LogicState::WAIT && state_ != LogicState::LAND &&
                           state_ != LogicState::DONE);
    out.publish_heartbeat = hb_state;

    switch (state_) {
    case LogicState::WAIT:
        if (in.has_position && in.status_fresh) {
            enter(LogicState::STREAM, in.now_sec);
        }
        break;

    case LogicState::STREAM:
        if (pos_lost) {
            fail("定位失效,放弃任务", in.now_sec);
            break;
        }
        if (status_lost) {
            fail("遥测断流,放弃任务", in.now_sec);
            break;
        }
        out.publish_setpoint = true;
        out.setpoint_alt = 0.0;
        if (in.now_sec - state_enter_ >= cfg_.stream_time) {
            enter(LogicState::OFFBOARD_REQ, in.now_sec);
        }
        break;

    case LogicState::OFFBOARD_REQ:
        if (pos_lost) {
            fail("定位失效,放弃任务", in.now_sec);
            break;
        }
        if (status_lost) {
            fail("遥测断流,放弃任务", in.now_sec);
            break;
        }
        out.publish_setpoint = true;
        out.setpoint_alt = 0.0;
        if (in.offboard_active) {
            enter(LogicState::ARM_REQ, in.now_sec);
        } else if (in.now_sec - state_enter_ > cfg_.offboard_timeout) {
            fail("切 OFFBOARD 超时", in.now_sec);
        }
        break;

    case LogicState::ARM_REQ:
        if (pos_lost) {
            fail("定位失效,放弃任务", in.now_sec);
            break;
        }
        if (status_lost) {
            fail("遥测断流,放弃任务", in.now_sec);
            break;
        }
        out.publish_setpoint = true;
        out.setpoint_alt = 0.0;
        if (in.armed) {
            enter(LogicState::TAKEOFF, in.now_sec);
        } else if (in.now_sec - state_enter_ > cfg_.arm_timeout) {
            fail("解锁超时", in.now_sec);
        }
        break;

    case LogicState::TAKEOFF:
    case LogicState::HOVER:
        if (in.status_fresh && !in.armed) {
            fail("飞行中提前上锁", in.now_sec);
            break;
        }
        if (pos_lost) {
            start_land("飞行中定位失效", in.now_sec);
            break;
        }
        if (status_lost) {
            start_land("遥测断流", in.now_sec);
            break;
        }
        if (mode_lost) {
            start_land("OFFBOARD 模式丢失", in.now_sec);
            break;
        }
        if (in.alt > cfg_.max_altitude) {
            start_land("高度超限", in.now_sec);
            break;
        }
        out.publish_setpoint = true;
        out.setpoint_alt = cfg_.takeoff_height;
        if (state_ == LogicState::TAKEOFF) {
            if (in.alt >= cfg_.takeoff_height - 0.15) {
                enter(LogicState::HOVER, in.now_sec);
            } else if (in.now_sec - state_enter_ > cfg_.takeoff_timeout) {
                start_land("起飞超时", in.now_sec);
            }
        } else {
            if (in.now_sec - state_enter_ >= cfg_.hover_time) {
                enter(LogicState::LAND, in.now_sec);
            }
        }
        break;

    case LogicState::LAND:
        if (in.status_fresh && !in.armed) {
            if (in.alt <= cfg_.landed_max_alt) {
                if (!failed_) {
                    success_ = true;
                }
                enter(LogicState::DONE, in.now_sec);
            } else {
                fail("空中异常上锁", in.now_sec);
            }
        } else if (in.now_sec - state_enter_ > cfg_.land_timeout) {
            fail("降落超时", in.now_sec);
        }
        break;

    case LogicState::DONE:
    default:
        break;
    }

    // LAND 阶段在确认进入 PX4 AUTO_LAND 前反复请求发送 NAV_LAND; 节点按 200ms 节流.
    // 状态遥测断流时无法判断 armed/AUTO_LAND, 仍持续重发.
    if (state_ == LogicState::LAND &&
        (!in.status_fresh || (in.armed && !in.land_mode_active))) {
        out.send_land = true;
    }
    return out;
}

}  // namespace px4_onboard_test
