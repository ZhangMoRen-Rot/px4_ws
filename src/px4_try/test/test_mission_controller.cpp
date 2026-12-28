#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include "px4_try/mission_controller.hpp"

namespace {

using px4_try::ControllerConfig;
using px4_try::ControllerInput;
using px4_try::ControllerOutput;
using px4_try::Event;
using px4_try::MissionController;
using px4_try::Recovery;
using px4_try::State;
using px4_try::VisualSample;

ControllerConfig test_config()
{
    ControllerConfig cfg;
    cfg.takeoff_height = 3.0;
    cfg.align_hold_time = 0.2;
    cfg.align_timeout = 20.0;
    cfg.hold_duration = 0.2;
    cfg.hold_timeout = 2.0;
    cfg.descend_rate = 1.0;
    cfg.final_descend_rate = 1.0;
    cfg.land_alt = 1.2;
    cfg.touchdown_alt = 0.2;
    cfg.lost_hold_time = 0.2;
    cfg.lost_retry_timeout = 0.5;
    cfg.reacquire_total_timeout = 5.0;
    cfg.reacquire_climb_timeout = 5.0;
    cfg.final_lost_timeout = 0.3;
    cfg.close_land_dist = 0.4;
    cfg.retry_alt = 2.0;
    cfg.retry_height = 0.5;
    cfg.max_retries = 2;
    cfg.reacquire_confirm_frames = 3;
    // 旧用例默认按单帧即捕获跑；捕获连续确认由专门用例覆盖。
    cfg.capture_confirm_frames = 1;
    return cfg;
}

ControllerInput base_input()
{
    ControllerInput in;
    in.now_sec = 0.0;
    in.odom_stale_sec = 0.0;
    in.offboard = false;
    in.armed = false;
    in.auto_land_mode = false;
    in.odom_x = 0.0;
    in.odom_y = 0.0;
    in.odom_z = 0.0;
    in.yaw = 0.0;
    in.ground_z = 0.0;
    in.alt = 0.0;
    return in;
}

VisualSample sample(double stamp, double dist3d = 3.0, double bx = 0.02, double by = 0.0)
{
    VisualSample s;
    s.stamp_sec = stamp;
    s.body_dx = bx;
    s.body_dy_frd = by;
    s.world_x = 0.0;
    s.world_y = 0.0;
    s.dist_3d = dist3d;
    s.yaw_ned = 0.0;
    s.yaw_valid = false;
    return s;
}

void push_sample(ControllerInput& in, double dist3d = 3.0, double bx = 0.02, double by = 0.0)
{
    in.observations.clear();
    in.observations.push_back(sample(in.now_sec, dist3d, bx, by));
}

void push_no_sample(ControllerInput& in)
{
    in.observations.clear();
}

void drive_to_search(MissionController& c, ControllerInput& in, double alt = 3.0)
{
    c.tick(in);
    in.now_sec = 1.1;
    c.tick(in);
    in.now_sec = 2.2;
    c.tick(in);
    in.now_sec = 2.3;
    in.offboard = true;
    c.tick(in);
    in.now_sec = 2.4;
    in.armed = true;
    c.tick(in);
    in.now_sec = 2.5;
    in.alt = alt - 0.05;
    const auto out = c.tick(in);
    ASSERT_EQ(out.to_state, State::SEARCH);
    ASSERT_EQ(c.state(), State::SEARCH);
    in.observations.clear();
}

void drive_to_track(MissionController& c, ControllerInput& in)
{
    drive_to_search(c, in);
    in.now_sec += 0.1;
    push_sample(in);
    const auto out = c.tick(in);
    ASSERT_EQ(out.to_state, State::TRACK);
    ASSERT_EQ(c.state(), State::TRACK);
}

void drive_to_descend(MissionController& c, ControllerInput& in)
{
    drive_to_track(c, in);
    for (int i = 0; i < 3; ++i)
    {
        in.now_sec += 0.1;
        push_sample(in);
        c.tick(in);
    }
    ASSERT_EQ(c.state(), State::DESCEND);
}

void drive_to_hold(MissionController& c, ControllerInput& in)
{
    drive_to_descend(c, in);
    in.alt = 1.2;
    in.now_sec += 0.1;
    push_sample(in);
    const auto out = c.tick(in);
    ASSERT_EQ(out.to_state, State::HOLD);
    ASSERT_EQ(c.state(), State::HOLD);
}

void drive_to_final(MissionController& c, ControllerInput& in)
{
    drive_to_hold(c, in);
    for (int i = 0; i < 3; ++i)
    {
        in.now_sec += 0.15;
        push_sample(in);
        c.tick(in);
    }
    ASSERT_EQ(c.state(), State::FINAL_DESCENT);
}

void drive_to_land(MissionController& c, ControllerInput& in, bool near_board = true)
{
    drive_to_final(c, in);
    in.alt = 0.15;
    in.now_sec += 0.1;
    push_sample(in, near_board ? 0.3 : 3.0);
    const auto out = c.tick(in);
    ASSERT_EQ(out.to_state, State::LAND);
    ASSERT_EQ(c.state(), State::LAND);
    in.observations.clear();
}

TEST(MissionController, FullNormalFlowToShutdown)
{
    MissionController c(test_config());
    ControllerInput in = base_input();
    drive_to_search(c, in);

    in.now_sec += 0.1;
    push_sample(in);
    auto out = c.tick(in);
    ASSERT_EQ(c.state(), State::TRACK);

    for (int i = 0; i < 3; ++i)
    {
        in.now_sec += 0.1;
        push_sample(in);
        out = c.tick(in);
    }
    ASSERT_EQ(c.state(), State::DESCEND);
    ASSERT_TRUE(out.setpoint.valid);

    in.alt = 1.2;
    in.now_sec += 0.1;
    push_sample(in);
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::HOLD);

    for (int i = 0; i < 3; ++i)
    {
        in.now_sec += 0.15;
        push_sample(in);
        out = c.tick(in);
    }
    ASSERT_EQ(c.state(), State::FINAL_DESCENT);

    in.alt = 0.15;
    in.now_sec += 0.1;
    push_sample(in);
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::LAND);
    ASSERT_TRUE(out.request_land);
    ASSERT_FALSE(out.setpoint.valid);

    in.now_sec += 0.1;
    in.armed = false;
    push_no_sample(in);
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::DONE);
    ASSERT_EQ(out.event, Event::LANDED_AND_DISARMED);
    ASSERT_NE(out.log_text.find("已落地并上锁"), std::string::npos);

    in.now_sec += 2.1;
    out = c.tick(in);
    ASSERT_TRUE(out.shutdown_node);
}

TEST(MissionController, OdomPauseFreezesAndRecoversOnce)
{
    MissionController c(test_config());
    ControllerInput in = base_input();
    drive_to_search(c, in);
    const double enter_before = c.state_enter_time();

    in.now_sec += 1.0;
    in.odom_stale_sec = 0.5;
    push_sample(in);
    auto out = c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH);
    ASSERT_FALSE(out.setpoint.valid);
    ASSERT_TRUE(out.publish_offboard_mode);
    ASSERT_EQ(out.event, Event::WARN_ODOM_PAUSE);

    in.now_sec += 2.0;
    in.odom_stale_sec = 0.0;
    out = c.tick(in);
    ASSERT_EQ(out.event, Event::RECOVER_ODOM_PAUSE);
    ASSERT_NEAR(c.state_enter_time(), enter_before + 2.0, 1e-9);
    // Search budget was 4.1s before pause + 0.5s since recovery = 4.6s < 5.0s
    ASSERT_EQ(c.state(), State::SEARCH);
}

TEST(MissionController, OdomTimeoutForcesLandAndStillReachesDoneWhileStale)
{
    MissionController c(test_config());
    ControllerInput in = base_input();
    drive_to_search(c, in);

    in.now_sec += 0.5;
    in.odom_stale_sec = 3.5;
    auto out = c.tick(in);
    ASSERT_EQ(c.state(), State::LAND);
    ASSERT_TRUE(out.request_land);
    ASSERT_FALSE(out.setpoint.valid);
    ASSERT_TRUE(out.log_error);
    ASSERT_NE(out.log_text.find("断流超时"), std::string::npos);

    // Still stale, but PX4 has disarmed -> DONE must not be frozen.
    in.now_sec += 0.1;
    in.armed = false;
    push_no_sample(in);
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::DONE);
    ASSERT_EQ(out.event, Event::LANDED_AND_DISARMED);

    in.now_sec += 2.1;
    out = c.tick(in);
    ASSERT_TRUE(out.shutdown_node);
}

TEST(MissionController, PauseShiftsAllTimersExactlyOnce)
{
    auto cfg = test_config();
    cfg.lost_hold_time = 5.0;   // 隔离恢复分支，专门验证暂停补偿事件
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_track(c, in);
    const double enter_track = c.state_enter_time();

    in.now_sec += 0.1;
    push_sample(in);
    c.tick(in);
    const double align_before = enter_track;

    in.now_sec += 0.2;
    in.odom_stale_sec = 0.4;
    push_no_sample(in);
    auto out = c.tick(in);
    ASSERT_EQ(out.event, Event::WARN_ODOM_PAUSE);

    in.now_sec += 0.7;
    in.odom_stale_sec = 0.0;
    push_no_sample(in);
    out = c.tick(in);
    ASSERT_EQ(out.event, Event::RECOVER_ODOM_PAUSE);
    ASSERT_NEAR(c.state_enter_time(), enter_track + 0.7, 1e-9);
    ASSERT_NEAR(c.align_budget_start_time(), enter_track + 0.7, 1e-9);

    in.now_sec += 0.1;
    out = c.tick(in);
    ASSERT_NE(out.event, Event::RECOVER_ODOM_PAUSE);
    ASSERT_NEAR(c.state_enter_time(), enter_track + 0.7, 1e-9);
    ASSERT_NEAR(c.align_budget_start_time(), enter_track + 0.7, 1e-9);
    (void)align_before;
}

TEST(MissionController, InPlaceRecoveryDoesNotRefundAlignTimeout)
{
    auto cfg = test_config();
    cfg.align_timeout = 1.05;
    cfg.marker_stale_timeout = 0.15;
    cfg.lost_hold_time = 0.15;
    cfg.lost_retry_timeout = 1.0;
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_track(c, in);

    // Align budget starts at TRACK entry; keep error large so it never completes.
    for (int i = 0; i < 4; ++i)
    {
        in.now_sec += 0.1;
        push_sample(in, 3.0, 0.3, 0.0);
        c.tick(in);
    }
    ASSERT_EQ(c.state(), State::TRACK);

    // Lose the marker long enough to enter recovery.
    for (int i = 0; i < 3; ++i)
    {
        in.now_sec += 0.1;
        push_no_sample(in);
        c.tick(in);
    }
    ASSERT_NE(c.recovery(), Recovery::INACTIVE);

    // Confirm 3 new frames in-place.
    for (int i = 0; i < 3; ++i)
    {
        in.now_sec += 0.1;
        push_sample(in, 3.0, 0.3, 0.0);
        c.tick(in);
    }
    ASSERT_EQ(c.state(), State::TRACK);
    ASSERT_EQ(c.recovery(), Recovery::INACTIVE);

    // Original align_timeout=1.05s has been exceeded: must land, not restart budget.
    in.now_sec += 0.1;
    push_sample(in, 3.0, 0.3, 0.0);
    const auto out = c.tick(in);
    ASSERT_EQ(c.state(), State::LAND);
    ASSERT_TRUE(out.log_error);
    ASSERT_NE(out.log_text.find("对准超时"), std::string::npos);
}

TEST(MissionController, ClimbRecoveryReturnsToTrackAndHoldsAltitudeBeforeDescending)
{
    auto cfg = test_config();
    cfg.hold_duration = 5.0;        // 防止无新帧前 HOLD 先进入末段下降
    cfg.marker_stale_timeout = 0.15;
    cfg.lost_hold_time = 0.15;
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_hold(c, in);

    // Lose marker until recovery starts climbing.
    for (int i = 0; i < 8; ++i)
    {
        in.now_sec += 0.1;
        push_no_sample(in);
        c.tick(in);
    }
    ASSERT_EQ(c.state(), State::HOLD);
    ASSERT_EQ(c.recovery(), Recovery::CLIMBING);
    ASSERT_GE(c.target_altitude(), cfg.retry_alt - 1e-9);

    // Reach safe altitude.
    in.now_sec += 0.1;
    in.alt = c.target_altitude();
    push_no_sample(in);
    auto out = c.tick(in);
    ASSERT_EQ(c.recovery(), Recovery::SAFE_SEARCH);
    ASSERT_FALSE(out.log_text.empty());
    const double safe_alt = in.alt;

    // 3 confirm frames -> climb recovery must re-enter TRACK, not DESCEND.
    for (int i = 0; i < 3; ++i)
    {
        in.now_sec += 0.1;
        push_sample(in);
        out = c.tick(in);
    }
    ASSERT_EQ(c.recovery(), Recovery::INACTIVE);
    ASSERT_EQ(c.state(), State::TRACK);
    ASSERT_GE(c.target_altitude(), safe_alt - 1e-9);
    ASSERT_TRUE(out.filter_reset);
    ASSERT_TRUE(out.setpoint.valid);

    // 横向仍偏 30cm 时不得直接下降。
    for (int i = 0; i < 3; ++i)
    {
        in.now_sec += 0.1;
        push_sample(in, 3.0, 0.3, 0.0);
        c.tick(in);
        ASSERT_EQ(c.state(), State::TRACK);
    }

    // 小误差需连续保持满 align_hold_time 才进入 DESCEND。
    for (int i = 0; i < 3; ++i)
    {
        in.now_sec += 0.1;
        push_sample(in, 3.0, 0.02, 0.0);
        c.tick(in);
        ASSERT_EQ(c.state(), State::TRACK);
    }
    for (int i = 0; i < 2 && c.state() == State::TRACK; ++i)
    {
        in.now_sec += 0.1;
        push_sample(in, 3.0, 0.02, 0.0);
        out = c.tick(in);
    }
    ASSERT_EQ(out.to_state, State::DESCEND);
    ASSERT_EQ(c.state(), State::DESCEND);
}

TEST(MissionController, InPlaceRecoveryFromDescendReturnsToTrackAndRealigns)
{
    auto cfg = test_config();
    cfg.marker_stale_timeout = 0.15;
    cfg.lost_hold_time = 0.15;
    cfg.lost_retry_timeout = 2.0;   // 原地恢复阶段不触发爬升
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_descend(c, in);
    const double alt_before = in.alt;

    // 下降中丢失并进入 HOLD_WAIT 原地恢复。
    for (int i = 0; i < 4 && c.recovery() == Recovery::INACTIVE; ++i)
    {
        in.now_sec += 0.1;
        push_no_sample(in);
        c.tick(in);
    }
    ASSERT_EQ(c.state(), State::DESCEND);
    ASSERT_NE(c.recovery(), Recovery::INACTIVE);

    // 3 帧确认 -> 必须回 TRACK，而不是继续 DESCEND。
    for (int i = 0; i < 3; ++i)
    {
        in.now_sec += 0.1;
        push_sample(in, 3.0, 0.3, 0.0);
        c.tick(in);
    }
    ASSERT_EQ(c.recovery(), Recovery::INACTIVE);
    ASSERT_EQ(c.state(), State::TRACK);
    ASSERT_GE(c.target_altitude(), alt_before - 1e-9);

    // 未重新对准前保持 TRACK；对准满 align_hold_time 后才回 DESCEND。
    for (int i = 0; i < 4; ++i)
    {
        in.now_sec += 0.1;
        push_sample(in, 3.0, 0.3, 0.0);
        c.tick(in);
        ASSERT_EQ(c.state(), State::TRACK);
    }
    for (int i = 0; i < 5 && c.state() == State::TRACK; ++i)
    {
        in.now_sec += 0.1;
        push_sample(in, 3.0, 0.02, 0.0);
        c.tick(in);
    }
    ASSERT_EQ(c.state(), State::DESCEND);
}

TEST(MissionController, InPlaceRecoveryFromHoldDoesNotSkipToFinalDescent)
{
    auto cfg = test_config();
    cfg.hold_duration = 0.2;
    cfg.marker_stale_timeout = 0.15;
    cfg.lost_hold_time = 0.15;
    cfg.lost_retry_timeout = 2.0;   // 原地恢复阶段不触发爬升
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_hold(c, in);

    // HOLD 中丢失并原地恢复。
    for (int i = 0; i < 4 && c.recovery() == Recovery::INACTIVE; ++i)
    {
        in.now_sec += 0.1;
        push_no_sample(in);
        c.tick(in);
    }
    ASSERT_EQ(c.state(), State::HOLD);
    ASSERT_NE(c.recovery(), Recovery::INACTIVE);

    // 3 帧确认 -> 回 TRACK；即使旧 hold_duration 早已满足、alt 仍在 1.2m，
    // 也必须重新对准，不能直接冲进 FINAL_DESCENT。
    for (int i = 0; i < 3; ++i)
    {
        in.now_sec += 0.1;
        push_sample(in, 3.0, 0.02, 0.0);
        c.tick(in);
    }
    ASSERT_EQ(c.recovery(), Recovery::INACTIVE);
    ASSERT_EQ(c.state(), State::TRACK);

    in.now_sec += 0.1;
    push_sample(in, 3.0, 0.02, 0.0);
    c.tick(in);
    ASSERT_EQ(c.state(), State::TRACK);
}

TEST(MissionController, HoldRequiresAltitudeGateBeforeFinalDescent)
{
    MissionController c(test_config());
    ControllerInput in = base_input();
    drive_to_hold(c, in);

    // Make hold duration elapsed but stay above land_alt+0.1.
    for (int i = 0; i < 3; ++i)
    {
        in.now_sec += 0.15;
        in.alt = 1.5;
        push_sample(in);
        c.tick(in);
    }
    ASSERT_EQ(c.state(), State::HOLD);

    // Return to low altitude -> gate opens.
    in.now_sec += 0.15;
    in.alt = 1.2;
    push_sample(in);
    const auto out = c.tick(in);
    ASSERT_EQ(out.to_state, State::FINAL_DESCENT);
    ASSERT_EQ(c.state(), State::FINAL_DESCENT);
}

TEST(MissionController, FinalDescentCloseLossLandsAndFarLossClimbs)
{
    MissionController c(test_config());
    ControllerInput in = base_input();
    drive_to_final(c, in);
    in.observations.clear();

    // Feed a close sample once（先推进时间，避免 stamp 与上一帧重复被去重）.
    in.now_sec += 0.05;
    push_sample(in, 0.25);
    c.tick(in);
    in.observations.clear();

    // Stay out of vision past marker stale + final_lost_timeout; close distance lets it hand to LAND.
    for (int i = 0; i < 20 && c.state() == State::FINAL_DESCENT; ++i)
    {
        in.now_sec += 0.1;
        push_no_sample(in);
        c.tick(in);
    }
    ASSERT_EQ(c.state(), State::LAND);

    // Separate controller for far loss.
    MissionController c2(test_config());
    ControllerInput in2 = base_input();
    drive_to_final(c2, in2);
    in2.now_sec += 0.05;
    push_sample(in2, 1.2);
    c2.tick(in2);
    in2.observations.clear();
    for (int i = 0; i < 20 && c2.recovery() == Recovery::INACTIVE; ++i)
    {
        in2.now_sec += 0.1;
        push_no_sample(in2);
        c2.tick(in2);
    }
    ASSERT_EQ(c2.state(), State::FINAL_DESCENT);
    ASSERT_EQ(c2.recovery(), Recovery::CLIMBING);
    ASSERT_GE(c2.target_altitude(), 2.0 - 1e-9);

    // 末段远距丢失爬升恢复后，也必须先回 TRACK 重新对准，而不是直接 DESCEND。
    in2.now_sec += 0.1;
    in2.alt = c2.target_altitude();
    push_no_sample(in2);
    c2.tick(in2);
    ASSERT_EQ(c2.recovery(), Recovery::SAFE_SEARCH);
    const double safe_alt = in2.alt;
    px4_try::ControllerOutput out2;
    for (int i = 0; i < 3; ++i)
    {
        in2.now_sec += 0.1;
        push_sample(in2);
        out2 = c2.tick(in2);
    }
    ASSERT_EQ(c2.recovery(), Recovery::INACTIVE);
    ASSERT_EQ(c2.state(), State::TRACK);
    ASSERT_GE(c2.target_altitude(), safe_alt - 1e-9);
    ASSERT_TRUE(out2.filter_reset);
}

TEST(MissionController, FinalDescentAltitudeGateWorksWithoutMarker)
{
    ControllerConfig cfg = test_config();
    cfg.marker_stale_timeout = 0.2;
    cfg.final_lost_timeout = 0.6;   // 拉宽丢失宽限，隔离 Step 3 干扰，专测 Step 5 高度判据
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_final(c, in);

    // 视觉已过期（0.25s > 0.2s），但丢失时长 0.25s < 0.6s，高度 0.30m 尚未到交接线。
    const double last_stamp = in.now_sec;
    in.now_sec = last_stamp + 0.25;
    in.alt = 0.30;
    push_no_sample(in);
    c.tick(in);
    ASSERT_EQ(c.state(), State::FINAL_DESCENT);
    ASSERT_EQ(c.recovery(), Recovery::INACTIVE);

    // 视觉仍丢失且尚未到丢失宽限，仅高度降到 <=0.25m 就应立即转 LAND。
    in.now_sec = last_stamp + 0.30;
    in.alt = cfg.touchdown_alt + 0.03;
    push_no_sample(in);
    const auto out = c.tick(in);
    ASSERT_EQ(out.to_state, State::LAND);
    ASSERT_EQ(c.state(), State::LAND);
}

TEST(MissionController, FinalDescentFarLossAtTouchdownHeightLandsInsteadOfClimbing)
{
    ControllerConfig cfg = test_config();
    cfg.marker_stale_timeout = 0.2;
    cfg.final_lost_timeout = 0.6;   // 保证最后一次判定落在 Step 3 丢失超时分支内
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_final(c, in);

    // 推一帧远距样本（dist_3d > close_land_dist），让 last_dist_3d_ 不满足原近距直落条件。
    in.now_sec += 0.05;
    in.alt = 0.30;
    push_sample(in, 0.45);
    c.tick(in);
    ASSERT_EQ(c.state(), State::FINAL_DESCENT);

    // 视觉过期且 lost=0.25s 未超 0.6s，高度 0.30m 不触发 Step 5，状态保持不变。
    const double last_stamp = in.now_sec;
    in.observations.clear();
    in.now_sec = last_stamp + 0.25;
    push_no_sample(in);
    c.tick(in);
    ASSERT_EQ(c.state(), State::FINAL_DESCENT);
    ASSERT_EQ(c.recovery(), Recovery::INACTIVE);

    // lost=0.85s 超过 0.6s（进入 Step 3 丢失分支），同时高度已降到 <=0.25m：必须转 LAND 而非爬升。
    in.now_sec = last_stamp + 0.85;
    in.alt = cfg.touchdown_alt + 0.03;
    push_no_sample(in);
    const auto out = c.tick(in);
    ASSERT_EQ(c.state(), State::LAND);
    ASSERT_EQ(c.recovery(), Recovery::INACTIVE);
    ASSERT_FALSE(out.setpoint.valid);
    ASSERT_EQ(out.log_text, "末段丢失视觉但已贴近板面高度,转 PX4 LAND");
}

TEST(MissionController, LandDisarmIntentRespectsAutoLandAndVisualFallback)
{
    MissionController c(test_config());
    ControllerInput in = base_input();
    drive_to_land(c, in, true);

    in.now_sec += 0.1;
    in.auto_land_mode = true;
    in.armed = true;
    push_no_sample(in);
    auto out = c.tick(in);
    ASSERT_FALSE(out.request_land);   // PX4 already in AUTO_LAND
    ASSERT_FALSE(out.request_disarm);
    ASSERT_FALSE(out.setpoint.valid);

    // Visual fallback: armed still true, 3.5s after entering LAND and 2s after last close frame.
    MissionController c2(test_config());
    ControllerInput in2 = base_input();
    drive_to_land(c2, in2, true);
    in2.observations.clear();
    for (int i = 0; i < 40; ++i)
    {
        in2.now_sec += 0.1;
        push_no_sample(in2);
        auto o = c2.tick(in2);
        if (o.request_disarm)
        {
            ASSERT_TRUE(o.disarm_visual_fallback);
            return;
        }
    }
    FAIL() << "expected visual fallback disarm request";
}

TEST(MissionController, SearchTimeoutRaisesAndRetriesThenLands)
{
    auto cfg = test_config();
    cfg.max_retries = 1;
    cfg.research_timeout = 0.2;
    cfg.search_timeout = 0.5;
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_search(c, in);
    const double alt0 = c.target_altitude();

    in.now_sec += 0.6;
    push_no_sample(in);
    auto out = c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH_CLIMB);
    ASSERT_NEAR(c.target_altitude(), alt0 + cfg.retry_height, 1e-9);

    in.alt = c.target_altitude();
    in.now_sec += 0.1;
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH_CLIMB);

    // After reaching and research timeout, no retries left -> LAND
    in.now_sec += 0.3;
    push_no_sample(in);
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::LAND);
    ASSERT_TRUE(out.log_error);
}

TEST(MissionController, SearchCaptureRequiresConsecutiveFrames)
{
    auto cfg = test_config();
    cfg.capture_confirm_frames = 3;
    cfg.search_timeout = 5.0;
    cfg.marker_stale_timeout = 0.5;
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_search(c, in);

    in.now_sec += 0.1;
    push_sample(in);
    auto out = c.tick(in);  // 第 1 帧
    ASSERT_EQ(c.state(), State::SEARCH);

    in.now_sec += 0.1;
    push_no_sample(in);
    c.tick(in);  // 无新帧，计数不增加但仍保持候选
    ASSERT_EQ(c.state(), State::SEARCH);

    in.now_sec += 0.05;
    push_sample(in);
    c.tick(in);  // 第 2 帧（间隔 0.15s）
    ASSERT_EQ(c.state(), State::SEARCH);

    in.now_sec += 0.1;
    push_sample(in);
    out = c.tick(in);  // 第 3 帧
    ASSERT_EQ(c.state(), State::TRACK);
    ASSERT_EQ(out.to_state, State::TRACK);
    ASSERT_NE(out.log_text.find("捕获标记"), std::string::npos);
}

TEST(MissionController, SearchCaptureConfirmResetsOnGapAndLoss)
{
    auto cfg = test_config();
    cfg.capture_confirm_frames = 3;
    cfg.search_timeout = 5.0;
    cfg.marker_stale_timeout = 0.1;
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_search(c, in);

    // 2 帧后间隔 0.3s（>0.2s）来第 3 帧：从当前帧重新计 1，不捕获。
    in.now_sec += 0.1;
    push_sample(in);
    c.tick(in);
    in.now_sec += 0.1;
    push_sample(in);
    c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH);
    in.now_sec += 0.3;
    push_sample(in);
    c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH);

    // 紧接着 2 帧补齐到 3 帧才捕获。
    in.now_sec += 0.1;
    push_sample(in);
    c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH);
    in.now_sec += 0.1;
    push_sample(in);
    c.tick(in);
    ASSERT_EQ(c.state(), State::TRACK);

    // 另一控制器：2 帧后目标不新鲜，计数必须清零重新开始。
    // marker_stale_timeout=0.1：空拍 0.15s 就判不新鲜清零，而下一帧与上一帧
    // 图像时间戳只差 0.2s（不大于确认间隔阈值），能单独抓住漏清 !marker_fresh 的回归。
    MissionController c2(cfg);
    ControllerInput in2 = base_input();
    drive_to_search(c2, in2);
    in2.now_sec += 0.1;
    push_sample(in2);
    c2.tick(in2);
    in2.now_sec += 0.1;
    push_sample(in2);
    c2.tick(in2);
    ASSERT_EQ(c2.state(), State::SEARCH);
    in2.now_sec += 0.15;  // 2.85 > marker_stale_timeout
    push_no_sample(in2);
    c2.tick(in2);
    ASSERT_EQ(c2.state(), State::SEARCH);
    in2.now_sec += 0.05;  // 2.9，与最后一帧 2.7 间隔 0.2s（不大于阈值）
    push_sample(in2);
    c2.tick(in2);
    ASSERT_EQ(c2.state(), State::SEARCH);
    in2.now_sec += 0.1;
    push_sample(in2);
    c2.tick(in2);
    ASSERT_EQ(c2.state(), State::SEARCH);
    in2.now_sec += 0.1;
    push_sample(in2);
    c2.tick(in2);
    ASSERT_EQ(c2.state(), State::TRACK);
}

TEST(MissionController, SearchTimeoutStillFiresDuringUnconfirmedCandidate)
{
    auto cfg = test_config();
    cfg.capture_confirm_frames = 3;
    cfg.search_timeout = 0.5;
    cfg.marker_stale_timeout = 0.5;
    cfg.max_retries = 2;
    cfg.search_climb_timeout = 5.0;
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_search(c, in);

    // 帧间隔 0.3s（>0.2s 不连续，<0.5s 目标仍新鲜）：计数反复停在 1，
    // 搜索超时必须照常触发，不能卡死在 SEARCH。
    in.now_sec += 0.1;
    push_sample(in);
    c.tick(in);
    in.now_sec += 0.3;
    push_sample(in);
    c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH);
    in.now_sec += 0.3;
    push_sample(in);
    auto out = c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH_CLIMB);
    ASSERT_NE(out.log_text.find("搜索超时"), std::string::npos);

    // 进入 SEARCH_CLIMB 后计数已清零；连续 3 帧仍可正常捕获并转 TRACK。
    for(int i = 0; i < 2; ++i)
    {
        in.now_sec += 0.1;
        push_sample(in);
        c.tick(in);
        ASSERT_EQ(c.state(), State::SEARCH_CLIMB);
    }
    in.now_sec += 0.1;
    push_sample(in);
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::TRACK);
    ASSERT_NE(out.log_text.find("捕获标记"), std::string::npos);
}

TEST(MissionController, SearchClimbTimeoutsStillFireDuringUnconfirmedCandidate)
{
    // 爬升不到位的候选阶段：帧间隔 0.3s 让确认计数停在 1，search_climb_timeout 仍应直接 LAND。
    auto cfg = test_config();
    cfg.capture_confirm_frames = 3;
    cfg.search_timeout = 0.5;
    cfg.search_climb_timeout = 0.8;
    cfg.marker_stale_timeout = 0.5;
    cfg.max_retries = 2;
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_search(c, in);
    in.now_sec += 0.6;
    push_no_sample(in);
    auto out = c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH_CLIMB);

    for(int i = 0; i < 2; ++i)
    {
        in.now_sec += 0.3;
        push_sample(in);
        out = c.tick(in);
        ASSERT_EQ(c.state(), State::SEARCH_CLIMB);
    }
    in.now_sec += 0.3;  // 进入爬升后 0.9s > 0.8s，且本帧确认计数仍只有 1
    push_sample(in);
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::LAND);
    ASSERT_TRUE(out.log_error);
    ASSERT_NE(out.log_text.find("爬升超时"), std::string::npos);

    // 到达重试高度后的候选阶段：帧间隔 0.3s 让计数停在 1，research_timeout 仍应继续升高重试。
    auto cfg2 = cfg;
    cfg2.research_timeout = 0.4;
    cfg2.search_climb_timeout = 5.0;
    MissionController c2(cfg2);
    ControllerInput in2 = base_input();
    drive_to_search(c2, in2);
    in2.now_sec += 0.6;
    push_no_sample(in2);
    c2.tick(in2);
    ASSERT_EQ(c2.state(), State::SEARCH_CLIMB);
    const double alt1 = c2.target_altitude();
    in2.alt = alt1;
    in2.now_sec += 0.1;
    push_no_sample(in2);
    c2.tick(in2);  // 到位，climb_reached_=true 并重置研究计时

    in2.now_sec += 0.3;
    push_sample(in2);
    c2.tick(in2);
    ASSERT_EQ(c2.state(), State::SEARCH_CLIMB);
    in2.now_sec += 0.3;  // 研究计时 0.6s > 0.4s，本帧确认计数只有 1
    push_sample(in2);
    const auto out2 = c2.tick(in2);
    ASSERT_EQ(c2.state(), State::SEARCH_CLIMB);
    ASSERT_NEAR(c2.target_altitude(), alt1 + cfg2.retry_height, 1e-9);
    ASSERT_FALSE(out2.log_error);
    ASSERT_NE(out2.log_text.find("继续升高重试"), std::string::npos);
}

TEST(MissionController, SearchClimbTimeoutLandsDirectly)
{
    auto cfg = test_config();
    cfg.max_retries = 2;
    cfg.search_timeout = 0.5;
    cfg.search_climb_timeout = 0.8;
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_search(c, in);
    const double alt0 = c.target_altitude();

    // 搜索超时 -> 进入 SEARCH_CLIMB 并抬高一档目标高度
    in.now_sec += 0.6;
    push_no_sample(in);
    auto out = c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH_CLIMB);
    ASSERT_NEAR(c.target_altitude(), alt0 + cfg.retry_height, 1e-9);

    // 高度始终没到目标高度: 未超时保持 SEARCH_CLIMB
    in.alt = c.target_altitude() - 0.5;
    in.now_sec += 0.7;
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH_CLIMB);

    // 超过 search_climb_timeout: 不重试,直接转 LAND 降落
    in.now_sec += 0.2;
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::LAND);
    ASSERT_EQ(out.from_state, State::SEARCH_CLIMB);
    ASSERT_EQ(out.to_state, State::LAND);
    ASSERT_TRUE(out.request_land);
    ASSERT_TRUE(out.log_error);
    ASSERT_NE(out.log_text.find("爬升超时"), std::string::npos);
}

TEST(MissionController, SearchClimbTimeoutResetsOnReachAndRetry)
{
    auto cfg = test_config();
    cfg.max_retries = 3;
    cfg.search_timeout = 0.5;
    cfg.search_climb_timeout = 0.8;
    cfg.research_timeout = 1.0;
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_search(c, in);

    // 搜索超时 -> 进入 SEARCH_CLIMB(目标 3.5m)
    in.now_sec += 0.6;
    push_no_sample(in);
    auto out = c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH_CLIMB);
    const double alt1 = c.target_altitude();

    // 到达目标高度: 重置计时,开始研究窗口
    in.alt = alt1;
    in.now_sec += 0.1;
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH_CLIMB);
    ASSERT_NE(out.log_text.find("到达重试高度"), std::string::npos);

    // 距进入已超过 search_climb_timeout,但距到位未超过 research_timeout:
    // 不应误触发爬升超时
    in.now_sec += 0.75;
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH_CLIMB);

    // 研究超时 -> 继续升高重试,新一档重新给满 search_climb_timeout
    in.now_sec += 0.3;
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH_CLIMB);
    ASSERT_NEAR(c.target_altitude(), alt1 + cfg.retry_height, 1e-9);

    // 高度没跟上: 未超过新一档超时保持 SEARCH_CLIMB
    in.now_sec += 0.7;
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH_CLIMB);

    // 超过新一档爬升超时 -> 直接转 LAND
    in.now_sec += 0.2;
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::LAND);
    ASSERT_TRUE(out.request_land);
    ASSERT_TRUE(out.log_error);
    ASSERT_NE(out.log_text.find("爬升超时"), std::string::npos);
}

TEST(MissionController, MisalignedTimeoutFailsToLand)
{
    auto cfg = test_config();
    cfg.align_timeout = 0.3;
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_track(c, in);

    for (int i = 0; i < 3; ++i)
    {
        in.now_sec += 0.15;
        push_sample(in, 3.0, 0.4, 0.0);
        c.tick(in);
    }
    ASSERT_EQ(c.state(), State::LAND);
}

TEST(MissionController, OffboardLossDuringMissionLandsImmediately)
{
    MissionController c(test_config());
    ControllerInput in = base_input();
    drive_to_descend(c, in);

    in.now_sec += 0.1;
    in.offboard = false;
    push_no_sample(in);
    const auto out = c.tick(in);
    ASSERT_EQ(c.state(), State::LAND);
    ASSERT_EQ(out.from_state, State::DESCEND);
    ASSERT_EQ(out.to_state, State::LAND);
    ASSERT_TRUE(out.request_land);
    ASSERT_FALSE(out.setpoint.valid);
    ASSERT_TRUE(out.log_error);
    ASSERT_NE(out.log_text.find("退出offboard"), std::string::npos);
}

TEST(MissionController, LandContinuousCloseVisionDoesNotPostponeVisualFallback)
{
    MissionController c(test_config());
    ControllerInput in = base_input();
    drive_to_land(c, in, true);   // LAND 前记录过近距视觉

    // 进入 LAND 后持续喂近距帧、但始终 armed。
    bool disarmed = false;
    for (int i = 0; i < 45 && !disarmed; ++i)
    {
        in.now_sec += 0.1;
        in.armed = true;
        push_sample(in, 0.3);
        const auto out = c.tick(in);
        if (out.request_disarm)
        {
            ASSERT_TRUE(out.disarm_visual_fallback);
            disarmed = true;
        }
    }
    ASSERT_TRUE(disarmed);
}

TEST(MissionController, RecoveryPauseShiftsRecoveryTimers)
{
    auto cfg = test_config();
    cfg.marker_stale_timeout = 0.15;
    cfg.lost_hold_time = 0.15;
    cfg.lost_retry_timeout = 0.5;
    cfg.reacquire_total_timeout = 5.0;
    cfg.reacquire_climb_timeout = 5.0;
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_track(c, in);

    // 丢失并进入 HOLD_WAIT 原地恢复。
    for (int i = 0; i < 4 && c.recovery() == Recovery::INACTIVE; ++i)
    {
        in.now_sec += 0.1;
        push_no_sample(in);
        c.tick(in);
    }
    ASSERT_EQ(c.state(), State::TRACK);
    ASSERT_EQ(c.recovery(), Recovery::HOLD_WAIT);

    // 恢复期间断流 0.7s；恢复后不得把断流时间算进 lost_retry_timeout 而立刻爬升。
    in.now_sec += 0.1;
    in.odom_stale_sec = 0.4;
    push_no_sample(in);
    auto out = c.tick(in);
    ASSERT_EQ(out.event, Event::WARN_ODOM_PAUSE);

    in.now_sec += 0.6;
    push_no_sample(in);
    out = c.tick(in);
    ASSERT_EQ(out.event, Event::WARN_ODOM_PAUSE);
    ASSERT_EQ(c.recovery(), Recovery::HOLD_WAIT);

    in.now_sec += 0.1;
    in.odom_stale_sec = 0.0;
    push_no_sample(in);
    out = c.tick(in);
    ASSERT_EQ(out.event, Event::RECOVER_ODOM_PAUSE);
    ASSERT_EQ(c.recovery(), Recovery::HOLD_WAIT);   // 若未平移计时器，这里会立刻转 CLIMBING
    ASSERT_EQ(c.state(), State::TRACK);
}

TEST(MissionController, IntermittentFramesDoNotExtendReacquireTotalTimeout)
{
    auto cfg = test_config();
    cfg.marker_stale_timeout = 0.05;
    cfg.lost_hold_time = 0.15;
    cfg.lost_retry_timeout = 10.0;
    cfg.reacquire_total_timeout = 0.5;
    cfg.reacquire_confirm_frames = 3;
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_track(c, in);

    // 等标记过期并进入 HOLD_WAIT 恢复。
    for (int i = 0; i < 10 && c.recovery() == Recovery::INACTIVE; ++i)
    {
        in.now_sec += 0.1;
        push_no_sample(in);
        c.tick(in);
    }
    ASSERT_NE(c.recovery(), Recovery::INACTIVE);
    ASSERT_EQ(c.state(), State::TRACK);

    // 每 0.2s 来 1 帧、其余空拍：确认帧数凑不满 3，且总超时不得被续命。
    bool landed = false;
    for (int i = 0; i < 15 && !landed; ++i)
    {
        in.now_sec += 0.1;
        if (i % 2 == 0)
            push_sample(in);
        else
            push_no_sample(in);
        const auto out = c.tick(in);
        if (c.state() == State::LAND)
        {
            landed = true;
            ASSERT_TRUE(out.log_error);
            ASSERT_NE(out.log_text.find("重捕总超时"), std::string::npos);
        }
    }
    ASSERT_TRUE(landed);
}

TEST(MissionController, IntermittentConfirmFramesNeverTriggerReentry)
{
    auto cfg = test_config();
    cfg.marker_stale_timeout = 0.5;
    cfg.lost_hold_time = 0.2;
    cfg.lost_retry_timeout = 10.0;   // 保持 HOLD_WAIT，不触发爬升
    cfg.reacquire_total_timeout = 1.2;
    cfg.reacquire_confirm_frames = 3;
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_track(c, in);

    // 等标记过期并进入 HOLD_WAIT 恢复。
    for (int i = 0; i < 10 && c.recovery() == Recovery::INACTIVE; ++i)
    {
        in.now_sec += 0.1;
        push_no_sample(in);
        c.tick(in);
    }
    ASSERT_EQ(c.state(), State::TRACK);
    ASSERT_NE(c.recovery(), Recovery::INACTIVE);

    // 每 0.4s 才来 1 帧：仍小于 marker_stale_timeout=0.5，但相邻确认帧间隔 >0.2s，
    // 必须重置连续确认，不能靠 0.4s 间隔凑满 3 帧。
    bool reentered = false;
    bool landed = false;
    for (int i = 0; i < 12 && !landed; ++i)
    {
        in.now_sec += 0.4;
        push_sample(in);
        const auto out = c.tick(in);
        if (out.filter_reset) reentered = true;
        if (c.state() == State::LAND)
        {
            landed = true;
            ASSERT_TRUE(out.log_error);
            ASSERT_NE(out.log_text.find("重捕总超时"), std::string::npos);
        }
    }
    ASSERT_FALSE(reentered);
    ASSERT_TRUE(landed);
}

TEST(MissionController, OdomPauseInterruptsContinuousAlignment)
{
    auto cfg = test_config();
    cfg.align_hold_time = 0.5;
    cfg.marker_stale_timeout = 5.0;   // 只考察断流暂停，不让视觉丢失介入
    cfg.lost_hold_time = 5.0;
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_track(c, in);

    // 已连续稳定 0.4s（未满 0.5s）。
    for (int i = 0; i < 4; ++i)
    {
        in.now_sec += 0.1;
        push_sample(in);
        c.tick(in);
    }
    ASSERT_EQ(c.state(), State::TRACK);

    // 断流 0.9s 后恢复；暂停期间视觉冻结，不能把暂停时间算进连续稳定。
    in.now_sec += 0.1;
    in.odom_stale_sec = 0.4;
    push_no_sample(in);
    auto out = c.tick(in);
    ASSERT_EQ(out.event, Event::WARN_ODOM_PAUSE);

    in.now_sec += 0.9;
    in.odom_stale_sec = 0.0;
    push_sample(in);
    out = c.tick(in);
    ASSERT_EQ(out.event, Event::RECOVER_ODOM_PAUSE);
    ASSERT_EQ(c.state(), State::TRACK);   // 修复前这里会立刻进入 DESCEND

    for (int i = 0; i < 4; ++i)
    {
        in.now_sec += 0.1;
        push_sample(in);
        c.tick(in);
        ASSERT_EQ(c.state(), State::TRACK);
    }
    for (int i = 0; i < 2 && c.state() == State::TRACK; ++i)
    {
        in.now_sec += 0.1;
        push_sample(in);
        c.tick(in);
    }
    ASSERT_EQ(c.state(), State::DESCEND);
}

TEST(MissionController, LandVisualFallbackRequiresLowAltitude)
{
    MissionController c(test_config());
    ControllerInput in = base_input();
    drive_to_land(c, in, true);   // 接近板面时记录了 land_close_sec_

    // 即使 3.5s/2s 条件都满足，高度仍高时不能盲上锁。
    for (int i = 0; i < 45; ++i)
    {
        in.now_sec += 0.1;
        in.armed = true;
        in.alt = 1.0;
        push_no_sample(in);
        const auto out = c.tick(in);
        ASSERT_FALSE(out.request_disarm);
    }

    // 降到接近地面后才允许近距视觉兜底上锁。
    in.alt = 0.15;
    in.now_sec += 0.1;
    push_no_sample(in);
    const auto out = c.tick(in);
    ASSERT_TRUE(out.request_disarm);
    ASSERT_TRUE(out.disarm_visual_fallback);
}

TEST(MissionController, OffboardRequestTimeoutWhileArmedGoesLand)
{
    MissionController c(test_config());
    ControllerInput in = base_input();
    c.tick(in);                     // WAIT
    in.now_sec = 1.1;
    c.tick(in);                     // STREAM
    in.now_sec = 2.2;
    c.tick(in);                     // OFFBOARD_REQ
    ASSERT_EQ(c.state(), State::OFFBOARD_REQ);

    in.now_sec = 7.3;               // 超过 5s 超时
    in.armed = true;                // 外部已提前解锁
    in.offboard = false;
    const auto out = c.tick(in);
    ASSERT_EQ(c.state(), State::LAND);
    ASSERT_TRUE(out.request_land);
    ASSERT_TRUE(out.log_error);
    ASSERT_NE(out.log_text.find("切 OFFBOARD 超时"), std::string::npos);
}

TEST(MissionController, DoneWaitsForDisarmBeforeShutdown)
{
    MissionController c(test_config());
    ControllerInput in = base_input();
    drive_to_land(c, in, true);

    in.now_sec += 0.1;
    in.armed = false;
    auto out = c.tick(in);
    ASSERT_EQ(c.state(), State::DONE);
    ASSERT_EQ(out.event, Event::LANDED_AND_DISARMED);

    // 外部重新解锁：DONE 满 2s 也不能关机，只告警等待。
    in.now_sec += 2.1;
    in.armed = true;
    push_no_sample(in);
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::DONE);
    ASSERT_FALSE(out.shutdown_node);
    ASSERT_EQ(out.event, Event::WARN_DONE_ARMED);

    // 再次上锁后允许退出。
    in.now_sec += 0.1;
    in.armed = false;
    out = c.tick(in);
    ASSERT_TRUE(out.shutdown_node);
}

TEST(MissionController, NonFiniteObservationIsIgnored)
{
    MissionController c(test_config());
    ControllerInput in = base_input();
    drive_to_search(c, in);

    // 世界坐标 NaN 的观测必须被过滤，不能当作捕获标记。
    in.now_sec += 0.1;
    in.observations.clear();
    VisualSample bad_world = sample(in.now_sec);
    bad_world.world_x = std::numeric_limits<double>::quiet_NaN();
    in.observations.push_back(bad_world);
    c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH);

    // 偏航角为 Inf 的观测也必须被过滤，且不能让 wrapPi 进入死循环。
    in.now_sec += 0.1;
    in.observations.clear();
    VisualSample bad_yaw = sample(in.now_sec);
    bad_yaw.yaw_valid = true;
    bad_yaw.yaw_ned = std::numeric_limits<double>::infinity();
    in.observations.push_back(bad_yaw);
    c.tick(in);
    ASSERT_EQ(c.state(), State::SEARCH);

    // 下一帧正常观测仍能正常捕获。
    in.now_sec += 0.1;
    push_sample(in);
    const auto out = c.tick(in);
    ASSERT_EQ(out.to_state, State::TRACK);
    ASSERT_EQ(c.state(), State::TRACK);
}

TEST(MissionController, PauseMidwayStateSwitchDoesNotPushTimerIntoFuture)
{
    MissionController c(test_config());
    ControllerInput in = base_input();
    drive_to_search(c, in);

    // 断流先开始（尚未触发强降），暂停起点为 3.0s。
    in.now_sec = 3.0;
    in.odom_stale_sec = 0.5;
    push_no_sample(in);
    auto out = c.tick(in);
    ASSERT_EQ(out.event, Event::WARN_ODOM_PAUSE);
    ASSERT_EQ(c.state(), State::SEARCH);

    // 暂停中途断流超过 3s，G1 强降进入 LAND（state_enter 写在暂停期间 4.0s）。
    in.now_sec = 4.0;
    in.odom_stale_sec = 3.5;
    push_no_sample(in);
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::LAND);
    ASSERT_TRUE(out.request_land);
    ASSERT_NEAR(c.state_enter_time(), 4.0, 1e-9);

    // 5.0s 恢复：只补偿暂停开始前已有的计时；4.0s 新建的 LAND 起点不能被推到 6.0s。
    in.now_sec = 5.0;
    in.odom_stale_sec = 0.0;
    push_no_sample(in);
    out = c.tick(in);
    ASSERT_EQ(out.event, Event::RECOVER_ODOM_PAUSE);
    ASSERT_EQ(c.state(), State::LAND);
    ASSERT_NEAR(c.state_enter_time(), 4.0, 1e-9);
    ASSERT_GE(in.now_sec - c.state_enter_time(), 0.0);
}

TEST(MissionController, ResetVisionStreamRestartsAlignment)
{
    auto cfg = test_config();
    cfg.align_hold_time = 1.0;
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_track(c, in);

    in.now_sec = 2.7;
    push_sample(in);
    c.tick(in);  // 开始对准
    in.now_sec = 3.2;
    push_sample(in);
    c.tick(in);  // 0.5s < align_hold_time，仍在 TRACK
    ASSERT_EQ(c.state(), State::TRACK);

    c.reset_vision_stream();
    in.now_sec = 3.3;
    push_sample(in);
    c.tick(in);
    in.now_sec = 3.9;
    push_sample(in);
    c.tick(in);  // 距重置后重新对准仅 0.6s；若旧 align_start 未清会被判成 1.2s 而提前下降
    ASSERT_EQ(c.state(), State::TRACK);
    in.now_sec = 4.4;
    push_sample(in);
    c.tick(in);
    ASSERT_EQ(c.state(), State::DESCEND);
}

TEST(MissionController, ResetVisionStreamForgetsCloseDistanceMemory)
{
    MissionController c(test_config());
    ControllerInput in = base_input();
    drive_to_final(c, in);

    // 末段先看到一次近距离样本（< close_land_dist），随后视觉流被重置。
    in.now_sec += 0.05;
    push_sample(in, 0.25);
    c.tick(in);
    c.reset_vision_stream();
    in.observations.clear();

    // 丢视觉后应爬升重捕，而不是凭重置前的近距离记忆"就近转 LAND"。
    for(int i = 0; i < 20 && c.recovery() == Recovery::INACTIVE; ++i)
    {
        in.now_sec += 0.1;
        push_no_sample(in);
        c.tick(in);
    }
    ASSERT_EQ(c.state(), State::FINAL_DESCENT);
    ASSERT_EQ(c.recovery(), Recovery::CLIMBING);
    ASSERT_GE(c.target_altitude(), 2.0 - 1e-9);
}

TEST(MissionController, ClockJumpBackwardResetsTimeBase)
{
    auto cfg = test_config();
    cfg.align_timeout = 1.0;
    cfg.marker_stale_timeout = 5.0;
    cfg.lost_hold_time = 5.0;
    MissionController c(cfg);
    ControllerInput in = base_input();
    drive_to_track(c, in);

    in.now_sec = 2.7;
    push_sample(in, 3.0, 0.3, 0.0);
    c.tick(in);
    ASSERT_EQ(c.state(), State::TRACK);

    // 时间从 2.7 回跳到 1.0：必须重置时间基准，不能留下负的超时差值。
    in.now_sec = 1.0;
    push_sample(in, 3.0, 0.3, 0.0);
    auto out = c.tick(in);
    ASSERT_EQ(out.event, Event::WARN_CLOCK_JUMP);
    ASSERT_EQ(c.state(), State::TRACK);

    // 从回跳后的 1.0 再走 1.1s，原 1.0s 对准超时必须仍然生效。
    in.now_sec = 2.1;
    push_sample(in, 3.0, 0.3, 0.0);
    out = c.tick(in);
    ASSERT_EQ(c.state(), State::LAND);
    ASSERT_TRUE(out.log_error);
    ASSERT_NE(out.log_text.find("对准超时"), std::string::npos);
}

}  // namespace
