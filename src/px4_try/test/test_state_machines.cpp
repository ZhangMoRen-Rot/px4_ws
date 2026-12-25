#include <gtest/gtest.h>

#include "px4_try/flight_state_machine.hpp"
#include "px4_try/mission_state_machine.hpp"

using px4_try::FlightInput;
using px4_try::FlightOutput;
using px4_try::FlightState;
using px4_try::FlightStateMachine;
using px4_try::MissionConfig;
using px4_try::MissionOutput;
using px4_try::MissionResult;
using px4_try::MissionStateMachine;

namespace {

FlightInput make_flight_input(double now)
{
    FlightInput in{};
    in.offboard = false;
    in.armed = false;
    in.mission_done = false;
    in.mission_failed = false;
    in.pos_z = 0.0;
    in.ground_z = 0.0;
    in.target_altitude = 0.0;
    in.now = now;
    in.odom_stale_sec = 0.0;
    in.odom_lost_land_timeout = 3.0;
    return in;
}

void drive_to_takeoff(FlightStateMachine& fsm)
{
    FlightInput in = make_flight_input(1.1);
    fsm.tick(in);                 // WAIT -> STREAM
    in = make_flight_input(2.2);
    fsm.tick(in);                 // STREAM -> OFFBOARD_REQ
    in = make_flight_input(2.3);
    in.offboard = true;
    fsm.tick(in);                 // OFFBOARD_REQ -> ARM_REQ
    in = make_flight_input(2.4);
    in.offboard = true;
    in.armed = true;
    fsm.tick(in);                 // ARM_REQ -> TAKEOFF
    ASSERT_EQ(fsm.state(), FlightState::TAKEOFF);
}

MissionOutput mission_tick(MissionStateMachine& msm, const MissionConfig& cfg,
    bool detected, double dist, double now, uint32_t sample_id)
{
    return msm.tick(detected, dist, 4.0, now, sample_id, false, false, dist, cfg);
}

} // namespace

// ---------------- FlightStateMachine watchdog tests ----------------

TEST(FlightStateMachine, UnarmedOnGroundStaleDoesNotForceLand)
{
    FlightStateMachine fsm;
    FlightInput in = make_flight_input(10.0);
    in.armed = false;
    in.odom_stale_sec = 5.0;
    const FlightOutput out = fsm.tick(in);

    EXPECT_EQ(fsm.state(), FlightState::WAIT);
    EXPECT_FALSE(out.force_land_event);
    EXPECT_FALSE(out.publish_setpoint);
}

TEST(FlightStateMachine, ArmedTakeoffShortStaleFreezesWithoutChangingState)
{
    FlightStateMachine fsm;
    drive_to_takeoff(fsm);

    FlightInput in = make_flight_input(3.0);
    in.offboard = true;
    in.armed = true;
    in.odom_stale_sec = 2.9;
    const FlightOutput out = fsm.tick(in);

    EXPECT_EQ(fsm.state(), FlightState::TAKEOFF);
    EXPECT_FALSE(out.force_land_event);
    EXPECT_FALSE(out.publish_setpoint);
}

TEST(FlightStateMachine, ArmedTakeoffStaleOverTimeoutForcesLand)
{
    FlightStateMachine fsm;
    drive_to_takeoff(fsm);

    FlightInput in = make_flight_input(3.0);
    in.offboard = true;
    in.armed = true;
    in.odom_stale_sec = 3.1;
    const FlightOutput out = fsm.tick(in);

    EXPECT_EQ(fsm.state(), FlightState::LAND);
    EXPECT_TRUE(out.force_land_event);
    EXPECT_TRUE(out.error);
    EXPECT_NE(out.log, nullptr);
}

TEST(FlightStateMachine, LandStaysLandWhenOdomRecovers)
{
    FlightStateMachine fsm;
    drive_to_takeoff(fsm);

    FlightInput in = make_flight_input(3.0);
    in.offboard = true;
    in.armed = true;
    in.odom_stale_sec = 3.1;
    fsm.tick(in);
    ASSERT_EQ(fsm.state(), FlightState::LAND);

    in = make_flight_input(3.2);
    in.offboard = true;
    in.armed = true;
    const FlightOutput out = fsm.tick(in);

    EXPECT_EQ(fsm.state(), FlightState::LAND);
    EXPECT_FALSE(out.force_land_event);
}

TEST(FlightStateMachine, MissionDoneAndStaleSameTickForcesLandOnce)
{
    FlightStateMachine fsm;
    drive_to_takeoff(fsm);

    // TAKEOFF -> MISSION
    FlightInput in = make_flight_input(2.5);
    in.offboard = true;
    in.armed = true;
    in.pos_z = -4.0;
    in.ground_z = 0.0;
    in.target_altitude = 4.0;
    const FlightOutput to_mission = fsm.tick(in);
    ASSERT_EQ(fsm.state(), FlightState::MISSION);
    ASSERT_TRUE(to_mission.start_mission);

    // mission_done 与断流超时同一拍:全局守卫优先,进入 LAND
    in = make_flight_input(2.6);
    in.offboard = true;
    in.armed = true;
    in.mission_done = true;
    in.odom_stale_sec = 3.1;
    const FlightOutput first = fsm.tick(in);
    EXPECT_EQ(fsm.state(), FlightState::LAND);
    EXPECT_TRUE(first.force_land_event);

    // 下一拍仍在 LAND,不能重复触发强降事件
    const FlightOutput second = fsm.tick(in);
    EXPECT_EQ(fsm.state(), FlightState::LAND);
    EXPECT_FALSE(second.force_land_event);
}

TEST(FlightStateMachine, LandDisarmedWhileStillStaleGoesDoneThenShutsDown)
{
    FlightStateMachine fsm;
    drive_to_takeoff(fsm);

    FlightInput in = make_flight_input(3.0);
    in.offboard = true;
    in.armed = true;
    in.odom_stale_sec = 3.1;
    const FlightOutput force = fsm.tick(in);
    ASSERT_EQ(fsm.state(), FlightState::LAND);
    ASSERT_TRUE(force.force_land_event);

    // odom 仍断流,但 PX4 已自动上锁:必须能进 DONE
    in = make_flight_input(3.1);
    in.offboard = true;
    in.armed = false;
    in.odom_stale_sec = 3.5;
    const FlightOutput done = fsm.tick(in);
    EXPECT_EQ(fsm.state(), FlightState::DONE);
    EXPECT_NE(done.log, nullptr);
    EXPECT_FALSE(done.shutdown);

    // 仍在断流,但 DONE 的 2s 计时继续走,最终 shutdown
    in.now = 5.2;
    in.odom_stale_sec = 3.5;
    const FlightOutput shutdown = fsm.tick(in);
    EXPECT_TRUE(shutdown.shutdown);
}

// ---------------- MissionStateMachine regression tests ----------------

TEST(MissionStateMachine, AlignTimeoutFailsAfterTotalBudget)
{
    MissionStateMachine msm;
    MissionConfig cfg;
    cfg.align_timeout = 20.0;
    msm.start_search(0.0);
    ASSERT_EQ(msm.state(), MissionStateMachine::State::SEARCHING);

    mission_tick(msm, cfg, true, 0.2, 1.0, 1);
    ASSERT_EQ(msm.state(), MissionStateMachine::State::TRACKING);

    // 未到总预算
    mission_tick(msm, cfg, true, 0.2, 1.1, 2);
    EXPECT_EQ(msm.state(), MissionStateMachine::State::TRACKING);

    // 超过 align_timeout=20s,仍无法进入阈值 -> FAILED
    const MissionOutput out = mission_tick(msm, cfg, true, 0.2, 21.1, 3);
    EXPECT_EQ(out.result, MissionResult::FAILED);
    EXPECT_TRUE(out.error);
}

TEST(MissionStateMachine, ReacquireNeedsThreeFramesAndResetsFilterOnce)
{
    MissionStateMachine msm;
    MissionConfig cfg;
    cfg.reacquire_confirm_frames = 3;
    msm.start_search(0.0);
    mission_tick(msm, cfg, true, 0.2, 1.0, 1);
    ASSERT_EQ(msm.state(), MissionStateMachine::State::TRACKING);

    // 丢失超过 lost_hold_time -> REACQUIRE
    mission_tick(msm, cfg, false, 0.2, 1.6, 1);
    ASSERT_EQ(msm.state(), MissionStateMachine::State::REACQUIRE);

    MissionOutput out = mission_tick(msm, cfg, true, 0.2, 1.7, 2);
    EXPECT_EQ(msm.state(), MissionStateMachine::State::REACQUIRE);
    EXPECT_FALSE(out.reset_filter);

    out = mission_tick(msm, cfg, true, 0.2, 1.8, 3);
    EXPECT_EQ(msm.state(), MissionStateMachine::State::REACQUIRE);
    EXPECT_FALSE(out.reset_filter);

    out = mission_tick(msm, cfg, true, 0.2, 1.9, 4);
    EXPECT_EQ(msm.state(), MissionStateMachine::State::TRACKING);
    EXPECT_TRUE(out.reset_filter);
    EXPECT_TRUE(out.servo);

    // 已经回到 TRACKING,后续拍不应重复 reset
    out = mission_tick(msm, cfg, true, 0.2, 2.0, 5);
    EXPECT_EQ(msm.state(), MissionStateMachine::State::TRACKING);
    EXPECT_FALSE(out.reset_filter);
}

TEST(MissionStateMachine, IntermittentDetectionStillHitsReacquireTotalTimeout)
{
    MissionStateMachine msm;
    MissionConfig cfg;
    cfg.reacquire_confirm_frames = 3;
    cfg.reacquire_total_timeout = 15.0;
    msm.start_search(0.0);
    mission_tick(msm, cfg, true, 0.2, 1.0, 1);
    ASSERT_EQ(msm.state(), MissionStateMachine::State::TRACKING);

    mission_tick(msm, cfg, false, 0.2, 1.6, 1);
    ASSERT_EQ(msm.state(), MissionStateMachine::State::REACQUIRE);

    // 每隔 0.4s 来一帧单帧检测:永远凑不满连续 3 帧,但最后一帧时间不断刷新;
    // 必须有独立的总超时,否则会无限悬停。
    bool done = false;
    double t = 1.7;
    uint32_t sample = 2;
    for(int i = 0; i < 50 && !done; ++i)
    {
        MissionOutput out = mission_tick(msm, cfg, true, 0.2, t, sample++);
        if(out.result == MissionResult::DONE) { done = true; break; }

        out = mission_tick(msm, cfg, false, 0.2, t + 0.2, sample);
        if(out.result == MissionResult::DONE) { done = true; break; }

        t += 0.4;
    }
    EXPECT_TRUE(done);
}
