#include <gtest/gtest.h>

#include "px4_onboard_test/offboard_logic.hpp"

using namespace px4_onboard_test;

namespace {

LogicInput make_input(double t, bool pos = true, bool heading = true,
                      bool offboard = false, bool armed = false, double alt = 0.0,
                      bool land_mode = false, bool status_fresh = true,
                      bool pilot_override = false)
{
    LogicInput in;
    in.now_sec = t;
    in.has_position = pos;
    in.status_fresh = status_fresh;
    in.heading_ok = heading;
    in.offboard_active = offboard;
    in.land_mode_active = land_mode;
    in.pilot_override = pilot_override;
    in.armed = armed;
    in.alt = alt;
    return in;
}

// 节点用: 每拍 tick 后按 request_* / out.send_land 发命令; 测试也按这个顺序调用.
struct Step {
    LogicOutput out;
    bool offboard = false;
    bool arm = false;
    bool land = false;
};

Step step(OffboardLogic &logic, const LogicInput &in)
{
    Step s;
    s.out = logic.tick(in);
    s.offboard = logic.request_offboard();
    s.arm = logic.request_arm();
    s.land = s.out.send_land;
    return s;
}

void drive_to_hover(OffboardLogic &logic, const OffboardLogic::Config &cfg)
{
    logic.reset(make_input(0.0), cfg);
    step(logic, make_input(0.5));                                     // WAIT -> STREAM
    step(logic, make_input(1.5));                                     // STREAM 1s -> OFFBOARD_REQ
    step(logic, make_input(1.6, true, true, true, false));            // OFFBOARD -> ARM_REQ
    step(logic, make_input(1.7, true, true, true, true, 0.0));        // armed -> TAKEOFF
    step(logic, make_input(2.0, true, true, true, true, cfg.takeoff_height));  // -> HOVER
    ASSERT_EQ(logic.state(), LogicState::HOVER);
}

}  // namespace

TEST(OffboardLogic, WaitsForPositionThenStreamsOffboard)
{
    OffboardLogic::Config cfg;
    OffboardLogic logic;
    logic.reset(make_input(0.0, false), cfg);

    Step s = step(logic, make_input(1.0, false));
    EXPECT_EQ(logic.state(), LogicState::WAIT);
    EXPECT_FALSE(s.out.publish_heartbeat);
    EXPECT_FALSE(s.offboard);

    s = step(logic, make_input(2.0, true, false));  // 地面 heading_good_for_control=false 也不阻塞
    EXPECT_EQ(logic.state(), LogicState::STREAM);

    s = step(logic, make_input(2.5));
    EXPECT_EQ(logic.state(), LogicState::STREAM);
    EXPECT_TRUE(s.out.publish_heartbeat);
    EXPECT_TRUE(s.out.publish_setpoint);

    s = step(logic, make_input(3.0));  // 2.0 + 1.0 -> OFFBOARD_REQ
    EXPECT_EQ(logic.state(), LogicState::OFFBOARD_REQ);
    EXPECT_TRUE(s.offboard);

    s = step(logic, make_input(3.05));  // 只请求一次
    EXPECT_FALSE(s.offboard);
}

TEST(OffboardLogic, FullFlowStreamOffboardArmTakeoffHoverLandDone)
{
    OffboardLogic::Config cfg;
    OffboardLogic logic;
    logic.reset(make_input(0.0), cfg);

    step(logic, make_input(0.5));
    ASSERT_EQ(logic.state(), LogicState::STREAM);
    Step s = step(logic, make_input(1.5));  // 0.5+1.0 -> OFFBOARD_REQ
    ASSERT_EQ(logic.state(), LogicState::OFFBOARD_REQ);
    EXPECT_TRUE(s.offboard);

    s = step(logic, make_input(1.6));  // 还没切进 offboard
    EXPECT_FALSE(s.offboard);
    EXPECT_EQ(logic.state(), LogicState::OFFBOARD_REQ);

    s = step(logic, make_input(1.7, true, true, true, false, 0.0));  // OFFBOARD 了 -> ARM_REQ
    EXPECT_EQ(logic.state(), LogicState::ARM_REQ);
    EXPECT_TRUE(s.arm);

    s = step(logic, make_input(1.8, true, true, true, true, 0.0));  // 解锁 -> TAKEOFF
    EXPECT_EQ(logic.state(), LogicState::TAKEOFF);
    s = step(logic, make_input(1.9, true, true, true, true, 0.0));
    EXPECT_TRUE(s.out.publish_setpoint);
    EXPECT_DOUBLE_EQ(s.out.setpoint_alt, cfg.takeoff_height);

    step(logic, make_input(2.0, true, true, true, true, 1.0));
    EXPECT_EQ(logic.state(), LogicState::TAKEOFF);
    step(logic, make_input(3.0, true, true, true, true, 1.4));  // >=1.5-0.15 -> HOVER
    EXPECT_EQ(logic.state(), LogicState::HOVER);

    // 悬停 4.9s 还在 HOVER, 5.0s 后进入 LAND
    step(logic, make_input(7.9, true, true, true, true, 1.5));
    EXPECT_EQ(logic.state(), LogicState::HOVER);
    s = step(logic, make_input(8.0, true, true, true, true, 1.5));  // 3.0+5.0 -> LAND
    EXPECT_EQ(logic.state(), LogicState::LAND);
    EXPECT_TRUE(s.land);
    EXPECT_TRUE(s.out.publish_heartbeat);  // 进入当拍仍是 HOVER 的心跳
    EXPECT_TRUE(s.out.publish_setpoint);

    // LAND 后停心跳/setpoint; 未确认 AUTO_LAND 前持续请求 NAV_LAND
    s = step(logic, make_input(8.1, true, true, false, true, 1.5));
    EXPECT_FALSE(s.out.publish_heartbeat);
    EXPECT_FALSE(s.out.publish_setpoint);
    EXPECT_TRUE(s.land);
    s = step(logic, make_input(8.2, true, true, false, true, 1.4, true));
    EXPECT_FALSE(s.land);  // 已进入 AUTO_LAND, 不再重发

    s = step(logic, make_input(8.5, true, true, false, true, 1.0, true));
    EXPECT_EQ(logic.state(), LogicState::LAND);

    s = step(logic, make_input(9.0, true, true, false, false, 0.0, true));  // 触地且上锁 -> DONE
    EXPECT_EQ(logic.state(), LogicState::DONE);
    EXPECT_TRUE(logic.success());
    EXPECT_FALSE(logic.failed());

    s = step(logic, make_input(10.5, true, true, false, false, 0.0, true));
    EXPECT_FALSE(s.out.finished);
    s = step(logic, make_input(11.0, true, true, false, false, 0.0, true));
    EXPECT_TRUE(s.out.finished);
}

TEST(OffboardLogic, OffboardTimeoutGivesUp)
{
    OffboardLogic::Config cfg;
    cfg.offboard_timeout = 2.0;
    OffboardLogic logic;
    logic.reset(make_input(0.0), cfg);
    step(logic, make_input(0.0));  // WAIT: 有位置 -> STREAM
    step(logic, make_input(1.0));  // STREAM 1s -> OFFBOARD_REQ
    ASSERT_EQ(logic.state(), LogicState::OFFBOARD_REQ);
    step(logic, make_input(1.1));
    step(logic, make_input(3.1));  // 1.0 + 2.0 < 3.1 -> DONE
    EXPECT_EQ(logic.state(), LogicState::DONE);
    EXPECT_TRUE(logic.failed());
    EXPECT_FALSE(logic.success());
    EXPECT_EQ(logic.failure_reason(), "切 OFFBOARD 超时");
}

TEST(OffboardLogic, ArmTimeoutGivesUp)
{
    OffboardLogic::Config cfg;
    cfg.arm_timeout = 2.0;
    OffboardLogic logic;
    logic.reset(make_input(0.0), cfg);
    step(logic, make_input(0.0));
    step(logic, make_input(1.0));
    Step s = step(logic, make_input(1.1, true, true, true, false));
    ASSERT_EQ(logic.state(), LogicState::ARM_REQ);
    EXPECT_TRUE(s.arm);
    step(logic, make_input(3.2, true, true, true, false));
    EXPECT_EQ(logic.state(), LogicState::DONE);
    EXPECT_TRUE(logic.failed());
    EXPECT_EQ(logic.failure_reason(), "解锁超时");
}

TEST(OffboardLogic, TakeoffTimeoutLandsDirectly)
{
    OffboardLogic::Config cfg;
    cfg.takeoff_timeout = 2.0;
    OffboardLogic logic;
    logic.reset(make_input(0.0), cfg);
    step(logic, make_input(0.0));
    step(logic, make_input(1.0));
    step(logic, make_input(1.1, true, true, true, false));  // ARM_REQ
    step(logic, make_input(1.2, true, true, true, true));   // TAKEOFF
    ASSERT_EQ(logic.state(), LogicState::TAKEOFF);
    Step s = step(logic, make_input(3.3, true, true, true, true, 0.2));  // 1.2+2.0 < 3.3 -> LAND
    EXPECT_EQ(logic.state(), LogicState::LAND);
    EXPECT_TRUE(s.land);
    EXPECT_TRUE(logic.failed());
    EXPECT_EQ(logic.failure_reason(), "起飞超时");
    s = step(logic, make_input(3.35, true, true, false, true, 0.2));
    EXPECT_FALSE(s.out.publish_heartbeat);
    EXPECT_TRUE(s.land);
    // 即使后来安全触地上锁, 失败任务也不能报成功
    step(logic, make_input(5.0, true, true, false, false, 0.0, true));
    EXPECT_EQ(logic.state(), LogicState::DONE);
    EXPECT_FALSE(logic.success());
    EXPECT_TRUE(logic.failed());
}

TEST(OffboardLogic, LandTimeoutGivesUp)
{
    OffboardLogic::Config cfg;
    cfg.hover_time = 0.1;
    cfg.land_timeout = 2.0;
    OffboardLogic logic;
    logic.reset(make_input(0.0), cfg);
    step(logic, make_input(0.0));
    step(logic, make_input(1.0));
    step(logic, make_input(1.1, true, true, true, false));
    step(logic, make_input(1.2, true, true, true, true));  // TAKEOFF
    step(logic, make_input(2.0, true, true, true, true, 1.5));  // HOVER
    ASSERT_EQ(logic.state(), LogicState::HOVER);
    step(logic, make_input(2.1, true, true, true, true, 1.5));  // 2.0+0.1 -> LAND
    ASSERT_EQ(logic.state(), LogicState::LAND);
    step(logic, make_input(2.2, true, true, false, true, 1.5, true));
    step(logic, make_input(4.3, true, true, false, true, 0.0, true));  // 2.1+2.0 < 4.3 -> DONE
    EXPECT_EQ(logic.state(), LogicState::DONE);
    EXPECT_TRUE(logic.failed());
    EXPECT_FALSE(logic.success());
    EXPECT_EQ(logic.failure_reason(), "降落超时");
}

TEST(OffboardLogic, BriefPositionLossBelowTimeoutDoesNotAbort)
{
    OffboardLogic::Config cfg;
    OffboardLogic logic;
    drive_to_hover(logic, cfg);
    Step s = step(logic, make_input(2.2, false, true, true, true, 1.5));
    EXPECT_EQ(logic.state(), LogicState::HOVER);
    EXPECT_TRUE(s.out.publish_heartbeat);
    s = step(logic, make_input(2.4, false, true, true, true, 1.5));  // 距上次有效 0.4s < 0.5s
    EXPECT_EQ(logic.state(), LogicState::HOVER);
    s = step(logic, make_input(2.45, true, true, true, true, 1.5));
    EXPECT_EQ(logic.state(), LogicState::HOVER);
}

TEST(OffboardLogic, PositionLossBeforeArmAbortsTask)
{
    OffboardLogic::Config cfg;
    cfg.position_loss_timeout = 0.5;
    OffboardLogic logic;
    logic.reset(make_input(0.0), cfg);
    step(logic, make_input(0.5));  // STREAM
    ASSERT_EQ(logic.state(), LogicState::STREAM);
    step(logic, make_input(0.8, false));  // 0.3s < 0.5s
    EXPECT_EQ(logic.state(), LogicState::STREAM);
    step(logic, make_input(1.1, false));  // 0.6s >= 0.5s -> DONE fail
    EXPECT_EQ(logic.state(), LogicState::DONE);
    EXPECT_TRUE(logic.failed());
    EXPECT_EQ(logic.failure_reason(), "定位失效,放弃任务");
}

TEST(OffboardLogic, PositionLossInAirTriggersLandAndFails)
{
    OffboardLogic::Config cfg;
    OffboardLogic logic;
    drive_to_hover(logic, cfg);
    step(logic, make_input(2.2, false, true, true, true, 1.5));
    Step s = step(logic, make_input(2.6, false, true, true, true, 1.5));  // 0.6s >= 0.5s -> LAND
    EXPECT_EQ(logic.state(), LogicState::LAND);
    EXPECT_TRUE(logic.failed());
    EXPECT_EQ(logic.failure_reason(), "飞行中定位失效");
    EXPECT_TRUE(s.land);

    step(logic, make_input(4.0, true, true, false, false, 0.0, true));
    EXPECT_EQ(logic.state(), LogicState::DONE);
    EXPECT_FALSE(logic.success());
    EXPECT_TRUE(logic.failed());
}

TEST(OffboardLogic, OffboardLossInAirTriggersLand)
{
    OffboardLogic::Config cfg;
    OffboardLogic logic;
    drive_to_hover(logic, cfg);
    step(logic, make_input(2.2, true, true, false, true, 1.5));
    Step s = step(logic, make_input(2.6, true, true, false, true, 1.5));  // 0.6s >= 0.5s -> LAND
    EXPECT_EQ(logic.state(), LogicState::LAND);
    EXPECT_TRUE(logic.failed());
    EXPECT_EQ(logic.failure_reason(), "OFFBOARD 模式丢失");
    EXPECT_TRUE(s.land);
}

TEST(OffboardLogic, PrematureDisarmInAirFails)
{
    OffboardLogic::Config cfg;
    OffboardLogic logic;
    drive_to_hover(logic, cfg);
    step(logic, make_input(2.1, true, true, true, false, 1.5));
    EXPECT_EQ(logic.state(), LogicState::DONE);
    EXPECT_TRUE(logic.failed());
    EXPECT_FALSE(logic.success());
    EXPECT_EQ(logic.failure_reason(), "飞行中提前上锁");
}

TEST(OffboardLogic, AltitudeExceededTriggersLand)
{
    OffboardLogic::Config cfg;
    OffboardLogic logic;
    drive_to_hover(logic, cfg);
    Step s = step(logic, make_input(2.1, true, true, true, true, cfg.max_altitude + 0.1));
    EXPECT_EQ(logic.state(), LogicState::LAND);
    EXPECT_TRUE(logic.failed());
    EXPECT_EQ(logic.failure_reason(), "高度超限");
    EXPECT_TRUE(s.land);
}

TEST(OffboardLogic, LandWaitsForDisarmThenUsesAltitude)
{
    OffboardLogic::Config cfg;
    OffboardLogic logic;
    drive_to_hover(logic, cfg);
    step(logic, make_input(7.1, true, true, true, true, 1.5));  // 2.0+5.0 -> LAND
    ASSERT_EQ(logic.state(), LogicState::LAND);

    // 已触地但尚未上锁, 保持 LAND
    step(logic, make_input(7.5, true, true, false, true, 0.0, true));
    EXPECT_EQ(logic.state(), LogicState::LAND);
    EXPECT_FALSE(logic.success());

    // 上锁且高度接近地面 -> 成功 (不依赖 PX4 默认未桥接的 vehicle_land_detected)
    step(logic, make_input(7.6, true, true, false, false, 0.3, true));
    EXPECT_EQ(logic.state(), LogicState::DONE);
    EXPECT_TRUE(logic.success());
    EXPECT_FALSE(logic.failed());
}

TEST(OffboardLogic, DisarmInAirFailsNotSuccess)
{
    OffboardLogic::Config cfg;
    OffboardLogic logic;
    drive_to_hover(logic, cfg);
    step(logic, make_input(7.1, true, true, true, true, 1.5));  // -> LAND
    ASSERT_EQ(logic.state(), LogicState::LAND);
    step(logic, make_input(7.5, true, true, false, false, 1.0, true));
    EXPECT_EQ(logic.state(), LogicState::DONE);
    EXPECT_FALSE(logic.success());
    EXPECT_TRUE(logic.failed());
    EXPECT_EQ(logic.failure_reason(), "空中异常上锁");
}

TEST(OffboardLogic, StatusStaleInAirTriggersLand)
{
    OffboardLogic::Config cfg;
    OffboardLogic logic;
    drive_to_hover(logic, cfg);
    // status 断流: armed/offboard 都不可信, 不清零故障, 连续 0.5s 后触发遥测断流保护
    step(logic, make_input(2.2, true, true, false, false, 1.5, false, false));
    Step s = step(logic, make_input(2.6, true, true, false, false, 1.5, false, false));
    EXPECT_EQ(logic.state(), LogicState::LAND);
    EXPECT_TRUE(logic.failed());
    EXPECT_EQ(logic.failure_reason(), "遥测断流");
    EXPECT_TRUE(s.land);
}

TEST(OffboardLogic, LandRetriesWhenStatusStale)
{
    OffboardLogic::Config cfg;
    OffboardLogic logic;
    drive_to_hover(logic, cfg);
    step(logic, make_input(7.1, true, true, true, true, 1.5));  // -> LAND
    ASSERT_EQ(logic.state(), LogicState::LAND);
    Step s = step(logic, make_input(7.2, true, true, false, false, 0.0, true, false));
    EXPECT_EQ(logic.state(), LogicState::LAND);
    EXPECT_TRUE(s.land);  // 状态不可信时仍持续重发 NAV_LAND
}

TEST(OffboardLogic, PilotOverrideIgnoredBeforeTakeoff)
{
    OffboardLogic::Config cfg;
    OffboardLogic logic;
    logic.reset(make_input(0.0, true, true, false, false, 0.0, false, true, false), cfg);
    // 地面 PX4 默认 POSCTL: STREAM/OFFBOARD_REQ/ARM_REQ 阶段 pilot_override=true 不触发接管
    step(logic, make_input(0.5, true, true, false, false, 0.0, false, true, true));
    ASSERT_EQ(logic.state(), LogicState::STREAM);
    step(logic, make_input(1.5, true, true, false, false, 0.0, false, true, true));
    ASSERT_EQ(logic.state(), LogicState::OFFBOARD_REQ);
    step(logic, make_input(1.6, true, true, true, false, 0.0, false, true, true));
    ASSERT_EQ(logic.state(), LogicState::ARM_REQ);
    step(logic, make_input(1.7, true, true, true, true, 0.0, false, true, true));
    ASSERT_EQ(logic.state(), LogicState::TAKEOFF);
    // 进入 TAKEOFF 后飞手切手动才算接管
    Step s = step(logic, make_input(1.8, true, true, false, true, 0.0, false, true, true));
    EXPECT_EQ(logic.state(), LogicState::DONE);
    EXPECT_TRUE(logic.failed());
    EXPECT_EQ(logic.failure_reason(), "飞手接管");
    EXPECT_FALSE(s.out.publish_heartbeat);
    EXPECT_FALSE(s.out.publish_setpoint);
}

TEST(OffboardLogic, PilotOverrideStopsOutput)
{
    OffboardLogic::Config cfg;
    OffboardLogic logic;
    drive_to_hover(logic, cfg);
    Step s = step(logic, make_input(2.1, true, true, false, true, 1.5, false, true, true));
    EXPECT_EQ(logic.state(), LogicState::DONE);
    EXPECT_TRUE(logic.failed());
    EXPECT_EQ(logic.failure_reason(), "飞手接管");
    EXPECT_FALSE(s.out.publish_heartbeat);
    EXPECT_FALSE(s.out.publish_setpoint);
    EXPECT_FALSE(s.land);
}

TEST(OffboardLogic, WaitRequiresFreshStatus)
{
    OffboardLogic::Config cfg;
    OffboardLogic logic;
    logic.reset(make_input(0.0, true, true, false, false, 0.0, false, false), cfg);
    step(logic, make_input(1.0, true, true, false, false, 0.0, false, false));
    EXPECT_EQ(logic.state(), LogicState::WAIT);
    step(logic, make_input(2.0, true, true, false, false, 0.0, false, true));
    EXPECT_EQ(logic.state(), LogicState::STREAM);
}

TEST(OffboardLogic, StatusLossBeforeArmAbortsTask)
{
    OffboardLogic::Config cfg;
    OffboardLogic logic;
    logic.reset(make_input(0.0), cfg);
    step(logic, make_input(0.5));  // STREAM
    ASSERT_EQ(logic.state(), LogicState::STREAM);
    step(logic, make_input(0.8, true, true, false, false, 0.0, false, false));
    EXPECT_EQ(logic.state(), LogicState::STREAM);
    step(logic, make_input(1.1, true, true, false, false, 0.0, false, false));
    EXPECT_EQ(logic.state(), LogicState::DONE);
    EXPECT_TRUE(logic.failed());
    EXPECT_EQ(logic.failure_reason(), "遥测断流,放弃任务");
}
