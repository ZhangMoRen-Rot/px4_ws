#include <gtest/gtest.h>

#include "px4_try/safety_policy.hpp"

namespace {

using px4_try::ControllerConfig;
using px4_try::OdomGuardAction;
using px4_try::SafetyPolicy;
using px4_try::State;

TEST(SafetyPolicy, OdomGuardTruthTable)
{
    ControllerConfig cfg;
    cfg.odom_lost_land_timeout = 3.0;

    // 正常拍：无断流。
    EXPECT_EQ(SafetyPolicy::evaluate_odom_guard(State::TRACK, true, 0.0, cfg),
              OdomGuardAction::kNone);

    // 小断流：冻结，不触发强降。
    EXPECT_EQ(SafetyPolicy::evaluate_odom_guard(State::TRACK, true, 0.1, cfg),
              OdomGuardAction::kFreeze);

    // 等于阈值不算超时（条件为严格 >）。
    EXPECT_EQ(SafetyPolicy::evaluate_odom_guard(State::TRACK, true, 3.0, cfg),
              OdomGuardAction::kFreeze);
    EXPECT_EQ(SafetyPolicy::evaluate_odom_guard(State::TRACK, true, 3.0001, cfg),
              OdomGuardAction::kForceLand);

    // 未解锁时不断流强降，但仍可冻结。
    EXPECT_EQ(SafetyPolicy::evaluate_odom_guard(State::TRACK, false, 10.0, cfg),
              OdomGuardAction::kFreeze);

    // LAND/DONE 不受断流守卫拦截。
    EXPECT_EQ(SafetyPolicy::evaluate_odom_guard(State::LAND, true, 10.0, cfg),
              OdomGuardAction::kNone);
    EXPECT_EQ(SafetyPolicy::evaluate_odom_guard(State::DONE, true, 10.0, cfg),
              OdomGuardAction::kNone);
}

TEST(SafetyPolicy, LandCloseFallbackTruthTable)
{
    ControllerConfig cfg;
    cfg.touchdown_alt = 0.20;

    // 正常满足：曾近距看到、满 3.5s/2.0s、高度在门控内。
    EXPECT_TRUE(SafetyPolicy::allow_land_close_fallback(10.0, 1.0, 2.0, 0.45, cfg));
    EXPECT_TRUE(SafetyPolicy::allow_land_close_fallback(10.0, 1.0, 2.0, 0.20, cfg));

    // 高度门控是 <=：0.45 允许，0.451 拒绝。
    EXPECT_FALSE(SafetyPolicy::allow_land_close_fallback(10.0, 1.0, 2.0, 0.451, cfg));

    // 从未近距看到板，永远不允许。
    EXPECT_FALSE(SafetyPolicy::allow_land_close_fallback(10.0, 1.0, 0.0, 0.20, cfg));

    // 3.5s/2.0s 都是严格 >。
    EXPECT_FALSE(SafetyPolicy::allow_land_close_fallback(4.5, 1.0, 2.0, 0.20, cfg));
    EXPECT_FALSE(SafetyPolicy::allow_land_close_fallback(4.0, 0.0, 2.0, 0.20, cfg));
}

}  // namespace
