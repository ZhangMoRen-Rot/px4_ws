#pragma once

#include "px4_try/mission_controller.hpp"

namespace px4_try {

// 全局断流守卫的裁决结果（无状态纯策略，不直接修改状态或输出动作）。
enum class OdomGuardAction {
    kNone,
    kFreeze,
    kForceLand
};

// 安全策略：只回答“现在允许/要求什么”，不拥有状态、不发命令。
// 真正执行状态切换、日志和 ControllerOutput 仍由 MissionController 负责。
struct SafetyPolicy {
    // G1 强制降落优先于 G2 冻结；LAND/DONE 不受断流守卫拦截。
    static OdomGuardAction evaluate_odom_guard(
        State state, bool armed, double odom_stale_sec, const ControllerConfig& cfg);

    // LAND 阶段近距视觉兜底上锁许可：
    // 必须曾经近距看到板、进入 LAND 满 3.5s、最后近距视觉满 2s、且高度接近地面。
    static bool allow_land_close_fallback(
        double now, double state_enter_sec, double land_close_sec,
        double alt, const ControllerConfig& cfg);
};

}  // namespace px4_try
