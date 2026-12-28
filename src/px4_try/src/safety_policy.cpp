#include "px4_try/safety_policy.hpp"

namespace px4_try {

OdomGuardAction SafetyPolicy::evaluate_odom_guard(
    State state, bool armed, double odom_stale_sec, const ControllerConfig& cfg)
{
    if(state != State::LAND && state != State::DONE &&
       armed && odom_stale_sec > cfg.odom_lost_land_timeout)
        return OdomGuardAction::kForceLand;

    if(odom_stale_sec > 0.0 && state != State::LAND && state != State::DONE)
        return OdomGuardAction::kFreeze;

    return OdomGuardAction::kNone;
}

bool SafetyPolicy::allow_land_close_fallback(
    double now, double state_enter_sec, double land_close_sec,
    double alt, const ControllerConfig& cfg)
{
    return land_close_sec > 0.0 &&
           (now - state_enter_sec > 3.5) &&
           (now - land_close_sec > 2.0) &&
           (alt <= cfg.touchdown_alt + 0.25);
}

}  // namespace px4_try
