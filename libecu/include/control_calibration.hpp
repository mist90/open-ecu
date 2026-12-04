/** @file control_calibration.hpp @brief Speed-PI calibration and integral limits. */
#ifndef LIBECU_CONTROL_CALIBRATION_HPP
#define LIBECU_CONTROL_CALIBRATION_HPP

#include "numeric_ops.hpp"
#include <algorithm>

namespace libecu::motor_config {
/** @brief Speed PI gains at an absolute mechanical speed; hold the first and last pair outside the curve. */
template<class Gain = float, class Speed = float>
struct SpeedPiPoint {
    Gain kp, ki;
    Speed upper_rps;
};
} // namespace libecu::motor_config

namespace libecu {

struct RollingIntegralLimit {
    float standstill_a{}, start_rps{}, amps_per_rps{}; // Zero slope disables the rolling limit.
};

/** @brief Bound the positive integral by motion in the commanded direction and the actual current limit. */
template<class P, const RollingIntegralLimit& Limit>
inline typename P::Current rollingIntegralCeiling(typename P::Speed measured_rps,
                                                  typename P::Current maximum) noexcept {
    static_assert(Limit.standstill_a >= 0 && Limit.start_rps >= 0 && Limit.amps_per_rps >= 0);
    using Speed = typename P::Speed;
    using Current = typename P::Current;
    if constexpr (Limit.amps_per_rps == 0) return maximum;
    constexpr auto start = constant<Speed>(Limit.start_rps), slope = constant<Speed>(Limit.amps_per_rps);
    constexpr auto base = constant<Current>(Limit.standstill_a);
    return std::min(maximum, base + multiplyTo<Current>(std::max(measured_rps, start) - start, slope));
}

} // namespace libecu
#endif // LIBECU_CONTROL_CALIBRATION_HPP
