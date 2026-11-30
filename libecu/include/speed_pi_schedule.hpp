/** @file speed_pi_schedule.hpp @brief Compile and interpolate the motor's speed PI calibration. */
#ifndef LIBECU_SPEED_PI_SCHEDULE_HPP
#define LIBECU_SPEED_PI_SCHEDULE_HPP

#include "motor_config.hpp"
#include "numeric_ops.hpp"
#include <array>
#include <cstdint>
#include <iterator>
#include <type_traits>

namespace libecu::motor_config {

template<class Kernel, const auto& Curve>
inline constexpr auto native_speed_pi_curve = [] {
    using Speed = typename Kernel::Input;
    using Gain = typename Kernel::Gain;
    static_assert(std::size(Curve) > 0, "A speed PI curve must have at least one point");
    static_assert([] {
        float previous = -1.0f;
        for (const auto& p : Curve) {
            if (!(p.kp >= 0 && p.ki >= 0 && p.upper_rps >= 0 &&
                  constant<Speed>(p.upper_rps) > constant<Speed>(previous))) return false;
            previous = p.upper_rps;
        }
        return true;
    }(), "Speed PI gains must be nonnegative and speed breakpoints strictly increasing");
    std::array<SpeedPiPoint<Gain, Speed>, std::size(Curve)> native{};
    for (std::size_t i = 0; i < native.size(); ++i) {
        const auto& p = Curve[i];
        native[i] = {constant<Gain>(p.kp), constant<Gain>(p.ki), constant<Speed>(p.upper_rps)};
    }
    return native;
}();

/** @brief Interpolate speed gains from the magnitude of filtered mechanical rev/s, in native PI formats. */
template<class Kernel, const auto& Curve = speed_pi_curve>
constexpr typename Kernel::Gains scheduledSpeedGains(typename Kernel::Input feedback) noexcept {
    using Gain = typename Kernel::Gain;
    constexpr auto& points = native_speed_pi_curve<Kernel, Curve>;
    const auto sample = [](Gain kp, Gain ki) -> typename Kernel::Gains {
        return {kp, ki, divideByInteger<typename Kernel::StepGain>(ki, 2u * Kernel::FREQUENCY_HZ)};
    };
    const auto speed = numericAbs(feedback);
    if constexpr (points.size() == 2) {
        // Preserve the original multiply/round sequence when the slope reaches both endpoints exactly.
        constexpr auto from = points.front(), to = points.back();
        constexpr auto width = to.upper_rps - from.upper_rps;
        constexpr auto kp_slope = divideTo<Gain>(from.kp - to.kp, width);
        constexpr auto ki_slope = divideTo<Gain>(from.ki - to.ki, width);
        if constexpr (from.kp - multiplyTo<Gain>(width, kp_slope) == to.kp &&
                      from.ki - multiplyTo<Gain>(width, ki_slope) == to.ki) {
            const auto distance = numericClamp(speed, from.upper_rps, to.upper_rps) - from.upper_rps;
            return sample(from.kp - multiplyTo<Gain>(distance, kp_slope),
                          from.ki - multiplyTo<Gain>(distance, ki_slope));
        }
    }

    auto upper = points.begin();
    while (upper != &points.back() && speed > upper->upper_rps) ++upper;
    Gain kp = upper->kp, ki = upper->ki;
    if (upper != points.begin() && speed < upper->upper_rps) {
        const auto& lower = *(upper - 1);
        if constexpr (std::is_same_v<Gain, float>) {
            const auto part = (speed - lower.upper_rps) / (upper->upper_rps - lower.upper_rps);
            kp = lower.kp + (kp - lower.kp) * part;
            ki = lower.ki + (ki - lower.ki) * part;
        } else {
            const auto offset = speed.raw() - lower.upper_rps.raw();
            const auto width = upper->upper_rps.raw() - lower.upper_rps.raw();
            const auto interpolate = [offset, width](Gain from, Gain to) {
                // The slope need not fit in Gain; interpolate between the representable endpoints.
                const auto delta = int64_t(to.raw() - from.raw()) * offset;
                return Gain::fromRaw(from.raw() + fixed_detail::roundedDivide(delta, width));
            };
            kp = interpolate(lower.kp, kp);
            ki = interpolate(lower.ki, ki);
        }
    }
    return sample(kp, ki);
}

} // namespace libecu::motor_config
#endif // LIBECU_SPEED_PI_SCHEDULE_HPP
