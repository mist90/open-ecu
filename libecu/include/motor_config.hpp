/**
 * @file motor_config.hpp
 * @brief Per-motor configuration for the ECU
 *
 * Properties of the machine on the shaft: pole count, electrical model,
 * limits and loop tuning. Properties of the board it is driven from - PWM and
 * control-loop rates, dead time, DC link voltage, shunt and divider values -
 * belong to the port and reach the ECU through libecu::BoardInfo.
 */

#ifndef LIBECU_MOTOR_CONFIG_HPP
#define LIBECU_MOTOR_CONFIG_HPP

#include "control_calibration.hpp"
#include "current_loop_tuning.hpp"
#include <array>
#include <iterator>

namespace libecu::motor_config {

/** @brief Speed PI gains at an absolute mechanical speed; hold the first and last pair outside the curve. */
template<class Gain = float, class Speed = float>
struct SpeedPiPoint {
    Gain kp, ki;
    Speed upper_rps;
};

// The target selects the machine. Each machine has one calibration.
#ifdef MOTOR_1
#define BLDC_NUM_POLES 40
#define BLDC_MAX_CURRENT 45.0f
#define BLDC_MIN_CURRENT  -6.0f
#define BLDC_MAX_SPEED 12.0f
#define BLDC_MAX_ACCELERATION 4.0f
// Thermal cut-out, degrees C, measured by the NTC on the board. Above this the
// drive goes to NEUTRAL, the same way over-voltage does. Not yet calibrated
// against a reference thermometer - see the NTC note in stm32_adc.cpp.
#define BLDC_MAX_TEMPERATURE 100.0f
#define BLDC_INVERTION false
// {Kp, Ki, mechanical rev/s}. Interpolate between adjacent points; equal pairs form a plateau.
inline constexpr SpeedPiPoint<> speed_pi_curve[] = {
    {27.5f, 12.0f, 0.125f},
    {11.0f,  3.0f, 1.0f},
};
#define BLDC_PLL_KP 50.0f
#define BLDC_PLL_KI 1250.0f
// Mechanical velocity PI feedback only. Set to 0 for a stock-PLL comparison build.
#ifndef LIBECU_HALL_PERIOD_SPEED
#define LIBECU_HALL_PERIOD_SPEED 1
#endif

// Hall sectors/s (120 per mechanical revolution here). Both axes recover full
// PI authority after the low-speed ramp; only Iq fades again at high speed.
inline constexpr ErrorWeightRamp low_speed_weight{60, 75, 1.0f / 16};
inline constexpr CurrentLoopCalibration current_loop{
    {low_speed_weight, {}}, {low_speed_weight, {360, 480, 1.0f / 16}}, true
};
// The integral earns 16 A/(rev/s) above 7.5 RPM, within the configured current limit.
inline constexpr RollingIntegralLimit rolling_integral{12.0f, 0.125f, 16.0f};
inline constexpr float speed_integral_max_a = BLDC_MAX_CURRENT;
inline constexpr float soft_start_rps2 = BLDC_MAX_ACCELERATION; // Mechanical speed command ramp.
// Retain 1/8 of fast speed error within a 0.25 RPS band around its moving mean.
// Sustained error and large transients still reach the PI (no steady-state deadband).
inline constexpr float velocity_error_band_rps = .25f, velocity_fast_weight = .125f;
inline constexpr float velocity_error_alpha = 1.f/80; // 100 Hz service, ~0.8 s.
#define BLDC_SIX_STEP_USE_MOTOR_MODEL true
#define BLDC_CURRENT_FALLBACK_KP 0.1f
#define BLDC_CURRENT_FALLBACK_KI 50.0f
#define BLDC_START_WITH_FOC true
#define BLDC_FOC_ANGLE_OFFSET_DEG -60.0f
// Electrical model of one phase, used for model-based six-step PI tuning.
//
// ke and R were identified from a captured no-load speed sweep over 14
// operating points (0.30 V rms fit).
// L is NOT the demag-window figure (5.2 mH) - that quantises to whole PWM
// cycles and over-estimated by an order of magnitude. This value is backed out
// of the measured closed-loop current step: L = kp*Vbus/(2*w_measured), with
// the step settling in ~1.05 ms at kp = 0.1.
//
// R is an upper bound: a no-load speed sweep cannot separate winding resistance
// from the dead-time and diode drops, so ki (which scales with R) is the less
// trustworthy of the two gains.
#define BLDC_KE_V_S_PER_RAD_E   1.2336e-2f
#define BLDC_R_PHASE_OHM        0.658f
#define BLDC_L_PHASE_H          0.0007f
// Six-step current-loop bandwidth. Measured sweep against the old hand-tuned gains
// (which are themselves ~356 Hz by the same formula):
//   500 Hz: mean |Ierr| -15%/-9% at 5/8 RPS, worst case and commutation swing
//           unchanged, duty activity 1.4x
//   800 Hz: mean |Ierr| -35%/-24%, but at 8 RPS the commutation swing grows
//           26% and p95 11%, and duty activity is 2.3x
// 500 Hz ships because it never regresses; raise it if mean accuracy matters
// more than worst-case excursion.
#define BLDC_ILOOP_BW_HZ        500.0f
// Measured drive's d/q gains (125-Hz model tuning with filtered feedback).
inline constexpr PiParameters foc_current_pi{0.549775f, 516.792f};
#else
// JK42BLS01, FOC qualified unloaded on STM32G431 at 20 V.
#define BLDC_NUM_POLES 8
#define BLDC_MAX_CURRENT 6.0f
#define BLDC_MIN_CURRENT  -6.0f
#define BLDC_MAX_SPEED 200.0f
#define BLDC_MAX_ACCELERATION 20.0f
#define BLDC_MAX_TEMPERATURE 100.0f
#define BLDC_INVERTION true
inline constexpr SpeedPiPoint<> speed_pi_curve[] = {{0.025f, 0.025f, 0.0f}};
inline constexpr CurrentLoopCalibration current_loop{};
inline constexpr RollingIntegralLimit rolling_integral{};
inline constexpr float speed_integral_max_a = 12.0f;
inline constexpr float soft_start_rps2 = BLDC_MAX_ACCELERATION;
inline constexpr float velocity_error_band_rps = 0.f, velocity_fast_weight = 1.f, velocity_error_alpha = 1.f;
// Six-step uses its independently tuned duty-output current PI.
#define BLDC_SIX_STEP_USE_MOTOR_MODEL false
#define BLDC_CURRENT_FALLBACK_KP 0.15f
#define BLDC_CURRENT_FALLBACK_KI 200.0f
#define BLDC_PLL_KP 100.0f
#define BLDC_PLL_KI 5000.0f
#ifndef LIBECU_HALL_PERIOD_SPEED
#define LIBECU_HALL_PERIOD_SPEED 0
#endif
#define BLDC_START_WITH_FOC true
// The inverse commutation alignment needs the opposite vector to MOTOR_1.
#define BLDC_FOC_ANGLE_OFFSET_DEG 120.0f
// Effective FOC model from biased fixed-field voltage steps at 20 kHz:
// tau ~= 1.067 ms, R ~= 1.6 ohm, L ~= 1.7 mH. Includes inverter/current-scale
// effects; these are not bare-winding datasheet values (nominal R_LL = 1.8 ohm).
// At 500 Hz: FPID ~= 5.340708 V/A, 5026.548 V/(A*s). Hardware current steps
// 0.2..0.6 A settle to 95% in about 0.85..0.90 ms; see docs/JK42BLS01_FOC.md.
// Back-EMF remains unidentified; feed-forward stays disabled.
#define BLDC_KE_V_S_PER_RAD_E   0.0f
#define BLDC_R_PHASE_OHM        1.6f
#define BLDC_L_PHASE_H          0.0017f
#define BLDC_ILOOP_BW_HZ        500.0f
inline constexpr PiParameters foc_current_pi =
    tuneFocCurrentPi({BLDC_L_PHASE_H, BLDC_R_PHASE_OHM, 0, BLDC_ILOOP_BW_HZ});
#endif

inline constexpr bool schedule_speed_pi = std::size(speed_pi_curve) > 1;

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
#endif // LIBECU_MOTOR_CONFIG_HPP
