/** @file main.cpp
 * @brief Verify both retained shunts' ADC apertures over the F410 modulation range
 */
#include "board_config.hpp"
#include "current_sampling.hpp"
#include "ecu_config.hpp"
#include "foc_control_core.hpp"
#include <algorithm>
#include <cstdio>
#include <initializer_list>

using namespace libecu;
static int failures = 0;

static void check(bool passed, const char* message) {
    if (!passed) {
        std::printf("FAIL: %s\n", message);
        ++failures;
    }
}

static void checkProtection() {
    using Frame = ihm08::CurrentFrame;
    using ihm08::checkCurrents;
    constexpr int32_t limit = 1607;
    constexpr std::array<int32_t, 3> trip_frame{399 - 2122, 2984 - 2129, 1997 - 2139};
    ihm08::FocSampleWindow window;
    window.prepare({2335, 818, 0}, true);
    check(window.ready() && window.validPhases() == 6 &&
          checkCurrents(window.validPhases(), trip_frame, limit) == Frame::RestoreU,
          "captured F410 trip: use V/W instead of the early U conversion");
    window.prepare({0, 0, 0}, false);
    check(window.validPhases() == 6, "late write: an older CCR can still open the U shunt");
    window.prepare({2100, 2208, 2311}, true);
    check(window.validPhases() == 7 && checkCurrents(7, trip_frame, limit) == Frame::Overcurrent,
          "same raw U in a qualified aperture trips; all rank boundaries are inclusive");
    window.prepare({2101, 2209, 2312}, true);
    check(window.validPhases() == 0, "one more timer tick violates each rank's aperture");
    window.invalidate();
    window.prepare({0, 0, 0}, false);
    check(!window.ready(), "handover after the valley cannot qualify an unknown opening edge");
    window.prepare({0, 0, 0}, true);
    check(window.ready() && window.validPhases() == 7, "zero vector primes a fresh FOC interval");

    for (unsigned missing = 0; missing < 3; ++missing) {
        const unsigned mask = 7U ^ (1U << missing);
        const unsigned a = (missing + 1) % 3, b = (missing + 2) % 3;
        for (const int sign : {-1, 1}) {
            std::array<int32_t, 3> delta{};
            delta[missing] = 2047 * sign;
            delta[a] = sign * limit;
            check(checkCurrents(mask, delta, limit) == static_cast<Frame>(missing),
                  "measured and reconstructed limits allow equality for either polarity");
            delta[b] = sign;
            check(checkCurrents(mask, delta, limit) == Frame::Overcurrent,
                  "two in-range measurements must trip if their sum is over the limit");
            delta[b] = -sign;
            delta[a] += sign;
            check(checkCurrents(mask, delta, limit) == Frame::Overcurrent,
                  "a real measured peak must trip even if the reconstructed phase is in range");
        }
    }
    for (unsigned mask : {0U, 1U, 2U, 4U})
        check(checkCurrents(mask, {}, limit) == Frame::NoPair, "too few measurements cannot certify current");
}

template<class P>
static void checkSampling() {
    using Core = FocControlCore<P, ActiveTiming::CURRENT_HZ>;
    constexpr uint32_t period = ihm08::TIMER_CLOCK_HZ / (2 * ActiveTiming::CURRENT_HZ);
    constexpr int adc_clock_ticks = 4; // APB2/4 = 25 MHz; timer = 100 MHz
    constexpr int sample_ticks = 15 * adc_clock_ticks;
    constexpr int conversion_ticks = 12 * adc_clock_ticks;
    constexpr int sync_ticks = 3 * adc_clock_ticks + 1; // DS11144: 3 ADC clocks + 1 APB2 clock
    constexpr int settling_ticks = (ihm08::DEAD_TIME_NS + ihm08::CURRENT_SETTLING_NS) /
                                  (1000000000 / ihm08::TIMER_CLOCK_HZ);
    int minimum_margin = period;
    unsigned rejected_apertures = 0;
    ihm08::FocSampleWindow window;
    Core core;
    typename Core::Params params;
    params.max_duty_cycle = numberCast<typename P::Duty>(ihm08::MAX_DUTY);
    params.low_side_clamped_pwm = ihm08::LOW_SIDE_CLAMPED_PWM;
    params.angle_offset_rad = typename P::Angle{};
    // An unsatisfied q-current step sweeps the actual regulator's voltage ceiling
    // at each electrical angle. Disable back-calculation to keep the P error fixed.
    params.anti_windup_kb = {};
    core.setCurrentPiGains(number<typename P::Gain>(1), {});
    typename Core::Input input;
    input.drive_mode = DriveMode::FORWARD;
    input.target_current = number<typename P::Current>(40);
    input.bus_voltage = number<typename P::Voltage>(31);

    for (float modulation : {0.0f, 0.2f, 0.6f, 0.8f, 0.9f, ihm08::MAX_MODULATION}) {
        params.max_modulation = numberCast<typename P::Duty>(modulation);
        core.setParams(params);
        core.reset();
        for (int step = 0; step < 3600; ++step) {
            input.angle_steps = number<typename P::Angle>(step, 600);
            const auto out = core.update(input);
            if (out.saturation != 1 || out.v_d != typename P::Voltage{}) ++failures;
            const typename P::Duty duties[] = {out.duty_u, out.duty_v, out.duty_w};
            const ihm08::FocSampleWindow::Compares ccr{dutyToCompare(duties[0], period),
                dutyToCompare(duties[1], period), dutyToCompare(duties[2], period)};
            window.prepare(ccr, true);
            // The same tie rule as current reconstruction, before timer quantization.
            const int discard = duties[0] >= duties[1] && duties[0] >= duties[2] ? 0 :
                                duties[1] >= duties[2] ? 1 : 2;
            for (int phase = 0; phase < 3; ++phase) {
                const int low_half = period - ccr[phase];
                const int start = -int(ihm08::ADC_LEAD_TICKS) + phase * (sample_ticks + conversion_ticks);
                const int end = start + sample_ticks + sync_ticks;
                const int margin = std::min(start - (-low_half + settling_ticks), low_half - end);
                if (bool(window.validPhases() & (1U << phase)) != (margin >= 0)) ++failures;
                if (phase == discard) {
                    rejected_apertures += margin < 0;
                } else {
                    minimum_margin = std::min(minimum_margin, margin);
                    if (margin < 0) ++failures;
                }
            }
        }
    }
    // Verify this really exercises two-shunt reconstruction, not merely an all-low window.
    if (minimum_margin < 0 || rejected_apertures == 0) ++failures;
    // This checks each retained shunt's conduction and settling, not analog
    // cross-phase coupling; the latter still requires captures on the real bridge.
    std::printf("F410 sampling: retained-shunt margin %d ticks, %u rejected apertures\n",
                minimum_margin, rejected_apertures);
}

int main() {
    checkProtection();
    checkSampling<FloatProfile>();
    checkSampling<FixedProfile>();
    std::printf("%d failures\n", failures);
    return failures != 0;
}
