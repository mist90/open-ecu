/** @file main.cpp @brief Selected current calibration from Hall speed through the real d/q regulators. */
#include "foc_algorithm.hpp"
#include "motor_config.hpp"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace {
using namespace libecu;
using P = ActiveNumericProfile;
using Core = FocAlgorithm::Core;
static_assert(ActiveTiming::CURRENT_HZ == 16000);

void near(double actual, double expected, double tolerance, const char* signal, double speed) {
    if (!(std::abs(actual - expected) <= tolerance)) {
        std::fprintf(stderr, "%s @ %.8g Hall steps/s: got %.10g, expected %.10g +/- %.3g\n",
                     signal, speed, actual, expected, tolerance);
        std::exit(1);
    }
}

struct Pwm final : PwmInterface {
    bool initialize(uint32_t, uint16_t) override { return true; }
    void setChannelState(PwmChannel, PwmState) override {}
    void updateDutyCycle(float, float, float) override {}
    void enable(bool) override {}
};

void activeFoc() {
    Pwm pwm;
    FocAlgorithm foc(pwm);
    auto options = foc.getParams();
    options.use_decoupling = true;
#ifdef MOTOR_1
    if (foc.setParams(options) || foc.getParams().use_decoupling) {
        std::fputs("PI-only scooter accepted decoupling\n", stderr);
        std::exit(1);
    }
#else
    // With zero current error a rotating motor needs only its signed back-EMF.
    options.flux_linkage_wb = 0.02f;
    if (!foc.setParams(options)) std::exit(1);
    for (int direction : {-1, 1}) {
        Core::Input in{};
        in.drive_mode = DriveMode::FORWARD;
        in.bus_voltage = number<P::Voltage>(40);
        in.speed_steps_s = number<P::PllSpeed>(direction * 60); // 10 electrical revolutions/s.
        const auto out = foc.updateNative(in);
        near(numberCast<float>(out.v_d), 0, 0, "zero-current decoupled Vd", direction * 60);
        near(numberCast<float>(out.v_q), direction * 20 * std::acos(-1.0) * options.flux_linkage_wb,
             0.001, "back-EMF compensation", direction * 60);
    }
    options.use_decoupling = false;
    if (!foc.setParams(options)) std::exit(1);
#endif
    // At 16 kHz, 128 frames integrate one d error and two q errors.
    if (!foc.setAngleOffsetRad(0) || !foc.setCurrentPiGains({{2, 125}, {.5f, 250}})) {
        std::fputs("FOC fixture setup failed\n", stderr);
        std::exit(1);
    }
    constexpr double v_lsb = 1.0 / 4096.0; // Fixed voltage request is Q12.
    for (float s : {0.f, 20.f, 60.f, 67.5f, 75.f, 180.f, 360.f, 420.f, 480.f, 800.f, 1860.f, 1920.f}) {
        for (int direction : {-1, 1}) for (int sign : {-1, 1}) {
            for (DriveMode mode : {DriveMode::FORWARD, DriveMode::REVERSE}) {
                const float speed = direction * s;
                Core::Input in{};
                in.drive_mode = mode;
                in.bus_voltage = number<Core::Voltage>(40);
                in.speed_steps_s = numberCast<P::PllSpeed>(speed);
                in.i_u = number<Core::Current>(sign);
                in.i_v = -in.i_u;
                in.target_current = number<Core::Current>(2 * sign);
                foc.reset();
                const auto out = foc.updateNative(in);
                // At angle zero, these zero-sum ADC phases yield Id=-sign, Iq=sign/sqrt(3).
                const double iq = sign / std::sqrt(3.0);
                near(numberCast<float>(out.i_d), -sign, 1e-6, "measured Id", speed);
                near(numberCast<float>(out.i_q), iq, 1e-6, "measured Iq", speed);
                const double target_q = (mode == DriveMode::REVERSE ? -2 : 2) * sign;
                const double error_q = target_q - iq;
                near(numberCast<float>(out.v_d), 2 * sign, v_lsb, "d proportional voltage", speed);
                near(numberCast<float>(out.v_q), .5 * error_q, v_lsb, "q proportional voltage", speed);
                for (unsigned k = 1; k < 128; ++k) foc.updateNative(in);
                // A speed change at zero error must preserve both integrators.
                in.i_u = in.i_v = in.target_current = {};
                in.speed_steps_s = number<P::PllSpeed>(s < 75 ? 200 : 0);
                const auto held = foc.updateNative(in);
                near(numberCast<float>(held.v_d), sign, v_lsb, "stored d voltage", speed);
                near(numberCast<float>(held.v_q), 2 * error_q, v_lsb, "stored q voltage", speed);
            }
        }
    }
}

void genericFoc() {
    // Standalone two-gain tuning applies the same PI to both axes.
    using Generic = FocControlCore<P, 16000>;
    Generic foc;
    Generic::Params p{};
    p.id_target = number<P::Current>(-1);
    foc.setParams(p);
    foc.setCurrentPiGains(number<P::Gain>(1), {});
    Generic::Input in{};
    in.drive_mode = DriveMode::FORWARD;
    in.bus_voltage = number<P::Voltage>(40);
    in.target_current = number<P::Current>(1);
    for (int speed : {-600, 0, 67, 75, 420, 600}) {
        in.speed_steps_s = number<P::PllSpeed>(speed);
        const auto out = foc.update(in);
        near(numberCast<float>(out.v_d), -1, 0, "generic d voltage", speed);
        near(numberCast<float>(out.v_q), 1, 0, "generic q voltage", speed);
    }
}

void rejectPartialTuning() {
    Pwm pwm;
    FocAlgorithm foc(pwm);
    if (!foc.setAngleOffsetRad(0) || !foc.setCurrentPiGains({{1, 125}, {2, 250}})) std::exit(1);
    Core::Input in{};
    in.drive_mode = DriveMode::FORWARD;
    in.bus_voltage = number<P::Voltage>(40);
    in.i_u = number<P::Current>(1);
    in.i_v = -in.i_u;
    in.target_current = number<P::Current>(2);
    const auto first = foc.updateNative(in);
    if (foc.setCurrentPiGains({{7, 125}, {2, std::numeric_limits<float>::infinity()}})) std::exit(1);
    const auto next = foc.updateNative(in);
    constexpr double lsb = 1.0 / 4096;
    near(numberCast<float>(next.v_d), 1.0 + 1.0 / 128, lsb, "rejected q tuning preserves d gain and integral", 0);
    near(numberCast<float>(next.v_q), (2.0 + 1.0 / 64) * (2.0 - numberCast<float>(first.i_q)), lsb,
         "rejected q tuning preserves q gain and integral", 0);
}

void largeQGain() {
    Pwm pwm;
    FocAlgorithm foc(pwm);
    if (!foc.setCurrentPiGains({{1, 0}, {512, 0}})) std::exit(1);
    Core::Input in{};
    in.drive_mode = DriveMode::FORWARD;
    in.bus_voltage = number<P::Voltage>(40);
    in.target_current = number<P::Current>(1536);
    const auto out = foc.updateNative(in);
    if (out.saturation != 1 || out.v_q <= Core::Voltage{}) {
        std::fputs("large q proportional request must clip positive when d gain fits the narrow path\n", stderr);
        std::exit(1);
    }
}
} // namespace

int main() {
    activeFoc();
    genericFoc();
    rejectPartialTuning();
    largeQGain();
    std::puts("PASS: independent d/q PI gains, signed voltage and integral handoff, transactional retuning");
}
