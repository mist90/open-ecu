/** @file main.cpp
 * @brief Control-clock, Hall duration and PI command integration regressions
 */
#include "../../libecu/include/bldc_controller.hpp"
#include "../../libecu/include/at_command_processor.hpp"
#include "../../libecu/include/crc16.hpp"
#include "../../libecu/include/critical_section.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

static uint32_t fake_time_us = 0;
uint32_t time_us() { return fake_time_us; }
static unsigned mask_depth = 0, mask_entries = 0;
static void (*before_mask_hook)() = nullptr;
static void (*unmasked_hook)() = nullptr;
extern "C" void disable_interrupts() {
    if (!mask_depth && before_mask_hook) {
        const auto hook = before_mask_hook;
        before_mask_hook = nullptr;
        hook();
    }
    ++mask_depth;
    ++mask_entries;
}
extern "C" void enable_interrupts() {
    if (--mask_depth == 0 && unmasked_hook) {
        const auto hook = unmasked_hook;
        unmasked_hook = nullptr;
        hook();
    }
}

using namespace libecu;
static constexpr DriveAlgorithm algorithms[] = {
    DriveAlgorithm::FOC,
#if LIBECU_ENABLE_SIX_STEP
    DriveAlgorithm::SIX_STEP,
#endif
};
static constexpr ControlMode electrical_test_modes[] = {
    ControlMode::CLOSED_LOOP_TORQUE,
#if LIBECU_ENABLE_OPEN_LOOP
    ControlMode::OPEN_LOOP,
#endif
};
static int checks = 0;
static int failures = 0;
static void check(bool condition, const char* message) {
    ++checks;
    if (!condition) { ++failures; std::printf("FAIL: %s\n", message); }
}

class Pwm final : public PwmInterface {
public:
    Pwm() { frequency_ = ActiveTiming::CURRENT_HZ; }
    bool initialize(uint32_t frequency, uint16_t) override { frequency_ = frequency; return true; }
    void setChannelState(PwmChannel, PwmState) override { ++calls; }
    void updateDutyCycle(float, float, float) override { ++calls; }
    void updateNativeDutyCycle(NativeDuty u, NativeDuty v, NativeDuty w) override {
        ++calls;
        ++native_writes;
        check(u >= NativeDuty{} && v >= NativeDuty{} && w >= NativeDuty{}, "native PWM is nonnegative");
        if (on_native_write) on_native_write(context);
    }
    void enable(bool value) override { ++calls; enabled = value; if (value) ++enables; }
    void apply() override { ++calls; }
    unsigned calls = 0;
    unsigned enables = 0;
    unsigned native_writes = 0;
    bool enabled = false;
    void (*on_native_write)(void*) = nullptr;
    void* context = nullptr;
};
class Hall final : public HallInterface {
public:
    bool initialize() override { return true; }
    uint8_t getPosition() override { ++reads; if (on_read) on_read(context); return position; }
    void (*on_read)(void*) = nullptr;
    void* context = nullptr;
    uint8_t position = 0;
    unsigned reads = 0;
};
class Adc : public AdcInterface {
public:
    Adc() {
        check(initialize(CurrentSensorCalibration{0.003f, 16.0f, 3.3f, 12, 1.65f, 1.65f, 1.65f, 2},
                         VoltageSensorParameters{169000.0f, 18000.0f}), "ADC calibration initializes");
    }
    uint32_t getRawAdcValue(PwmChannel channel) override { ++current_reads; return currents[unsigned(channel)]; }
    uint32_t getRawAdcValue() override { ++bus_reads; return bus; }
    uint32_t getRawTemperatureAdcValue() override { ++temperature_reads; return temperature; }
    unsigned reads() const { return current_reads + bus_reads + temperature_reads; }
    unsigned current_reads = 0;
    unsigned bus_reads = 0;
    unsigned temperature_reads = 0;
    uint32_t currents[3] = {4107, 4107, 4107};
    uint32_t bus = 5000;
    uint32_t temperature = 1000;
};
class CapturedAdc final : public Adc {
public:
    void readNativeCurrents(NativeCurrent& u, NativeCurrent& v, NativeCurrent& w) noexcept override {
        ++frame_reads;
        u = convertNativeAdcToCurrent(currents[0], PwmChannel::PHASE_U);
        v = convertNativeAdcToCurrent(currents[1], PwmChannel::PHASE_V);
        w = convertNativeAdcToCurrent(currents[2], PwmChannel::PHASE_W);
    }
    unsigned frame_reads = 0;
};
class Console final : public AtCommandProcessor {
public:
    explicit Console(BldcController& controller) : AtCommandProcessor(&controller) {}
    int32_t read() override {
        return position_ < input_.size() ? static_cast<uint8_t>(input_[position_++]) : -1;
    }
    void write(const char* data, std::size_t length) override { output_.append(data, length); }
    std::string command(const char* text) {
        char suffix[12];
        const auto crc = crc16_compute(reinterpret_cast<const uint8_t*>(text), std::strlen(text));
        std::snprintf(suffix, sizeof(suffix), "*%04X\r\n", crc);
        input_ = std::string(text) + suffix;
        position_ = 0;
        output_.clear();
        CommandProcessor& processor = *this;
        processor.process();
        return output_;
    }
    std::string feed(const std::string& bytes) {
        input_ = bytes;
        position_ = 0;
        output_.clear();
        CommandProcessor& processor = *this;
        processor.process();
        return output_;
    }
    const std::string& output() const { return output_; }
    void clearOutput() { output_.clear(); }
    std::string drainOsc() {
        output_.clear();
        CommandProcessor& processor = *this;
        for (unsigned i = 0; i < OSC_BUFFER_SIZE; ++i) processor.processOutput();
        return output_;
    }
private:
    std::string input_;
    std::string output_;
    std::size_t position_ = 0;
};

static MotorControlParams makeParams() {
    MotorControlParams params{};
    params.num_poles = 40;
    params.max_speed_rps = 12.0f;
    params.max_current = 18.0f;
    params.min_current = -6.0f;
    params.max_voltage = 36.0f;
    params.max_duty_cycle = 0.95f;
    params.max_temperature_c = 100.0f;
    params.algorithm = DriveAlgorithm::SIX_STEP;
    params.speed_pi.ki = 1.0f;
    params.speed_pi.integral_min = -4.0f;
    params.speed_pi.integral_max = 12.0f;
    params.pi_current_regulator.integral_max = 1.0f;
    return params;
}

// One interval starting with a fresh 100 Hz sample and ending just before the next one.
static void serviceInterval(BldcController& drive) {
    drive.update();
    for (uint32_t i = 1; i < ActiveTiming::SPEED_PI_HZ / ActiveTiming::SPEED_HZ; ++i)
        drive.updateSpeedPi();
}

static void testSpeedClock() {
    Pwm pwm;
    Hall hall;
    BldcController controller(pwm, hall, makeParams());
    controller.initialize();
    controller.start();
    controller.setDriveMode(DriveMode::FORWARD);
    controller.setTargetSpeed(1.0f);
    for (uint32_t tick = 0; tick < ActiveTiming::SPEED_HZ / 2; ++tick) {
        // Wall-clock jumps must not turn a fixed-frequency sample into a long integration step.
        fake_time_us += tick % 2 ? 1000000u : 1u;
        serviceInterval(controller);
    }
    const float expected = 0.5f - 0.5f / ActiveTiming::SPEED_PI_HZ;
    // Float integrates up to 500 rounded increments in this window at 1 kHz.
    check(std::abs(numberCast<float>(controller.io().in.target_current) - expected) < 5e-6f,
          "outer PI uses the speed clock rather than PWM or wall-clock intervals");

    controller.setDriveMode(DriveMode::NEUTRAL);
    controller.update();
    fake_time_us += 60000000u;
    controller.setDriveMode(DriveMode::FORWARD);
    controller.setTargetSpeed(1.0f);
    controller.update();
    check(std::abs(numberCast<float>(controller.io().in.target_current) - 0.5f / ActiveTiming::SPEED_PI_HZ) < 1e-6f,
          "re-engagement does not integrate the parked interval");
}

static void testSlewClock(float deceleration_rate) {
#if defined(ECU_FIXED_PI) || defined(ECU_FIXED_NUMERIC)
    // The speed-facing conversion rounds to Q16 before applying the unit gain.
    constexpr float tolerance = 1.0f / FixedProfile::Speed::SCALE;
#else
    constexpr float tolerance = 1e-6f;
#endif
    Pwm pwm;
    Hall hall;
    auto params = makeParams();
    params.speed_pi.kp = 1.0f;
    params.speed_pi.ki = 0.0f;
    params.acceleration_rate = 2.0f;
    params.deceleration_rate = deceleration_rate;
    BldcController controller(pwm, hall, params);
    controller.initialize();
    controller.start();
    controller.setDriveMode(DriveMode::FORWARD);
    controller.setTargetSpeed(10.0f);
    for (int tick = 0; tick < 10; ++tick) controller.update();
    const auto at = [&](float expected) {
        return std::abs(numberCast<float>(controller.io().in.target_current) - expected) < tolerance;
    };
    constexpr float hz = ActiveTiming::SPEED_HZ;
    check(at(20.f / hz),
          "speed reference advances by the configured ramp rate per sample");
    const float fall = deceleration_rate == 0 ? params.acceleration_rate : deceleration_rate;
    controller.setTargetSpeed(.01f);
    controller.update();
    check(controller.getParams().deceleration_rate == fall && at((20.f - fall) / hz),
          "lower positive demand uses the falling rate, inheriting the rising rate when omitted");
    controller.setTargetSpeed(10.0f);
    controller.update();
    const float rising = (22.f - fall) / hz;
    check(at(rising), "reversing an unfinished down-ramp continues from its last reference");
    if (deceleration_rate == 0) return;

    const float near = rising - 1.5f / hz;
    controller.setTargetSpeed(near);
    controller.update();
    check(at(rising - fall / hz), "a nearby lower target cannot skip the smaller falling step");
    controller.update();
    check(at(near), "the last partial falling step lands on the target without overshoot");

    controller.setTargetSpeed(10.0f);
    controller.update();
    const float before_override = near + 2.f / hz;
    check(at(before_override), "the unfinished rise starts at the reached target");
    Console console(controller);
    check(console.command("AT+ACC=4") == "OK\r\n" && console.command("AT+ACC?") == "+ACC:4.00\r\n",
          "AT accepts and reports the explicit symmetric override");
    controller.update();
    check(at(before_override + 4.f / hz), "changing the rise rate under load does not jump to the requested target");
    controller.setTargetSpeed(.01f);
    controller.update();
    check(at(before_override), "the same AT override also applies to the falling step");
    check(console.command("AT+ACC=0") == "OK\r\n", "a zero override disables both ramp directions");
    controller.update();
    check(at(.01f), "zero override immediately follows a lower nonzero target");
    controller.setTargetSpeed(3.f);
    controller.update();
    check(at(3.f), "zero override immediately follows a higher target");
}

static void testIntermediatePi() {
    if constexpr (ActiveTiming::SPEED_PI_HZ == ActiveTiming::SPEED_HZ) return;
    Pwm pwm;
    Hall hall;
    Adc adc;
    auto params = makeParams();
    params.acceleration_rate = 2.0f;
    params.speed_pi.kp = 0;
    params.speed_pi.ki = 24;
    BldcController motor(pwm, hall, params, &adc);
    check(motor.initialize(), "multirate controller initialized");
    motor.start();
    motor.setDriveMode(DriveMode::FORWARD);
    motor.setTargetSpeed(3);
    motor.updateSpeedPi();
    check(motor.io().in.target_current == BldcController::Current{}, "no PI before first reference sample");
    motor.update();
    const auto first_current = motor.io().in.target_current;
    const auto first_speed = motor.io().in.current_speed_rps;
    const auto reads = adc.reads(), writes = pwm.calls;
    motor.setTargetSpeed(4); // New positive command waits for next slow ramp; the PI still uses the old sample.
    motor.updateSpeedPi();
    const auto& next = motor.io().in;
    check(std::abs(numberCast<float>(next.target_current - first_current) - 24.f * .02f / ActiveTiming::SPEED_PI_HZ) < 2e-6f &&
          next.current_speed_rps == first_speed && reads == adc.reads() && writes == pwm.calls,
          "intermediate PI integrates the held ramp once, without auxiliary acquisition or PWM writes");
    // A higher-priority carrier parks after PI computation, immediately before committing the request.
    static BldcController* interrupted;
    interrupted = &motor;
    before_mask_hook = [] { interrupted->parkFromCarrier(); };
    motor.updateSpeedPi();
    check(!before_mask_hook && motor.getDriveMode() == DriveMode::FORWARD &&
          motor.getEffectiveDriveMode() == DriveMode::NEUTRAL &&
          motor.io().in.target_current == BldcController::Current{} && !pwm.enabled,
          "PI publication cannot reinstate a demand calculated across a carrier park");
    motor.setDriveMode(DriveMode::FORWARD);
    motor.setTargetSpeed(3);
    motor.updateSpeedPi();
    check(motor.io().in.target_current == BldcController::Current{},
          "park and re-arm between service ticks cannot replay an old current demand");
    motor.setControlMode(ControlMode::CLOSED_LOOP_TORQUE);
    motor.setCurrent(-3);
    motor.updateSpeedPi();
    check(numberCast<float>(motor.io().in.target_current) == -3, "intermediate speed PI never takes ownership of torque mode");
}

static void testSpeedPiOutputRails() {
    Pwm pwm;
    Hall hall;
    auto params = makeParams();
    params.speed_pi.kp = 10.0f;
    params.speed_pi.ki = 24.0f;
    params.speed_pi.kb = 2.0f;
    BldcController drive(pwm, hall, params);
    check(drive.initialize(), "speed PI output rail fixture initializes");
    drive.start();
    drive.setDriveMode(DriveMode::FORWARD);
    auto& io = const_cast<MotorIo&>(drive.io());
    const auto amps = [&] { return numberCast<float>(io.in.target_current); };
    drive.setTargetSpeed(4.0f);
    drive.update();
    check(amps() == params.max_current, "an unramped speed step can reach the drive rail on its first sample");
    for (unsigned i = 0; i < 25; ++i) serviceInterval(drive);
    check(amps() == params.max_current, "sustained positive speed error stays on the drive rail");
    io.out.pll.speed_steps_s = number_v<ActiveNumericProfile::PllSpeed, 480>; // 4 mechanical RPS.
    drive.setTargetSpeed(1.0f);
    drive.update();
    check(amps() == params.min_current, "a moving wheel above target reaches the independent braking rail");
    drive.setControlMode(ControlMode::CLOSED_LOOP_TORQUE);
    drive.setCurrent(-3.0f);
    drive.update();
    check(amps() == -3.0f, "torque mode accepts the commanded braking current");
    drive.setDriveMode(DriveMode::NEUTRAL);
    drive.update();
    check(!pwm.enabled && amps() == 0, "park removes torque");
    io.out.pll.speed_steps_s = {};
    drive.setControlMode(ControlMode::CLOSED_LOOP_VELOCITY);
    drive.setDriveMode(DriveMode::REVERSE);
    drive.setTargetSpeed(0.25f);
    drive.update();
    const float first = 0.25f * (params.speed_pi.kp + 0.5f * params.speed_pi.ki / ActiveTiming::SPEED_PI_HZ);
    check(std::abs(amps() - first) < 0.00001f, "reverse rearm starts with the new PI error and no stored torque");
}

static void testLiveSpeedPiGains() {
    Pwm pwm, reference_pwm;
    Hall hall;
    auto params = makeParams();
    params.speed_pi.kp = 6.0f;
    params.speed_pi.ki = 24.0f;
    params.speed_pi.integral_max = 18.0f;
    BldcController motor(pwm, hall, params), reference(reference_pwm, hall, params);
    for (auto* drive : {&motor, &reference}) {
        check(drive->initialize(), "speed retune fixture initializes");
        drive->start();
        drive->setDriveMode(DriveMode::FORWARD);
        drive->setTargetSpeed(1.0f);
        for (unsigned i = 0; i < 25; ++i) serviceInterval(*drive);
    }
    const float before = numberCast<float>(motor.io().in.target_current);
    check(std::abs(before - (12.0f - 12.0f / ActiveTiming::SPEED_PI_HZ)) < 0.00006f,
          "250 ms at the selected PI frequency accumulates the expected trapezoidal integral");
    check(motor.setSpeedPi(6, 24), "repeating speed gains succeeds under load");
    motor.update();
    reference.update();
    const auto held = motor.io().in.target_current;
    check(held == reference.io().in.target_current, "identical gains preserve the untouched PI trajectory");
    check(motor.setSpeedPi(4, 0), "changed speed gains have a feasible integral rebase");
    motor.update();
    check(motor.io().in.target_current == held, "changing Kp with zero Ki holds the exact last command");
    motor.setTargetSpeed(1.5f);
    motor.update();
    check(std::abs(numberCast<float>(motor.io().in.target_current) - (numberCast<float>(held) + 2.0f)) < 0.000003f,
          "subsequent speed error uses the new proportional gain");
    check(motor.setSpeedPi(4, 10), "Ki-only speed edit succeeds");
    motor.setTargetSpeed(1.0f);
    motor.update();
    check(std::abs(numberCast<float>(motor.io().in.target_current) - (numberCast<float>(held) + 12.5f / ActiveTiming::SPEED_PI_HZ)) < 0.000003f,
          "Ki-only edit retains I and both trapezoidal error endpoints");

    const auto command = motor.io().in.target_current;
    check(!motor.setSpeedPi(100, 5), "unreachable compensated integral is rejected");
    float kp, ki;
    motor.getSpeedPiGains(kp, ki);
    check(kp == 4 && ki == 10 && motor.io().in.target_current == command,
          "rejected transfer preserves gains and the active command");
#ifdef MOTOR_1
    check(!motor.setSpeedPi(0, 0), "stationary scooter rejects a rebase above 12 A but below the static limit");
#endif
    static BldcController* interrupted;
    interrupted = &motor;
    unmasked_hook = [] { interrupted->setDriveMode(DriveMode::NEUTRAL); };
    check(!motor.setSpeedPi(5, 10) && !pwm.enabled && motor.io().in.target_current == BldcController::Current{},
          "parking between snapshot and publish cancels a retune and keeps zero torque");
    motor.getSpeedPiGains(kp, ki);
    check(kp == 4 && ki == 10, "a cancelled retune cannot change stored gains");

    motor.setDriveMode(DriveMode::FORWARD);
    motor.setTargetSpeed(10.0f);
    motor.update();
    check(numberCast<float>(motor.io().in.target_current) == params.max_current && !motor.setSpeedPi(2, 5) &&
          motor.setSpeedPi(4, 10), "active output rail refuses changed gains but accepts an identical write");
    std::printf("Speed PI 6/24: %.5f -> %.5f A (unchanged twin); live Kp retune held %.5f A\n",
                before, numberCast<float>(reference.io().in.target_current), numberCast<float>(held));
}

static void testCalibratedSpeedPi() {
    constexpr float kp = motor_config::speed_pi_kp, ki = motor_config::speed_pi_ki;
    Pwm pwm;
    Hall hall;
    auto params = makeParams();
    params.num_poles = BLDC_NUM_POLES;
    params.max_speed_rps = BLDC_MAX_SPEED;
    params.shape_velocity_error = motor_config::velocity_error_band_rps > 0;
    params.measured_speed_lpf_alpha = .5f;
    params.speed_pi.kp = kp;
    params.speed_pi.ki = ki;
    params.speed_pi.kb = 2.f;
    BldcController drive(pwm, hall, params);
    check(drive.initialize(), "calibrated velocity controller initializes");
    drive.start();
    drive.setDriveMode(DriveMode::FORWARD);

    // Substitute the carrier's signed PLL sample, in electrical Hall steps/s.
    // With no Hall-period history, the real 100 Hz feedback filter takes that sample.
    auto& io = const_cast<MotorIo&>(drive.io());
    const auto sample = [&](float feedback, float target) {
        const float previous = numberCast<float>(io.in.velocity_feedback_rps);
        const float steps_s = (2 * feedback - previous) * params.num_poles * 3;
        io.out.pll.speed_steps_s = numberCast<ActiveNumericProfile::PllSpeed>(steps_s);
        drive.setTargetSpeed(target);
        drive.update();
        check(numberCast<float>(io.in.velocity_feedback_rps) == feedback, "fixture reaches requested filtered RPS");
    };
#if LIBECU_HALL_PERIOD_SPEED
    io.in.current_speed_rps = number_v<BldcController::Speed, 2>;
#endif
    struct Frame { float speed, target; int inner_saturation; };
    constexpr Frame frames[] = {
        {0, .5f, 0}, {.125f, .625f, 0}, {.5625f, 1.0625f, 0}, {1, 1.75f, 0},
        {-.5625f, .125f, 0}, {-1.25f, .125f, 0}, {-.125f, .375f, 0},
        {0, 8, 0}, {1.25f, .125f, 0}, // Into both actuator rails, then leave them.
        {.5625f, 1.0625f, 0}, {.125f, .625f, 1}, {.5625f, 1.3125f, 1},
        {1, 1.5f, 0}, {.5625f, .125f, -1},
        {6, 6.5f, 0}, {9, 9.5f, 0}, {2, 2.75f, 0}, {-2, .125f, 0}, {-6, .125f, 0}, {-9, .125f, 0},
    };
    constexpr double dt = 1.0 / ActiveTiming::SPEED_PI_HZ;
    double integral = 0, previous_error = 0, mean = 0;
    bool saw_high_rail = false, saw_low_rail = false;
    for (auto frame : frames) {
        io.out.electrical.current_pi_saturation = frame.inner_saturation;
        sample(frame.speed, frame.target);
        const double raw = frame.target - frame.speed;
        mean += (raw - mean) / 80;
        const double error = params.shape_velocity_error ? raw - .875 * std::clamp(raw - mean, -.25, .25) : raw;
        for (unsigned tick = 0; tick < ActiveTiming::SPEED_PI_HZ / ActiveTiming::SPEED_HZ; ++tick) {
            if (tick) drive.updateSpeedPi();
            if (error * frame.inner_saturation <= 0)
                integral = std::clamp(integral + .5 * dt * ki * (error + previous_error), -4., 12.);
            previous_error = error;
            const double request = kp * error + integral;
            const double applied = std::clamp(request, -6., 18.);
            saw_high_rail |= request > 18.;
            saw_low_rail |= request < -6.;
            integral = std::clamp(integral + 2. * dt * (applied - request), -4., 12.);
            check(std::abs(numberCast<float>(io.in.target_current) - applied) < 8e-6,
                  "calibrated P+I, both trapezoid endpoints and back-calculation match on each PI tick");
            if (!tick && request != applied)
                check(!drive.setSpeedPi(4, 0), "saturated speed PI rejects the retune");
            float reported_kp{}, reported_ki{};
            drive.getSpeedPiGains(reported_kp, reported_ki);
            check(std::abs(reported_kp - kp) < 2e-6 && std::abs(reported_ki - ki) < 1e-6,
                  "speed PI retains the calibrated pair across feedback speeds and load limits");
        }
    }
#ifdef MOTOR_1
    check(saw_high_rail && saw_low_rail, "trace exercises back-calculation on both actuator rails");
#else
    check(!saw_high_rail && !saw_low_rail, "JK42 calibration stays unsaturated on the same error trace");
#endif
    io.out.electrical.current_pi_saturation = 0;
    constexpr float fresh_target = .5f; // Keep the first command inside the actuator rails for the live retune.
    const float fresh_error = fresh_target - (params.shape_velocity_error ? .875f * .25f : 0.f);
    const double first = (kp + .5 * dt * ki) * fresh_error;
    const auto fresh = [&] {
        sample(0, fresh_target);
        check(std::abs(numberCast<float>(io.in.target_current) - first) < 2e-6,
              "first active sample has no stale shaped error, integral or trapezoid endpoint");
    };
    drive.stop();
    drive.start();
    check(!pwm.enabled && drive.getEffectiveDriveMode() == DriveMode::NEUTRAL &&
          io.in.target_speed_rps == BldcController::Speed{}, "restart cannot replay the previous speed request");
    drive.setDriveMode(DriveMode::FORWARD);
    fresh();
    drive.setTargetSpeed(0);
    drive.update();
    check(io.in.target_current == BldcController::Current{}, "standstill release zeros the PI command");
    fresh();
#if LIBECU_SPEED_PI_CURRENT_CAP
    const auto unlimited = io.in.target_current;
    drive.updateProtectionCap(true);
    const auto derated = io.in.target_current;
    drive.updateSpeedPi();
    const double reduced = std::max(0., first - 500. / ActiveTiming::SYSTICK_HZ);
    check(derated < unlimited && std::abs(numberCast<float>(derated) - reduced) < 2e-6 &&
          io.in.target_current == derated,
          "speed PI publishes the protection-limited command");
#endif
    static BldcController* interrupted;
    interrupted = &drive;
    before_mask_hook = [] { interrupted->parkFromCarrier(); };
    drive.updateSpeedPi();
    check(!before_mask_hook && !pwm.enabled && io.in.target_current == BldcController::Current{},
          "a carrier park during a speed PI step wins publication");
#if LIBECU_SPEED_PI_CURRENT_CAP
    drive.updateProtectionCap(false); // A parked protection tick restores its available ceiling.
#endif
    drive.setDriveMode(DriveMode::FORWARD);
    drive.updateSpeedPi();
    check(io.in.target_current == BldcController::Current{}, "rearm cannot replay the previous PI command");
    fresh();

    sample(6, 6.5f);
    Console console(drive);
    char calibrated[64];
    std::snprintf(calibrated, sizeof(calibrated), "+SPID:%.3f,%.3f\r\nOK\r\n", kp, ki);
    check(console.command("AT+SPID?") == calibrated, "AT reports the calibrated gains above 5 RPS");
    sample(.5625f, .9375f); // Leave room under the 12 A integral ceiling to compensate the new Kp.
    const auto before = io.in.target_current;
    check(console.command("AT+SPID?") == calibrated, "AT reports the same gains at low speed");
    check(console.command("AT+SPID=0.03125,0") == "OK\r\n", "a feasible AT retune is accepted under load");
    drive.updateSpeedPi();
    check(io.in.target_current == before, "live Kp rebase holds the previous output");
    sample(-.25f, .125f); // Same error at the opposite wheel speed.
    constexpr char manual_response[] = "+SPID:0.031,0.000\r\nOK\r\n";
    check(io.in.target_current == before && console.command("AT+SPID?") == manual_response,
          "signed speed transition preserves the manual gain pair and compensated command");
    drive.stop();
    drive.start();
    drive.setDriveMode(DriveMode::FORWARD);
    sample(0, .5f);
    const float manual = .03125f * fresh_error;
    check(numberCast<float>(io.in.target_current) == manual && console.command("AT+SPID?") == manual_response,
          "restarting at standstill applies the explicit AT gains with no residual integral");
}

static void testCommands() {
    Pwm pwm;
    Hall hall;
    BldcController controller(pwm, hall, makeParams());
    Console console(controller);
    const char* const gain_commands[] = {
        "SPID", "FPID", "PLLID",
#if LIBECU_ENABLE_SIX_STEP
        "CPID",
#endif
    };
    for (const char* prefix : gain_commands) {
        char text[64];
        std::snprintf(text, sizeof(text), "AT+%s=0.25,2.5", prefix);
        check(console.command(text) == "OK\r\n", "PI setter accepts two finite coefficients");
        std::snprintf(text, sizeof(text), "AT+%s?", prefix);
        const std::string response = console.command(text);
        const std::size_t first = response.find(',');
        check(first != std::string::npos && response.find(',', first + 1) == std::string::npos,
              "PI query publishes exactly two coefficients");
        for (const char* args : {"0.5,3,0", "0.5,3,0.01", "0.5", "0.5,", ",3", "nan,3", "1,inf", "1,2x"}) {
            std::snprintf(text, sizeof(text), "AT+%s=%s", prefix, args);
            check(console.command(text) == "ERROR\r\n", "malformed or three-parameter PI setting is rejected");
        }
        std::snprintf(text, sizeof(text), "AT+%s?", prefix);
        check(console.command(text) == response, "rejected command does not change gains");
    }
    const auto& foc_tuning = controller.getParams().foc_current_regulator;
#ifdef MOTOR_1
    check(foc_tuning.q.kp == .25f / 64 && foc_tuning.q.ki == 2.5f / 64, "FPID preserves the scooter q:d ratios");
#else
    check(foc_tuning.q.kp == .25f && foc_tuning.q.ki == 2.5f, "FPID tunes both JK42 axes equally");
#endif
    controller.setSpeedPi(0.75f, 3.0f);
    for (const char* command : {"AT+EMODE?", "AT+EMODE=0", "AT+EMODE=1", "AT+DUT?", "AT+DUT=0.5"})
        check(console.command(command) == "ERROR\r\n", "retired electrical commands are rejected");
    check(console.command("AT+STATUS?").find("+STATUS:1,1,") == 0,
          "legacy status retains current-regulation wire position");
    float kp, ki;
    controller.getSpeedPiGains(kp, ki);
    check(kp == 0.75f && ki == 3.0f, "obsolete requests do not alter speed tuning");
#if defined(ECU_FIXED_PI) || defined(ECU_FIXED_NUMERIC)
    check(console.command("AT+SPID=1000,3") == "ERROR\r\n", "speed-gain format overflow is rejected");
    check(console.command("AT+CPID=0.15,40000") == "ERROR\r\n", "current-gain format overflow is rejected");
    controller.getSpeedPiGains(kp, ki);
    check(kp == 0.75f && ki == 3.0f, "rejected fixed-point gains preserve the previous tuning");
#endif
#ifdef ECU_FIXED_NUMERIC
    const auto foc_before = console.command("AT+FPID?");
    check(console.command("AT+FPID=1,40000") == "ERROR\r\n", "FOC gain overflow is rejected");
    check(console.command("AT+FPID?") == foc_before, "rejected FOC gains are transactional");
    const auto pll_before = console.command("AT+PLLID?");
    check(console.command("AT+PLLID=100,200000") == "ERROR\r\n", "PLL gain overflow is rejected");
    check(console.command("AT+PLLID?") == pll_before, "rejected PLL gains are transactional");
    for (bool q_axis : {false, true}) {
        auto bad = makeParams();
        auto& axis = q_axis ? bad.foc_current_regulator.q : bad.foc_current_regulator.d;
        axis.ki = 40000.0f;
        BldcController invalid_foc(pwm, hall, bad);
        check(!invalid_foc.initialize(), "unrepresentable FOC boot configuration prevents initialization");
    }
#endif
}

static void testDriveProfile() {
    Pwm pwm, twin_pwm;
    Hall hall;
    BldcController drive(pwm, hall, makeParams()), twin(twin_pwm, hall, makeParams());
    for (auto* motor : {&drive, &twin}) {
        check(motor->initialize(), "controller initializes with the compiled algorithms");
        motor->start();
        motor->setDriveMode(DriveMode::FORWARD);
        motor->setTargetSpeed(2);
        serviceInterval(*motor);
    }
    Console console(drive);
    const auto selected = LIBECU_ENABLE_SIX_STEP ? DriveAlgorithm::SIX_STEP : DriveAlgorithm::FOC;
    const auto held = drive.io().in.target_current;
    const auto writes = pwm.calls;
    check(drive.getAlgorithm() == selected, "unavailable startup algorithm falls back to FOC");
    check(!drive.setControlMode(static_cast<ControlMode>(255)) && !drive.setAlgorithm(static_cast<DriveAlgorithm>(255)),
          "unknown control modes and electrical algorithms are rejected");
    drive.setDriveMode(static_cast<DriveMode>(4));
    check(console.command("AT+DMODE=4") == "ERROR\r\n" && console.command("AT+DMODE=-1") == "ERROR\r\n" &&
          drive.getDriveMode() == DriveMode::FORWARD, "unknown drive modes leave the running drive alone");
    if (!LIBECU_ENABLE_OPEN_LOOP)
        check(!drive.setControlMode(ControlMode::OPEN_LOOP) && console.command("AT+MODE=0") == "ERROR\r\n",
              "disabled open loop is rejected by both the controller and AT");
    if (!LIBECU_ENABLE_SIX_STEP) {
        check(!drive.setAlgorithm(DriveAlgorithm::SIX_STEP) && console.command("AT+ALGO=0") == "ERROR\r\n",
              "disabled six-step is rejected by both the controller and AT");
        check(!drive.setCurrentPi(1, 2) && console.command("AT+CPID=1,2") == "ERROR\r\n" &&
              console.command("AT+CPID?") == "ERROR\r\n", "a missing six-step regulator cannot be retuned or queried");
    }
    check(pwm.calls == writes && pwm.enabled && drive.io().in.target_current == held &&
          drive.io().in.control_mode == ControlMode::CLOSED_LOOP_VELOCITY && drive.getAlgorithm() == selected,
          "rejection preserves the bridge, mode and current");
    serviceInterval(drive);
    serviceInterval(twin);
    check(drive.io().in.target_current == twin.io().in.target_current && drive.io().in.target_current > held,
          "rejected requests do not reset the running PI");
    check(console.command("AT+ALGO=1") == "OK\r\n" && console.command("AT+MODE=2") == "OK\r\n",
          "FOC torque mode remains available in every profile");
    if (LIBECU_ENABLE_SIX_STEP)
        check(console.command("AT+ALGO=0") == "OK\r\n" && drive.getAlgorithm() == DriveAlgorithm::SIX_STEP,
              "compiled six-step can be selected independently of the field generator");
    if (LIBECU_ENABLE_OPEN_LOOP)
        check(console.command("AT+MODE=0") == "OK\r\n" && drive.io().in.openLoop(),
              "compiled open loop can be selected independently of six-step");
}

static void testFragmentedCommands() {
    Pwm pwm;
    Hall hall;
    BldcController controller(pwm, hall, makeParams());
    Console console(controller);
    const char* text = "AT+SPID=0.25,2.5";
    const auto crc = crc16_compute(reinterpret_cast<const uint8_t*>(text), std::strlen(text));
    char suffix[8];
    std::snprintf(suffix, sizeof(suffix), "*%04X", crc);
    const std::string frame = std::string(text) + suffix;

    // Every possible UART-buffer boundary, including each of the four CRC digits.
    for (std::size_t split = 1; split < frame.size(); ++split) {
        controller.setSpeedPi(0.5f, 3.0f);
        check(console.feed(frame.substr(0, split)).empty(), "partial AT frame has no response");
        float kp, ki;
        controller.getSpeedPiGains(kp, ki);
        check(kp == 0.5f && ki == 3.0f, "partial AT frame does not change the controller");
        check(console.feed(frame.substr(split)) == "OK\r\n", "fragmented CRC completes once");
        controller.getSpeedPiGains(kp, ki);
        check(kp == 0.25f && ki == 2.5f, "fragmented command reaches the controller");
    }
    for (std::size_t i = 0; i < frame.size(); ++i) {
        const std::string response = console.feed(frame.substr(i, 1));
        check(response == (i + 1 == frame.size() ? "OK\r\n" : ""),
              "one-byte UART fragments preserve the CRC accumulator");
    }
    std::string bad = frame;
    bad.back() = bad.back() == '0' ? '1' : '0';
    controller.setSpeedPi(0.5f, 3.0f);
    check(console.feed(bad) == "ERROR\r\n", "bad CRC is rejected");
    float kp, ki;
    controller.getSpeedPiGains(kp, ki);
    check(kp == 0.5f && ki == 3.0f, "bad CRC cannot change gains");
    check(console.feed(frame + "\r\n" + frame + "\r\n") == "OK\r\nOK\r\n",
          "parser recovers after bad CRC and handles concatenated frames");
}

static void testAtLifecycle() {
    Pwm pwm;
    Hall hall;
    BldcController controller(pwm, hall, makeParams());
    Console console(controller);
    CommandProcessor& processor = console;
    check(console.isTelemetryEnabled() && !console.isPllTelemetryEnabled() &&
          !console.isHallTelemetryEnabled(), "AT telemetry defaults are retained");
    check(!processor.wantsCurrentSample(), "AT capture is opt-in");
    processor.onStarted();
    const std::string greeting = std::string("ECU started, control: ") + CONTROL_PROFILE_NAME +
                                 ", PI: " + PI_PROFILE_NAME + "\n";
    check(console.output() == greeting, "generic startup hook preserves the AT greeting");
    console.clearOutput();
    processor.onControlTick();
    const std::string default_output = console.output();
    check(default_output.find("+TM:") == 0 && default_output.find("+PLL:") == std::string::npos &&
          default_output.find("+HSTATUS:") == std::string::npos, "default tick sends only motor telemetry");
    console.setTelemetryEnabled(false);
    console.clearOutput();
    processor.onControlTick();
    check(console.output().empty(), "disabled telemetry leaves a silent control tick");
    console.setPllTelemetryEnabled(true);
    console.setHallTelemetryEnabled(true);
    processor.onControlTick();
    check(console.output().find("+PLL:") == 0 && console.output().find("+HSTATUS:") != std::string::npos &&
          console.output().find("+TM:") == std::string::npos, "PLL and Hall tick output remains independently enabled");

    console.clearOutput();
    console.startOscilloscope();
    check(processor.wantsCurrentSample(), "OSC start requests native ISR samples");
    MotorIo sample{};
    for (std::size_t i = 0; i < Console::OSC_BUFFER_SIZE; ++i) processor.captureCurrentSample(sample);
    check(console.output().empty(), "ISR capture never transmits");
    check(!processor.wantsCurrentSample(), "full OSC buffer stops requesting snapshots");
    const std::string capture = console.drainOsc();
    check(capture.find("+OSC:0,") == 0 && capture.substr(capture.size() - 7) == "+OSC:\r\n",
          "generic output hook drains the configured-size OSC buffer");
    check(processor.wantsCurrentSample(), "drained OSC buffer resumes capture");
    console.stopOscilloscope();
    console.clearOutput();
    processor.captureCurrentSample(sample);
    processor.processOutput();
    check(!processor.wantsCurrentSample() && console.output().empty(), "OSC stop disables capture and output");
}

static void testHallDuration() {
    HallMonitor monitor;
    auto params = monitor.getParameters();
    params.invalid_persist_time_us = 301;
    monitor.setParameters(params);
    monitor.onPosition(HALL_POSITION_INVALID, true);
    const uint32_t limit = ActiveTiming::CurrentClock::ticksFromUs(301);
    for (uint32_t tick = 1; tick < limit; ++tick) monitor.tick(true);
    check(!monitor.isFaulted(), "Hall persistence never trips before the rounded-up threshold");
    monitor.tick(true);
    check(monitor.faultCause() == HallFault::INVALID_CODE, "Hall persistence trips on the exact sample");
    check(monitor.getInfo().invalid_time_us == ActiveTiming::CurrentClock::ticksToUs(limit),
          "Hall duration telemetry is derived from integer ticks");
    monitor.reset();
    monitor.onPosition(HALL_POSITION_INVALID, false);
    for (int tick = 0; tick < 100; ++tick) monitor.tick(false);
    check(!monitor.isFaulted() && monitor.getInfo().invalid_time_us == 0,
          "inactive drive does not accumulate Hall persistence");
#ifdef ECU_FIXED_NUMERIC
    const auto previous = monitor.getParameters();
    auto oversized = previous;
    constexpr auto too_many = uint32_t(INT32_MAX / FixedProfile::Count::SCALE + 1);
    oversized.decay_time_us = ActiveTiming::CurrentClock::ticksToUs(too_many);
    check(!monitor.setParameters(oversized), "Hall window exceeding the count range is rejected");
    check(monitor.getParameters().decay_time_us == previous.decay_time_us,
          "rejected Hall tuning preserves the running configuration");
#endif
}

static void testInvalidHallRetry(bool suspend_on_invalid_hall) {
    for (bool direct : {false, true}) {
        for (bool persistent : {false, true}) {
            Pwm pwm;
            Hall hall;
            Adc adc;
            auto params = makeParams();
            params.algorithm = DriveAlgorithm::FOC;
            params.suspend_on_invalid_hall = suspend_on_invalid_hall;
            BldcController controller(pwm, hall, params, &adc);
            check(controller.initialize(), "invalid-Hall retry controller initializes");
            HallMonitor defaults;
            auto monitor = defaults.getParameters();
            monitor.invalid_threshold = 0.0f;
            monitor.invalid_persist_time_us = 300;
            check(controller.setHallMonitorParams(monitor), "configure unchanged 300us invalid-Hall hold");
            controller.start();
            controller.setDriveMode(DriveMode::FORWARD);
            const auto tick = [&] {
                if (direct) controller.pwmInterruptHandler(adc, pwm);
                else controller.pwmInterruptHandler();
            };
            tick(); // Consume the healthy Hall sample requested by drive entry.
            hall.position = HALL_POSITION_INVALID;
            controller.hallSensorInterruptHandler();
            tick();
            check(controller.getHallFault() == HallFault::NONE && controller.getHallInfo().invalid_time_us == 0,
                  "one transient illegal reading starts the hold rather than faulting immediately");
            const auto effective = suspend_on_invalid_hall ? DriveMode::NEUTRAL : DriveMode::FORWARD;
            check(pwm.enabled == !suspend_on_invalid_hall && controller.getDriveMode() == DriveMode::FORWARD &&
                  controller.getEffectiveDriveMode() == effective,
                  "the board chooses whether to suspend normal traction during the Hall hold interval");
            const unsigned reads = hall.reads;
            const auto limit = ActiveTiming::CurrentClock::ticksFromUs(monitor.invalid_persist_time_us);
            if (!persistent) {
                hall.position = 1; // GPIO settles without another filtered Hall edge/interrupt.
                tick();
                check(hall.reads == reads + 1 && controller.io().out.measured_position == 1 &&
                      controller.getHallInfo().invalid_time_us == 0,
                      "next control tick re-reads the illegal GPIO and observes recovery without a new edge");
                for (uint32_t sample = 0; sample < limit + 2; ++sample) tick();
                check(controller.getHallFault() == HallFault::NONE && pwm.enabled == !suspend_on_invalid_hall &&
                      controller.getDriveMode() == DriveMode::FORWARD && hall.reads == reads + 1,
                      "recovered Hall stops retries without latching a fault or changing the bridge state");
                controller.setDriveMode(DriveMode::FORWARD);
                check(pwm.enabled && controller.io().in.target_current == BldcController::Current{},
                      "a new command can rearm a recovered Hall input");
            } else {
                for (uint32_t sample = 1; sample < limit; ++sample) {
                    tick();
                    check(controller.getHallFault() == HallFault::NONE && hall.reads == reads + sample &&
                          controller.getHallInfo().invalid_time_us == ActiveTiming::CurrentClock::ticksToUs(sample),
                          "persistent illegal GPIO is retried without resetting or shortening its hold");
                }
                tick();
                check(controller.getHallFault() == HallFault::INVALID_CODE && !pwm.enabled &&
                      controller.getEffectiveDriveMode() == DriveMode::NEUTRAL && hall.reads == reads + limit &&
                      controller.getHallInfo().invalid_time_us == ActiveTiming::CurrentClock::ticksToUs(limit),
                      "persistent illegal GPIO still trips on the exact configured hold tick without new edges");
                hall.position = 2;
                tick();
                auto& io = const_cast<MotorIo&>(controller.io());
                io.out.pll.speed_steps_s = number_v<ActiveNumericProfile::PllSpeed, 400>;
                const auto enables = pwm.enables;
                controller.setDriveProtection(false, true, true);
                controller.updateSpeedPi();
                controller.setDriveMode(DriveMode::PARKING);
                controller.updateSpeedPi();
                controller.setDriveProtection(false, false, true);
                controller.setDriveMode(DriveMode::FORWARD);
                check(controller.getHallFault() == HallFault::INVALID_CODE && !pwm.enabled && pwm.enables == enables,
                      "braking, parking and a fresh drive command all respect a latched Hall fault");
            }
        }
    }
}

static void testCapturedCurrentFrames() {
    for (auto algorithm : algorithms) {
        Pwm raw_pwm, captured_pwm;
        Hall raw_hall, captured_hall;
        Adc raw;
        CapturedAdc captured;
        auto params = makeParams();
        params.algorithm = algorithm;
        params.max_voltage = 24.0f;
        BldcController reference(raw_pwm, raw_hall, params, &raw);
        BldcController controller(captured_pwm, captured_hall, params, &captured);
        for (auto* next : {&reference, &controller}) {
            check(next->initialize(), "captured-frame controller initializes");
            next->start();
            next->setControlMode(ControlMode::CLOSED_LOOP_TORQUE);
            next->setDriveMode(DriveMode::FORWARD);
            next->setCurrent(1.5f);
        }
        // The common loop sees normalized frames, whether from injected x1/x2,
        // hardware oversampling or DMA. Actual scan count stays below this API.
        const uint32_t frames[][3] = {
            {2000u * 2, 2060u * 2, 2080u * 2},
            {2000u + 2001u, 2060u + 2059u, 2080u + 2081u},
            {2100u * 2, 2020u * 2, 2010u * 2},
        };
        for (const auto& frame : frames) {
            for (unsigned i = 0; i < 3; ++i) raw.currents[i] = captured.currents[i] = frame[i];
            const unsigned reads = captured.frame_reads, writes = captured_pwm.native_writes;
            const unsigned bus_reads = captured.bus_reads;
            reference.pwmInterruptHandler();
            controller.pwmInterruptHandler();
            check(captured.frame_reads == reads + 1 && captured.current_reads == 0 &&
                  captured.bus_reads == bus_reads + 1 && captured.temperature_reads == 0,
                  "one controller tick uses the coherent native override and a separate cached bus read");
            check(captured_pwm.native_writes == writes + 1,
                  "one completed current frame produces one PWM update regardless of scan count");
            const auto& expected = reference.io().out.electrical;
            const auto& actual = controller.io().out.electrical;
            check(actual.measured_current == expected.measured_current &&
                  actual.i_d == expected.i_d && actual.i_q == expected.i_q &&
                  actual.v_d == expected.v_d && actual.v_q == expected.v_q &&
                  actual.duty_u == expected.duty_u && actual.duty_v == expected.duty_v &&
                  actual.duty_w == expected.duty_w && actual.bus_voltage == expected.bus_voltage,
                  "native captured frames and raw getter frames produce identical control outputs");
        }
        captured.bus = 8190;
        controller.pwmInterruptHandler();
        check(controller.getDriveMode() == DriveMode::FORWARD &&
              controller.getEffectiveDriveMode() == DriveMode::NEUTRAL && !captured_pwm.enabled,
              "independently updated cached Vbus still protects a native captured-current path");
    }
}

// A standalone PLL is the oracle for ownership: one update per qualified ADC tick,
// no updates from Hall EXTI, command publication, or the slow loop.
static void testCurrentTick() {
    for (auto algorithm : algorithms) {
        for (auto mode : electrical_test_modes) {
            Pwm pwm;
            Hall hall;
            CapturedAdc adc;
            auto params = makeParams();
            params.algorithm = algorithm;
            params.pi_current_regulator.kp = .1f;
            params.foc_current_regulator = FocAlgorithm::sharedCurrentPiTuning(1, 0);
            BldcController motor(pwm, hall, params, &adc);
            check(motor.initialize(), "ADC owner fixture initializes");
            motor.start();
            motor.setControlMode(mode);
            motor.setDriveMode(DriveMode::FORWARD);
            motor.setTargetSpeed(2);
            MotorPLL reference(params.max_speed_rps * params.num_poles * 3, params.useInverseCommTable);
            reference.setUsePLL(true);
            reference.updateHall(hall.position);
            reference.reset();
            auto& io = motor.io();
            for (unsigned n = 0; n < 100; ++n) {
                const uint8_t sector = (n / 8) % 6;
                const auto angle = io.out.pll.angle_steps;
                const auto applied = io.out.electrical.duty_u;
                motor.hallSensorInterruptHandler();
                motor.setCurrent(n % 2 ? 2 : 1);
                check(io.out.pll.angle_steps == angle && io.out.electrical.duty_u == applied,
                      "Hall notification and demand publication do not change the previous result");
                const unsigned masks = mask_entries, writes = pwm.native_writes, reads = hall.reads;
                check(motor.pwmInterruptHandler(adc, pwm, sector), "one qualified tick completes");
                reference.updateHall(sector);
                reference.updateTick();
                check(mask_entries == masks && hall.reads == reads && io.out.measured_position == sector,
                      "predecoded Hall is consumed without reread or masking the carrier");
                check(io.out.pll.angle_steps == reference.angle_steps &&
                      io.out.pll.speed_steps_s == reference.speed_steps_s,
                      "coalesced EXTI advances the real rotor exactly once per current tick");
                check(adc.frame_reads == n + 1 && adc.bus_reads == n + 1 && pwm.native_writes == writes + 1,
                      "one current triple drives exactly one electrical update");
            }
            motor.setDriveMode(DriveMode::NEUTRAL);
            const auto writes = pwm.native_writes;
            check(motor.pwmInterruptHandler(adc, pwm, 5) && !pwm.enabled && pwm.native_writes == writes,
                  "parked acquisition continues without applying duty");
            const auto& e = io.out.electrical;
            check(e.i_d == BldcController::Current{} && e.i_q == BldcController::Current{} &&
                  e.v_q == BldcController::Voltage{} && e.v_d == BldcController::Voltage{} &&
                  e.duty_u == BldcController::Duty{} && e.duty_v == BldcController::Duty{} &&
                  e.duty_w == BldcController::Duty{}, "parked output contains no stale drive results");
        }
    }
}

static void testBreakCancellation() {
    Pwm pwm;
    Hall hall;
    CapturedAdc adc;
    auto params = makeParams();
    params.algorithm = DriveAlgorithm::FOC;
    BldcController motor(pwm, hall, params, &adc);
    check(motor.initialize(), "cancellation fixture initializes");
    motor.start();
    motor.setDriveMode(DriveMode::FORWARD);
    struct Break {
        Pwm& pwm;
        BldcController& motor;
    } source{pwm, motor};
    const auto interrupt = [](void* ptr) {
        auto& b = *static_cast<Break*>(ptr);
        check(!mask_depth, "BRK can preempt the current tick");
        b.pwm.enabled = false; // Hardware latch clears the gate before the ISR.
        b.motor.cancelPwmTick();
    };
    hall.context = &source;
    hall.on_read = interrupt;
    const auto writes = pwm.native_writes;
    check(!motor.pwmInterruptHandler() && !pwm.enabled && pwm.native_writes == writes && !adc.frame_reads,
          "break in unmasked Hall work cancels the tick before acquisition/PWM");
    hall.on_read = nullptr;
    check(!motor.pwmInterruptHandler() && pwm.native_writes == writes,
          "unparked software cannot clear a break on the next IRQ entry");
    motor.parkFromCarrier();
    check(motor.pwmInterruptHandler() && !pwm.enabled, "qualified neutral acquisition can resume tracking");
    motor.setDriveMode(DriveMode::FORWARD);
    pwm.context = &source;
    pwm.on_native_write = interrupt;
    const auto enables = pwm.enables;
    check(!motor.pwmInterruptHandler() && !pwm.enabled && pwm.enables == enables,
          "break during duty writes cannot re-enable the bridge or publish a scope sample");
}

static void testBorrowedTargetGuard() {
    Pwm pwm;
    Hall hall;
    BldcController controller(pwm, hall, makeParams());
    BldcController other(pwm, hall, makeParams());
    check(controller.initialize(), "borrowed target guard initializes");
    controller.start();
    BldcController::PreparedTargetSpeed prepared, foreign, invalid;
    check(controller.prepareNativeTargetSpeed(number_v<BldcController::Speed, 3, 2>, prepared) &&
          other.prepareNativeTargetSpeed(number_v<BldcController::Speed, 2>, foreign),
          "prepare owner-bound commands without enabling the bridge");
    check(mask_depth == 0, "preparation does not hold an IRQ mask");
    {
        CriticalSection guard;
        const unsigned entries = mask_entries;
        check(!controller.commitNativeTargetSpeed(prepared, guard) && !pwm.enabled,
              "borrowed guard still rejects a freshly parked drive");
        check(mask_depth == 1 && mask_entries == entries, "rejected commit does not nest the mask");
    }
    controller.setDriveMode(DriveMode::FORWARD);
    {
        CriticalSection guard;
        const unsigned entries = mask_entries;
        check(controller.commitNativeTargetSpeed(prepared, guard),
              "borrowed guard accepts this controller's prepared command");
        check(!controller.commitNativeTargetSpeed(foreign, guard) &&
              !controller.commitNativeTargetSpeed(invalid, guard),
              "borrowed guard rejects foreign and invalid commands without replacing the target");
        check(controller.io().in.target_speed_rps == number_v<BldcController::Speed, 3, 2>,
              "failed commits preserve the accepted target");
        check(mask_depth == 1 && mask_entries == entries, "accepted commit does not nest the safety mask");
    }
    const unsigned entries = mask_entries;
    check(controller.commitNativeTargetSpeed(prepared) && mask_entries == entries + 1 && mask_depth == 0,
          "standalone commit still owns and restores exactly one mask");
    controller.setDriveMode(DriveMode::NEUTRAL);
}

static void testNativePath() {
    Pwm pwm;
    Hall hall;
    Adc adc;
    auto params = makeParams();
    params.max_voltage = 24.0f;
    params.foc_current_regulator = {{16, 0}, {1, 0}};
    BldcController controller(pwm, hall, params, &adc);
    check(controller.initialize(), "native controller initializes");
    controller.start();
    controller.setControlMode(ControlMode::CLOSED_LOOP_TORQUE);
    controller.setDriveMode(DriveMode::FORWARD);
    controller.setCurrent(2);
    const unsigned initial_writes = pwm.native_writes;
    controller.pwmInterruptHandler();
    controller.pwmInterruptHandler();
    check(pwm.native_writes == initial_writes + 2, "both PWM samples use the native interface");
    if (LIBECU_ENABLE_SIX_STEP)
        check(std::abs(numberCast<float>(controller.io().out.electrical.measured_current) - 0.1007326f) < 0.0001f,
              "integer ADC sum reaches six-step current telemetry with the right physical scale");
    controller.setAlgorithm(DriveAlgorithm::FOC);
    controller.pwmInterruptHandler();
    const auto& fast = controller.io().out.electrical;
    const float vd = numberCast<float>(fast.v_d), vq = numberCast<float>(fast.v_q);
    [[maybe_unused]] const auto duty_u = fast.duty_u;
    const float expected_modulation = std::hypot(vd, vq) *
                                      FOC_SQRT3 / numberCast<float>(fast.bus_voltage);
    controller.update();
#if LIBECU_FOC_DUTY_TELEMETRY
    check(expected_modulation > 0.08f &&
          std::abs(numberCast<float>(controller.io().reportedDuty()) - expected_modulation) < 0.00003f,
          "FOC modulation telemetry is computed from a slow coherent native snapshot");
#else
    check(expected_modulation > 0.08f && numberCast<float>(controller.io().reportedDuty()) == 0.0f &&
          numberCast<float>(fast.v_q) == vq && fast.duty_u == duty_u,
          "host-math telemetry omits only scalar FOC duty; voltage and PWM control are preserved");
#endif
    adc.bus = 8190;
    controller.pwmInterruptHandler();
    check(!pwm.enabled && controller.getEffectiveDriveMode() == DriveMode::NEUTRAL,
          "native bus measurement still trips overvoltage protection");
    check(numberCast<float>(controller.io().reportedDuty()) == 0.0f && numberCast<float>(controller.io().in.target_current) == 0.0f,
          "protection parks command and telemetry together");

    Console console(controller);
    MotorIo sample{};
    using P = ActiveNumericProfile;
    sample.in.is_running = true;
    sample.in.drive_mode = DriveMode::FORWARD;
    sample.in.target_current = number_v<P::Current, 50>;
    sample.out.electrical.measured_current = number_v<P::Current, -50>;
    sample.out.electrical.i_d = number_v<P::Current, -1, 8>;
    sample.out.electrical.i_q = number_v<P::Current, 1, 8>;
    sample.out.electrical.angle_e_rad = -number_v<P::Angle, 1570796326795LL, 1000000000000LL>;
    sample.out.electrical.duty_cycle = number_v<P::Duty, 95, 100>;
#if LIBECU_FOC_DUTY_TELEMETRY
    sample.in.foc_modulation = number_v<P::Duty, 95, 100>;
#endif
    constexpr unsigned osc_duty = LIBECU_ENABLE_SIX_STEP || LIBECU_FOC_DUTY_TELEMETRY ? 95 : 0;
    sample.out.measured_position = 4;
    console.startOscilloscope();
    for (unsigned i = 0; i < Console::OSC_BUFFER_SIZE; ++i) console.captureCurrentSample(sample);
    const std::string first_sample = "+OSC:0,-32768,32767," + std::to_string(osc_duty) + ",4,-125,125,270\r\n";
    check(console.drainOsc().find(first_sample) == 0,
          "native OSC preserves signs, saturates milliamps and wraps negative angles");
#ifdef ECU_FIXED_NUMERIC
    console.startOscilloscope();
    constexpr auto period = number_v<P::Angle, 628318530718LL, 100000000000LL>;
    uint32_t random = 0x36a902c7u;
    std::string expected;
    for (unsigned i = 0; i < Console::OSC_BUFFER_SIZE; ++i) {
        random ^= random << 13; random ^= random >> 17; random ^= random << 5;
        sample.out.electrical.angle_e_rad = P::Angle::fromRaw(static_cast<int32_t>(random));
        console.captureCurrentSample(sample);
        int32_t wrapped = sample.out.electrical.angle_e_rad.raw() % period.raw();
        if (wrapped < 0) wrapped += period.raw();
        const uint32_t turn = (uint64_t(wrapped) << 16) / uint32_t(period.raw());
        char line[96];
        std::snprintf(line, sizeof(line), "+OSC:%u,-32768,32767,%u,4,-125,125,%u\r\n",
                      i, osc_duty, turn * 360u / 65536u);
        expected += line;
    }
    expected += "+OSC:\r\n";
    check(console.drainOsc() == expected, "fixed OSC angles match exact division over the complete signed range");
#endif
}

// Generate physical Hall sectors from a prescribed mechanical coast, independently
// of controller estimates and bridge commands. Only real sector changes raise the
// Hall IRQ; only the PWM frame advances the PLL, including during a coast.
enum class RotorClock { PWM, STOPPED };
class RotorTrace {
public:
    RotorTrace(BldcController& controller, Hall& hall) : controller_(controller), hall_(hall) {}

    void advance(float from_rps, float to_rps, uint32_t ticks, RotorClock clock = RotorClock::PWM) {
        const float steps_per_rev = controller_.getParams().num_poles * 3.0f;
        for (uint32_t i = 0; i < ticks; ++i) {
            const float rps = from_rps + (to_rps - from_rps) * float(i + 1) / float(ticks);
            phase_ = std::fmod(phase_ + rps * steps_per_rev / ActiveTiming::CURRENT_HZ + 6.0f, 6.0f);
            const uint8_t position = static_cast<unsigned>(phase_ + 0.5f) % 6u;
            if (position != hall_.position) {
                hall_.position = position;
                controller_.hallSensorInterruptHandler();
            }
            fake_time_us += 1000000u / ActiveTiming::CURRENT_HZ;
            if (clock == RotorClock::PWM) controller_.pwmInterruptHandler();
            if (++ticks_ % (ActiveTiming::CURRENT_HZ / ActiveTiming::SPEED_HZ) == 0)
                controller_.update();
            else if (ticks_ % (ActiveTiming::CURRENT_HZ / ActiveTiming::SPEED_PI_HZ) == 0)
                controller_.updateSpeedPi();
        }
    }

private:
    BldcController& controller_;
    Hall& hall_;
    float phase_ = 0.0f;
    uint32_t ticks_ = 0;
};

struct BrakeFixture {
    Pwm pwm;
    Hall hall;
    Adc adc;
    BldcController drive;

    explicit BrakeFixture(const MotorControlParams& params) : drive(pwm, hall, params, &adc) {
        check(drive.initialize(), "brake controller initializes");
        drive.start();
    }

    void setRotorRpm(int rpm) {
        auto& io = const_cast<MotorIo&>(drive.io());
        io.out.pll.speed_steps_s = number<ActiveNumericProfile::PllSpeed>(rpm * drive.getParams().num_poles * 3, 60);
        io.in.velocity_feedback_rps = number<BldcController::Speed>(rpm, 60);
    }
    void sample(int rpm, unsigned steps = 1) {
        setRotorRpm(rpm);
        for (unsigned i = 0; i < steps; ++i) {
            fake_time_us += 1000000 / ActiveTiming::SPEED_PI_HZ;
            drive.updateSpeedPi();
        }
    }
    float amps() const { return numberCast<float>(drive.io().in.target_current); }
};

static void testBrakeEnvelope() {
    auto params = makeParams();
    params.max_current = 45;
    params.max_brake_current = 80;
    params.algorithm = DriveAlgorithm::FOC;
    params.speed_pi.kp = 11;
    params.speed_pi.ki = 3;
    BrakeFixture rig(params);
    auto& drive = rig.drive;
    auto& pwm = rig.pwm;
    const auto& in = drive.io().in;
    drive.setControlMode(ControlMode::CLOSED_LOOP_TORQUE);
    drive.setDriveProtection(false, true, true);
    rig.sample(-550);
    check(!pwm.enabled, "handle cannot start a parked bridge into reverse motion");
    rig.sample(11);
    check(!pwm.enabled, "a held brake does not energize a coast below 0.2 mechanical RPS");
    rig.sample(540);
    const float step = 500.f / ActiveTiming::SPEED_PI_HZ;
    check(pwm.enabled && rig.amps() == 0 && numberCast<float>(in.target_speed_rps) == 9 && in.usesFoc() &&
          drive.inColdBrakePickup(fake_time_us) &&
          drive.getDriveMode() == DriveMode::NEUTRAL && drive.getEffectiveDriveMode() == DriveMode::FORWARD,
          "cold brake starts FOC at the measured speed and zero torque");
    const auto enables = pwm.enables;
    drive.setDriveMode(DriveMode::NEUTRAL);
    drive.setCurrent(40);
    drive.setTargetSpeed(12);
    drive.brakeToZeroSpeed();
    check(!rig.amps() && numberCast<float>(in.target_speed_rps) == 9 && pwm.enables == enables,
          "repeated idle or drive setters cannot interrupt or override the handle");
    rig.sample(540, ActiveTiming::SPEED_PI_HZ / 2);
    check(std::abs(numberCast<float>(in.target_speed_rps) - 8) < .003f && rig.amps() < -6 && rig.amps() > -20 &&
          !drive.inColdBrakePickup(fake_time_us), "after half a second the reference has fallen by one RPS");
    rig.sample(300);
    check(!rig.amps(), "the brake cannot drive a rotor that slowed faster than the reference");
    rig.sample(540, 5 * ActiveTiming::SPEED_PI_HZ);
    check(in.target_speed_rps == BldcController::Speed{} && rig.amps() == -45, "service brake uses the drive rating");
    drive.setBrakeBridgeCurrent(number_v<BldcController::Current, -19>);
    rig.sample(550);
    check(std::abs(rig.amps() + 45 - step) < .002f, "excess DC-link regeneration weakens the brake immediately");
    drive.setBrakeBridgeCurrent(number_v<BldcController::Current, -18>);
    rig.sample(550, 2);
    check(rig.amps() == -45, "DC-link equality permits the full service brake");
    drive.setManualBrake(true);
    drive.setDriveProtection(false, false, true);
    rig.sample(540);
    drive.setDriveProtection(false, true, true);
    drive.setManualBrake(false);
    rig.sample(540);
    check(pwm.enabled && pwm.enables == enables && rig.amps() == -45,
          "transferring between manual and board brake sources does not restart the ramp");
    rig.sample(6);
    check(pwm.enabled, "0.1 RPS equality is not below the stop threshold");
    rig.sample(5);
    check(!pwm.enabled && !rig.amps(), "the bridge is parked below 0.1 RPS");
    rig.sample(8, 2);
    check(!pwm.enabled, "a held brake does not restart between the two speed thresholds");
    rig.sample(300, 10);
    drive.setDriveProtection(false, false, true);
    rig.sample(300);
    check(pwm.enabled && !rig.amps() && drive.getDriveMode() == DriveMode::NEUTRAL,
          "a released moving brake coasts without replaying the old direction");
    drive.setCurrent(10);
    check(!rig.amps(), "a coasting bridge in requested NEUTRAL still needs an explicit direction");
    rig.setRotorRpm(0);
    drive.update();
    check(!pwm.enabled, "the slow update parks the coasting wheel at rest");
#ifdef MOTOR_1
    check(drive.setSpeedPi(motor_config::speed_pi_kp, motor_config::speed_pi_ki),
          "parked controller accepts the calibrated pair before reverse brake pickup");
#endif
    drive.setDriveMode(DriveMode::REVERSE);
    drive.setCurrent(10);
    rig.setRotorRpm(-540);
    const unsigned warm_enables = pwm.enables;
    drive.setDriveProtection(false, true, true);
    drive.setCurrent(11);
    drive.pwmInterruptHandler();
    check(!in.braking && rig.amps() == 10 && pwm.enables == warm_enables,
          "a pending brake rejects new traction immediately but waits for the speed tick to hand over");
    rig.sample(-540);
    check(pwm.enabled && pwm.enables == warm_enables && !drive.inColdBrakePickup(fake_time_us) && !rig.amps(),
          "a moving FOC hands over without a gate cycle or initial torque step");
    float kp, ki;
    drive.getSpeedPiGains(kp, ki);
    unsigned previous_tick = 0;
    for (unsigned tick : {ActiveTiming::SPEED_PI_HZ / 10, ActiveTiming::SPEED_PI_HZ / 2}) {
        rig.sample(-540, tick - previous_tick);
        previous_tick = tick;
        const float seconds = float(tick) / ActiveTiming::SPEED_PI_HZ;
        const float error = 9.f - numberCast<float>(in.target_speed_rps);
        const float demand = error * (kp + .5f * seconds * ki);
        check(std::abs(error - 2.f * seconds) < .003f &&
              std::abs(rig.amps() - std::min(demand, params.max_current)) < .002f,
              "reverse service brake integrates the error ramp and applies the current rail");
    }
    rig.sample(-540, 5 * ActiveTiming::SPEED_PI_HZ - previous_tick);
    check(pwm.enables == warm_enables && drive.getDriveMode() == DriveMode::REVERSE && rig.amps() == 45,
          "the warm reverse handover applies opposing physical Iq within the drive rating");
    drive.setDriveProtection(false, true, false);
    rig.sample(-550, 2);
    drive.setDriveMode(DriveMode::FORWARD);
    drive.setCurrent(3);
    drive.setTargetSpeed(3);
    check(!pwm.enabled && !rig.amps() && in.target_speed_rps == BldcController::Speed{},
          "handle plus blocked regeneration always coasts, even after a new command");
}

static void testMovingThrottleRelease() {
    auto params = makeParams();
    params.algorithm = DriveAlgorithm::FOC;
    BrakeFixture rig(params);
    auto& drive = rig.drive;
    drive.setDriveMode(DriveMode::FORWARD);
    drive.setTargetSpeed(4);
    rig.setRotorRpm(120);
    const unsigned enables = rig.pwm.enables;
    {
        CriticalSection lock;
        check(drive.coastOnThrottleRelease(lock), "a released throttle takes a moving bridge to zero torque");
    }
    serviceInterval(drive);
    check(rig.pwm.enabled && rig.pwm.enables == enables && !rig.amps() &&
          drive.io().in.target_speed_rps == BldcController::Speed{}, "coasting cannot restore the old speed request");
    rig.setRotorRpm(0);
    CriticalSection lock;
    check(!drive.coastOnThrottleRelease(lock), "the manual loop can park once both speed estimates settle");
}

static void testUndervoltageAndRecovery(int sign) {
    auto params = makeParams();
    params.speed_pi.kp = 10;
    BrakeFixture rig(params);
    auto& drive = rig.drive;
    const auto mode = sign > 0 ? DriveMode::FORWARD : DriveMode::REVERSE;
    const auto& in = drive.io().in;
    drive.setDriveMode(mode);
    drive.setTargetSpeed(3);
    drive.update();
    check(rig.amps() > 0, "active traction before the low voltage stop");
    rig.setRotorRpm(sign * 24);
    BldcController::PreparedTargetSpeed speed;
    check(drive.prepareNativeTargetSpeed(number_v<BldcController::Speed, 5>, speed), "valid prepared demand");
    const auto lease = drive.driveSuspension();
    drive.setDriveProtection(false, false, true, true);
    check(drive.driveProtectionActive() && !rig.pwm.enabled && !rig.amps() && drive.getDriveMode() == mode &&
          in.target_speed_rps == BldcController::Speed{} && drive.driveSuspension() != lease,
          "undervoltage immediately drops the old ramp, current and bridge");
    rig.sample(sign * 24, 10);
    check(rig.pwm.enabled && std::abs(rig.amps() + 4 * sign) < .001f && !drive.commitNativeTargetSpeed(speed),
          "bus sag actively brakes both directions below the handle deadband");
    rig.sample(sign * 600, ActiveTiming::SPEED_PI_HZ / 5);
    check(std::abs(rig.amps() + sign * params.max_current) < .001f,
          "a brake without a separate phase rating respects the configured current ceiling");
    rig.sample(0);
    check(!rig.pwm.enabled && !rig.amps(), "zero-speed bus-sag brake has no standstill hold");
    drive.setDriveProtection(true, true, false, true);
    drive.setDriveProtection(true, false, true);
    drive.setDriveMode(mode);
    drive.setCurrent(12);
    drive.setTargetSpeed(5);
    drive.start();
    serviceInterval(drive);
    check(!rig.pwm.enabled && !rig.amps() && drive.getDriveMode() == mode,
          "hard inhibit survives releasing other guards, drive commands and start");
    drive.setDriveProtection(false, false, true);
    serviceInterval(drive);
    check(!rig.pwm.enabled && !rig.amps() && !drive.driveProtectionActive() && !drive.commitNativeTargetSpeed(speed),
          "clearing every guard cannot replay a demand or accept a speed without rearming");
    drive.setDriveMode(mode);
    check(rig.pwm.enabled && !rig.amps() && in.target_speed_rps == BldcController::Speed{}, "fresh rearm starts empty");
    drive.setTargetSpeed(1);
    drive.update();
    check(rig.amps() > 0, "a fresh demand reaches the current loop");
    drive.suspendDrive();
    check(!rig.amps() && !rig.pwm.enabled && drive.getDriveMode() == mode &&
          drive.getEffectiveDriveMode() == DriveMode::NEUTRAL, "suspension preserves the requested direction");
}

static void testNoRegeneration(int sign) {
    auto params = makeParams();
    params.max_current = 45;
    params.speed_pi.kp = 20;
    BrakeFixture rig(params);
    auto& drive = rig.drive;
    drive.setDriveMode(sign > 0 ? DriveMode::FORWARD : DriveMode::REVERSE);
    for (int relative : {1, -1}) {
        drive.setControlMode(ControlMode::CLOSED_LOOP_VELOCITY);
        rig.setRotorRpm(sign * relative * 180);
        drive.setDriveProtection(false, false, true);
        drive.setTargetSpeed(0);
        drive.update();
        check(rig.amps() == (relative > 0 ? -6 : 45), "ordinary speed PI retains its own -6/+45 A rails");
        drive.setDriveProtection(false, false, false);
        check(!drive.driveProtectionActive() && !rig.amps(), "a regeneration ban immediately drops opposing PI current");
        drive.update();
        drive.updateSpeedPi();
        check(!rig.amps(), "a fresh PI calculation still respects the directional regeneration rail");
        drive.setControlMode(ControlMode::CLOSED_LOOP_TORQUE);
        drive.setCurrent(-relative * 3);
        check(!rig.amps(), "external torque setter cannot bypass the directional regen rail");
        drive.setCurrent(relative * 3);
        check(rig.amps() == relative * 3, "the voltage guard alone still permits motoring current");
    }
    drive.setDriveProtection(false, false, true);
    RotorTrace rotor(drive, rig.hall);
    rotor.advance(sign, sign, ActiveTiming::CURRENT_HZ);
    drive.setDriveProtection(false, false, false);
    drive.setCurrent(3);
    check(rig.amps() == 3, "a motoring command reaches a wheel moving in the selected direction");
    rig.hall.position = uint8_t((rig.hall.position + 6 - sign) % 6);
    drive.hallSensorInterruptHandler();
    drive.pwmInterruptHandler();
    check(!rig.amps(), "the carrier drops the old torque as soon as physical Hall and PLL directions disagree");
    if (LIBECU_ENABLE_OPEN_LOOP) {
        check(!drive.setControlMode(ControlMode::OPEN_LOOP), "open loop cannot bypass a regeneration ban");
        drive.setDriveProtection(false, false, true);
        drive.setControlMode(ControlMode::OPEN_LOOP);
        drive.setDriveProtection(false, false, false);
        check(!rig.pwm.enabled && !rig.amps(), "a regeneration ban gates off a running open-loop field");
    }
}

static void testParking() {
    static_assert(int(DriveMode::FORWARD) == 0 && int(DriveMode::REVERSE) == 1 &&
                  int(DriveMode::NEUTRAL) == 2 && int(DriveMode::PARKING) == 3);
    auto params = makeParams();
    params.foc_current_regulator = FocAlgorithm::sharedCurrentPiTuning(1, 0);
    BrakeFixture rig(params);
    auto& drive = rig.drive;
    const auto& io = drive.io();
    Console console(drive);
    check(console.command("AT+DMODE?") == "+DMODE:2\r\n", "a fresh controller reports neutral over AT");
    if (LIBECU_ENABLE_OPEN_LOOP) drive.setControlMode(ControlMode::OPEN_LOOP);
    check(console.command("AT+DMODE=0") == "OK\r\n", "the original AT forward command remains available");
    drive.setCurrent(8);
    drive.setTargetSpeed(3);
    for (unsigned i = 0; i < ActiveTiming::CURRENT_HZ / 5; ++i) drive.pwmInterruptHandler();
    check(console.command("AT+DMODE=3") == "OK\r\n" && console.command("AT+DMODE?") == "+DMODE:3\r\n" &&
          drive.getEffectiveDriveMode() == DriveMode::NEUTRAL && !rig.pwm.enabled && !rig.amps(),
          "selecting parking immediately cancels traction and reports the requested mode");
    for (const char* command : {"AT+DMODE", "AT+DMODE=", "AT+DMODE=3x", "AT+DMODE=3?", "AT+DMODEXYZ=0"}) {
        check(console.command(command) == "ERROR\r\n" && drive.getDriveMode() == DriveMode::PARKING && !rig.pwm.enabled,
              "malformed drive commands cannot select traction or clear parking");
    }
    RotorTrace rotor(drive, rig.hall);
    const unsigned parked = rig.pwm.enables;
    rotor.advance(0, 0, ActiveTiming::CURRENT_HZ / 5);
    check(rig.pwm.enables == parked && !rig.amps(), "the previous virtual field does not count as a push");
    for (int direction : {1, -1}) {
        rig.sample(6 * direction);
        check(!rig.pwm.enabled && !rig.amps(), "parking equality at 0.1 mechanical RPS is unpowered for either sign");
        rig.sample(7 * direction);
        const float damping = 7.f / 30;
        check(rig.pwm.enabled && std::abs(rig.amps() + direction * std::min(damping, 100.f / ActiveTiming::SPEED_PI_HZ))
              < .001f && drive.getEffectiveDriveMode() == DriveMode::PARKING && io.in.usesFoc() && !io.in.openLoop(),
              "a fresh push starts an opposing physical FOC current with no old displacement");
        rig.sample(0);
        check(!rig.pwm.enabled && !rig.amps(), "a push episode ends without a residual current");
    }
    for (int direction : {1, -1}) {
        rotor.advance(direction, direction, ActiveTiming::CURRENT_HZ);
        check(rig.amps() == -15 * direction && numberCast<float>(io.out.electrical.v_q) * direction < 0 &&
              rig.pwm.enabled, "actual Hall progress ramps to the 15 A cap with opposing physical FOC voltage");
        const auto angle = io.out.electrical.angle_e_rad;
        const auto enables = rig.pwm.enables;
        rotor.advance(direction, direction, ActiveTiming::CURRENT_HZ / 4 + ActiveTiming::CURRENT_HZ / 200);
        const float rotor_angle = numberCast<float>(io.out.pll.angle_steps) * FOC_RAD_PER_STEP;
        const float expected = rotor_angle + params.foc.angle_offset_rad;
        check(rig.pwm.enables == enables && rig.amps() == -15 * direction && angle != io.out.electrical.angle_e_rad &&
              std::abs(numberCast<float>(io.out.electrical.angle_e_rad) - expected) < .00001f,
              "Hall sector wraps retain the parking episode and FOC uses the live rotor angle");
        check(console.command("AT+SPD=10") == "OK\r\n" && console.command("AT+CUR=4") == "OK\r\n" &&
              console.command("AT+DMODE=3") == "OK\r\n" && io.in.target_speed_rps == BldcController::Speed{} &&
              rig.amps() == -15 * direction && rig.pwm.enables == enables,
              "AT speed, torque and repeated parking requests cannot override an active push brake");
        rig.hall.position = uint8_t((rig.hall.position + 6 - direction) % 6);
        drive.hallSensorInterruptHandler();
        drive.pwmInterruptHandler();
        check(!rig.pwm.enabled && !rig.amps(), "a reversed Hall edge cancels old parking torque in its carrier frame");
        rotor.advance(0, 0, 2 * ActiveTiming::CURRENT_HZ);
        check(!rig.pwm.enabled && !rig.amps(), "stationary parking draws no current after a moving episode");
    }
    drive.setDriveProtection(false, true, false, true);
    rig.sample(120);
    check(!rig.pwm.enabled && !rig.amps() && drive.getDriveMode() == DriveMode::PARKING,
          "a regen ban and simultaneous brake requests never turn parking into traction");
    drive.setDriveProtection(false, false, true);
    rig.sample(0);
    check(console.command("AT+DMODE=1") == "OK\r\n" && console.command("AT+DMODE?") == "+DMODE:1\r\n" &&
          rig.pwm.enabled && !rig.amps() && io.in.target_speed_rps == BldcController::Speed{},
          "leaving parking by AT cannot restore the interrupted traction demand");
}

static void testBrakingPublication() {
    BrakeFixture rig(makeParams());
    auto& drive = rig.drive;
    drive.setDriveProtection(false, true, true);
    rig.sample(0); // Accept the request before interrupting preparation of a moving brake.
    static BrakeFixture* interrupted;
    interrupted = &rig;
    before_mask_hook = [] { interrupted->drive.parkFromCarrier(); };
    rig.sample(200);
    check(!before_mask_hook && !rig.pwm.enabled && !rig.amps(),
          "carrier suspension invalidates a prepared brake command before PWM enable");
    before_mask_hook = [] { interrupted->setRotorRpm(-200); };
    rig.sample(200);
    check(!before_mask_hook && !rig.pwm.enabled && !rig.amps(),
          "a parked wheel reversing before the brake commit cannot be driven in its new direction");
}

#if LIBECU_SPEED_PI_CURRENT_CAP && defined(MOTOR_1)
static void testProtectionCap() {
    auto params = makeParams();
    params.max_current = BLDC_MAX_CURRENT;
    params.max_brake_current = 63.6f;
    params.speed_pi.kp = 20;
    BrakeFixture rig(params);
    auto& drive = rig.drive;
    drive.setDriveMode(DriveMode::FORWARD);
    rig.setRotorRpm(240);
    drive.setTargetSpeed(8);
    drive.update();
    check(rig.amps() == params.max_current, "overload monitoring leaves the normal drive rail unchanged");
    drive.setTargetSpeed(1);
    drive.update();
    check(rig.amps() == params.min_current, "overload monitoring leaves the ordinary PI braking floor unchanged");
    drive.updateProtectionCap(true);
    const float reduction = 500.f / ActiveTiming::SYSTICK_HZ;
    const float available = -params.min_current - reduction;
    check(std::abs(rig.amps() + available) < .001f, "overload immediately reduces a live braking request");
    drive.update();
    check(std::abs(rig.amps() + available) < .001f, "speed PI respects the negative overload rail");
    drive.setTargetSpeed(8);
    drive.update();
    check(std::abs(rig.amps() - available) < .001f, "speed PI respects the positive overload rail");
    drive.updateProtectionCap(false);
    drive.updateSpeedPi();
    check(std::abs(rig.amps() - available - 50.f / ActiveTiming::SYSTICK_HZ) < .001f,
          "speed PI recovers current at the SysTick rate");
    drive.setDriveMode(DriveMode::NEUTRAL);
    drive.updateProtectionCap(false);
    drive.setDriveProtection(false, true, true);
    rig.sample(550, 3 * ActiveTiming::SPEED_PI_HZ);
    check(rig.amps() == -params.max_current, "the service brake cannot exceed the drive rating after recovery");
    drive.updateProtectionCap(true);
    drive.updateSpeedPi();
    check(std::abs(rig.amps() + params.max_current - reduction) < .001f, "the protective brake respects the overload rail");

    params.acceleration_rate = BLDC_MAX_ACCELERATION;
    params.speed_pi.kp = 0;
    params.speed_pi.ki = 12;
    params.speed_pi.integral_max = 30;
    BrakeFixture integral(params);
    integral.drive.setDriveMode(DriveMode::FORWARD);
    integral.drive.setTargetSpeed(8);
    integral.drive.update();
    const float first = .5f * params.speed_pi.ki * params.acceleration_rate /
                        (ActiveTiming::SPEED_HZ * ActiveTiming::SPEED_PI_HZ);
    check(std::abs(integral.amps() - first) < .00005f, "first PI sample sees the speed ramp rather than the step");
    for (unsigned i = 0; i < 3 * ActiveTiming::SPEED_HZ; ++i) serviceInterval(integral.drive);
    check(integral.amps() == 12, "stationary integral stops at the rolling 12 A ceiling");
}
#endif

static void testBrakeInterlocks() {
    auto params = makeParams();
    params.max_voltage = 24;
    for (bool thermal : {false, true}) {
        BrakeFixture rig(params);
        auto& drive = rig.drive;
        drive.setDriveMode(DriveMode::PARKING);
        rig.sample(120);
        check(rig.pwm.enabled && rig.amps() < 0, "parking operates before the fault");
        if (thermal) {
            rig.adc.temperature = 4000;
            drive.update();
            check(numberCast<float>(drive.io().in.temperature_c) > params.max_temperature_c,
                  "the test applied an overtemperature reading");
        } else {
            rig.adc.bus = 8190;
            drive.pwmInterruptHandler();
            check(numberCast<float>(drive.io().out.electrical.bus_voltage) > params.max_voltage,
                  "the test applied an overvoltage reading");
        }
        const unsigned enables = rig.pwm.enables;
        drive.setDriveMode(DriveMode::FORWARD);
        drive.setDriveProtection(false, true, true);
        rig.sample(120);
        drive.setDriveMode(DriveMode::PARKING);
        rig.sample(120);
        check(!rig.pwm.enabled && !rig.amps() && rig.pwm.enables == enables,
              "an unsafe temperature or bus voltage blocks parking, handle and traction without a gate pulse");
    }
    BrakeFixture rig(params);
    auto& drive = rig.drive;
    drive.setDriveProtection(false, true, true);
    rig.sample(120, 2);
    check(rig.pwm.enabled && rig.amps() < 0, "handle brake operates on a healthy Hall");
    rig.hall.position = HALL_POSITION_INVALID;
    drive.hallSensorInterruptHandler();
    drive.pwmInterruptHandler();
    check(!rig.pwm.enabled && !rig.amps() && drive.getHallFault() == HallFault::NONE,
          "raw invalid Hall drops the protective brake even before the normal traction fault latches");
    const auto enables = rig.pwm.enables;
    drive.setDriveMode(DriveMode::PARKING);
    rig.sample(120);
    check(rig.pwm.enables == enables && !rig.amps(), "parking also needs a valid physical Hall");
}

static void testVelocityDirectionRearm() {
    Pwm pwm;
    Hall hall;
    Adc adc;
    auto params = makeParams();
    params.acceleration_rate = 4;
    params.measured_speed_lpf_alpha = .5f;
    params.speed_pi.kp = 11;
    params.speed_pi.ki = 3;
    params.shape_velocity_error = true;
    BldcController motor(pwm, hall, params, &adc);
    check(motor.initialize(), "moving rearm fixture initializes");
    motor.start();
    motor.setDriveMode(DriveMode::FORWARD);
    motor.setTargetSpeed(12);
    RotorTrace rotor(motor, hall);
    rotor.advance(2.f, 2.f, 3*ActiveTiming::CURRENT_HZ);
    check(numberCast<float>(motor.io().in.target_current) > 5.f, "loaded wheel has pending forward torque");
    motor.brakeToZeroSpeed();
    check(motor.io().in.target_current == BldcController::Current{}, "brake wins before next speed sample");
    for (unsigned i=0; i<10; ++i) {
        rotor.advance(2.f, 2.f, ActiveTiming::CURRENT_HZ/100);
        motor.brakeToZeroSpeed();
        check(numberCast<float>(motor.io().in.target_current) < 0, "held brake retains retarding torque on a moving wheel");
    }
    motor.setTargetSpeed(12);
    rotor.advance(2.f, 2.f, 3*ActiveTiming::CURRENT_HZ);
    check(numberCast<float>(motor.io().in.target_current) > 5.f, "fixture reloads before rapid rearm");
    motor.parkFromCarrier();
    motor.setDriveMode(DriveMode::FORWARD); // No intervening slow sample and no new SPD.
    motor.updateSpeedPi();
    check(motor.io().in.target_current == BldcController::Current{}, "empty rearm cannot replay fast PI output");
    for (unsigned i=0; i<15; ++i) {
        rotor.advance(2.f, 2.f, ActiveTiming::CURRENT_HZ/100);
        check(numberCast<float>(motor.io().in.target_current) <= .1f, "old ramp cannot pull a rearmed wheel");
    }
    motor.setDriveMode(DriveMode::NEUTRAL);
    rotor.advance(2.f, -4.f, ActiveTiming::CURRENT_HZ);
    rotor.advance(-4.f, -4.f, ActiveTiming::CURRENT_HZ);
    motor.setDriveMode(DriveMode::REVERSE);
    motor.setTargetSpeed(5);
    motor.update();
    check(numberCast<float>(motor.io().in.velocity_feedback_rps) > 3.8f &&
          numberCast<float>(motor.io().in.current_speed_rps) > 3.8f &&
          numberCast<float>(motor.io().in.target_current) >= 0,
          "engaging reverse on a backward coast uses the proper sign for both filters and command ramp");
}

static void checkCoastTelemetry(Console& console, BldcController& controller, float physical_rps) {
    const float tolerance = physical_rps == 0.0f ? 0.005f : 0.15f;
    float speed = 1000.0f;
    check(std::sscanf(console.command("AT+SPD?").c_str(), "+SPD:%f", &speed) == 1 &&
          std::abs(speed - physical_rps) < tolerance,
          "UART SPD? follows the signed physical coast while PWM continues");
    console.clearOutput();
    console.onControlTick();
    float instantaneous = 1000.0f, integral = 1000.0f, angle = -1.0f;
    unsigned hall = 255;
    int sync = -1;
    check(std::sscanf(console.output().c_str(), "+PLL:%f;%f;%f;%u;%d",
                      &instantaneous, &integral, &angle, &hall, &sync) == 5,
          "UART PLL telemetry remains available with the bridge disabled");
    const auto& out = controller.io().out;
    check(std::abs(integral / (controller.getParams().num_poles * 3) - physical_rps) < tolerance,
           "UART PLL integrator follows the changing physical coast speed");
    check(hall == out.measured_position && std::abs(angle - numberCast<float>(out.pll.angle_steps)) < 0.001f,
          "observer publishes native angle and Hall position used by UART telemetry");
    if (physical_rps == 0.0f)
        check(std::abs(instantaneous) < 0.1f, "PLL angle advance also settles at standstill");
}

static void testParkedPwmTracking(int direction, DriveAlgorithm algorithm) {
    Pwm pwm;
    Hall hall;
    Adc adc;
    auto params = makeParams();
    params.algorithm = algorithm;
    BldcController controller(pwm, hall, params, &adc);
    check(controller.initialize(), "coast controller initializes");
    controller.start();
    controller.setControlMode(ControlMode::CLOSED_LOOP_TORQUE);
    controller.setDriveMode(direction > 0 ? DriveMode::FORWARD : DriveMode::REVERSE);
    controller.setCurrent(4);
    RotorTrace trace(controller, hall);
    trace.advance(direction * 8.08f, direction * 8.08f, 2 * ActiveTiming::CURRENT_HZ);
    const float running_speed = numberCast<float>(controller.io().in.current_speed_rps);
    check(pwm.enabled && std::abs(running_speed - 8.08f) < 0.15f && controller.getPllInfo().is_sync,
           "PWM tracks a real Hall sequence in either drive direction");

    // Disable torque, but keep the physical PWM time base and acquisition running.
    controller.setDriveMode(DriveMode::NEUTRAL);
    controller.update();
    check(!pwm.enabled && std::abs(numberCast<float>(controller.io().in.current_speed_rps) - direction * running_speed) < 0.0001f,
          "entering NEUTRAL retains physical signed rotor speed instead of faking zero");
    const unsigned enables = pwm.enables;
    const auto hall_before = controller.getHallInfo();
    trace.advance(direction * 8.08f, direction * 8.08f, 1);
    controller.update();
    check(std::abs(numberCast<float>(controller.io().in.current_speed_rps)) > 7.5f,
          "first parked PWM tick preserves the already-moving rotor estimate");

    Console console(controller);
    console.setTelemetryEnabled(false);
    check(console.command("AT+PLL=1") == "OK\r\n", "PLL telemetry enables in NEUTRAL");
    trace.advance(direction * 8.08f, direction * 6.0f, 3 * ActiveTiming::CURRENT_HZ / 5);
    checkCoastTelemetry(console, controller, direction * 6.0f);
    const float coast_fast = numberCast<float>(controller.io().in.current_speed_rps);
    check(controller.getHallInfo().edges > hall_before.edges &&
          controller.getHallInfo().edge_accum < hall_before.edge_accum &&
          controller.io().out.measured_position == hall.position,
          "parked PWM ticks consume real Hall edges and age Hall health");

    for (int repeat = 0; repeat < 3; ++repeat) {
        const auto before = controller.getPllInfo();
        for (const char* command : {"AT+DMODE=2", "AT+SPD=12", "AT+CUR=6", "AT+MODE=1"})
            check(console.command(command) == "OK\r\n", "parked demand command remains protocol-compatible");
        controller.update();
        const auto& parked = controller.io();
        check(!pwm.enabled && pwm.enables == enables && parked.in.target_current == BldcController::Current{} &&
              parked.in.target_speed_rps == BldcController::Speed{} && parked.reportedDuty() == BldcController::Duty{},
              "repeated neutral and AT demands cannot energize the parked bridge or wind up its speed loop");
        check(controller.getPllInfo().pll_integral == before.pll_integral &&
              controller.getPllInfo().angle == before.angle,
              "repeated neutral and AT demands cannot reset an actual coast estimate");
    }

    const unsigned duty_writes = pwm.native_writes;
    trace.advance(direction * 6.0f, direction * 2.0f, ActiveTiming::CURRENT_HZ);
    checkCoastTelemetry(console, controller, direction * 2.0f);
    const float coast_slow = numberCast<float>(controller.io().in.current_speed_rps);
    trace.advance(direction * 2.0f, 0.0f, ActiveTiming::CURRENT_HZ);
    trace.advance(0.0f, 0.0f, 2 * ActiveTiming::CURRENT_HZ);
    checkCoastTelemetry(console, controller, 0.0f);
    check(std::abs(numberCast<float>(controller.io().in.current_speed_rps)) < 0.005f,
          "speed reaches telemetry zero from stationary Hall feedback on PWM ticks");
    check(pwm.native_writes == duty_writes, "parked PWM frames do not apply new electrical outputs");
    check(!pwm.enabled && pwm.enables == enables && controller.getHallFault() == HallFault::NONE,
          "coast observation leaves the bridge disabled and preserves healthy Hall diagnostics");
    std::printf("Parked PWM %s %s: drive %.3f, coast %.3f -> %.3f -> %.6f RPS\n",
                algorithm == DriveAlgorithm::FOC ? "FOC" : "six-step", direction > 0 ? "forward" : "reverse",
                running_speed, coast_fast, coast_slow, numberCast<float>(controller.io().in.current_speed_rps));
}

static void testVelocityStandstillRelease(bool filtered) {
    Pwm pwm, fresh_pwm;
    Hall hall, fresh_hall;
    Adc adc, fresh_adc;
    auto params = makeParams();
    params.speed_pi.kp = 0.25f;
    params.speed_pi.ki = 0.5f;
    params.target_speed_lpf_alpha = params.measured_speed_lpf_alpha = filtered ? 0.2f : 0.0f;
    params.acceleration_rate = filtered ? 2.0f : 0.0f;
    const auto direction = filtered ? DriveMode::REVERSE : DriveMode::FORWARD;
    BldcController controller(pwm, hall, params, &adc);
    BldcController fresh(fresh_pwm, fresh_hall, params, &fresh_adc);
    for (auto* drive : {&controller, &fresh}) {
        check(drive->initialize(), "standstill release controller initializes");
        drive->start();
        drive->setDriveMode(direction);
    }
    controller.setTargetSpeed(1.0f);
    for (unsigned i = 0; i < ActiveTiming::SPEED_HZ; ++i) controller.update();
    check(numberCast<float>(controller.io().in.target_current) > 0.1f,
          "nonzero stationary speed demand builds real PI output before release");
    controller.setTargetSpeed(0.0f);
    controller.update();
    check(numberCast<float>(controller.io().in.target_current) == 0.0f,
          "zero command at standstill releases PI immediately, including an unfinished filtered ramp");
    bool stays_zero = true;
    for (unsigned i = 0; i < ActiveTiming::SPEED_HZ; ++i) {
        controller.update();
        stays_zero &= numberCast<float>(controller.io().in.target_current) == 0.0f;
    }
    check(stays_zero, "active velocity idle remains exactly zero rather than retaining PI history");

    // Below the standstill speed tolerance, but still a genuine user command.
    controller.setTargetSpeed(0.0005f);
    fresh.setTargetSpeed(0.0005f);
    bool same_restart = true;
    for (unsigned i = 0; i < 20; ++i) {
        controller.update();
        fresh.update();
        same_restart &= std::abs(numberCast<float>(controller.io().in.target_current) - numberCast<float>(fresh.io().in.target_current)) < 2e-6f;
    }
    check(numberCast<float>(controller.io().in.target_current) > 0.0f,
          "tiny nonzero stationary command is not swallowed by idle release");
    check(same_restart, "restart after release matches a fresh controller without stale integral or ramp");

    controller.setTargetSpeed(0.0f);
    controller.setControlMode(ControlMode::CLOSED_LOOP_TORQUE);
    controller.setCurrent(0.125f);
    controller.update();
    check(std::abs(numberCast<float>(controller.io().in.target_current) - 0.125f) < 2e-6f,
          "zero speed command does not cancel an explicit standstill torque demand");
}

static void testVelocityBrakingRelease(int direction) {
    Pwm pwm;
    Hall hall;
    Adc adc;
    auto params = makeParams();
    params.speed_pi.kp = 0.25f;
    params.speed_pi.ki = 0.5f;
    params.measured_speed_lpf_alpha = 0.2f;
    BldcController controller(pwm, hall, params, &adc);
    check(controller.initialize(), "braking release controller initializes");
    controller.start();
    controller.setDriveMode(direction > 0 ? DriveMode::FORWARD : DriveMode::REVERSE);
    RotorTrace trace(controller, hall);
    trace.advance(direction * 2.0f, direction * 2.0f, ActiveTiming::CURRENT_HZ);
    check(numberCast<float>(controller.io().in.current_speed_rps) > 1.8f && numberCast<float>(controller.io().in.target_current) < -0.1f,
          "zero speed command retains braking current while the rotor moves in the selected direction");
    trace.advance(direction * 2.0f, 0.0f, ActiveTiming::CURRENT_HZ);
    trace.advance(0.0f, 0.0f, 3 * ActiveTiming::CURRENT_HZ);
    check(std::abs(controller.getPllInfo().pll_integral) < 0.1f,
          "decelerated Hall trace settles the real PLL into standstill");
    check(numberCast<float>(controller.io().in.target_current) == 0.0f,
          "braking integral releases to exact zero after real Hall deceleration");
    trace.advance(-direction * 2.0f, -direction * 2.0f, ActiveTiming::CURRENT_HZ);
    check(numberCast<float>(controller.io().in.current_speed_rps) < -1.8f && numberCast<float>(controller.io().in.target_current) > 0.1f,
          "zero command still applies opposite corrective current when the rotor moves against drive direction");
}

static void testOneFrameReconstruction() {
    using Core = FocAlgorithm::Core;
    using Current = Core::Current;
    for (bool clamped : {false, true}) {
        for (unsigned discarded = 0; discarded < 3; ++discarded) {
            Core core;
            Core::Params params{};
            params.angle_offset_rad = Core::Angle{};
            params.low_side_clamped_pwm = clamped;
            core.setParams(params);
            core.reset();
            Core::Input in{};
            in.bus_voltage = number_v<Core::Voltage, 24>;
            core.setCurrentPiGains(number_v<Core::Gain, 1>, Core::Gain{});
            in.target_current = number_v<Current, 16>;
            in.drive_mode = DriveMode::FORWARD;
            // A positive q voltage at 0 degrees gives V the highest duty;
            // rotating it by 120 degrees gives W the highest. Force a DIFFERENT
            // phase, reproducing the sampled-window vs latest-duty mismatch.
            in.angle_steps = discarded == 1 ? number_v<Core::Angle, 2> : Core::Angle{};
            const unsigned automatic = discarded == 1 ? 2u : 1u;
            const auto seeded = core.update(in);
            const Core::Duty duties[] = {seeded.duty_u, seeded.duty_v, seeded.duty_w};
            check(core.reconstructedPhase() == automatic && automatic != discarded &&
                  duties[automatic] > duties[(automatic + 1) % 3] &&
                  duties[automatic] > duties[(automatic + 2) % 3],
                  "physical voltage vector seeds an automatic reconstruction different from the invalid shunt");

            // Balanced physical motor currents: U=2 A, V=-0.5 A, W=-1.5 A.
            // ADC-facing signs are opposite. Expected dq is calculated from
            // that physical vector, independently of the reconstruction code.
            in.i_u = number_v<Current, -2>;
            in.i_v = number_v<Current, 1, 2>;
            in.i_w = number_v<Current, 3, 2>;
            const float angle = numberCast<float>(in.angle_steps) * FOC_RAD_PER_STEP;
            const float expected_d = 2.0f * std::cos(angle) + std::sin(angle) / std::sqrt(3.0f);
            const float expected_q = -2.0f * std::sin(angle) + std::cos(angle) / std::sqrt(3.0f);
            const auto accurate = [&](const Core::Output& out) {
                return std::abs(numberCast<float>(out.i_d) - expected_d) < 0.002f &&
                       std::abs(numberCast<float>(out.i_q) - expected_q) < 0.002f;
            };
            for (int poison : {15, -19}) {
                auto sampled = in;
                Current* phases[] = {&sampled.i_u, &sampled.i_v, &sampled.i_w};
                *phases[discarded] = numberCast<Current>(float(poison));
                Core default_only = core;
                check(!accurate(default_only.update(sampled)),
                      "negative control: highest-duty reconstruction consumes the poisoned invalid shunt");
                check(core.setNextReconstructedPhase(discarded) &&
                      core.reconstructedPhase() == discarded && core.reconstructedPhase() == discarded,
                      "explicit U/V/W choice is visible without consuming the one-frame override");
                check(!core.setNextReconstructedPhase(3) &&
                      !core.setNextReconstructedPhase(static_cast<unsigned>(-1)) &&
                      core.reconstructedPhase() == discarded,
                      "invalid reconstruction requests cannot corrupt a pending qualified choice");
                const auto out = core.update(sampled);
                check(accurate(out), "poisoning the discarded physical shunt cannot influence measured Id/Iq");
                check(sampled.i_u == (discarded == 0 ? numberCast<Current>(float(poison)) : in.i_u) &&
                      sampled.i_v == (discarded == 1 ? numberCast<Current>(float(poison)) : in.i_v) &&
                      sampled.i_w == (discarded == 2 ? numberCast<Current>(float(poison)) : in.i_w),
                      "reconstruction leaves all original raw phase inputs intact");
                check(core.reconstructedPhase() == automatic,
                      "one-frame override expires back to the next actual highest duty");
                sampled = in;
                *phases[automatic] = number_v<Current, 15>;
                check(accurate(core.update(sampled)),
                      "following frame really reconstructs the automatic phase rather than retaining the override");
            }
            check(core.setNextReconstructedPhase(discarded), "queue reconstruction before parameter replacement");
            core.setParams(params);
            check(core.reconstructedPhase() == automatic,
                  "parameter replacement clears the pending override while preserving automatic duty history");
            check(core.setNextReconstructedPhase(2), "queue reconstruction before reset");
            core.reset();
            check(core.reconstructedPhase() == 0, "reset clears the pending choice and restores the U tie rule");
            check(!core.setNextReconstructedPhase(256) && core.reconstructedPhase() == 0,
                  "large invalid phase cannot truncate into a valid override");
        }
    }
}

static void testControllerReconstruction() {
    Pwm pwm;
    Hall hall;
    Adc adc;
    auto params = makeParams();
    params.foc_current_regulator = FocAlgorithm::sharedCurrentPiTuning(1, 0);
    BldcController controller(pwm, hall, params, &adc);
    check(controller.initialize(), "reconstruction controller initializes");
    controller.start();
    controller.setDriveMode(DriveMode::FORWARD);
    unsigned reads = adc.reads(), writes = pwm.calls;
    if (LIBECU_ENABLE_SIX_STEP) {
        check(!controller.setCurrentReconstructedPhase(0) && controller.currentReconstructedPhase() == -1,
              "board reconstruction setter rejects six-step");
        check(adc.reads() == reads && pwm.calls == writes, "rejected reconstruction makes no hardware calls");
    }
    controller.setAlgorithm(DriveAlgorithm::FOC);
    controller.setControlMode(ControlMode::CLOSED_LOOP_TORQUE);
    controller.setCurrent(4);
    adc.currents[0] = 3895; adc.currents[1] = 4145; adc.currents[2] = 4245;
    controller.pwmInterruptHandler();
    const auto& e = controller.io().out.electrical;
    const auto healthy_d = e.i_d, healthy_q = e.i_q;
    check(controller.currentReconstructedPhase() == 1, "controller's current frame requests highest-duty V");
    adc.currents[0] = 6000; // U aperture was invalid even though V is the latest duty maximum.
    reads = adc.reads(); writes = pwm.calls;
    check(controller.setCurrentReconstructedPhase(0) && controller.currentReconstructedPhase() == 0,
          "board can select sampled-invalid U instead of latest-highest V for active FOC");
    check(!controller.setCurrentReconstructedPhase(3) && controller.currentReconstructedPhase() == 0,
          "controller rejects invalid phase without replacing qualified U");
    check(adc.reads() == reads && pwm.calls == writes, "successful reconstruction setter is also hardware-free");
    const unsigned current_reads = adc.current_reads;
    controller.pwmInterruptHandler();
    check(std::abs(numberCast<float>(e.i_d - healthy_d)) < 0.002f && std::abs(numberCast<float>(e.i_q - healthy_q)) < 0.002f,
          "board-to-controller-to-FOC path rejects poisoned U using qualified V/W");
    check(adc.currents[0] == 6000 && adc.currents[1] == 4145 && adc.currents[2] == 4245 &&
          adc.current_reads == current_reads + 3,
          "normal current handler still acquires all three original phase samples");
    check(controller.currentReconstructedPhase() == 1, "controller getter returns to automatic selection next frame");

    check(controller.setCurrentReconstructedPhase(2), "queue choice before an aborted frame parks the bridge");
    controller.setDriveMode(DriveMode::NEUTRAL);
    reads = adc.reads(); writes = pwm.calls;
    check(!controller.setCurrentReconstructedPhase(1) && controller.currentReconstructedPhase() == -1,
          "board reconstruction setter rejects NEUTRAL FOC");
    check(adc.reads() == reads && pwm.calls == writes, "neutral rejection has no ADC/PWM side effects");
    controller.setDriveMode(DriveMode::FORWARD);
    check(controller.currentReconstructedPhase() == 0, "re-entry cannot leak an aborted frame's reconstruction");
    check(controller.setCurrentReconstructedPhase(2) && controller.initialize(),
          "controller reinitialization accepts valid configuration");
    check(!pwm.enabled && controller.currentReconstructedPhase() == -1, "reinitialization suspends the bridge");
    controller.setDriveMode(DriveMode::FORWARD);
    check(controller.currentReconstructedPhase() == 0, "reinitialization clears queued reconstruction");
    check(controller.setCurrentReconstructedPhase(2), "queue choice before algorithm handover");
    if (LIBECU_ENABLE_SIX_STEP) {
        controller.setAlgorithm(DriveAlgorithm::SIX_STEP);
        check(!controller.setCurrentReconstructedPhase(1), "inactive FOC cannot accept a board reconstruction choice");
        controller.setAlgorithm(DriveAlgorithm::FOC);
        check(controller.currentReconstructedPhase() == 0, "algorithm handover cannot restore a stale FOC choice");
    } else {
        check(!controller.setAlgorithm(DriveAlgorithm::SIX_STEP) && controller.currentReconstructedPhase() == 2,
              "rejected algorithm handover leaves the qualified ADC pair intact");
    }

    FocAlgorithm standalone(pwm);
    check(standalone.setNextReconstructedPhase(2) && standalone.setParams(standalone.getParams()),
          "FOC wrapper forwards reconstruction and valid parameter replacement");
    check(standalone.reconstructedPhase() == 0, "FOC parameter replacement cancels the pending choice");
}

static void testFrozenRotorClock() {
    Pwm pwm;
    Hall hall;
    Adc adc;
    BldcController controller(pwm, hall, makeParams(), &adc);
    check(controller.initialize(), "frozen-clock regression setup initializes");
    controller.start();
    controller.setDriveMode(DriveMode::FORWARD);
    RotorTrace trace(controller, hall);
    trace.advance(8.08f, 8.08f, 2 * ActiveTiming::CURRENT_HZ);
    const float before = numberCast<float>(controller.io().in.current_speed_rps);
    controller.setDriveMode(DriveMode::NEUTRAL);
    const auto pll = controller.getPllInfo();
    const auto health = controller.getHallInfo();
    const unsigned reads = hall.reads;
    trace.advance(8.08f, 0.0f, 2 * ActiveTiming::CURRENT_HZ, RotorClock::STOPPED);
    trace.advance(0.0f, 0.0f, ActiveTiming::CURRENT_HZ, RotorClock::STOPPED);
    const auto after = controller.getPllInfo();
    check(before > 7.5f && numberCast<float>(controller.io().in.current_speed_rps) == before &&
          after.angle == pll.angle && after.pll_integral == pll.pll_integral &&
          after.hall_state_raw == pll.hall_state_raw &&
          hall.reads == reads && controller.getHallInfo().edges == health.edges,
          "Hall edges, speed PI, slow service and telemetry never advance tracking without PWM");
    controller.pwmInterruptHandler();
    check(hall.reads == reads + 1 && controller.getPllInfo().hall_state_raw == hall.position,
          "first real PWM frame consumes the pending Hall sector once");
}

int main() {
    testBrakeEnvelope();
    testMovingThrottleRelease();
    for (int direction : {-1, 1}) {
        testUndervoltageAndRecovery(direction);
        testNoRegeneration(direction);
    }
    testParking();
    testBrakingPublication();
    testBrakeInterlocks();
#if LIBECU_SPEED_PI_CURRENT_CAP && defined(MOTOR_1)
    testProtectionCap();
#endif
    testCalibratedSpeedPi();
    testSpeedClock();
    testIntermediatePi();
    testLiveSpeedPiGains();
    testSlewClock(0.f);
    testSlewClock(1.f);
    testSpeedPiOutputRails();
    testVelocityDirectionRearm();
    for (bool filtered : {false, true}) testVelocityStandstillRelease(filtered);
    for (int direction : {1, -1}) testVelocityBrakingRelease(direction);
    testCommands();
    testDriveProfile();
    testFragmentedCommands();
    testAtLifecycle();
    testHallDuration();
    for (bool immediate : {false, true}) testInvalidHallRetry(immediate);
    testNativePath();
    testBorrowedTargetGuard();
    testCapturedCurrentFrames();
    testCurrentTick();
    testBreakCancellation();
    testFrozenRotorClock();
    testParkedPwmTracking(1, DriveAlgorithm::FOC);
    testParkedPwmTracking(-1, DriveAlgorithm::FOC);
    if (LIBECU_ENABLE_SIX_STEP) testParkedPwmTracking(1, DriveAlgorithm::SIX_STEP);
    testOneFrameReconstruction();
    testControllerReconstruction();
    std::printf("Control integration: %d checks, %d failures\n", checks, failures);
    return failures != 0;
}
