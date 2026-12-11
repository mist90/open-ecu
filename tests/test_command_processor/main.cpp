/**
 * @file main.cpp
 * @brief Execute the shared firmware main with a protocol that does not link AT
 */
#include "board.hpp"
#include "bldc_controller.hpp"
#include "command_processor.hpp"
#include "motor_config.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

uint32_t time_us() { return 0; }
extern "C" void disable_interrupts() {}
extern "C" void enable_interrupts() {}

namespace {
using namespace libecu;
unsigned checks = 0;
unsigned failures = 0;
void check(bool condition, const char* message) {
    ++checks;
    if (!condition) {
        ++failures;
        std::printf("FAIL: %s\n", message);
    }
}

class SilentProcessor final : public CommandProcessor {
public:
    using CommandProcessor::CommandProcessor;
    int32_t read() override { return -1; }
    void write(const char*, std::size_t) override { ++writes; }
    void process() noexcept override { ++process_calls; }
    unsigned writes = 0;
    unsigned process_calls = 0;
};
static_assert(sizeof(SilentProcessor) < 128, "non-AT processors must not inherit capture storage");

void testDefaults(BldcController& controller) {
    SilentProcessor silent(&controller);
    CommandProcessor& processor = silent;
    const auto before = controller.getDriveMode();
    processor.onStarted();
    processor.onControlTick();
    processor.process();
    processor.processOutput();
    processor.captureCurrentSample(controller.io());
    check(!processor.wantsCurrentSample(), "capture is disabled by default");
    check(silent.writes == 0, "default lifecycle hooks emit no bytes");
    check(silent.process_calls == 1, "process dispatches through the protocol-neutral base");
    check(controller.getDriveMode() == before, "default hooks preserve drive state");
}

void testMotorDefaults(BldcController& controller, const BoardInfo& board) {
    // Exercise the real shared main's configuration assembly, before any
    // protocol can hide an incorrect boot default with runtime setters.
    const auto& params = controller.getParams();
    check(controller.getDriveMode() == DriveMode::NEUTRAL, "motor boots in neutral");
    check(controller.getAlgorithm() == DriveAlgorithm::FOC, "qualified motor boots with FOC selected");
    check(!params.foc.use_decoupling, "unqualified feed-forward stays disabled");
    float speed_kp{}, speed_ki{}, current_kp{}, current_ki{}, foc_kp{}, foc_ki{};
    controller.getSpeedPiGains(speed_kp, speed_ki);
    controller.getCurrentPiGains(current_kp, current_ki);
    controller.getFocCurrentPi(foc_kp, foc_ki);
    float pll_kp{}, pll_ki{};
    controller.getPllBaseGains(pll_kp, pll_ki);
    check(pll_kp == 100.f && pll_ki == 5000.f,
          "shared main installs the physical Hall PLL gains at the selected current-loop frequency");
#ifdef MOTOR_1
    check(params.num_poles == 40 && !params.useInverseCommTable, "scooter Hall configuration survives");
    check(std::fabs(controller.getFocAngleOffsetDeg() + 60.0f) < 0.001f,
          "scooter FOC alignment remains -60 degrees");
    check(speed_kp == 46.f && speed_ki == 20.f, "MOTOR_1 boots with the calibrated speed PI on every port");
    check(params.acceleration_rate == 2.f && params.deceleration_rate == 1.f && params.shape_velocity_error,
          "MOTOR_1 boots with 2 RPS/s up, 1 RPS/s down and shaped speed error");
    const float positive_limit = std::min(60.f, board.max_drive_current_a);
    check(params.speed_pi.integral_max == positive_limit, "rolling I headroom cannot exceed the drive rail");
    using FocGain = ActiveNumericProfile::Gain;
    check(foc_kp == numberCast<float>(constant<FocGain>(0.549775f)) &&
          foc_ki == numberCast<float>(constant<FocGain>(516.792f)) &&
          params.foc_current_regulator.q.kp == 0.549775f / TEST_MOTOR1_Q_KP_DIVISOR &&
          params.foc_current_regulator.q.ki == 8.074875f,
          "scooter boots with the port's d/q PI gains");
    check(std::fabs(current_kp - 0.183260f) < 0.0001f && std::fabs(current_ki - 172.264f) < 0.002f,
          "scooter six-step PI still follows the model and the test board's 24 V bus");
#else
    check(params.num_poles == 8 && params.useInverseCommTable, "JK42 inverse Hall configuration loads");
    check(std::fabs(controller.getFocAngleOffsetDeg() - 120.0f) < 0.001f,
          "JK42 boots with the hardware-qualified inverse FOC alignment");
    check(std::fabs(speed_kp - 0.025f) < 0.00001f && std::fabs(speed_ki - 0.025f) < 0.00001f,
          "JK42 boots with the damped speed PI");
    check(std::fabs(foc_kp - 5.340708f) < 0.0001f && std::fabs(foc_ki - 5026.548f) < 0.002f &&
          params.foc_current_regulator.q.kp == params.foc_current_regulator.d.kp &&
          params.foc_current_regulator.q.ki == params.foc_current_regulator.d.ki,
          "JK42 model produces the hardware-qualified FOC gains without AT commands");
    check(std::fabs(current_kp - 0.15f) < 0.0001f && std::fabs(current_ki - 200.0f) < 0.002f,
          "JK42 FOC model does not replace the independently tuned six-step PI");
    check(params.acceleration_rate == 20.f && params.deceleration_rate == 20.f && !params.shape_velocity_error,
          "JK42 boots with symmetric 20 RPS/s ramps and unshaped speed error");
    const float positive_limit = std::min(6.f, board.max_drive_current_a);
#endif
    check(params.max_current == positive_limit && params.speed_pi.max_output == positive_limit &&
          params.min_current == -6.f && params.speed_pi.min_output == -6.f,
          "positive PI rail respects both board and motor; the braking rail is independent");
}

char events[96]{};
std::size_t event_count = 0;
void record(char event) {
    if (event_count + 1 < sizeof(events)) events[event_count++] = event;
    else check(false, "lifecycle event buffer did not overflow");
}

class Protocol final : public CommandProcessor {
public:
    using CommandProcessor::CommandProcessor;
    int32_t read() override { return -1; }
    void write(const char*, std::size_t) override { check(false, "main never writes protocol bytes directly"); }
    void onStarted() noexcept override { record('S'); }
    void onControlTick() noexcept override { record('T'); }
    void process() noexcept override { record('P'); }
    void processOutput() noexcept override { record('O'); }
};

class Pwm final : public PwmInterface {
public:
    bool initialize(uint32_t frequency, uint16_t) override { frequency_ = frequency; return true; }
    void setChannelState(PwmChannel, PwmState) override {}
    void updateDutyCycle(float, float, float) override {}
    void enable(bool value) override {
#if defined(LIBECU_BRAKE_PROFILE) && defined(THROTTLE_BRAKE_CONTROL)
        if (value) check(allow_enable, "manual input must not pulse the bridge on a blocked tick");
#endif
        enabled = value;
    }
    bool enabled = false;
#if defined(LIBECU_BRAKE_PROFILE) && defined(THROTTLE_BRAKE_CONTROL)
    bool allow_enable = false;
#endif
};

class Hall final : public HallInterface {
public:
    bool initialize() override { return true; }
    uint8_t getPosition() override { return position; }
    uint8_t position = 0;
};

class TestBoard final : public Board {
#if defined(LIBECU_BRAKE_PROFILE) && defined(THROTTLE_BRAKE_CONTROL)
    enum class Input { Held, Idle, InvalidZero };
    enum class Event { None, Brake, HardStop, Release, Pulse, PulseDuringRead, BadHall, GoodHall, Park };
    struct Tick { Event event; Input input; DriveMode requested; bool drive; };
    static constexpr Tick trace[] = {
        {Event::None, Input::Held, DriveMode::FORWARD, true},
        {Event::Brake, Input::Held, DriveMode::FORWARD, false},
        {Event::HardStop, Input::Idle, DriveMode::FORWARD, false},
        {Event::Release, Input::Held, DriveMode::FORWARD, false},
        {Event::None, Input::InvalidZero, DriveMode::FORWARD, false},
        {Event::None, Input::Held, DriveMode::FORWARD, false},
        {Event::None, Input::Idle, DriveMode::NEUTRAL, false},
        {Event::None, Input::Held, DriveMode::FORWARD, true},
        {Event::Pulse, Input::Held, DriveMode::FORWARD, false},
        {Event::None, Input::Held, DriveMode::FORWARD, false},
        {Event::None, Input::Idle, DriveMode::NEUTRAL, false},
        {Event::PulseDuringRead, Input::Held, DriveMode::NEUTRAL, false},
        {Event::None, Input::Held, DriveMode::NEUTRAL, false},
        {Event::None, Input::Idle, DriveMode::NEUTRAL, false},
        {Event::None, Input::Held, DriveMode::FORWARD, true},
        {Event::None, Input::InvalidZero, DriveMode::FORWARD, false},
        {Event::None, Input::Held, DriveMode::FORWARD, false},
        {Event::None, Input::Idle, DriveMode::NEUTRAL, false},
        {Event::None, Input::Held, DriveMode::FORWARD, true},
        {Event::None, Input::Idle, DriveMode::NEUTRAL, false},
        {Event::BadHall, Input::Held, DriveMode::FORWARD, false},
        {Event::GoodHall, Input::Held, DriveMode::FORWARD, false},
        {Event::None, Input::Idle, DriveMode::NEUTRAL, false},
        {Event::None, Input::Held, DriveMode::FORWARD, true},
        {Event::Park, Input::Held, DriveMode::PARKING, false},
        {Event::None, Input::Idle, DriveMode::PARKING, false},
    };

    void pulse() {
        controller_->setDriveProtection(true, false, false);
        controller_->setDriveProtection(false, false, true);
    }

    bool manualTick(unsigned iteration) {
        if (iteration) {
            const auto& expected = trace[iteration - 1];
            controller_->update();
            const auto& in = controller_->io().in;
            const bool output = expected.drive ? in.target_speed_rps > BldcController::Speed{} &&
                                                 in.target_current > BldcController::Current{}
                                               : in.target_speed_rps == BldcController::Speed{} &&
                                                 in.target_current == BldcController::Current{};
            const bool matches = pwm_.enabled == expected.drive && output &&
                controller_->getDriveMode() == expected.requested &&
                controller_->getEffectiveDriveMode() == (expected.drive ? DriveMode::FORWARD : DriveMode::NEUTRAL);
            if (!matches) std::printf("HW051 manual trace: tick %u\n", iteration - 1);
            check(matches, "only a valid release followed by a new opening can resume manual traction");
        }
        if (iteration == std::size(trace)) {
            pwm_.allow_enable = true; // Remaining controller API checks explicitly drive the bridge.
            return false;
        }
        pwm_.allow_enable = trace[iteration].drive;
        switch (trace[iteration].event) {
        case Event::Brake:    controller_->setDriveProtection(false, true, true); break;
        case Event::HardStop: controller_->setDriveProtection(true, false, true); break;
        case Event::Release:  controller_->setDriveProtection(false, false, true); break;
        case Event::Pulse:    pulse(); break;
        case Event::BadHall:  hall_.position = HALL_POSITION_INVALID; break;
        case Event::GoodHall: hall_.position = 0; break;
        case Event::Park:     controller_->setDriveMode(DriveMode::PARKING); break;
        default: break;
        }
        return true;
    }
#endif
public:
    bool initialize() noexcept override {
        record('I');
        if (const char* limit = std::getenv("TEST_BOARD_DRIVE_LIMIT_A"))
            info_.max_drive_current_a = std::strtof(limit, nullptr);
        if (const char* cutoff = std::getenv("TEST_BOARD_CURRENT_FILTER_HZ"))
            info_.current_feedback_filter_hz = std::strtof(cutoff, nullptr);
        return pwm_.initialize(info_.pwm_frequency_hz, info_.requested_dead_time_ns) && hall_.initialize();
    }
    const BoardInfo& info() const noexcept override { return info_; }
    PwmInterface& pwm() noexcept override { return pwm_; }
    HallInterface& hall() noexcept override { return hall_; }
    AdcInterface* adc() noexcept override { return nullptr; }
    CommandProcessor& createConsole(BldcController& controller) noexcept override {
        record('C');
        testDefaults(controller);
        testMotorDefaults(controller, info_);
        const auto& foc = controller.getParams().foc;
        const auto expected_order = info_.current_feedback_filter_hz > 0.0f
            ? CurrentFilterOrder::FIRST_ORDER : CurrentFilterOrder::OFF;
        check(foc.current_filter_order == expected_order,
              "board enables dq filtering independently of the selected motor");
        check(foc.current_filter_cutoff_hz == info_.current_feedback_filter_hz,
              "shared main loads the board's actual dq cutoff without a motor override");
        static Protocol protocol(&controller);
        return protocol;
    }
    bool startCurrentLoop(BldcController& controller, CommandProcessor& protocol) noexcept override {
        controller_ = &controller;
        record('F');
        check(!protocol.wantsCurrentSample(), "board can omit snapshots for a non-capturing protocol");
        return true;
    }
    bool startControlLoop() noexcept override { record('L'); return true; }
#ifdef THROTTLE_BRAKE_CONTROL
#ifdef LIBECU_BRAKE_PROFILE
    bool readManualThrottle(ActiveNumericProfile::Duty& value) noexcept override {
        const auto& tick = trace[iterations_ - 1];
        value = tick.input == Input::Held ? number_v<ActiveNumericProfile::Duty, 1, 2> : ActiveNumericProfile::Duty{};
        if (tick.event == Event::PulseDuringRead) pulse();
        return tick.input != Input::InvalidZero;
    }
#else
    ActiveNumericProfile::Duty readNativeThrottle() noexcept override { return number_v<ActiveNumericProfile::Duty,1,2>; }
    bool brakeEngaged() noexcept override { return iterations_ >= 2; }
#endif
#endif
    bool takeControlTick() noexcept override {
        const auto iteration = iterations_++;
#if defined(LIBECU_BRAKE_PROFILE) && defined(THROTTLE_BRAKE_CONTROL)
        if (manualTick(iteration)) return true;
#else
#ifdef THROTTLE_BRAKE_CONTROL
        if (iteration == 1) {
            check(controller_->getDriveMode() == DriveMode::FORWARD, "released brake permits throttle input");
            controller_->update();
        }
        if (iteration == 2) {
            check(controller_->getDriveMode() == DriveMode::FORWARD &&
                  controller_->io().in.target_current == ActiveNumericProfile::Current{} &&
                  controller_->io().in.target_speed_rps == ActiveNumericProfile::Speed{},
                  "physical brake immediately removes positive torque despite a held throttle");
        }
#endif
        if (iteration < 2) return true;
#endif
        check(event_count == 5 + 3 * iteration && !std::strncmp(events, "ICFLS", 5),
              "shared main initializes the board, controller and protocol in order");
        for (unsigned tick = 0; tick < iteration; ++tick)
            check(!std::strncmp(events + 5 + 3 * tick, "TPO", 3), "every control tick dispatches all protocol hooks");
        controller_->setControlMode(ControlMode::CLOSED_LOOP_TORQUE);
        controller_->setDriveMode(DriveMode::FORWARD);
        controller_->setCurrent(100.f);
        check(numberCast<float>(controller_->io().in.target_current) == std::min(BLDC_MAX_CURRENT, info_.max_drive_current_a),
              "a torque command cannot exceed the installed board/motor pair");
        controller_->setCurrent(-100.f);
        check(numberCast<float>(controller_->io().in.target_current) == -6.f, "board drive rating does not change the braking floor");
        controller_->setDriveMode(DriveMode::NEUTRAL);
#ifdef MOTOR_1
        const auto& tuning = controller_->getParams().foc_current_regulator;
        check(controller_->setFocCurrentPi(1.f, 64.f) &&
              tuning.d.kp == 1.f && tuning.d.ki == 64.f &&
              tuning.q.kp == 1.f / TEST_MOTOR1_Q_KP_DIVISOR && tuning.q.ki == 1.f,
              "two-value FPID retuning preserves the port's q:d ratios");
#endif
        std::printf("Command processor lifecycle: %u checks, %u failures\n", checks, failures);
        std::exit(failures == 0 ? 0 : 1);
    }
    [[noreturn]] void fail() noexcept override {
        std::fprintf(stderr, "FAIL: shared main rejected the fake board\n");
        std::exit(1);
    }
private:
    BoardInfo info_{ActiveTiming::CURRENT_HZ, ActiveTiming::SPEED_HZ, 24.0f, 350, 350,
                    0.95f, 0.95f, 36.0f, false, 0.0f, 20.0f};
    BldcController* controller_ = nullptr;
    Pwm pwm_;
    Hall hall_;
    unsigned iterations_ = 0;
};
} // namespace

namespace libecu {
Board& createBoard() noexcept {
    static TestBoard board;
    return board;
}
} // namespace libecu
