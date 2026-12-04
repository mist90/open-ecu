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
    static_assert(motor_config::schedule_speed_pi);
    check(params.schedule_speed_pi && speed_kp == 27.5f && speed_ki == 12.f,
          "MOTOR_1 boots with the standstill gain pair on every port");
    check(params.acceleration_rate == 4.f && params.shape_velocity_error,
          "MOTOR_1 boots with a 4 RPS/s command ramp and shaped speed error");
    const float positive_limit = std::min(45.f, board.max_drive_current_a);
    check(params.speed_pi.integral_max == positive_limit, "rolling I headroom cannot exceed the drive rail");
    using FocGain = ActiveNumericProfile::Gain;
    check(foc_kp == numberCast<float>(constant<FocGain>(0.549775f)) &&
          foc_ki == numberCast<float>(constant<FocGain>(516.792f)) &&
          params.foc_current_regulator.q.kp == 0.008590234375f && params.foc_current_regulator.q.ki == 8.074875f,
          "scooter boots with independent filtered d/q PI gains");
    check(std::fabs(current_kp - 0.183260f) < 0.0001f && std::fabs(current_ki - 172.264f) < 0.002f,
          "scooter six-step PI still follows the model and the test board's 24 V bus");
#else
    static_assert(!motor_config::schedule_speed_pi);
    check(params.num_poles == 8 && params.useInverseCommTable, "JK42 inverse Hall configuration loads");
    check(std::fabs(controller.getFocAngleOffsetDeg() - 120.0f) < 0.001f,
          "JK42 boots with the hardware-qualified inverse FOC alignment");
    check(!params.schedule_speed_pi && std::fabs(speed_kp - 0.025f) < 0.00001f &&
          std::fabs(speed_ki - 0.025f) < 0.00001f,
          "JK42 boots with the damped speed PI");
    check(std::fabs(foc_kp - 5.340708f) < 0.0001f && std::fabs(foc_ki - 5026.548f) < 0.002f &&
          params.foc_current_regulator.q.kp == params.foc_current_regulator.d.kp &&
          params.foc_current_regulator.q.ki == params.foc_current_regulator.d.ki,
          "JK42 model produces the hardware-qualified FOC gains without AT commands");
    check(std::fabs(current_kp - 0.15f) < 0.0001f && std::fabs(current_ki - 200.0f) < 0.002f,
          "JK42 FOC model does not replace the independently tuned six-step PI");
    check(params.acceleration_rate == 20.f && !params.shape_velocity_error,
          "JK42 boots with its own command ramp and unshaped speed error");
    const float positive_limit = std::min(6.f, board.max_drive_current_a);
#endif
    check(params.max_current == positive_limit && params.speed_pi.max_output == positive_limit &&
          params.min_current == -6.f && params.speed_pi.min_output == -6.f,
          "positive PI rail respects both board and motor; the braking rail is independent");
}

char events[128]{};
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
        if (value) check(allow_enable, "the manual loop cannot pulse the bridge on a blocked tick");
        enabled = value;
    }
    bool enabled = false;
    bool allow_enable = false;
};

class Hall final : public HallInterface {
public:
    bool initialize() override { return true; }
    uint8_t getPosition() override { return position; }
    uint8_t position = 0;
};

class TestBoard final : public Board {
#ifdef THROTTLE_BRAKE_CONTROL
    enum class Input { Held, Idle, Deadband, InvalidZero };
    enum class Event { None, BrakeOn, BrakeOff, HardStop, Release, Pulse, PulseDuringRead, BadHall, GoodHall,
                       Park, ForwardCoast };
    enum class Output { Off, Drive, Brake };
    struct Tick { Event event; Input throttle; DriveMode requested; Output output; };
    static constexpr Tick trace[] = {
        {Event::None, Input::Held, DriveMode::FORWARD, Output::Drive},
        {Event::BrakeOn, Input::Held, DriveMode::FORWARD, Output::Off},
        {Event::HardStop, Input::Idle, DriveMode::FORWARD, Output::Off},
        {Event::BrakeOff, Input::Held, DriveMode::FORWARD, Output::Off},
        {Event::Release, Input::Held, DriveMode::FORWARD, Output::Off},
        {Event::None, Input::InvalidZero, DriveMode::FORWARD, Output::Off},
        {Event::None, Input::Held, DriveMode::FORWARD, Output::Off},
        {Event::None, Input::Deadband, DriveMode::NEUTRAL, Output::Off},
        {Event::None, Input::Held, DriveMode::FORWARD, Output::Drive},
        {Event::Pulse, Input::Held, DriveMode::FORWARD, Output::Off},
        {Event::None, Input::Held, DriveMode::FORWARD, Output::Off},
        {Event::None, Input::Idle, DriveMode::NEUTRAL, Output::Off},
        {Event::PulseDuringRead, Input::Held, DriveMode::NEUTRAL, Output::Off},
        {Event::None, Input::Held, DriveMode::NEUTRAL, Output::Off},
        {Event::None, Input::Idle, DriveMode::NEUTRAL, Output::Off},
        {Event::None, Input::Held, DriveMode::FORWARD, Output::Drive},
        {Event::None, Input::InvalidZero, DriveMode::FORWARD, Output::Off},
        {Event::None, Input::Held, DriveMode::FORWARD, Output::Off},
        {Event::None, Input::Idle, DriveMode::NEUTRAL, Output::Off},
        {Event::ForwardCoast, Input::Idle, DriveMode::NEUTRAL, Output::Brake},
        {Event::BrakeOff, Input::Idle, DriveMode::NEUTRAL, Output::Off},
        {Event::BadHall, Input::Held, DriveMode::FORWARD, Output::Off},
        {Event::GoodHall, Input::Held, DriveMode::FORWARD, Output::Off},
        {Event::None, Input::Idle, DriveMode::NEUTRAL, Output::Off},
        {Event::None, Input::Held, DriveMode::FORWARD, Output::Drive},
        {Event::Park, Input::Held, DriveMode::PARKING, Output::Off},
        {Event::None, Input::Idle, DriveMode::PARKING, Output::Off},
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
            const auto requested = controller_->getDriveMode();
            const auto effective = controller_->getEffectiveDriveMode();
            const float speed = numberCast<float>(in.target_speed_rps);
            const float target = expected.output == Output::Drive ? .49f * BLDC_MAX_SPEED : 0.f;
            const float amps = numberCast<float>(in.target_current);
            const bool torque = expected.output == Output::Drive ? amps > 0 : amps == 0;
            const bool reference = expected.output == Output::Brake ? speed > 0 && speed <= 2 :
                                   std::abs(speed - target) < .001f;
            const bool active = expected.output != Output::Off;
            const bool matches = pwm_.enabled == active && reference && torque &&
                                 requested == expected.requested &&
                                 effective == (active ? DriveMode::FORWARD : DriveMode::NEUTRAL);
            if (!matches) std::printf("Manual trace tick %u: requested=%d effective=%d target=%.4f Iq=%.4f\n",
                                      iteration - 1, int(requested), int(effective), speed, amps);
            check(matches, "manual inputs respect all brake releases, valid idle samples and drive transitions");
        }
        if (iteration == std::size(trace)) return false;
        const auto& next = trace[iteration];
        pwm_.allow_enable = next.output != Output::Off;
        switch (next.event) {
        case Event::BrakeOn: button_ = true; break;
        case Event::BrakeOff: {
            button_ = false;
            auto& io = const_cast<MotorIo&>(controller_->io());
            io.out.pll.speed_steps_s = {};
            io.in.velocity_feedback_rps = io.in.current_speed_rps = {};
            break;
        }
        case Event::HardStop: controller_->setDriveProtection(true, false, true); break;
        case Event::Release: controller_->setDriveProtection(false, false, true); break;
        case Event::Pulse: pulse(); break;
        case Event::BadHall: hall_.position = HALL_POSITION_INVALID; break;
        case Event::GoodHall: hall_.position = 0; break;
        case Event::Park: controller_->setDriveMode(DriveMode::PARKING); break;
        case Event::ForwardCoast:
            const_cast<MotorIo&>(controller_->io()).out.pll.speed_steps_s =
                number<ActiveNumericProfile::PllSpeed>(BLDC_NUM_POLES * 6);
            button_ = true;
            break;
        default: break;
        }
        controller_->setManualBrake(button_);
        controller_->updateSpeedPi(); // Both STM32 ports sample the contact before returning to the foreground.
        return true;
    }
    bool button_ = false;
#endif
public:
    bool initialize() noexcept override {
        record('I');
        check(info_.max_drive_current_a == 20.f, "a board without an explicit drive rating defaults to 20 A");
        if (const char* limit = std::getenv("TEST_BOARD_DRIVE_LIMIT_A"))
            info_.max_drive_current_a = std::strtof(limit, nullptr);
        if (const char* brake = std::getenv("TEST_BOARD_BRAKE_LIMIT_A"))
            info_.max_brake_current_a = std::strtof(brake, nullptr);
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
    ActiveNumericProfile::Duty readNativeThrottle() noexcept override {
        using Duty = ActiveNumericProfile::Duty;
        switch (trace[iterations_ - 1].throttle) {
        case Input::Held: return number_v<Duty, 1, 2>;
        case Input::Deadband: return constant<Duty>(.01f);
        default: return {};
        }
    }
    bool readManualThrottle(ActiveNumericProfile::Duty& value) noexcept override {
        const auto& tick = trace[iterations_ - 1];
        if (tick.event == Event::PulseDuringRead) pulse();
        return Board::readManualThrottle(value) && tick.throttle != Input::InvalidZero;
    }
    bool brakeEngaged() noexcept override { return button_; }
#endif
    bool takeControlTick() noexcept override {
        const auto iteration = iterations_++;
#ifdef THROTTLE_BRAKE_CONTROL
        if (manualTick(iteration)) return true;
#else
        if (iteration < 2) return true;
#endif
        check(event_count == 5 + 3 * iteration && !std::strncmp(events, "ICFLS", 5),
              "shared main initializes the board, controller and protocol in order");
        for (unsigned tick = 0; tick < iteration; ++tick)
            check(!std::strncmp(events + 5 + 3 * tick, "TPO", 3), "every control tick dispatches all protocol hooks");
        pwm_.allow_enable = true;
        controller_->setControlMode(ControlMode::CLOSED_LOOP_TORQUE);
        controller_->setDriveMode(DriveMode::FORWARD);
        controller_->setCurrent(100.f);
        check(numberCast<float>(controller_->io().in.target_current) == std::min(BLDC_MAX_CURRENT, info_.max_drive_current_a),
              "a torque command cannot exceed the installed board/motor pair");
        controller_->setCurrent(-100.f);
        check(numberCast<float>(controller_->io().in.target_current) == -6.f, "board drive rating does not change the braking floor");
        controller_->setDriveMode(DriveMode::NEUTRAL);
        const float board_brake = info_.max_brake_current_a > 0 ? info_.max_brake_current_a : info_.max_drive_current_a;
        const float brake_limit = std::min(BLDC_MAX_CURRENT, board_brake);
        auto& io = const_cast<MotorIo&>(controller_->io());
        io.out.pll.speed_steps_s = number<ActiveNumericProfile::PllSpeed>(BLDC_NUM_POLES * 30); // 600 RPM.
        io.in.velocity_feedback_rps = number_v<BldcController::Speed, 10>;
        check(controller_->setSpeedPi(20, 0), "brake test configures its speed PI");
        controller_->setDriveProtection(false, true, true);
        for (unsigned i = 0; i < ActiveTiming::SPEED_PI_HZ * 2; ++i) controller_->updateSpeedPi();
        const float service_limit = std::min(info_.max_drive_current_a, brake_limit);
        check(std::abs(numberCast<float>(io.in.target_current) + service_limit) < .001f,
              "service braking respects both the installed drive and brake ratings");
        controller_->setDriveProtection(false, false, true);
        controller_->setDriveMode(DriveMode::PARKING);
        for (unsigned i = 0; i < ActiveTiming::SPEED_PI_HZ / 5; ++i) controller_->updateSpeedPi();
        check(std::abs(numberCast<float>(controller_->io().in.target_current) + std::min(15.f, brake_limit)) < .001f,
              "parking also respects the installed motor/board phase rating");
        std::printf("Command processor lifecycle: %u checks, %u failures\n", checks, failures);
        std::exit(failures == 0 ? 0 : 1);
    }
    [[noreturn]] void fail() noexcept override {
        std::fprintf(stderr, "FAIL: shared main rejected the fake board\n");
        std::exit(1);
    }
private:
    BoardInfo info_{ActiveTiming::CURRENT_HZ, ActiveTiming::SPEED_HZ, 24.0f, 350, 350};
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
