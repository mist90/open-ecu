/**
 * @file bldc_controller.cpp
 * @brief Implementation of high-level BLDC motor controller
 */

#include "../include/bldc_controller.hpp"
#include "../include/critical_section.hpp"
#include "../include/motor_config.hpp"
#include <algorithm>
#include <cmath>

#define BLDC_NUM_PHASES           3        ///< Number of phases in BLDC motor
#ifndef LIBECU_FAST_HALL_SPEED
#define LIBECU_FAST_HALL_SPEED 1
#endif

namespace libecu {
namespace {
constexpr bool rolling_limit = motor_config::rolling_integral.amps_per_rps > 0;
}

LIBECU_SLOW_PATH BldcController::BldcController(
    PwmInterface& pwm_interface,
    HallInterface& hall_interface,
    const MotorControlParams& params,
    AdcInterface* adc_interface) noexcept
    : pwm_interface_(pwm_interface)
    , hall_interface_(hall_interface)
    , adc_interface_(adc_interface)
    , io_(params.max_speed_rps * params.num_poles * BLDC_NUM_PHASES, params.useInverseCommTable)
#if LIBECU_ENABLE_SIX_STEP
    , six_step_(pwm_interface)
#endif
    , foc_(pwm_interface)
    , params_(params)
{
    io_.in.algorithm = !LIBECU_ENABLE_SIX_STEP || params.algorithm == DriveAlgorithm::FOC
        ? DriveAlgorithm::FOC : DriveAlgorithm::SIX_STEP;
#ifdef LIBECU_BRAKE_PROFILE
    parking_threshold_ = divideByConstant<Profile::PllSpeed, drive_brake::stop_rev_period_s>(
        number<Profile::PllSpeed>(params.num_poles * BLDC_NUM_PHASES));
#endif

    // Speed PI integration and the 100 Hz ramp/measurement have separate clocks.
    params_.speed_pi.min_output = params_.min_current;
    params_.speed_pi.max_output = params_.max_current;
    pi_speed_controller_.setParameters(params_.speed_pi);
#if LIBECU_ENABLE_SIX_STEP
    // Output limits come from the caller. With a feed-forward attached the PI
    // has to be able to trim *downwards*, so min_output must be allowed to go
    // negative; fall back to [0,1] when the caller left them unset.
    if (params_.pi_current_regulator.max_output <= params_.pi_current_regulator.min_output) {
        params_.pi_current_regulator.min_output = 0.0f;
        params_.pi_current_regulator.max_output = 1.0f;
    }

    // Hand each algorithm its own configuration. Both are configured whether
    // or not they are selected, so switching with AT+ALGO never lands on an
    // algorithm running default gains.
    SixStepParams six_step_params;
    six_step_params.max_duty_cycle = params_.max_duty_cycle;
    six_step_params.blanking_cycles = params_.current_blanking_cycles;
    six_step_.setParams(six_step_params);
    six_step_.setCurrentPi(params_.pi_current_regulator);
#endif

    // MotorControlParams is a plain struct the caller fills field by field, so
    // a field added later can easily arrive uninitialised from an older call
    // site. These fall back rather than driving the bridge with garbage.
    //
    // The thermal limit is one of those late fields, and an indeterminate one
    // is worse than a wrong one: a tiny or negative value trips the drive into
    // NEUTRAL at room temperature, a huge one removes the protection.
    if (!(params_.max_temperature_c > 0.0f)) {  // catches NaN too
        params_.max_temperature_c = BLDC_MAX_TEMPERATURE;
    }

    FocParams foc_params = params_.foc;
    if (foc_params.max_duty_cycle <= 0.0f || foc_params.max_duty_cycle > 1.0f) {
        foc_params.max_duty_cycle = params_.max_duty_cycle;
    }
    if (foc_params.max_modulation <= 0.0f || foc_params.max_modulation > 1.0f) {
        foc_params.max_modulation = foc_.getParams().max_modulation;
    }
    params_.foc = foc_params;
    Profile::PllSpeed max_electrical_speed{};
    if (params_.deceleration_rate == 0.0f) params_.deceleration_rate = params_.acceleration_rate;
    Speed acceleration{}, deceleration{};
    parameters_valid_ =
        params.num_poles > 0 &&
        tryNumber(params.max_speed_rps * params.num_poles * BLDC_NUM_PHASES, max_electrical_speed) &&
        tryNumber(params_.max_duty_cycle, limits_.max_duty) &&
        tryNumber(params_.max_current, limits_.max_current) &&
        tryNumber(params_.min_current, limits_.min_current) &&
#if !LIBECU_BOARD_SUPPLY_PROTECTION
        tryNumber(params_.max_voltage, limits_.max_voltage) &&
        tryNumber(params_.max_temperature_c, limits_.max_temperature) &&
#endif
        tryNumber(params_.max_speed_rps, limits_.max_speed) &&
        tryNumber(params_.target_speed_lpf_alpha, limits_.target_alpha) &&
        tryNumber(params_.measured_speed_lpf_alpha, limits_.speed_alpha) &&
        tryNumber(params_.measured_current_lpf_alpha, limits_.current_alpha) &&
        tryNumber(params_.acceleration_rate, acceleration) &&
        tryNumber(params_.deceleration_rate, deceleration) && deceleration >= Speed{} &&
#if LIBECU_ENABLE_OPEN_LOOP
        MotorField::prepareSpeed(limits_.max_speed, params_.num_poles, io_.in.field_rate) &&
#endif
        foc_.setParams(foc_params) &&
        foc_.setCurrentPiGains(params_.foc_current_regulator);
    acceleration_step_ = divideByInteger<Accumulator>(acceleration, ActiveTiming::SPEED_HZ);
    deceleration_step_ = divideByInteger<Accumulator>(deceleration, ActiveTiming::SPEED_HZ);
#if LIBECU_ENABLE_OPEN_LOOP
    io_.in.field_rate = {};
#endif

    io_.out.pll.setUsePLL(true);
}

#if LIBECU_ENABLE_SIX_STEP
MotorAlgorithm& BldcController::algorithm() noexcept
{
    return io_.in.usesFoc()
         ? static_cast<MotorAlgorithm&>(foc_)
         : static_cast<MotorAlgorithm&>(six_step_);
}
#endif

LIBECU_SLOW_PATH bool BldcController::initialize() noexcept
{
    speed_pi_ready_ = false;
#if LIBECU_SPEED_PI_CURRENT_CAP
#ifdef LIBECU_BRAKE_PROFILE
    protection_cap_ = drive_brake::undervoltage_max;
#else
    protection_cap_ = limits_.max_current;
#endif
#endif
#ifdef LIBECU_BRAKE_PROFILE
    suspendDrive();
#elif defined(LIBECU_NATIVE_CARRIER_ONLY) && LIBECU_NATIVE_CARRIER_ONLY
    {
        CriticalSection lock; // Timer acquisition is already running during controller construction.
        pwm_interface_.parkExclusive();
    }
#else
    pwm_interface_.setNeutral();
#endif
    if (!parameters_valid_ || !pi_speed_controller_.isConfigured()) return false;

    // Reset PI controller
    pi_speed_controller_.reset();
#if LIBECU_ENABLE_SIX_STEP
    if (!six_step_.isCurrentPiConfigured()) return false;
    six_step_.reset();
#endif
    foc_.reset();

    return true;
}

LIBECU_SLOW_PATH void BldcController::update() noexcept
{
    if (current_monitor_) current_monitor_->sample(*this);
    // Speed feedback, signed **relative to the commanded direction**: positive
    // when the rotor turns the way io_.in.drive_mode asks, negative when it turns against
    // it. The PLL itself reports signed electrical speed in the Hall sequence's
    // own frame - negative in REVERSE, because the sequence descends - so the
    // direction sign converts one to the other.
    //
    // This used to be std::abs(). That fixed a real problem (the raw signed
    // value cannot reach a magnitude setpoint in REVERSE, which pinned the loop
    // at max_current) but replaced it with a worse one: a magnitude is blind to
    // direction. At SPD=0 *any* rotation then gives error = 0 - |v| < 0, the
    // PI winds its output down to min_current, and FOC turns that into
    // negative Iq - which brakes a forward-turning rotor but *accelerates* a
    // backward-turning one. Nudge the shaft the wrong way by hand and the motor
    // ran away to its no-load ceiling: measured 8.61 RPS, duty 0.95, demand
    // pinned at the -6 A floor.
    //
    // Six-step masked this for as long as it was the only algorithm: its
    // current PI has min_output = 0 and its duty is clamped non-negative, so it
    // cannot produce reverse torque at all and a negative demand merely coasts.
    // FOC can, so the latent sign error became a runaway.
    //
    // Signed feedback fixes all four quadrants: turning against the command now
    // yields a *positive* error and therefore corrective torque, while turning
    // with it behaves exactly as before.
#if LIBECU_HALL_PERIOD_SPEED
    struct Observation { HallPeriodSpeed::Window window; Profile::PllSpeed pll; };
    auto observation = [this] {
        CriticalSection lock;
        return Observation{hall_period_.pin(io_.out.hall.periodOrdinal(), io_.out.hall.periodSector()),
                           io_.out.pll.speed_steps_s};
    }();
    __asm__ volatile("" : "+m"(observation) : : "memory"); // All speed arithmetic follows PRIMASK restore.
    const auto speed_steps_s = observation.pll;
#else
    const auto speed_steps_s = io_.out.pll.speed_steps_s;
#endif
    Speed speed_rps = divideByInteger<Speed>(speed_steps_s, params_.num_poles * BLDC_NUM_PHASES);
#if LIBECU_HALL_PERIOD_SPEED
    bool short_window = false;
    Speed feedback = hall_period_.select<Profile, ActiveTiming::CURRENT_HZ>(
        observation.window, time_us(), params_.num_poles, limits_.max_speed, speed_rps,
        LIBECU_FAST_HALL_SPEED ? &short_window : nullptr);
#endif
    const bool reverse = io_.in.drive_mode == DriveMode::REVERSE;
    const bool invert_history = reverse != velocity_sample_reverse_;
    const auto filter = [alpha = limits_.speed_alpha, reverse, invert_history](Speed speed, Speed previous) {
        if (reverse) speed = -speed;
        if (invert_history) previous = -previous; // History and new sample must use the same direction frame.
        return alpha > Fraction{} && alpha < number_v<Fraction, 1>
            ? previous + multiplyTo<Speed>(alpha, speed - previous) : speed;
    };
    speed_rps = filter(speed_rps, io_.in.current_speed_rps);
#if LIBECU_HALL_PERIOD_SPEED
    feedback = short_window ? (reverse ? -feedback : feedback) : filter(feedback, io_.in.velocity_feedback_rps);
    __asm__ volatile("" : : "m"(feedback), "m"(speed_rps) : "memory");
#else
    const Speed feedback = speed_rps;
#endif

#if !LIBECU_BOARD_SUPPLY_PROTECTION
    // ---- Thermal protection -----------------------------------------------
    // Convert the last complete auxiliary snapshot at the slow-loop rate.
    // Acquisition is owned by each board's sampling pipeline; this read never
    // starts a conversion or waits for it. The board enforces readiness/freshness.
    //
    // Runs whether or not the motor is running: a drive that has just been
    // stopped hot is exactly when the limit matters, and it is what stops the
    // bridge being re-armed into a fault.
    if (adc_interface_) {
        const Temperature temperature_c = adc_interface_->readNativeTemperature();
        {
            CriticalSection cs;
            io_.in.temperature_c = temperature_c;
        }

        // Only the shared temperature needs publication. Parking is a separate transaction.
        //
        // TEMPERATURE_INVALID_C fails this comparison, so an open sensor
        // coasts rather than trips. See MotorControlParams::max_temperature_c.
        if (temperature_c > limits_.max_temperature && io_.in.drive_mode != DriveMode::NEUTRAL) {
            setDriveMode(DriveMode::NEUTRAL);
        }
    }
#endif

#if LIBECU_FOC_DUTY_TELEMETRY
    struct {
        Profile::Voltage v_d, v_q, bus_voltage;
        bool foc;
    } modulation_snapshot;
#endif
    {
        CriticalSection cs;
        io_.in.current_speed_rps = speed_rps;
        io_.in.velocity_feedback_rps = feedback;
        velocity_sample_reverse_ = reverse;
#if LIBECU_FOC_DUTY_TELEMETRY
        const auto& e = io_.out.electrical;
        modulation_snapshot = {e.v_d, e.v_q, e.bus_voltage, io_.in.usesFoc()};
#endif
    }

#if LIBECU_FOC_DUTY_TELEMETRY
    if (modulation_snapshot.foc) {
        const Duty modulation = FocAlgorithm::Core::modulationMagnitude(
            modulation_snapshot.v_d, modulation_snapshot.v_q, modulation_snapshot.bus_voltage);
        CriticalSection cs;
        if (io_.in.usesFoc())
            io_.in.foc_modulation = io_.in.drive_mode == DriveMode::NEUTRAL ? Duty{} : modulation;
    }
#endif

    // A parked drive still reaches here every tick, but NEUTRAL has already
    // high-Z'd the bridge, so the velocity loop has nothing to act on - and
    // running it anyway is what put a jerk into the next start.
    //
    // On release the setpoint drops to zero instantly while the rotor coasts
    // on, and the slew limiter walks its output down at acceleration_rate, so
    // the loop sees seconds of large positive error that no amount of output
    // can answer with the bridge off. It integrates to its ceiling and then
    // *stays* there, because once the ramp and the rotor both reach zero the
    // error is zero and nothing unwinds it. setDriveMode() resets the PI on
    // the way into NEUTRAL, but that reset happens once and the following
    // ticks simply wound it up again. In a bench run, releasing from
    // 5 RPS: parked target current settled at 3.2 A and held, and the next
    // FORWARD applied it as a step - 3.1 A into a stationary rotor inside
    // 40 ms. Releasing from 12 RPS reached the 9.4 A the throttle logs show.
#ifdef LIBECU_BRAKE_PROFILE
    if (updateBraking()) return;
    if (brake_coasting_) {
        CriticalSection lock;
        if (brake_coasting_ && !driveProtectionActive() && wheelStopped()) setDriveMode(DriveMode::NEUTRAL);
        return;
    }
#endif
    if (io_.in.drive_mode == DriveMode::NEUTRAL) {
        holdVelocityLoop();
        return;
    }
    if (!io_.in.is_running || io_.in.control_mode != ControlMode::CLOSED_LOOP_VELOCITY) return;

    // Release residual braking/traction integral at standstill; a moving rotor still needs braking.
    constexpr auto stopped_steps_s = number_v<Profile::PllSpeed, motor_config::pi_stop_millisteps_s, 1000>;
    const Speed target = io_.in.target_speed_rps;
    if (target == Speed{} && numericAbs(speed_steps_s) <= stopped_steps_s &&
        numericAbs(io_.in.velocity_feedback_rps) <=
            divideByInteger<Speed>(stopped_steps_s, params_.num_poles * BLDC_NUM_PHASES)) {
        speed_pi_ready_ = false;
        pi_speed_controller_.reset();
        filtered_target_speed_ = Speed{};
        limited_target_speed_ = Accumulator{};
        publishSpeedPiOutput({});
        return;
    }

    if (velocity_ramp_needs_seed_) {
        // Even a park/rearm *between* service ticks invalidates the old ramp. Both speed filters
        // above have now been expressed in the newly selected direction.
        filtered_target_speed_ = io_.in.velocity_feedback_rps;
        limited_target_speed_ = numberCast<Accumulator>(io_.in.velocity_feedback_rps);
        velocity_ramp_needs_seed_ = false;
    }
    applyAccelerationLimit(target);
    // One observation per slow frame. Preserve the original rounding of the setpoint and measured
    // speed before differencing in PI units. Intermediate PI ticks reuse this error, not a new sample.
    const auto raw_error = numberCast<SpeedPi::Input>(numberCast<Speed>(limited_target_speed_)) -
                           numberCast<SpeedPi::Input>(io_.in.velocity_feedback_rps);
    speed_pi_error_ = raw_error;
    if constexpr (motor_config::velocity_error_band_rps > 0) {
        if (params_.shape_velocity_error) {
            using Input = SpeedPi::Input;
            constexpr auto band = constant<Input>(motor_config::velocity_error_band_rps);
            constexpr auto alpha = constant<typename ActivePiProfile::Fraction>(motor_config::velocity_error_alpha);
            constexpr auto attenuation = constant<typename ActivePiProfile::Fraction>(1.f - motor_config::velocity_fast_weight);
            if (!speed_pi_ready_) mean_velocity_error_ = Input{};
            mean_velocity_error_ += multiplyTo<Input>(alpha, raw_error - mean_velocity_error_);
            speed_pi_error_ -= multiplyTo<Input>(attenuation, numericClamp(raw_error - mean_velocity_error_, -band, band));
        }
    }
    if constexpr (rolling_limit) {
        speed_integral_ceiling_ = numberCast<SpeedPi::Output>(
            rollingIntegralCeiling<Profile, motor_config::rolling_integral>(
                io_.in.velocity_feedback_rps, limits_.max_current));
    }
    speed_pi_ready_ = true;
    // The slow tick includes exactly one PI step, with a new speed measurement.
    stepSpeedPi();
}

#if LIBECU_SPEED_PI_CURRENT_CAP
LIBECU_SLOW_PATH void BldcController::updateProtectionCap(bool limiting) noexcept {
#ifdef LIBECU_BRAKE_PROFILE
    const Current maximum = drive_brake::undervoltage_max;
#else
    const Current maximum = limits_.max_current;
#endif
    if (io_.in.drive_mode == DriveMode::NEUTRAL) {
        protection_cap_ = maximum;
    } else if (limiting) {
        // Start at the live command, not the unused headroom above it.
        const Current step = number_v<Current, current_cap_fall_a_s, ActiveTiming::SYSTICK_HZ>;
        protection_cap_ = std::max(Current{}, std::min(protection_cap_, numericAbs(io_.in.target_current)) - step);
        CriticalSection lock; // A carrier park between calculation and publication must retain zero.
        io_.in.target_current = numericClamp(io_.in.target_current, -protection_cap_, protection_cap_);
    } else {
        protection_cap_ = std::min(maximum,
            protection_cap_ + number_v<Current, current_cap_recovery_a_s, ActiveTiming::SYSTICK_HZ>);
    }
}
#endif
LIBECU_SLOW_PATH void BldcController::updateSpeedPi() noexcept {
#ifdef LIBECU_BRAKE_PROFILE
    if (updateBraking()) return;
#endif
    stepSpeedPi();
}

LIBECU_SLOW_PATH void BldcController::stepSpeedPi() noexcept {
    if (!speed_pi_ready_) return;
    if (io_.in.drive_mode == DriveMode::NEUTRAL) {
        // A carrier park interrupted the slow preparation before it marked the frame ready.
        holdVelocityLoop();
        return;
    }
    // Saturation comes from the live current loop, not the last 100 Hz measurement.
    const int saturation = io_.out.electrical.current_pi_saturation;
#if LIBECU_SPEED_PI_CURRENT_CAP
    // updateNativeBounded intersects these protection rails with the configured motor limits.
    auto ceiling = numberCast<SpeedPi::Output>(protection_cap_);
    auto floor = -ceiling;
#else
#ifndef LIBECU_BRAKE_PROFILE
    if constexpr (!rolling_limit) {
        publishSpeedPiOutput(pi_speed_controller_.updateNative(speed_pi_error_, {}, saturation));
        return;
    }
#endif
    auto floor = pi_speed_controller_.native().outputFloor();
    auto ceiling = pi_speed_controller_.native().outputCeiling();
#endif
#ifdef LIBECU_BRAKE_PROFILE
    if (protection_ & NoRegen) {
        const int motoring = motoringSign();
        if (motoring <= 0) ceiling = {};
        if (motoring >= 0) floor = {};
    }
#endif
    const auto integral = rolling_limit ? speed_integral_ceiling_ :
        pi_speed_controller_.native().integralCeiling();
    publishSpeedPiOutput(pi_speed_controller_.updateNativeBounded(
        speed_pi_error_, saturation, integral, floor, ceiling));
}

LIBECU_SLOW_PATH void BldcController::publishSpeedPiOutput(SpeedPi::Output output) noexcept {
    // SysTick cannot re-enable the bridge. PWM can park it during the unmasked PI.
    const Current current = numberCast<Current>(output);
    __asm__ volatile("" : : "m"(current) : "memory");
    {
        CriticalSection lock;
        if (io_.in.drive_mode != DriveMode::NEUTRAL) {
#ifdef LIBECU_BRAKE_PROFILE
            if (brakingRequested() || (protection_ & Inhibit)) return;
            if (!speed_pi_ready_) {
                pi_speed_controller_.reset();
                if (current == Current{}) io_.in.target_current = {};
                return;
            }
            io_.in.target_current = regeneration(current) ? Current{} : current;
#else
            io_.in.target_current = current;
#endif
            return;
        }
    }
    // Discard integrator state calculated across a park, as well as the old demand.
    holdVelocityLoop();
}

void BldcController::setTargetSpeed(float speed_rps) noexcept
{
    Speed target{};
    if (!tryNumber(speed_rps, target)) return;
    setNativeTargetSpeed(target);
}

void BldcController::setNativeTargetSpeed(Speed target) noexcept {
    PreparedTargetSpeed prepared;
    if (prepareNativeTargetSpeed(target, prepared)) commitNativeTargetSpeed(prepared);
}

void BldcController::brakeToZeroSpeed() noexcept {
    CriticalSection lock;
    if (brakingRequested()) return;
    if (io_.in.drive_mode == DriveMode::NEUTRAL || io_.in.control_mode != ControlMode::CLOSED_LOOP_VELOCITY)
        return;
    // A held button must not repeatedly clear the negative braking integral. Positive torque
    // is also corrective if the wheel rolls backwards relative to the selected direction.
    if (!velocity_ramp_needs_seed_ && io_.in.target_speed_rps == Speed{} && limited_target_speed_ == Accumulator{} &&
        (io_.in.target_current <= Current{} || io_.in.velocity_feedback_rps < Speed{})) return;
    speed_pi_ready_ = false;
    velocity_ramp_needs_seed_ = false;
    limited_target_speed_ = Accumulator{};
    filtered_target_speed_ = io_.in.target_speed_rps = Speed{};
#if LIBECU_ENABLE_OPEN_LOOP
    io_.in.field_rate = {};
#endif
    io_.in.target_current = {};
    pi_speed_controller_.reset();
}

LIBECU_SLOW_PATH
bool BldcController::prepareNativeTargetSpeed(Speed target, PreparedTargetSpeed& prepared) const noexcept {
    prepared = PreparedTargetSpeed{};
    if (target < Speed{}) return false;
    // Clamp to maximum speed
    const Speed limited = std::min(target, limits_.max_speed);
#if LIBECU_ENABLE_OPEN_LOOP
    if (!MotorField::prepareSpeed(limited, params_.num_poles, prepared.rate_))
        return false;
#endif
    prepared.limited_speed_ = limited;
    prepared.owner_ = this;
    return true;
}

bool BldcController::commitNativeTargetSpeed(const PreparedTargetSpeed& prepared) noexcept {
    CriticalSection cs;
    return commitNativeTargetSpeed(prepared, cs);
}

bool BldcController::commitNativeTargetSpeed(const PreparedTargetSpeed& prepared,
                                            const CriticalSection&) noexcept {
    if (prepared.owner_ != this || io_.in.drive_mode == DriveMode::NEUTRAL) return false;
#ifdef LIBECU_BRAKE_PROFILE
    if (brakingRequested() || (protection_ & Inhibit)) return false;
    if (prepared.limited_speed_ != Speed{}) brake_coasting_ = false;
#endif
#if LIBECU_ENABLE_OPEN_LOOP
    io_.in.field_rate = prepared.rate_;
#endif
    // Positive commands go through the next slow ramp sample. On release, don't keep integrating
    // the old positive request before that sample; an identical lease refresh does nothing.
    if (prepared.limited_speed_ == Speed{} && io_.in.target_speed_rps != Speed{}) speed_pi_ready_ = false;
    io_.in.target_speed_rps = prepared.limited_speed_;
    return true;
}

void BldcController::setCurrent(float current_a) noexcept
{
    Current target{};
    if (!tryNumber(current_a, target)) return;
    const Current current = numericClamp(target, limits_.min_current, limits_.max_current);
    __asm__ volatile("" : : "m"(current) : "memory");
    CriticalSection cs;
    if (io_.in.drive_mode == DriveMode::NEUTRAL)
        return;
#ifdef LIBECU_BRAKE_PROFILE
    if (brakingRequested() || (protection_ & Inhibit)) return;
    if (current != Current{}) brake_coasting_ = false;
    if (regeneration(current)) { io_.in.target_current = {}; return; }
#endif
#if LIBECU_SPEED_PI_CURRENT_CAP
    io_.in.target_current = numericClamp(current, -protection_cap_, protection_cap_);
#else
    io_.in.target_current = current;
#endif
}

bool BldcController::setControlMode(ControlMode mode) noexcept
{
    if (mode != ControlMode::CLOSED_LOOP_VELOCITY && mode != ControlMode::CLOSED_LOOP_TORQUE &&
        !(LIBECU_ENABLE_OPEN_LOOP && mode == ControlMode::OPEN_LOOP)) return false;
    CriticalSection cs;
    if (io_.in.control_mode != mode) {
#ifdef LIBECU_BRAKE_PROFILE
        if (brakingRequested()) { io_.in.control_mode = mode; return true; }
        if ((protection_ & NoRegen) && mode == ControlMode::OPEN_LOOP) return false;
#endif
        invalidateCurrentMonitor();
        speed_pi_ready_ = false;
#if LIBECU_ENABLE_OPEN_LOOP
        const bool from_open_loop = io_.in.control_mode == ControlMode::OPEN_LOOP;
#endif
        io_.in.control_mode = mode;
#if LIBECU_ENABLE_OPEN_LOOP
        if (from_open_loop) {
            // Hall tracking continues during open loop. Refresh a stationary
            // sensor without discarding a valid estimate of a moving rotor.
            synchronizeHallPosition();
            algorithm().reset();
        } else if (mode == ControlMode::OPEN_LOOP) {
            io_.out.field.seed(io_.out.pll.angle_steps);
        }
#endif

        // Reset PI when switching to velocity control
        if (mode == ControlMode::CLOSED_LOOP_VELOCITY) {
            pi_speed_controller_.reset();
            velocity_ramp_needs_seed_ = true;
            io_.in.target_current = {};
        }
    }
    return true;
}

bool BldcController::setAlgorithm(DriveAlgorithm new_algorithm) noexcept
{
#if LIBECU_ENABLE_SIX_STEP
    if (new_algorithm != DriveAlgorithm::FOC && new_algorithm != DriveAlgorithm::SIX_STEP) return false;
    CriticalSection cs;
    if (io_.in.algorithm == new_algorithm) {
        return true;
    }
    if (brakingRequested()) { io_.in.algorithm = new_algorithm; return true; }
    invalidateCurrentMonitor();
    speed_pi_ready_ = false;

    // Hand the bridge over. The outgoing algorithm's integrators are cleared
    // so it cannot resume from a state that belonged to a different
    // modulation scheme, and the incoming one establishes its switching
    // configuration - six-step re-commutates from scratch, FOC puts all three
    // phases in UP and raises its one and only COM event.
    algorithm().reset();
    io_.in.algorithm = new_algorithm;
#if LIBECU_FOC_DUTY_TELEMETRY
    io_.in.foc_modulation = Duty{};
#endif
    if (io_.in.drive_mode != DriveMode::NEUTRAL)
        algorithm().onEnter();

    // The speed loop's anti-windup input came from the old inner loop.
    io_.out.electrical.current_pi_saturation = 0;
    pi_speed_controller_.reset();
    return true;
#else
    return new_algorithm == DriveAlgorithm::FOC;
#endif
}

DriveAlgorithm BldcController::getAlgorithm() const noexcept
{
    CriticalSection cs;
    return io_.in.algorithm;
}

bool BldcController::setFocCurrentPi(float kp, float ki) noexcept
{
    const auto tuning = FocAlgorithm::sharedCurrentPiTuning(kp, ki);
    FocAlgorithm::PreparedGains gains;
    if (!FocAlgorithm::prepareCurrentPiGains(tuning, gains)) return false;
    __asm__ volatile("" : : "m"(gains) : "memory");
    CriticalSection cs;
    foc_.applyCurrentPiGains(gains);
    params_.foc_current_regulator = tuning;
    return true;
}

void BldcController::getFocCurrentPi(float& kp, float& ki) const noexcept
{
    FocAlgorithm::Core::Gain p{}, i{};
    {
        CriticalSection cs;
        foc_.getNativeCurrentPiGains(p, i);
    }
    kp = numberCast<float>(p);
    ki = numberCast<float>(i);
}

bool BldcController::setFocAngleOffsetDeg(float degrees_e) noexcept
{
    const float rad = degrees_e * (FOC_PI / 180.0f);
    FocAlgorithm::Core::Angle angle{};
    if (!tryNumber(rad, angle)) return false;
    __asm__ volatile("" : : "m"(angle), "m"(rad) : "memory");
    CriticalSection cs;
    invalidateCurrentMonitor();
    foc_.applyAngleOffset(rad, angle);
    params_.foc.angle_offset_rad = rad;
    return true;
}

float BldcController::getFocAngleOffsetDeg() const noexcept
{
    float rad;
    {
        CriticalSection cs;
        rad = foc_.getAngleOffsetRad();
    }
    return rad * (180.0f / FOC_PI);
}

void BldcController::clearParkedCommands() noexcept {
    speed_pi_ready_ = false;
    velocity_ramp_needs_seed_ = true;
    io_.in.target_speed_rps = Speed{};
#if LIBECU_ENABLE_OPEN_LOOP
    io_.in.field_rate = {}; // Zero DDS increment/rate, retaining the running phase.
#endif
    io_.in.target_current = Current{};
    io_.out.electrical.current_pi_saturation = 0;
    pi_speed_controller_.reset();
    algorithm().reset();
#if LIBECU_FOC_DUTY_TELEMETRY
    io_.in.foc_modulation = {};
#endif
#if !defined(LIBECU_RAW_CURRENT_TELEMETRY) || !LIBECU_RAW_CURRENT_TELEMETRY
    io_.out.measured_current_filtered = {};
#endif
}

[[gnu::cold, gnu::noinline]] void BldcController::parkFromCarrier() noexcept {
    io_.in.drive_mode = DriveMode::NEUTRAL;
    pwm_interface_.parkExclusive(); // Gate off first; a preempting break can only reinforce the stop.
    invalidateCurrentMonitor();
    clearParkedCommands();
#ifdef LIBECU_BRAKE_PROFILE
    io_.in.braking = false;
    cold_brake_pickup_ = false;
    brake_coasting_ = false;
    ++suspension_;
#endif
}

void BldcController::setDriveMode(DriveMode mode) noexcept {
    CriticalSection cs;
    if (mode > LAST_DRIVE_MODE) return;
#ifdef LIBECU_BRAKE_PROFILE
    const auto previous = requested_mode_;
    const bool parking_changed = (previous == DriveMode::PARKING) != (mode == DriveMode::PARKING);
    const bool reversing = previous != mode && previous <= DriveMode::REVERSE && mode <= DriveMode::REVERSE;
    requested_mode_ = mode;
    if ((parking_changed || (reversing && !brakingRequested())) && io_.in.drive_mode != DriveMode::NEUTRAL)
        parkFromCarrier();
    if (brakingRequested() || (protection_ & Inhibit) || !io_.in.is_running) return;
    if (mode == io_.in.drive_mode) return;
#endif
    applyDriveMode(mode);
}

LIBECU_HOT_LOOP void BldcController::applyDriveMode(DriveMode mode) noexcept {
    if (mode == DriveMode::NEUTRAL) {
        parkFromCarrier();
        return;
    }
    invalidateCurrentMonitor(); // Even re-entering the same active algorithm restarts feedback.
    const bool was_neutral = io_.in.drive_mode == DriveMode::NEUTRAL;
    if (io_.in.drive_mode != mode) {
        speed_pi_ready_ = false;
        velocity_ramp_needs_seed_ = true;
        if (io_.in.control_mode == ControlMode::CLOSED_LOOP_VELOCITY && !was_neutral) {
            // Direct reversal without a neutral tick must not apply the old sign of torque.
            pi_speed_controller_.reset();
            io_.in.target_current = {};
        }
    }
    if (was_neutral) {
        synchronizeHallPosition();
#if LIBECU_ENABLE_OPEN_LOOP
        if (io_.in.openLoop()) io_.out.field.seed(io_.out.pll.angle_steps);
#endif
    }
#ifdef LIBECU_BRAKE_PROFILE
    if (pwm_cancelled_ || io_.out.hall.isFaulted() || ((protection_ & NoRegen) && io_.in.openLoop()) ||
        (was_neutral ? io_.out.measured_position : hall_interface_.getPosition()) > 5) {
        parkFromCarrier();
        return;
    }
#endif
    io_.in.drive_mode = mode;
    pwm_interface_.enable(true);
    // Must follow enable(): the PWM driver ignores channel-state writes while the outputs are off.
    algorithm().onEnter();
}

#ifdef LIBECU_BRAKE_PROFILE
int BldcController::motoringSign() const noexcept {
    const auto speed = io_.out.pll.speed_steps_s;
    if (speed == Profile::PllSpeed{}) return 1;
    const int direction = io_.out.hall.motionDirection();
    const bool backwards = speed < Profile::PllSpeed{};
    if (backwards ? direction > 0 : direction < 0) return 0;
    return backwards == (io_.in.drive_mode == DriveMode::REVERSE) ? 1 : -1;
}

bool BldcController::regeneration(Current current) const noexcept {
    if (!(protection_ & NoRegen) || current == Current{}) return false;
    const int motoring = motoringSign();
    return current > Current{} ? motoring <= 0 : motoring >= 0;
}

void BldcController::suspendDrive() noexcept {
    CriticalSection lock;
    parkFromCarrier();
}

bool BldcController::coastOnThrottleRelease(const CriticalSection&) noexcept {
    if (io_.in.drive_mode > DriveMode::REVERSE || protection_ || wheelStopped()) return false;
    if (io_.in.control_mode != ControlMode::CLOSED_LOOP_TORQUE) {
        setControlMode(ControlMode::CLOSED_LOOP_TORQUE);
    }
    io_.in.target_speed_rps = {};
    io_.in.target_current = {};
    return true;
}

LIBECU_SLOW_PATH void BldcController::setDriveProtection(bool inhibited, bool service_brake, bool regen_allowed,
                                                         bool undervoltage_brake) noexcept {
    const uint8_t next = (inhibited ? Inhibit : 0) | (service_brake ? ServiceBrake : 0) |
                         (regen_allowed ? 0 : NoRegen) | (undervoltage_brake ? UndervoltageBrake : 0);
    CriticalSection lock;
    const uint8_t changed = protection_ ^ next;
    if (!changed) return;
    protection_ = next;
    if (changed & ServiceBrake) brake_from_drive_ = service_brake && io_.in.drive_mode != DriveMode::NEUTRAL;
    if (changed == ServiceBrake && !(next & ~ServiceBrake) &&
        io_.in.drive_mode <= DriveMode::REVERSE && io_.in.algorithm == DriveAlgorithm::FOC &&
        io_.in.control_mode != ControlMode::OPEN_LOOP && !wheelStopped()) {
        io_.in.braking = cold_brake_pickup_ = false;
        brake_coasting_ = !service_brake;
        speed_pi_ready_ = false;
        io_.in.control_mode = ControlMode::CLOSED_LOOP_TORQUE;
        io_.in.target_speed_rps = {};
        io_.in.target_current = {};
        ++suspension_; // Retire traction commands, keeping the live current PIs and PWM.
        return;
    }
    if ((changed & (Inhibit | ServiceBrake | UndervoltageBrake)) ||
        (!regen_allowed && (brakingRequested() || io_.in.openLoop()))) {
        parkFromCarrier();
    } else if (regeneration(io_.in.target_current) || io_.in.target_current == Current{}) {
        speed_pi_ready_ = false;
        io_.in.target_current = {};
        pi_speed_controller_.reset();
        algorithm().reset();
    }
}

LIBECU_SLOW_PATH bool BldcController::updateBraking() noexcept {
    const uint32_t epoch = suspension_;
    if (!brakingRequested()) return false;
    if ((protection_ & (Inhibit | NoRegen)) || !io_.in.is_running || pwm_cancelled_ || io_.out.hall.isFaulted()) return true;
    const auto speed = io_.out.pll.speed_steps_s;
    const bool backwards = speed < Profile::PllSpeed{};
    const bool parking = requested_mode_ == DriveMode::PARKING;
    const bool active = io_.in.braking;
    const auto previous = io_.in.target_current;
    const auto rps = divideByInteger<Speed>(numericAbs(speed), params_.num_poles * BLDC_NUM_PHASES);
    const int rpm = roundInteger(scaleInteger<Speed>(rps, 60));
    const bool low_voltage = protection_ & UndervoltageBrake;
    const bool handle = !parking && !low_voltage;
    const bool cold = io_.in.drive_mode == DriveMode::NEUTRAL;
    const Speed measured = numericAbs(io_.in.velocity_feedback_rps);
    const bool handle_moving = !wheelStopped() &&
        (!cold || (measured >= drive_brake::pickup_speed && !backwards));
    if (!(parking || low_voltage || handle_moving) || !brakeMotionValid(backwards, parking) ||
        (backwards ? previous < Current{} : previous > Current{}) || io_.out.measured_position > 5) {
        if (!cold) suspendDrive();
        return true;
    }

    Current limit, step;
    const Current service_limit = std::min(limits_.max_current, drive_brake::service_max);
    Speed reference{};
    const uint32_t sector = io_.out.hall.periodOrdinal();
    if (parking) {
        limit = drive_brake::parkingCurrent(active ? sector - parking_origin_ : 0, rpm);
        step = number_v<Current, drive_brake::parking_slew_a_s, ActiveTiming::SPEED_PI_HZ>;
    } else {
        limit = (protection_ & ServiceBrake) ? service_limit : drive_brake::undervoltage_max;
        if (low_voltage) limit = std::min(limit, scaleInteger<Current>(rps, drive_brake::undervoltage_a_per_rps));
        step = number_v<Current, drive_brake::brake_slew_a_s, ActiveTiming::SPEED_PI_HZ>;
        if (brake_bridge_limiting_)
            limit = std::min(limit, std::max(Current{}, numericAbs(previous) - step));
    }
#if LIBECU_SPEED_PI_CURRENT_CAP
    limit = std::min(limit, protection_cap_);
#endif
    auto amps = std::min(limit, numericAbs(previous) + step);
    if (handle) {
        constexpr Speed decrement = constant<Speed>(drive_brake::deceleration_rps2 / ActiveTiming::SPEED_PI_HZ);
        static_assert(decrement > Speed{});
        if (!active) pi_speed_controller_.reset();
        reference = active ? std::max(Speed{}, io_.in.target_speed_rps - decrement) : measured;
        const int saturation = io_.out.electrical.current_pi_saturation;
        // Overspeed requests a positive braking magnitude; convert to physical Iq only at publication.
        amps = numberCast<Current>(pi_speed_controller_.updateNativeBounded(
            numberCast<SpeedPi::Input>(measured - reference), backwards ? saturation : -saturation,
            numberCast<SpeedPi::Output>(service_limit), {}, numberCast<SpeedPi::Output>(amps)));
    }
    __asm__ volatile("" : : "m"(amps) : "memory");
    CriticalSection lock;
    if (epoch != suspension_ || pwm_cancelled_ || io_.out.hall.isFaulted() || io_.out.measured_position > 5 ||
        !brakeMotionValid(backwards, parking))
        return true;
    if (!active && (handle || amps > Current{})) {
        parking_origin_ = sector;
        io_.in.braking = true;
        if (cold || !handle) {
            applyDriveMode(parking ? DriveMode::PARKING : DriveMode::FORWARD);
            if (handle && !brake_from_drive_ && io_.in.braking) {
                cold_brake_us_ = time_us();
                cold_brake_pickup_ = true;
            }
        } else io_.in.drive_mode = DriveMode::FORWARD;
    }
    if (cold_brake_pickup_ && !inColdBrakePickup(time_us())) cold_brake_pickup_ = false;
    if (io_.in.braking) {
        io_.in.target_speed_rps = reference;
        io_.in.target_current = backwards ? amps : -amps;
    }
    return true;
}
#endif

void BldcController::setAccelerationRate(float rate_rps2) noexcept
{
    Speed rate{};
    if (!tryNumber(rate_rps2, rate) || rate < Speed{}) return;
    const Accumulator step = divideByInteger<Accumulator>(rate, ActiveTiming::SPEED_HZ);
    __asm__ volatile("" : : "m"(step) : "memory");
    CriticalSection cs;
    params_.acceleration_rate = rate_rps2;
    params_.deceleration_rate = rate_rps2;
    acceleration_step_ = step;
    deceleration_step_ = step;
    // limited_target_speed_ is deliberately left alone: it is where the ramp
    // has got to so far, and resetting it to the raw target would turn a change
    // of rate limit into the very step the limiter exists to prevent.
}

float BldcController::getAccelerationRate() const noexcept
{
    CriticalSection cs;
    return params_.acceleration_rate;
}

LIBECU_SLOW_PATH bool BldcController::setSpeedPi(float kp, float ki) noexcept
{
    using Pi = decltype(pi_speed_controller_);
    using Kernel = Pi::Kernel;
    Pi::Gains gains;
    if (!Pi::prepareGains(kp, ki, gains)) return false;
    __asm__ volatile("" : : "m"(gains) : "memory");

    const auto& pi = pi_speed_controller_.native();
    const auto active = [&] {
        return io_.in.drive_mode != DriveMode::NEUTRAL && !io_.in.braking && io_.in.is_running &&
               io_.in.control_mode == ControlMode::CLOSED_LOOP_VELOCITY;
    };
    const auto publish = [&](const Kernel::Accumulator* integral) {
        pi_speed_controller_.applyGains(kp, ki, gains, integral);
        params_.speed_pi.kp = kp;
        params_.speed_pi.ki = ki;
    };

    Kernel::OperatingPoint point;
    Pi::Output floor, ceiling;
    DriveMode direction;
    Speed rolling_speed{};
    {
        CriticalSection lock;
        if (!pi_speed_controller_.isConfigured()) return false;
        const auto old_kp = pi.proportionalGain();
        const bool same = gains.kp == old_kp && gains.ki == pi.integralGain();
        if (!same && active() && (pi.isSaturated() || io_.out.electrical.current_pi_saturation)) return false;
        if (gains.kp == old_kp || !active()) {
            publish(nullptr); // In particular, a no-op or Ki-only change keeps every fractional bit of I.
            return true;
        }
        direction = io_.in.drive_mode;
        point = pi.operatingPoint();
        floor = pi.integralFloor();
        ceiling = pi.integralCeiling();
        if constexpr (rolling_limit) rolling_speed = io_.in.velocity_feedback_rps;
    }
    if constexpr (rolling_limit) {
        const auto limit = rollingIntegralCeiling<Profile, motor_config::rolling_integral>(rolling_speed, limits_.max_current);
        ceiling = std::clamp(numberCast<Pi::Output>(limit), floor, ceiling);
    }
    Kernel::Accumulator integral;
    if (!Kernel::rebaseIntegral(point, gains.kp, floor, ceiling, integral)) return false;
    __asm__ volatile("" : : "m"(integral) : "memory");
    // The PI runs in SysTick. Only commit against a still-valid operating
    // point: a tick or a higher-priority park can occur during preparation.
    CriticalSection lock;
    const auto& now = pi.operatingPoint();
    if (!active() || io_.in.drive_mode != direction ||
        pi.isSaturated() || io_.out.electrical.current_pi_saturation ||
        now.error != point.error || now.output != point.output) return false;
    if (rolling_limit && io_.in.velocity_feedback_rps != rolling_speed) return false;
    publish(&integral);
    return true;
}

bool BldcController::setCurrentPi(float kp, float ki) noexcept
{
#if LIBECU_ENABLE_SIX_STEP
    using Pi = SixStepAlgorithm::CurrentPi;
    if (six_step_.isCurrentPiConfigured()) {
        Pi::Gains gains;
        if (!Pi::prepareGains(kp, ki, gains)) return false;
        __asm__ volatile("" : : "m"(gains) : "memory");
        CriticalSection cs;
        six_step_.resetCurrentPiGains(kp, ki, gains);
        params_.pi_current_regulator.kp = kp;
        params_.pi_current_regulator.ki = ki;
        return true;
    }
    // Startup may have rejected the original gains. Revalidate the rails and
    // Kb too before making a previously unconfigured regulator usable.
    PiParameters p = params_.pi_current_regulator;
    p.kp = kp;
    p.ki = ki;
    const auto native = Pi::prepareTuning(p);
    if (!native) return false;
    __asm__ volatile("" : : "m"(*native) : "memory");
    CriticalSection cs;
    six_step_.resetCurrentPi(p, *native);
    params_.pi_current_regulator.kp = kp;
    params_.pi_current_regulator.ki = ki;
    return true;
#else
    (void)kp; (void)ki;
    return false;
#endif
}

HallMonitor::Info BldcController::getHallInfo() const noexcept {
    auto snapshot = [this] {
        CriticalSection cs;
        return io_.out.hall.snapshot();
    }();
    // An interrupt-mask barrier alone does not order pure soft-float/divide
    // helpers. Consume the raw snapshot strictly after PRIMASK restoration.
    __asm__ volatile("" : "+m"(snapshot) : : "memory");
    return HallMonitor::describe(snapshot);
}

HallFault BldcController::getHallFault() const noexcept {
    // The volatile scalar latch is atomic on all supported Cortex-M targets.
    // Callers checking a larger transaction hold their own snapshot mask.
    return io_.out.hall.faultCause();
}

void BldcController::clearHallFault() noexcept {
    CriticalSection cs;
    io_.out.hall.clearFault();
#if LIBECU_HALL_PERIOD_SPEED
    hall_period_.discard();
#endif
}

bool BldcController::setHallMonitorParams(const HallMonitorParams& params) noexcept {
    HallMonitor::PreparedParameters prepared;
    if (!HallMonitor::prepareParameters(params, prepared)) return false;
    // Materialize the whole bundle before masking, including under LTO: pure
    // coefficient arithmetic must not be sunk into the publication section.
    __asm__ volatile("" : : "m"(prepared) : "memory");
    CriticalSection cs;
#if LIBECU_HALL_PERIOD_SPEED
    if (params.invalid_debounce != io_.out.hall.getParameters().invalid_debounce) hall_period_.discard();
#endif
    io_.out.hall.applyPrepared(prepared);
    return true;
}

MotorPLL::PllInfo BldcController::getPllInfo() const noexcept {
    auto state = [this] {
        CriticalSection cs;
        return io_.out.pll.nativeInfo();
    }();
    __asm__ volatile("" : "+m"(state) : : "memory");
    return MotorPLL::describe(state);
}

bool BldcController::setPllGains(float kp, float ki) noexcept {
    MotorPLL::PreparedGains prepared;
    if (!MotorPLL::prepareGains(kp, ki, prepared)) return false;
    __asm__ volatile("" : : "m"(prepared) : "memory"); // Keep coefficient calculation before the mask under LTO.
    CriticalSection cs;
    io_.out.pll.applyPrepared(prepared);
    return true;
}

void BldcController::getSpeedPiGains(float& kp, float& ki) const noexcept {
    CriticalSection cs;
    const PiParameters& configured = pi_speed_controller_.getParameters();
    kp = configured.kp;
    ki = configured.ki;
}

void BldcController::getCurrentPiGains(float& kp, float& ki) const noexcept {
#if LIBECU_ENABLE_SIX_STEP
    CriticalSection cs;
    const PiParameters& p = six_step_.getCurrentPi();
    kp = p.kp;
    ki = p.ki;
#else
    kp = ki = 0;
#endif
}

void BldcController::getPllBaseGains(float& kp, float& ki) const noexcept {
    MotorPLL::Core::Gain p, i;
    {
        CriticalSection cs;
        io_.out.pll.getNativeBaseGains(p, i);
    }
    kp = numberCast<float>(p);
    ki = numberCast<float>(i);
}

void BldcController::start() noexcept
{
    CriticalSection cs;
    if (io_.in.is_running) return;
    invalidateCurrentMonitor();
    speed_pi_ready_ = false;
    if (io_.in.control_mode == ControlMode::CLOSED_LOOP_VELOCITY) {
        pi_speed_controller_.reset();
        io_.in.target_current = {};
    }
    io_.in.is_running = true;
    velocity_ramp_needs_seed_ = true;
    synchronizeHallPosition(true);
#if LIBECU_ENABLE_OPEN_LOOP
    io_.out.field.seed(io_.out.pll.angle_steps);
#endif

    // The inverter follows the *drive mode*, not the run flag.
    //
    // This used to call enable(true) unconditionally. io_.in.drive_mode is NEUTRAL at
    // construction and gets there through the initialiser list, never through
    // setDriveMode(), so nothing had ever called enable(false) - which left all
    // six switches live from boot while the drive mode reported NEUTRAL. The
    // only way to silence it was to cycle the mode to something non-NEUTRAL and
    // back, because setDriveMode() is the sole caller of enable(false).
    //
    // Latent in six-step, where CCR=0 leaves the low side statically on: a DC
    // short across the windings, wrong but inaudible. FOC made it obvious -
    // onEnter() puts all three phases at 50 % duty, so the bridge modulates at
    // 20 kHz and can be heard.
    if (io_.in.drive_mode == DriveMode::NEUTRAL) {
        pwm_interface_.enable(false);
    } else {
        pwm_interface_.enable(true);
        // After enable(), for the reason given in setDriveMode()
        algorithm().onEnter();
    }

    // Reset target speed filters
    filtered_target_speed_ = Speed{};
    io_.in.current_speed_rps = Speed{};
    io_.in.velocity_feedback_rps = Speed{};
    limited_target_speed_ = Accumulator{};
}

void BldcController::stop() noexcept
{
    CriticalSection cs;
#ifdef LIBECU_BRAKE_PROFILE
    parkFromCarrier();
    io_.in.is_running = false;
#else
    invalidateCurrentMonitor();
    speed_pi_ready_ = false;
    io_.in.is_running = false;
    io_.in.target_current = Current{};
    algorithm().reset();
    pwm_interface_.updateNativeDutyCycle(Duty{});
#endif

    io_.in.current_speed_rps = Speed{};
    io_.in.velocity_feedback_rps = Speed{};
#if LIBECU_HALL_PERIOD_SPEED
    hall_period_.discard();
#endif
}

MeasuredDqMonitor::Path MeasuredDqMonitor::path(const BldcController& motor, Path hardware) noexcept {
    if (motor.getHallFault() != HallFault::NONE) return Path::Unavailable;
    if (motor.io().in.drive_mode == DriveMode::NEUTRAL)
        return hardware == Path::GatesOff ? Path::GatesOff : Path::Unavailable;
    if (hardware != Path::Measuring || !motor.io().in.is_running) return Path::Unavailable;
#if !LIBECU_OBSERVE_SIX_STEP_DQ
    if (!motor.io().in.usesFoc()) return Path::Unavailable;
#endif
    return Path::Measuring;
}

LIBECU_SLOW_PATH void MeasuredDqMonitor::sample(const BldcController& motor) noexcept {
    decltype(motor.measuredFilteredCurrents()) dq;
    {
        CriticalSection lock;
        const bool active = path(motor, board_path_()) == Path::Measuring;
        const bool primed = continuous_;
        continuous_ = active;
        if (!primed || !active) {
            // Require one active timer interval before counting: a just-reset
            // filter can still hold zero from before the first conducting ADC frame.
            count_ = 0;
            return;
        }
        dq = motor.measuredFilteredCurrents();
    }
    __asm__ volatile("" : "+m"(dq) : : "memory");
    const auto q20 = [](auto current) {
        using Q20 = FixedPointType<20, int32_t>;
        if constexpr (std::is_same_v<decltype(current), float>) {
            bool clipped;
            const auto raw = Q20::fromFloat(current, &clipped).raw();
            return clipped ? INT32_MIN : raw;
        } else return numberCast<Q20>(current).raw();
    };
    const Pair sample{q20(dq.d), q20(dq.q)};
    if (sample.d == INT32_MIN || sample.q == INT32_MIN) {
        invalidate();
        return;
    }
    samples_[next_] = sample;
    next_ = (next_ + 1) % window;
    if (count_ < window) ++count_;
    if (count_ < window) return;
    int64_t d = 0, q = 0;
    for (const auto& value : samples_) { d += value.d; q += value.q; }
    mean_ = {int32_t(d / window), int32_t(q / window)};
}

MeasuredDqMonitor::Pair MeasuredDqMonitor::read(const BldcController& motor, Path hardware) noexcept {
    const auto state = path(motor, hardware);
    if (state == Path::Measuring) return continuous_ && count_ == window ? mean_ : unavailable;
    invalidate();
    return state == Path::GatesOff ? Pair{} : unavailable;
}

void BldcController::synchronizeHallPosition(bool discard_tracking) noexcept
{
    const uint8_t hall = hall_interface_.getPosition();
    io_.out.measured_position = hall;
    bool changed = io_.out.pll.getHallStateRaw() != hall;
#ifdef LIBECU_BRAKE_PROFILE
    // A real Hall edge can precede its carrier tick during a moving brake handoff.
    changed = changed && io_.out.pll.speed_steps_s == Profile::PllSpeed{};
#endif
    if (hall <= 5) io_.out.pll.updateHall(hall);
    // Preserve a real PLL that is already tracking a coasting rotor.
    if (discard_tracking || changed || hall > 5) {
        io_.out.pll.reset();
#if LIBECU_HALL_PERIOD_SPEED
        hall_period_.discard();
#endif
    }
    // Also feed the Hall monitor through the normal debounced PWM path, and
    // retry an invalid sample without requiring another physical edge.
    hall_update_pending_ = true;
}

void BldcController::holdVelocityLoop() noexcept
{
    speed_pi_ready_ = false;
    pi_speed_controller_.reset();
    filtered_target_speed_ = Speed{};
    // Park the ramp at the *measured* speed rather than at zero, so that
    // re-engaging starts from where the rotor actually is - bumpless whether
    // it is standing still or still coasting.
    limited_target_speed_ = numberCast<Accumulator>(io_.in.velocity_feedback_rps);
}

void BldcController::applyAccelerationLimit(Speed target_speed) noexcept
{
    // Stage 1: LPF to smooth noisy analog input
    const Fraction alpha = limits_.target_alpha;
    if (alpha > Fraction{} && alpha < number_v<Fraction, 1>) {
        filtered_target_speed_ += multiplyTo<Speed>(alpha, target_speed - filtered_target_speed_);
    } else {
        filtered_target_speed_ = target_speed;
    }

    // Stage 2: Slew rate limiter
    const Accumulator target = numberCast<Accumulator>(filtered_target_speed_);
    const Accumulator speed_diff = target - limited_target_speed_;
    const Accumulator max_change = speed_diff < Accumulator{} ? deceleration_step_ : acceleration_step_;

    if (max_change <= Accumulator{} || numericAbs(speed_diff) <= max_change) {
        limited_target_speed_ = target;
    } else if (speed_diff > Accumulator{}) {
        limited_target_speed_ += max_change;
    } else {
        limited_target_speed_ -= max_change;
    }

}

void BldcController::hallEdgeInterruptHandler() noexcept {
    hallSensorInterruptHandler();
#if LIBECU_HALL_PERIOD_SPEED
    const uint32_t stamp = time_us();
    uint8_t sector = hall_interface_.getPosition();
    const uint32_t ordinal = io_.out.hall.tagPeriodEdge(sector);
    hall_period_.capture(stamp, sector, ordinal);
#endif
}

LIBECU_HOT_LOOP void BldcController::hallSensorInterruptHandler() noexcept
{
    // Coalesce Hall events until the next PWM frame. This does not
    // guarantee a minimum settling time: an edge can arrive immediately before it.
    // Input pulse rejection belongs to the board's Hall acquisition path.
    hall_update_pending_ = true;
}

#if defined(LIBECU_PWM_DEADLINE_ONLY) && LIBECU_PWM_DEADLINE_ONLY
[[gnu::always_inline]] inline
#else
LIBECU_HOT_LOOP
#endif
void BldcController::observeHall(bool guard_active, uint8_t position) noexcept {
    // Age Hall health once per PWM frame even without a new edge.
    io_.out.hall.tick(guard_active);
    bool read = hall_update_pending_;
#ifdef LIBECU_BRAKE_PROFILE
    read = read || (position != HALL_NOT_SAMPLED && position != io_.out.measured_position);
#endif
    if (read) {
        hall_update_pending_ = false;
        // Share one decoded sample between the health monitor and the PLL.
        // This alone does not qualify a raw GPIO transition as stable.
        const uint8_t hall_state = position == HALL_NOT_SAMPLED ? hall_interface_.getPosition() : position;
        io_.out.hall.onPosition(hall_state, guard_active);
        if (hall_state <= 5) {
            io_.out.measured_position = hall_state;
            io_.out.pll.updateHall(hall_state);
        } else {
#ifdef LIBECU_BRAKE_PROFILE
            io_.out.measured_position = hall_state;
#endif
            // Recheck an illegal GPIO code on the next PWM tick.
            // A brief glitch must not look continuously illegal merely because
            // no further filtered Hall edge arrives during the hold timer.
            hall_update_pending_ = true;
        }
    }
}

LIBECU_HOT_LOOP bool BldcController::pwmInterruptHandler() noexcept {
    return adc_interface_ && pwmInterruptHandler(*adc_interface_, pwm_interface_);
}

LIBECU_DEADLINE_CODE("track_rotor") LIBECU_HOT_LOOP
void BldcController::trackRotor(uint8_t position) noexcept {
    const auto& in = io_.in;
    auto& out = io_.out;
#ifdef LIBECU_BRAKE_PROFILE
    observeHall(in.is_running && (requested_mode_ != DriveMode::NEUTRAL ||
                (protection_ & (ServiceBrake | UndervoltageBrake))), position);
#else
    observeHall(!in.openLoop() && in.drive_mode != DriveMode::NEUTRAL && in.is_running, position);
#endif
    recordLoopStage(LoopStage::Hall);
    out.pll.updateTick();
#if LIBECU_ENABLE_OPEN_LOOP
    if (in.openLoop()) {
        if (in.is_running) out.field.advance(in.drive_mode, in.field_rate);
#if LIBECU_ENABLE_SIX_STEP
        out.electrical.target_position = out.field.step(in.drive_mode, params_.useInverseCommTable);
#endif
    }
#if LIBECU_ENABLE_SIX_STEP
    else
#endif
#endif
#if LIBECU_ENABLE_SIX_STEP
        out.electrical.target_position = out.pll.getNextHall(in.drive_mode);
#endif
    recordLoopStage(LoopStage::Pll);
}

} // namespace libecu
