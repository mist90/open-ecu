/**
 * @file main.cpp
 * @brief ECU application entry point
 *
 * Platform independent by construction: every hardware detail is reached
 * through libecu::Board (board.hpp) and every motor detail through
 * motor_config.hpp. Adding a target means adding a port that implements
 * libecu::createBoard(), not editing this file.
 */

#include "../include/board.hpp"
#include "../include/bldc_controller.hpp"
#include "../include/command_processor.hpp"
#include "../include/critical_section.hpp"
#include "../include/current_loop_tuning.hpp"
#include "../include/motor_config.hpp"
#include <algorithm>

namespace {

/**
 * @brief Assemble the motor control parameters
 *
 * Motor properties come from motor_config.hpp; loop rates and the DC link
 * voltage come from the board, because those are the numbers that change when
 * the same motor is driven by different hardware.
 */
libecu::MotorControlParams makeMotorParams(const libecu::BoardInfo& board_info) noexcept
{
    libecu::MotorControlParams motor_params{};
    motor_params.num_poles = BLDC_NUM_POLES;
    motor_params.max_duty_cycle = board_info.max_duty_cycle;
    motor_params.max_current = std::min(board_info.max_drive_current_a, BLDC_MAX_CURRENT);
    motor_params.min_current = BLDC_MIN_CURRENT;
    motor_params.max_voltage = board_info.max_bus_voltage;
    motor_params.max_temperature_c = BLDC_MAX_TEMPERATURE;
    motor_params.max_speed_rps = BLDC_MAX_SPEED;
    motor_params.acceleration_rate = BLDC_MAX_ACCELERATION;  // RPS/s
    motor_params.deceleration_rate = BLDC_MAX_DECELERATION;
    motor_params.shape_velocity_error = libecu::motor_config::velocity_error_band_rps > 0;
    motor_params.target_speed_lpf_alpha = libecu::motor_config::target_speed_alpha;
    motor_params.measured_speed_lpf_alpha = libecu::motor_config::measured_speed_alpha;
    motor_params.measured_current_lpf_alpha = libecu::motor_config::measured_current_alpha;
    // Demagnetisation blanking: the current reading settles to its noise floor
    // about nine PWM cycles after a commutation on this motor. Six covers the
    // bulk of the transient without holding the duty for much of a short sector.
    motor_params.current_blanking_cycles = libecu::motor_config::commutation_blanking_cycles;
    motor_params.speed_pi = {libecu::motor_config::speed_pi_kp, libecu::motor_config::speed_pi_ki};
    motor_params.speed_pi.integral_max = std::min(board_info.max_drive_current_a,
                                                 libecu::motor_config::speed_integral_max_a);
    motor_params.speed_pi.integral_min = libecu::motor_config::speed_integral_min_a;
    motor_params.speed_pi.kb = libecu::motor_config::speed_anti_windup;

#if LIBECU_ENABLE_SIX_STEP
    // Current-loop PI from the electrical model: kp = 2*L*w_c/Vbus,
    // ki = 2*R*w_c/Vbus, which places the PI zero on the plant pole (Ti = L/R)
    // and puts the crossover at BLDC_ILOOP_BW_HZ. The motor configuration can
    // instead select independently tuned six-step gains; an unusable model
    // also falls back to those gains.
    {
        libecu::CurrentLoopModel iloop;
        iloop.l_phase_h    = BLDC_L_PHASE_H;
        iloop.r_phase_ohm  = BLDC_R_PHASE_OHM;
        iloop.bus_voltage  = board_info.nominal_bus_voltage;
        iloop.bandwidth_hz = BLDC_ILOOP_BW_HZ;
        libecu::PiParameters ip = BLDC_SIX_STEP_USE_MOTOR_MODEL
                               ? libecu::tuneCurrentPi(iloop) : libecu::PiParameters{};
        if (ip.kp <= 0.0f) {
            ip.kp = BLDC_CURRENT_FALLBACK_KP;
            ip.ki = BLDC_CURRENT_FALLBACK_KI;
        }
        motor_params.pi_current_regulator = ip;
    }
    motor_params.pi_current_regulator.min_output = 0.0f;
    motor_params.pi_current_regulator.max_output = 1.0f;
    motor_params.pi_current_regulator.integral_max = 1.0f;
    motor_params.pi_current_regulator.integral_min = 0.0f;
    motor_params.pi_current_regulator.kb = libecu::motor_config::six_step_anti_windup;
#endif
    motor_params.useInverseCommTable = BLDC_INVERTION;

    // ---- FOC ---------------------------------------------------------------
    motor_params.algorithm = BLDC_START_WITH_FOC
                           ? libecu::DriveAlgorithm::FOC : libecu::DriveAlgorithm::SIX_STEP;

    motor_params.foc.max_modulation = board_info.max_modulation;
    motor_params.foc.max_duty_cycle = motor_params.max_duty_cycle;
    motor_params.foc.low_side_clamped_pwm = board_info.low_side_clamped_pwm;
    motor_params.foc.angle_offset_rad =
        (BLDC_FOC_ANGLE_OFFSET_DEG / 60.0f) * libecu::FOC_RAD_PER_STEP;
    motor_params.foc.id_target = 0.0f;   // surface-magnet rotor: no reluctance to exploit
    // Cross-coupling and back-EMF feed-forward stays off for bring-up. A wrong
    // feed-forward is harder to diagnose than none; enable it once the plain
    // loops are known good.
    motor_params.foc.use_decoupling = false;
    motor_params.foc.l_phase_h = BLDC_L_PHASE_H;
    // ke is in V.s/rad_e, which is exactly the flux linkage the q-axis
    // feed-forward needs.
    motor_params.foc.flux_linkage_wb = BLDC_KE_V_S_PER_RAD_E;
    motor_params.foc.anti_windup_kb = libecu::motor_config::foc_anti_windup;
    motor_params.foc.current_filter_order = board_info.current_feedback_filter_hz > 0.0f
        ? libecu::CurrentFilterOrder::FIRST_ORDER : libecu::CurrentFilterOrder::OFF;
    motor_params.foc.current_filter_cutoff_hz = board_info.current_feedback_filter_hz;

    motor_params.foc_current_regulator = {libecu::motor_config::foc_d_current_pi,
                                          libecu::motor_config::foc_q_current_pi};

    return motor_params;
}

} // namespace

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{
    libecu::Board& board = libecu::createBoard();

    if (!board.initialize()) {
        board.fail();
    }

    libecu::MotorControlParams motor_params = makeMotorParams(board.info());
#ifdef THROTTLE_BRAKE_CONTROL
    using NativeDuty = libecu::ActiveNumericProfile::Duty;
    using NativeSpeed = libecu::ActiveNumericProfile::Speed;
    constexpr NativeDuty native_deadband = libecu::constant<NativeDuty>(libecu::throttle_deadband);
    const NativeSpeed native_max_speed = libecu::numberCast<NativeSpeed>(motor_params.max_speed_rps);
#endif

    static libecu::BldcController motor_controller(
        board.pwm(), board.hall(), motor_params, board.adc());

    if (!motor_controller.setHallMonitorParams(libecu::HallMonitor::defaultParameters()) ||
        !motor_controller.setPllGains(BLDC_PLL_KP, BLDC_PLL_KI)) {
        board.fail();
    }

    if (!motor_controller.initialize()) {
        board.fail();
    }

#if defined(THROTTLE_BRAKE_CONTROL) && defined(LIBECU_BRAKE_PROFILE)
    libecu::drive_brake::ManualThrottleGate gate{motor_controller.driveSuspension(),
                                                  motor_controller.driveProtectionActive()};
    const auto update_manual = [&]() noexcept {
        const uint32_t sampled = motor_controller.driveSuspension();
        NativeDuty throttle{};
        bool valid = board.readManualThrottle(throttle);
        const bool idle = throttle <= native_deadband;
        libecu::BldcController::PreparedTargetSpeed speed;
        if (valid && !idle) {
            const auto target = libecu::multiplyTo<NativeSpeed>(throttle - native_deadband, native_max_speed);
            valid = motor_controller.prepareNativeTargetSpeed(target, speed);
        }

        libecu::CriticalSection lock;
        const auto suspension = motor_controller.driveSuspension();
        const auto requested = motor_controller.getDriveMode();
        const bool blocked = motor_controller.driveProtectionActive() || requested == libecu::DriveMode::PARKING;
        const bool brake = !blocked && valid && board.brakeEngaged();
        const bool accepted = gate.accept(sampled, suspension, valid && !blocked && !brake, idle);
        if (blocked) return;
        if (brake) {
            if (!motor_controller.coastOnThrottleRelease(lock) &&
                motor_controller.getEffectiveDriveMode() != libecu::DriveMode::NEUTRAL) motor_controller.suspendDrive();
            return;
        }
        if (!accepted) {
            if (motor_controller.getEffectiveDriveMode() != libecu::DriveMode::NEUTRAL) motor_controller.suspendDrive();
            return;
        }
        if (idle && motor_controller.coastOnThrottleRelease(lock)) return;
        if (motor_controller.io().in.control_mode != libecu::ControlMode::CLOSED_LOOP_VELOCITY)
            motor_controller.setControlMode(libecu::ControlMode::CLOSED_LOOP_VELOCITY);
        const auto wanted = idle ? libecu::DriveMode::NEUTRAL : libecu::DriveMode::FORWARD;
        if (requested != wanted || motor_controller.getEffectiveDriveMode() != wanted)
            motor_controller.setDriveMode(wanted);
        if (!idle) motor_controller.commitNativeTargetSpeed(speed, lock);
        if (idle) gate.suspension = motor_controller.driveSuspension(); // A deliberate idle can itself gate off.
    };
#endif
    libecu::CommandProcessor& console = board.createConsole(motor_controller);

    if (!board.startCurrentLoop(motor_controller, console)) {
        board.fail();
    }

    motor_controller.start();

    if (!board.startControlLoop()) {
        board.fail();
    }

    console.onStarted();
    while (1) {
        // motor control loop
        if (board.takeControlTick()) {
            board.samplePhaseGains(motor_controller.phaseGains());
#if defined(THROTTLE_BRAKE_CONTROL) && defined(LIBECU_BRAKE_PROFILE)
            update_manual();
#elif defined(THROTTLE_BRAKE_CONTROL)
            const libecu::ControlMode control_mode = motor_controller.io().in.control_mode;
            // Reads the throttle sampled during the last control tick, not the
            // hardware. The board port owns ADC scheduling, including any
            // sharing with the NTC. See Board::readThrottle().
            //
            // Taken once per tick, normalised, and scaled below into the
            // speed demand.
            const NativeDuty throttle = board.readNativeThrottle();

            // The throttle is a velocity demand, so the controller is held in
            // closed-loop velocity for as long as this input owns the drive -
            // including back out of any mode set by commands. setControlMode()
            // ignores a no-op itself; reading only the mode avoids converting
            // a full status snapshot or entering a critical section.
            if (control_mode != libecu::ControlMode::CLOSED_LOOP_VELOCITY) {
                motor_controller.setControlMode(libecu::ControlMode::CLOSED_LOOP_VELOCITY);
            }

            // A closed throttle parks the drive rather than holding a zero
            // setpoint with the bridge live; anything past the dead-band
            // engages it forward.
            //
            // Edge-triggered against the controller's own mode, because
            // setDriveMode() is not idempotent: the non-NEUTRAL path runs
            // algorithm().onEnter(), which under FOC re-arms all three phases
            // at 50 % duty. Calling it every tick would keep resetting the
            // loop it is supposed to be driving.
            const libecu::DriveMode wanted = (throttle <= native_deadband)
                                                 ? libecu::DriveMode::NEUTRAL
                                                 : libecu::DriveMode::FORWARD;
            if (motor_controller.getDriveMode() != wanted) {
                motor_controller.setDriveMode(wanted);
            }

            if (wanted != libecu::DriveMode::NEUTRAL) {
                if (board.brakeEngaged()) {
                    motor_controller.brakeToZeroSpeed();
                } else {
                    const NativeDuty demand = throttle - native_deadband;
                    motor_controller.setNativeTargetSpeed(libecu::multiplyTo<NativeSpeed>(demand, native_max_speed));
                }
            } else {
                motor_controller.setNativeTargetSpeed(NativeSpeed{});
            }
#endif

            console.onControlTick();
        }

        console.process();
        console.processOutput();
    }
}
