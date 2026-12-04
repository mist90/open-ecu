/**
 * @file bldc_controller.hpp
 * @brief High-level BLDC motor controller integrating all components
 */

#ifndef LIBECU_BLDC_CONTROLLER_HPP
#define LIBECU_BLDC_CONTROLLER_HPP

#include <cstddef>
#include <cstdint>
#include <array>

#include "pwm_interface.hpp"
#include "hall_interface.hpp"
#include "adc_interface.hpp"
#include "motor_algorithm.hpp"
#include "foc_algorithm.hpp"
#include "pi_float_interface.hpp"
#include "ecu_config.hpp"
#include "motor_config.hpp"
#include "motor_pll.hpp"
#include "motor_io.hpp"
#if LIBECU_ENABLE_SIX_STEP
#include "six_step_algorithm.hpp"
#endif
#include "current_loop_tuning.hpp"
#include "hall_monitor.hpp"
#include "hall_period_speed.hpp"
#include "measured_dq_monitor.hpp"

namespace libecu {
class CriticalSection;

/**
 * @brief Motor control parameters
 */
struct MotorControlParams {
    /**
     * @brief Number of motor poles
     *
     * There are `num_poles / 2` electrical revolutions per mechanical one and
     * 6 commutation steps per electrical revolution, so the conversion the
     * whole controller uses is `steps_per_mech_rev = num_poles * 3`.
     *
     * Moved here from CommutationController, which no longer exists.
     */
    uint8_t num_poles;
    float max_duty_cycle;     ///< Maximum duty cycle (0.0 to 1.0)
    float max_current;        ///< Maximum motor current (A)
    float min_current;        ///< Minimum negative current (A)
    float max_voltage;        ///< Maximum bus voltage (V), in case of overvoltage (it means battery damage and recuperation) ECU goes to NEUTRAL mode.

    /**
     * @brief Thermal cut-out, degrees Celsius
     *
     * Above this the drive goes to NEUTRAL, the same way over-voltage does.
     * The bridge stays off while hot. Cooling releases this inhibit but does
     * not restore the old traction command or change the requested mode.
     *
     * Checked against AdcInterface::readTemperature(), which returns
     * TEMPERATURE_INVALID_C when the NTC reads open - that never trips, so a
     * disconnected sensor removes the protection silently. See
     * convertAdcToTemperature() for why the divider cannot tell "open" from
     * "cold". 0 or negative falls back to 100 C.
     */
    float max_temperature_c;
    float max_speed_rps;      ///< Maximum speed in RPS
    float acceleration_rate;  ///< Acceleration rate (RPS/s), 0 = disabled
    float target_speed_lpf_alpha; ///< LPF alpha for target speed (0.0-1.0), 0 = disabled, 1.0 = no filtering
    float measured_speed_lpf_alpha; ///< LPF alpha for target speed (0.0-1.0), 0 = disabled, 1.0 = no filtering
    /**
     * LPF alpha for the *reported* measured current, applied per PWM cycle.
     *
     * The raw current is one current-frame value per PWM cycle of a chopped waveform, so
     * reading it at the 100 Hz telemetry rate aliases badly - consecutive +TM
     * lines can differ by an amp with nothing actually changing. This filter
     * only affects what is reported; the control loop and the +OSC capture keep
     * using the raw value.
     *
     * 0.005 at 20 kHz is a 10 ms time constant, matched to the telemetry period.
     * 0 or 1 disables it.
     */
    float measured_current_lpf_alpha;

    /**
     * @brief PWM cycles to blank the current measurement for after a commutation
     *
     * For the first cycles after the phases change, the outgoing phase is still
     * freewheeling through the body diodes, so the shunt of the nominal DOWN
     * phase is not carrying the phase current. Those samples are wrong by up to
     * an amp, and handing them to the current PI turns a measurement artefact
     * into real duty modulation - which is torque ripple the motor can be heard
     * and felt making. During the blanking window the duty is held and the PI
     * is not updated, so the integrator cannot wind up on the bad samples.
     *
     * 0 disables blanking.
     */
    uint8_t current_blanking_cycles;
    bool useInverseCommTable; ///< Use inverse six-step commutation table
    PiParameters speed_pi; ///< Velocity PI, outputs current in amperes
    PiParameters pi_current_regulator; ///< Six-step current PI, outputs duty

    /**
     * @brief Which electrical algorithm the drive starts in
     *
     * SIX_STEP is the default because it is the mode with years of bench time
     * behind it; FOC is selected at runtime with AT+ALGO.
     */
    DriveAlgorithm algorithm;

    /// @brief FOC modulation limits, angle offset and feed-forward configuration
    FocParams foc;

    /**
     * @brief d/q current regulator gains for FOC (output in volts)
     *
     * Only kp and ki are used. These are NOT the same numbers as
     * pi_current_regulator: that one outputs duty and sees two phases in
     * series, this one outputs volts and sees one. Use tuneFocCurrentPi().
     */
    FocAlgorithm::CurrentPiTuning foc_current_regulator;
    bool shape_velocity_error = false; ///< Apply the motor's transient-error calibration in velocity mode.
    bool schedule_speed_pi = false; ///< Use the motor's speed-dependent gains until an explicit setSpeedPi().
    float max_brake_current = 0.0f; ///< Independent braking rating in A; 0 uses max_current.
    bool suspend_on_invalid_hall = false; ///< Suspend closed-loop traction on a single invalid sample.
};

/**
 * @brief High-level BLDC motor controller
 */
class BldcController {
public:
    using Profile = ActiveNumericProfile;
    using Current = Profile::Current;
    using Voltage = Profile::Voltage;
    using Speed = Profile::Speed;
    using Duty = Profile::Duty;
    using Fraction = Profile::Fraction;
    using Temperature = Profile::Temperature;
    using Accumulator = Profile::Accumulator;

    /** @brief Controller-bound rate command; default construction is invalid. */
    class PreparedTargetSpeed {
    public:
        PreparedTargetSpeed() noexcept = default;
    private:
        friend class BldcController;
        const BldcController* owner_ = nullptr;
        Speed limited_speed_{};
#if LIBECU_ENABLE_OPEN_LOOP
        MotorField::PreparedRate rate_{};
#endif
    };

    /**
     * @brief Constructor
     * @param pwm_interface PWM interface
     * @param hall_interface Hall sensor interface
     * @param params Motor and regulator parameters
     * @param adc_interface Current acquisition; without it the generic PWM handler does no work
     */
    BldcController(
        PwmInterface& pwm_interface,
        HallInterface& hall_interface,
        const MotorControlParams& params,
        AdcInterface* adc_interface = nullptr
    ) noexcept;

    /**
     * @brief Initialize motor controller
     * @return true if initialization successful
     */
    bool initialize() noexcept;

    /**
     * @brief Run the slow service tick: sample speed, update the ramp and limits, then take one speed PI step.
     */
    void update() noexcept;
    /** @brief Take one intermediate speed PI step. Same SysTick owner as update(); never call both on one tick.
     * Uses the last slow sample and ceilings; without a valid velocity command there is no work. */
    void updateSpeedPi() noexcept;
    /** Read both measurement filter states under the caller's short snapshot lock. */
    auto measuredFilteredCurrents() const noexcept { return foc_.measuredFilteredCurrents(); }
    /** Attach a board-owned monitor before enabling the 100 Hz control timer. */
    void attachCurrentMonitor(MeasuredDqMonitor& monitor) noexcept { current_monitor_ = &monitor; }
#if LIBECU_SPEED_PI_CURRENT_CAP
    /** Speed-tick owner: reduce the allowed magnitude of Iq* under overload, recover on release. */
    void updateProtectionCap(bool limiting) noexcept;
#endif

    /**
     * @brief Set mechanical-RPS demand for velocity control or the open-loop field
     * @param speed_rps Target speed in RPS
     */
    void setTargetSpeed(float speed_rps) noexcept;
    /** @brief Set a native throttle/speed-loop request without float conversion. */
    void setNativeTargetSpeed(Speed speed_rps) noexcept;
    /** @brief Physical brake: discard a positive request/ramp immediately, then regulate zero speed. */
    void brakeToZeroSpeed() noexcept;

    /**
     * @brief Clamp and convert a demand without masking interrupts or reading live drive state
     *
     * Motor poles and speed limit are immutable, so a successful command may be
     * cached across gain/mode changes. Preparation neither enables nor changes the drive.
     * @param speed_rps Native mechanical RPS
     * @param prepared Controller-bound output; invalidated on failure
     * @return true for a valid demand (including a representable DDS rate when open loop is enabled)
     */
    bool prepareNativeTargetSpeed(Speed speed_rps, PreparedTargetSpeed& prepared) const noexcept;

    /**
     * @brief Atomically publish a prepared rate and target, preserving the current phase
     * @param prepared Command produced by this controller
     * @return false for an invalid/foreign command or while traction is suspended or overridden
     */
    bool commitNativeTargetSpeed(const PreparedTargetSpeed& prepared) noexcept;
    /**
     * @brief Publish inside an existing safety transaction without nesting the mask
     * @param guard Live guard owned by the caller for the entire call
     */
    bool commitNativeTargetSpeed(const PreparedTargetSpeed& prepared, const CriticalSection& guard) noexcept;

    /**
     * @brief Set target current for torque control
     * @param current_a Target current in Amperes (min_current to max_current)
     *                  Clamped to [min_current, max_current] range
     */
    void setCurrent(float current_a) noexcept;

    /**
     * @brief Set control mode (mechanical/commutation strategy)
     * @param mode Control mode
     * @return false if the selected build or active drive permissions do not support the mode.
     */
    bool setControlMode(ControlMode mode) noexcept;

    /**
     * @brief Select the electrical algorithm (six-step or FOC)
     *
     * Switching hands the bridge over: the outgoing algorithm's state is
     * cleared and the incoming one's onEnter() runs, which is what puts the
     * inverter into the switching configuration that algorithm assumes. Safe
     * to call while running, but it is a discontinuity in the applied voltage
     * - do it at standstill or in NEUTRAL unless you are deliberately testing
     * the transition.
     *
     * @param algorithm SIX_STEP or FOC
     * @return false for an unknown or disabled algorithm, without changing the drive.
     */
    bool setAlgorithm(DriveAlgorithm algorithm) noexcept;

    /// @brief Electrical algorithm selected for traction; a protective brake always uses FOC.
    DriveAlgorithm getAlgorithm() const noexcept;
    /** @brief Next active FOC's discarded phase, or -1 for other modes.
     *  @note Read under current-ISR ownership, before pwmInterruptHandler().
     */
    int currentReconstructedPhase() const noexcept {
        return io_.in.usesFoc() && io_.in.drive_mode != DriveMode::NEUTRAL
            ? int(foc_.reconstructedPhase()) : -1;
    }
    /** @brief Set this current frame's FOC reconstruction choice without changing its raw samples.
     *  @return false outside active FOC or for a phase outside U/V/W (0/1/2).
     *  @note Caller qualifies both retained phases and owns the serialized current ISR.
     *        Call immediately before pwmInterruptHandler();
     *        if the frame is aborted, park/reset the drive.
     */
    bool setCurrentReconstructedPhase(unsigned phase) noexcept {
        return io_.in.usesFoc() && io_.in.drive_mode != DriveMode::NEUTRAL &&
               foc_.setNextReconstructedPhase(phase);
    }

    /**
     * @brief Set the FOC d-axis gains and retain the calibrated q:d ratios.
     * @param kp Proportional gain (V/A)
     * @param ki Integral gain (V/A/s)
     */
    bool setFocCurrentPi(float kp, float ki) noexcept;

    /// @brief Get the d-axis gains reported by the two-value AT query.
    void getFocCurrentPi(float& kp, float& ki) const noexcept;

    /**
     * @brief Set the FOC electrical angle offset
     *
     * The offset between the PLL's Hall-derived step angle and the rotor d
     * axis. Default is -60 electrical degrees; see the derivation in
     * foc_algorithm.hpp. Expect to trim this on the bench.
     *
     * @param degrees_e Offset in electrical degrees
     */
    bool setFocAngleOffsetDeg(float degrees_e) noexcept;

    /// @brief Get the FOC electrical angle offset, in electrical degrees
    float getFocAngleOffsetDeg() const noexcept;

    /**
     * @brief Request a drive mode; the bridge remains subject to braking and protection.
     * @param mode FORWARD, REVERSE, NEUTRAL or motion-dependent PARKING
     */
    void setDriveMode(DriveMode mode) noexcept;

    /**
     * @brief Set the target-speed slew rate limit
     *
     * Applies to the velocity command only - it is the rate at which the
     * *setpoint* is allowed to move, not a torque limit, so it does nothing in
     * TORQUE or OPEN_LOOP mode. Defaults to BLDC_MAX_ACCELERATION.
     *
     * Worth keeping below what the PLL can follow: the steady-state tracking
     * error during a ramp is alpha/ki steps, and past 1.5 steps the commutation
     * lead goes negative. See the tuning notes under AT+PLLID.
     *
     * @param rate_rps2 Rate in RPS per second, 0 disables the limiter
     */
    void setAccelerationRate(float rate_rps2) noexcept;

    /// @brief Get the target-speed slew rate limit (RPS/s), 0 = disabled
    float getAccelerationRate() const noexcept;

    /**
     * @brief Set speed PI controller gains (kp, ki)
     * @param kp Proportional gain
     * @param ki Integral gain
     *
     * Foreground setter for the velocity loop. Preserves the last
     * command at the last sampled error, error history, and output/integral
     * limits. Normal integration continues on the next speed tick.
     * An accepted write selects constant gains, including when they match the current schedule point.
     * @return false without changing the tuning if it is unrepresentable or a
     * live bumpless transfer is unavailable (saturation, integral limit or
     * changed operating point); the caller may retry on a later tick.
     */
    bool setSpeedPi(float kp, float ki) noexcept;

    /**
     * @brief Set current PI controller gains (kp, ki)
     * @param kp Proportional gain
     * @param ki Integral gain
     *
     * Preserves existing output limits.
     * @return false if six-step is disabled or the selected numerical profile cannot represent the tuning
     */
    bool setCurrentPi(float kp, float ki) noexcept;

    /**
     * @brief Get PLL internal state snapshot (for telemetry)
     * @return PllInfo struct snapshot, taken atomically under CriticalSection
     */
    MotorPLL::PllInfo getPllInfo() const noexcept;

    /**
     * @brief Hall sensor health snapshot
     *
     * The monitor latches; clear it with clearHallFault() once the wiring has
     * been dealt with.
     */
    HallMonitor::Info getHallInfo() const noexcept;

    /// @brief Atomic Hall fault only, without telemetry conversion or floating-point work
    HallFault getHallFault() const noexcept;

    /// @brief Release a latched Hall fault
    void clearHallFault() noexcept;

    /// @brief Configure the Hall health monitor
    bool setHallMonitorParams(const HallMonitorParams& params) noexcept;

    /**
     * @brief Set PLL base PI gains (kp_base, ki_base)
     * @param kp Base proportional gain
     * @param ki Base integral gain
     */
    bool setPllGains(float kp, float ki) noexcept;

    /**
     * @brief Get the requested drive mode, including while the bridge is off
     * @return Last selected FORWARD, REVERSE, NEUTRAL or PARKING
     */
    // One volatile scalar load is atomic on supported Cortex-M targets. Keep
    // this in the caller's optimization domain, including size-optimized code.
    DriveMode getDriveMode() const noexcept { return requested_mode_; }
    /** @brief Execution mode; NEUTRAL while suspended or coasting in PARKING. */
    DriveMode getEffectiveDriveMode() const noexcept { return io_.in.drive_mode; }
    /** @brief A gate-off or brake handover invalidates previously sampled traction inputs. */
    uint32_t driveSuspension() const noexcept { return suspension_; }
    /** @brief Whether an inhibit or service brake is overriding ordinary traction. */
    bool driveProtectionActive() const noexcept {
        return (protection_ & (stop_flags | brake_flags)) || service_brake_requested_ || manual_brake_requested_;
    }
    /** @brief Gate off and discard all setpoints, retaining the requested mode. */
    void suspendDrive() noexcept;
    /** @brief Publish the board's independent drive and braking permissions in one transaction. */
    void setDriveProtection(bool inhibited, bool service_brake, bool regen_allowed,
                            bool undervoltage_brake = false) noexcept;
    /** @brief Submit the manual contact; the speed tick applies it independently of the board brake. */
    void setManualBrake(bool engaged) noexcept { manual_brake_requested_ = engaged; }
    /** @brief Keep a moving bridge at zero torque on throttle release; caller holds the lock. */
    bool coastOnThrottleRelease(const CriticalSection&) noexcept;
    /** @brief First 12 ms after the service brake enabled a previously unpowered wheel. */
    bool inColdBrakePickup(uint32_t now_us) const noexcept {
        return cold_brake_pickup_ && uint32_t(now_us - cold_brake_us_) < 12000u;
    }
    /** @brief Publish whether the board's DC-link regeneration limit has been exceeded. */
    void setBrakeBridgeLimiting(bool limiting) noexcept { brake_bridge_limiting_ = limiting; }
    /** @brief Publish measured, filtered DC-link current in amperes; negative current is regeneration. */
    void setBrakeBridgeCurrent(Current amps) noexcept { setBrakeBridgeLimiting(amps < number_v<Current, -18>); }
    /** @brief Publish a calibrated temperature in degrees Celsius and apply its configured cut-out. */
    void setBoardTemperature(Temperature c) noexcept;

    /**
     * @brief Get the effective speed PI gains (last sampled pair while scheduling)
     * @param kp Output: proportional gain
     * @param ki Output: integral gain
     */
    void getSpeedPiGains(float& kp, float& ki) const noexcept;

    /**
     * @brief Get current PI controller gains
     * @param kp Output: proportional gain
     * @param ki Output: integral gain
     */
    void getCurrentPiGains(float& kp, float& ki) const noexcept;

    /**
     * @brief Get PLL base PI gains
     * @param kp Output: base proportional gain
     * @param ki Output: base integral gain
     */
    void getPllBaseGains(float& kp, float& ki) const noexcept;

    /**
     * @brief Start motor
     */
    void start() noexcept;

    /**
     * @brief Stop motor
     */
    void stop() noexcept;

    /** @brief Live native I/O; read after PWM completion or under a reader's CriticalSection. */
    const MotorIo& io() const noexcept { return io_; }

    /**
     * @brief Get motor control parameters (configured limits)
     * @return Reference to the parameters the controller was configured with
     */
    const MotorControlParams& getParams() const noexcept { return params_; }

    void hallSensorInterruptHandler() noexcept;
    /** @brief Physical Hall EXTI/capture only; synthetic carrier notifications still use hallSensorInterruptHandler. */
    void hallEdgeInterruptHandler() noexcept;

    /**
     * @brief Process one qualified current frame at ActiveTiming::CURRENT_HZ.
     * The port calls this once per PWM period after capture and protection,
     * regardless of the acquisition mechanism or number of samples in the frame.
     * Currents and the separately cached bus voltage must be ready to read.
     */
    bool pwmInterruptHandler() noexcept;
#if defined(LIBECU_PWM_BUS_LOOKAHEAD) && LIBECU_PWM_BUS_LOOKAHEAD
    /** @brief Prepare exact normalization for an available auxiliary DMA result outside the PWM IRQ. */
    void prepareFocBus(typename Profile::Voltage voltage) noexcept { foc_.prepareBus(voltage); }
#endif
    /** @brief Same single PWM tick with statically bound drivers. An exclusive
     * carrier can commit directly to its preloads and pass the decoded Hall
     * sector sampled at entry (0xff is invalid). */
    static constexpr uint8_t HALL_NOT_SAMPLED = 0xfe;
    template<class Adc, class Pwm>
    bool pwmInterruptHandler(Adc& adc, Pwm& pwm, uint8_t hall = HALL_NOT_SAMPLED) noexcept;
    /** A protection IRQ can cancel this tick without touching rotor or command state. */
    void cancelPwmTick() noexcept { pwm_cancelled_ = true; }
    void parkFromCarrier() noexcept;

private:
    /// @brief The algorithm currently selected, never null
#if LIBECU_ENABLE_SIX_STEP
    MotorAlgorithm& algorithm() noexcept;
#else
    FocAlgorithm& algorithm() noexcept { return foc_; }
#endif

    // Component references
    PwmInterface& pwm_interface_;
    HallInterface& hall_interface_;
    AdcInterface* adc_interface_;

    // Owned components
    MotorIo io_;
    volatile bool pwm_cancelled_ = false; // Only BRK can preempt the carrier.
    using SpeedPi = PiFloatInterface<ActivePiProfile::SpeedPiTypes, ActiveTiming::SPEED_PI_HZ>;
    SpeedPi pi_speed_controller_;
    SpeedPi::Output speed_integral_ceiling_{}; // Updated on the measured-speed tick.
    volatile bool speed_pi_ready_ = false; // A park in the higher-priority current ISR invalidates it.
#if LIBECU_SPEED_PI_CURRENT_CAP
    Current protection_cap_{};
#endif
    enum : uint8_t {
        Inhibit = 1, ServiceBrake = 2, NoRegen = 4, UndervoltageBrake = 8,
        Overvoltage = 16, Overtemperature = 32, ManualBrake = 64
    };
    static constexpr uint8_t stop_flags = Inhibit | Overvoltage | Overtemperature;
    static constexpr uint8_t handle_flags = ServiceBrake | ManualBrake;
    static constexpr uint8_t brake_flags = handle_flags | UndervoltageBrake;
    volatile uint8_t protection_ = 0;
    volatile DriveMode requested_mode_ = DriveMode::NEUTRAL;
    volatile uint32_t suspension_ = 0;
    volatile bool service_brake_requested_ = false, manual_brake_requested_ = false;
    bool brake_bridge_limiting_ = false, brake_coasting_ = false, cold_brake_pickup_ = false;
    uint32_t cold_brake_us_ = 0;
    uint32_t parking_origin_ = 0;
    bool brake_from_drive_ = false;
    Profile::PllSpeed parking_threshold_{};
    bool wheelStopped() const noexcept {
        return numericAbs(io_.out.pll.speed_steps_s) < parking_threshold_ &&
               numericAbs(io_.in.velocity_feedback_rps) < number_v<Speed, 1, 10>;
    }
    bool brakingRequested() const noexcept {
        return (protection_ & brake_flags) || service_brake_requested_ || manual_brake_requested_ ||
               requested_mode_ == DriveMode::PARKING;
    }
    bool brakeMotionValid(bool backwards, bool parking) const noexcept {
        const auto speed = io_.out.pll.speed_steps_s;
        const auto threshold = parking ? parking_threshold_ : number_v<Profile::PllSpeed, 1, 10>;
        const int direction = io_.out.hall.motionDirection();
        return backwards ? speed < -threshold && direction <= 0 : speed > threshold && direction >= 0;
    }
    void setProtectionBits(uint8_t mask, uint8_t value) noexcept;
    bool updateBraking(bool new_speed_sample) noexcept;
    int motoringSign() const noexcept;
    bool regeneration(Current current) const noexcept;
    void applyDriveMode(DriveMode mode) noexcept;

#if LIBECU_ENABLE_SIX_STEP
    SixStepAlgorithm six_step_;
#endif
    FocAlgorithm foc_;

    // Configuration
    MotorControlParams params_;
    struct NativeLimits {
        Duty max_duty{};
        Current max_current{}, min_current{}, max_brake_current{};
        Voltage max_voltage{};
        Temperature max_temperature{};
        Speed max_speed{};
        Fraction target_alpha{}, speed_alpha{}, current_alpha{};
    } limits_;
    bool parameters_valid_ = false;
    bool acceleration_enabled_ = false;

    // State variables
    // Deferred Hall update (re-read by the active current-rate handler)
    volatile bool hall_update_pending_ = false; ///< Set by Hall ISR, consumed by the PWM tick

    // Target speed filtering state (LPF → slew rate limiter cascade)
    Speed filtered_target_speed_{};          ///< LPF-filtered target speed
    Accumulator limited_target_speed_{};     ///< Retains sub-LSB ramp increments
    Accumulator acceleration_step_{};        ///< Maximum target-speed change per control tick
#if LIBECU_HALL_PERIOD_SPEED
    HallPeriodSpeed hall_period_{};
#endif
    SpeedPi::Input speed_pi_error_{}, mean_velocity_error_{};
    bool velocity_ramp_needs_seed_ = true, velocity_sample_reverse_ = false;

    /**
     * @brief Hold the velocity loop while the drive is parked in NEUTRAL
     *
     * Keeps the speed PI and the slew limiter from integrating against a
     * setpoint the disabled bridge cannot follow, and leaves both in the state
     * a bumpless re-engagement needs. See the note at the call site.
     */
    void holdVelocityLoop() noexcept;
    void stepSpeedPi(bool new_speed_sample) noexcept;
    SpeedPi::Output boundedSpeedPi(SpeedPi::Input error, int saturation, SpeedPi::Output integral,
                                   SpeedPi::Output floor, SpeedPi::Output ceiling, bool new_sample) noexcept;
    void publishSpeedPiOutput(SpeedPi::Output output) noexcept;

    /// @brief Refresh physical Hall after a mode change/parking; caller holds CriticalSection.
    void synchronizeHallPosition(bool discard_tracking = false) noexcept;

    /// @brief Age Hall health and consume a deferred reading; caller owns the current-rate ISR.
    void observeHall(bool guard_active, uint8_t position = HALL_NOT_SAMPLED) noexcept;
    void trackRotor(uint8_t position) noexcept;
    void clearParkedCommands() noexcept;
    MeasuredDqMonitor* current_monitor_ = nullptr;
    void invalidateCurrentMonitor() noexcept {
        if (current_monitor_) current_monitor_->invalidate();
    }

    /**
     * @brief Apply acceleration/deceleration limits to target speed
     *
     * Implements a slew rate limiter that restricts how fast target_speed can change.
     * Stores previous limited value internally - does NOT use measured speed.
     *
     * @param target_speed Desired target speed
     */
    void applyAccelerationLimit(Speed target_speed) noexcept;

};

} // namespace libecu

#include "bldc_pwm_frame.hpp"

#endif // LIBECU_BLDC_CONTROLLER_HPP
