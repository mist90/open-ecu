/**
 * @file foc_algorithm.hpp
 * @brief Field-oriented control with space-vector modulation
 *
 * One cycle, start to finish:
 *
 *     i_u,i_v,i_w  ->  reject worst shunt  ->  Clarke  ->  Park  ->  Id, Iq
 *                                                                     |
 *                                          d/q current PI (volts) <----+
 *                                                    |
 *                        vector magnitude limit  ->  inverse Park  ->  Valpha, Vbeta
 *                                                                     |
 *                                                    SVPWM  ->  duty_u, duty_v, duty_w
 *
 * The maths is in foc_math.hpp and is pure; this class holds the state -
 * regulator integrators, the previous highest-duty phase, the angle offset - and owns the
 * PWM interface.
 *
 * ## What FOC assumes about the bridge
 *
 * All three phases sit in PwmState::UP permanently. onEnter() sets that once
 * and raises the single COM event needed to latch it; after that nothing but
 * updateDutyCycle() is ever called, which is exactly the split the PWM driver
 * was restructured for (see the preload note in Stm32Pwm::initialize()). There
 * are no commutation events in FOC, so the six-step post-commutation blanking
 * window has nothing to blank and does not exist here.
 *
 * ## Current sampling, which is the part that bites
 *
 * The board supplies PWM-synchronized current samples and validates their
 * low-side apertures. That window is (1 - duty) * PWM period wide, and SVPWM drives the
 * highest phase duty towards 1 as the modulation index rises: at 0.95 duty it
 * is 2.5 us. The sample from
 * that one phase lands in or near a switching transient and is not to be
 * trusted.
 *
 * The fix used here needs no hardware change and no moving ADC trigger: all
 * three shunts are read, the phase whose duty was highest during the sampled
 * period is discarded, and it is reconstructed from the other two using
 * i_u + i_v + i_w = 0. Two good samples are all a three-phase system needs.
 * The alternative - tracking CCR4 with the duty, as VESC does - remains open if
 * two shunts are ever not enough.
 *
 * Sampling order and skew are board-specific. The port must qualify every
 * retained phase's aperture. reconstructedPhase() exposes the exact next
 * discarded phase, including resets/ties, for guards that rely on two shunts;
 * a highest-CCR guess alone does not describe this core's private history.
 * A port that qualifies the other two phases can setNextReconstructedPhase()
 * for that one frame. The following update returns to the duty-history rule.
 *
 * ## The angle offset, and why it is tunable
 *
 * The PLL reports angle in "steps" of 60 electrical degrees, and its zero is
 * defined by the Hall sector boundaries, not by the rotor d axis. Working the
 * offset out from the six-step table: row k of COMMUTATION_TABLE puts the
 * stator field at (k*60 - 30) electrical degrees, and MotorPLL::getNextHall()
 * applies step round(angle + 1) in FORWARD, so the field sits at
 * (angle*60 + 30) degrees. Six-step is at its torque optimum when the field
 * leads the rotor by 90 degrees, so
 *
 *     angle*60 + 30 = theta_d + 90   =>   theta_d = (angle - 1) * 60 degrees
 *
 * hence the default offset of -1 step = -60 electrical degrees. That is a
 * derivation, not a measurement: if it is wrong it is wrong by a whole
 * multiple of 60 degrees and the motor will produce little or no torque, so
 * the offset is a runtime parameter (AT+FANG) to be trimmed on the bench. An
 * inverse commutation table (MotorControlParams::useInverseCommTable) reverses
 * the step sequence and needs its own value.
 */

#ifndef LIBECU_FOC_ALGORITHM_HPP
#define LIBECU_FOC_ALGORITHM_HPP

#include <cstdint>

#include "pwm_interface.hpp"
#include "foc_math.hpp"
#include "motor_algorithm.hpp"
#include "ecu_config.hpp"
#include "foc_control_core.hpp"
#include "motor_config.hpp"
#include "motor_io.hpp"

namespace libecu {

/**
 * @brief Tuning for the FOC algorithm
 */
struct FocParams {
    /**
     * @brief Fraction of the SVM linear range to use, 0.0 to 1.0
     *
     * The requested voltage vector is limited to
     * max_modulation * Vbus / sqrt(3). Leaving headroom below 1.0 keeps the
     * modulator out of overmodulation, where the output stops being sinusoidal
     * and the current loops start seeing harmonics they cannot reject.
     */
    float max_modulation;

    /**
     * @brief Upper duty clamp, matching MotorControlParams::max_duty_cycle
     *
     * A backstop only - the voltage limit above should keep the duties in
     * range - but it also enforces a minimum low-side on-time, which is what
     * keeps the two surviving shunt samples valid.
     * With low_side_clamped_pwm, max_modulation may reach max_duty_cycle;
     * centered modulation needs max_modulation <= 2*max_duty_cycle - 1
     * to avoid clipping any angle of the voltage vector.
     */
    float max_duty_cycle;

    /**
     * @brief Electrical angle offset from the PLL step angle, in radians
     *
     * Default -FOC_RAD_PER_STEP (-60 electrical degrees); see the derivation
     * in the file comment.
     */
    float angle_offset_rad;

    /// @brief d-axis current reference (A). 0 for a surface-magnet motor.
    float id_target;

    /**
     * @name Cross-coupling and back-EMF feed-forward
     *
     * At speed the d and q axes are coupled through omega_e * L, and the q axis
     * additionally has to overcome the back-EMF omega_e * flux_linkage. The PI
     * loops can reject both as disturbances, but only within their bandwidth,
     * so feeding them forward buys accuracy at high speed for a few flops.
     *
     * Off by default: it depends on L and ke being right, and a wrong
     * feed-forward is harder to diagnose than none at all. Bring the drive up
     * without it, then enable it.
     */
    ///@{
    bool  use_decoupling;    ///< Enable the terms below
    float l_phase_h;         ///< Per-phase inductance (H)
    float flux_linkage_wb;   ///< ke in V.s/rad_e - the back-EMF constant
    ///@}

    /**
     * @brief Back-calculation anti-windup gain for the d/q regulators
     *
     * **Dimensionless** - the fraction of the clipped voltage excess folded
     * back into the integrator each sample, not scaled by dt. 1.0 removes the
     * whole excess in one sample and is the sensible default; 0 disables
     * back-calculation and leaves only the hard clamp at the voltage limit.
     *
     * Note this is a different quantity from PiParameters::kb, which is
     * divided by the sample frequency. At 20 kHz that form produces a
     * correction some three orders of magnitude too small to oppose the
     * integration it is meant to cancel.
     */
    float anti_windup_kb;

    /// @brief Clamp the lowest phase duty to zero (DPWMMIN), preserving line voltages.
    bool low_side_clamped_pwm = false;

    /// @brief dq feedback filtering; raw currents remain available in the output.
    CurrentFilterOrder current_filter_order = CurrentFilterOrder::OFF;
    /// @brief Digital -3 dB cutoff; coefficients are designed outside the fast loop.
    float current_filter_cutoff_hz = 2000.0f;
    /// @brief dq noise floor in amperes for zero-demand standstill; zero disables it.
    float current_noise_floor_a = 0.0f;
};

/**
 * @brief Field-oriented control with space-vector modulation
 */
class FocAlgorithm final : public MotorAlgorithm {
public:
    using Core = FocControlCore<ActiveNumericProfile, ActiveTiming::CURRENT_HZ, motor_config::disable_foc_decoupling>;
    using CurrentPiTuning = DqVectorT<FocPiGains>;
    using PreparedGains = DqVectorT<Core::AxisGains>;
    auto measuredFilteredCurrents() const noexcept { return core_.measuredFilteredCurrents(); }
    void observePhaseCurrents(const MotorElectricalOutput& e) noexcept {
        core_.observePhaseCurrents(e.i_u, e.i_v, e.i_w, e.angle_e_rad);
    }
    /** @brief Next discarded phase, including a one-frame override or reset to U. */
    unsigned reconstructedPhase() const noexcept { return core_.reconstructedPhase(); }
    /** @brief Select one frame's discarded phase; caller qualifies both retained phases and owns the ISR. */
    bool setNextReconstructedPhase(unsigned phase) noexcept { return core_.setNextReconstructedPhase(phase); }
    Core::Output updateNative(const Core::Input& input) noexcept;
#if defined(LIBECU_PWM_BUS_LOOKAHEAD) && LIBECU_PWM_BUS_LOOKAHEAD
    void prepareBus(Core::Voltage voltage) noexcept { core_.prepareBus(voltage); }
#endif
    /** @brief Compute in the PWM owner's electrical storage and commit its three phase duties. */
    template<class Pwm>
    void updateCarrier(const MotorInput& in, MotorElectricalOutput& out, Core::Angle angle_steps,
                       Core::PllSpeed speed_steps_s, Pwm& pwm) noexcept {
        updateDriveStatus(in, out, angle_steps, speed_steps_s);
        pwm.writeCarrierDuty(out.duty_u, out.duty_v, out.duty_w);
        recordLoopStage(LoopStage::Pwm);
    }
    /**
     * @brief Constructor
     * @param pwm_interface PWM interface this algorithm drives
     */
    explicit FocAlgorithm(PwmInterface& pwm_interface) noexcept;

    /// @brief Set modulation limits, angle offset and feed-forward configuration
    bool setParams(const FocParams& params) noexcept;

    /// @brief Get the current configuration
    const FocParams& getParams() const noexcept { return params_; }

    /// @brief Independent d and q gains in V/A and V/(A·s); publish both or neither.
    bool setCurrentPiGains(const CurrentPiTuning& tuning) noexcept;
    /// @brief Motor PI gains with the board's current-sense correction applied.
    static constexpr CurrentPiTuning defaultCurrentPiTuning() noexcept {
        auto q = motor_config::foc_q_current_pi;
#ifdef MOTOR_1
        q.kp *= motor1_foc_q_kp_scale;
        q.ki *= motor1_foc_q_ki_scale;
#endif
        return {motor_config::foc_d_current_pi, q};
    }
    /// @brief Two-value tuning sets the d pair and retains the calibrated q:d ratios for this port.
    bool setCurrentPiGains(float kp, float ki) noexcept;
    static CurrentPiTuning sharedCurrentPiTuning(float kp, float ki) noexcept;
    /** @brief Validate and convert outside the critical section; publish with the integrator reset. */
    static bool prepareCurrentPiGains(const CurrentPiTuning& tuning, PreparedGains& out) noexcept;
    void applyCurrentPiGains(const PreparedGains& gains) noexcept { core_.setCurrentPiGains(gains); }
    void getNativeCurrentPiGains(Core::Gain& kp, Core::Gain& ki) const noexcept { core_.getCurrentPiGains(kp, ki); }

    /// @brief Get the d-axis gains for the two-value tuning interface.
    void getCurrentPiGains(float& kp, float& ki) const noexcept;

    /// @brief Set the electrical angle offset (radians)
    bool setAngleOffsetRad(float offset_rad) noexcept;
    void applyAngleOffset(float rad, Core::Angle angle) noexcept {
        core_.setAngleOffset(angle);
        params_.angle_offset_rad = rad;
    }

    /// @brief Get the electrical angle offset (radians)
    float getAngleOffsetRad() const noexcept { return params_.angle_offset_rad; }

    void reset() noexcept override;
    void onEnter() noexcept override;
    MotorAlgorithmOutput update(const MotorAlgorithmInput& in) noexcept;

    /// @brief Modulation magnitude for a slow telemetry snapshot, outside the PWM ISR.
    static float modulationMagnitude(float d, float q, float bus) noexcept;

private:
    void updateDriveStatus(const MotorInput& in, MotorElectricalOutput& out, Core::Angle angle_steps,
                           Core::PllSpeed speed_steps_s) noexcept;
    PwmInterface& pwm_interface_;
    FocParams params_{};
    Core core_;
};

} // namespace libecu

#endif // LIBECU_FOC_ALGORITHM_HPP
