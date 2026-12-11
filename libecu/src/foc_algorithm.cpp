/** @file foc_algorithm.cpp
 * @brief PWM ownership and float-facing boundary of the typed FOC kernel
 */
#include "../include/foc_algorithm.hpp"

namespace libecu {
// Both PWM commit conventions use this one kernel. A non-template entry
// keeps the HW051 deadline build's named SRAM section through GCC LTO.
LIBECU_DEADLINE_CODE("drive_foc") LIBECU_HOT_LOOP
void FocAlgorithm::updateDriveStatus(const MotorInput& in, MotorElectricalOutput& out,
                                     Core::Angle angle_steps, Core::PllSpeed speed_steps_s) noexcept {
    core_.update(in, out, angle_steps, speed_steps_s);
    out.duty_cycle = Core::Duty{}; // FOC reports modulation depth on the slow telemetry tick.
}

#if defined(LIBECU_PWM_RAM) && LIBECU_PWM_RAM
// Unlike an inline constexpr COMDAT, this definition retains its section
// through GCC LTO. Only the load image is in flash; interpolation reads SRAM.
LIBECU_RAM_DATA("sine") const std::array<int32_t, 129> FixedMath::RAM_SINE = FixedMath::SIN_TABLE;
LIBECU_RAM_CODE("rotation") LIBECU_HOT_LOOP
void FixedMath::sinCos(Angle angle, Fraction& sine, Fraction& cosine) noexcept {
    sinCosKernel(angle, sine, cosine);
}
#endif

FocAlgorithm::FocAlgorithm(PwmInterface& pwm) noexcept : pwm_interface_(pwm) {
    setParams(FocParams{0.95f, 0.95f, -FOC_RAD_PER_STEP, 0.0f, false, 0.0f, 0.0f, 1.0f});
}

bool FocAlgorithm::setParams(const FocParams& params) noexcept {
    if (motor_config::disable_foc_decoupling && params.use_decoupling) return false;
    Core::Params typed{};
    if (!tryNumber(params.max_modulation, typed.max_modulation) ||
        !tryNumber(params.max_duty_cycle, typed.max_duty_cycle) ||
        !tryNumber(params.angle_offset_rad, typed.angle_offset_rad) ||
        !tryNumber(params.id_target, typed.id_target) || !tryNumber(params.l_phase_h, typed.l_phase_h) ||
        !tryNumber(params.flux_linkage_wb, typed.flux_linkage_wb) ||
        !tryNumber(params.anti_windup_kb, typed.anti_windup_kb) ||
        !tryNumber(params.current_noise_floor_a, typed.current_noise_floor)) return false;
    if (params.max_modulation < 0.0f || params.max_modulation > 1.0f ||
        params.max_duty_cycle < 0.5f || params.max_duty_cycle > 1.0f ||
        params.anti_windup_kb < 0.0f || params.anti_windup_kb > 1.0f ||
        params.current_noise_floor_a < 0.0f) return false;
    typed.use_decoupling = params.use_decoupling;
    typed.low_side_clamped_pwm = params.low_side_clamped_pwm;
    if (!makeCurrentFilterCoefficients(params.current_filter_order, params.current_filter_cutoff_hz,
                                       ActiveTiming::CURRENT_HZ, typed.current_filter)) return false;
    core_.setParams(typed);
    params_ = params;
    return true;
}

FocAlgorithm::CurrentPiTuning FocAlgorithm::sharedCurrentPiTuning(float kp, float ki) noexcept {
    constexpr auto tuning = defaultCurrentPiTuning();
    constexpr auto d = tuning.d, q = tuning.q;
    const float q_kp = d.kp != 0 ? kp * (q.kp / d.kp) : q.kp;
    const float q_ki = d.ki != 0 ? ki * (q.ki / d.ki) : q.ki;
    return {{kp, ki}, {q_kp, q_ki}};
}

bool FocAlgorithm::prepareCurrentPiGains(const CurrentPiTuning& tuning, PreparedGains& out) noexcept {
    const auto prepare = [](const FocPiGains& pi, Core::AxisGains& axis) {
        if (!tryNumber(pi.kp, axis.kp) || !tryNumber(pi.ki, axis.ki) ||
            !tryNumber(numberCast<float>(axis.ki) / ActiveTiming::CURRENT_HZ, axis.ki_step)) return false;
        axis.ki_step = divideByInteger<Core::StepGain>(axis.ki, ActiveTiming::CURRENT_HZ);
        return true;
    };
    PreparedGains prepared;
    if (!prepare(tuning.d, prepared.d) || !prepare(tuning.q, prepared.q)) return false;
    out = prepared;
    return true;
}

bool FocAlgorithm::setCurrentPiGains(const CurrentPiTuning& tuning) noexcept {
    PreparedGains gains;
    if (!prepareCurrentPiGains(tuning, gains)) return false;
    applyCurrentPiGains(gains);
    return true;
}

bool FocAlgorithm::setCurrentPiGains(float kp, float ki) noexcept {
    return setCurrentPiGains(sharedCurrentPiTuning(kp, ki));
}

void FocAlgorithm::getCurrentPiGains(float& kp, float& ki) const noexcept {
    Core::Gain p{}, i{};
    core_.getCurrentPiGains(p, i);
    kp = numberCast<float>(p);
    ki = numberCast<float>(i);
}

bool FocAlgorithm::setAngleOffsetRad(float angle) noexcept {
    Core::Angle typed{};
    if (!tryNumber(angle, typed)) return false;
    applyAngleOffset(angle, typed);
    return true;
}

void FocAlgorithm::reset() noexcept { core_.reset(); }

void FocAlgorithm::onEnter() noexcept {
    core_.reset();
    pwm_interface_.setChannelState(PwmChannel::PHASE_U, PwmState::UP);
    pwm_interface_.setChannelState(PwmChannel::PHASE_V, PwmState::UP);
    pwm_interface_.setChannelState(PwmChannel::PHASE_W, PwmState::UP);
    const Core::Duty zero = params_.low_side_clamped_pwm ? Core::Duty{} : number_v<Core::Duty, 1, 2>;
    pwm_interface_.updateNativeDutyCycle(zero);
    pwm_interface_.apply();
}

MotorAlgorithmOutput FocAlgorithm::update(const MotorAlgorithmInput& in) noexcept {
    return motorOutputCast<MotorAlgorithmOutput>(updateNative(motorInputCast<Core::Input>(in)));
}

FocAlgorithm::Core::Output FocAlgorithm::updateNative(const Core::Input& sample) noexcept {
    MotorInput in{};
    MotorElectricalOutput out{};
    sample.unpack(in, out);
    updateDriveStatus(in, out, sample.angle_steps, sample.speed_steps_s);
    pwm_interface_.updateNativeDutyCycle(out.duty_u, out.duty_v, out.duty_w);
    recordLoopStage(LoopStage::Pwm);
    return Core::Output::fromCarrier(out);
}

float FocAlgorithm::modulationMagnitude(float d, float q, float bus) noexcept {
    return numberCast<float>(Core::modulationMagnitude(numberCast<Core::Voltage>(d),
                            numberCast<Core::Voltage>(q), numberCast<Core::Voltage>(bus)));
}

} // namespace libecu
