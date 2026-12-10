/** @file stm32_phase_capture.hpp @brief On-demand three-shunt snapshot across a TIM1 preload commit. */
#ifndef LIBECU_STM32_PHASE_CAPTURE_HPP
#define LIBECU_STM32_PHASE_CAPTURE_HPP
#include "../include/critical_section.hpp"
#include "../include/phase_gain_estimator.hpp"

namespace libecu {
class Stm32PhaseCapture {
public:
    bool pending() const noexcept { return state_ >= State::Request; }

    /** @brief Qualify the compares just written for the next ADC trigger, not its successors. */
    template<class Timer>
    static bool wideWindow(const Timer& timer, unsigned half_window) noexcept {
        constexpr unsigned three_low_sides = 0x444; // TIM1 CC1NE, CC2NE, CC3NE.
        const unsigned period = timer.ARR;
        if ((timer.CCER & three_low_sides) != three_low_sides || period <= half_window) return false;
        const unsigned last = period - half_window;
        return timer.CCR1 <= last && timer.CCR2 <= last && timer.CCR3 <= last;
    }

    /** @brief Both compare generations around the sample must leave room, even if a write missed the valley. */
    template<class Arm, class Read>
    void carrier(Arm arm, Read read) noexcept {
        const State state = state_;
        if (state == State::Request || state == State::Qualify) {
            if (!arm()) state_ = State::Idle;
            else state_ = state == State::Request ? State::Qualify : State::Armed;
        } else if (state == State::Armed) state_ = read(raw_) ? State::Ready : State::Idle;
    }

    /** @brief Topology/gate changes invalidate a pending aperture. */
    void invalidate() noexcept { state_ = State::Idle; }

    /** @brief Foreground consumes at most one frame and requests another. */
    void service(PhaseGainEstimator& estimator, unsigned scale) noexcept {
        uint16_t raw[3];
        {
            CriticalSection lock;
            const bool ready = state_ == State::Ready;
            state_ = State::Request;
            if (!ready) return;
            std::memcpy(raw, raw_, sizeof(raw));
        }
        estimator.observe(raw, UINT16_MAX, scale);
    }

private:
    enum class State : uint8_t { Idle, Ready, Request, Qualify, Armed };
    volatile State state_ = State::Idle;
    uint16_t raw_[3]{};
};
}
#endif
