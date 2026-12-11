/** @file current_sampling.hpp @brief IHM08M1 shunt apertures and per-frame current protection. */
#ifndef OPEN_ECU_F410_CURRENT_SAMPLING_HPP
#define OPEN_ECU_F410_CURRENT_SAMPLING_HPP
#include "board_config.hpp"
#include "ecu_config.hpp"
#include <algorithm>
#include <array>

namespace ihm08 {
class FocSampleWindow {
public:
    using Compares = std::array<uint32_t, 3>;
    void invalidate() noexcept {
        ready_ = false;
        valid_ = 0;
    }
    bool ready() const noexcept { return ready_; }
    unsigned validPhases() const noexcept { return valid_; }

    /** @brief Cache the preloads written during this JEOC for the following scan. */
    void prepare(const Compares& next, bool before_valley) noexcept {
        unsigned valid = 0;
        if (before_valley || ready_) {
            for (unsigned rank = 0; rank < next.size(); ++rank) {
                // If the writer straddled the valley, either generation could have opened this shunt.
                const uint32_t opening = before_valley ? next[rank] : std::max(ccr_[rank], next[rank]);
                if (apertureFits(rank, opening, next[rank])) valid |= 1U << rank;
            }
            ready_ = true;
        }
        ccr_ = next;
        valid_ = valid;
    }

private:
    static constexpr bool apertureFits(unsigned rank, uint32_t opening, uint32_t closing) noexcept {
        constexpr int period = TIMER_CLOCK_HZ / (2 * libecu::ActiveTiming::CURRENT_HZ);
        constexpr int settling = (DEAD_TIME_NS + CURRENT_SETTLING_NS) / (1000000000 / TIMER_CLOCK_HZ);
        constexpr int adc_ticks = 4; // ADC1 at APB2/4, TIM1 at APB2.
        constexpr int sync = 3 * adc_ticks + 1;
        const int start = -int(ADC_LEAD_TICKS) + int(rank) * (15 + 12) * adc_ticks;
        const int end = start + 15 * adc_ticks + sync;
        return period - int(opening) >= settling - start && period - int(closing) >= end;
    }
    Compares ccr_{};
    unsigned valid_ = 0;
    bool ready_ = false;
};

enum class CurrentFrame { RestoreU = 0, RestoreV, RestoreW, AllMeasured, NoPair, Overcurrent };

inline CurrentFrame checkCurrents(unsigned valid, std::array<int32_t, 3> delta, int32_t limit) noexcept {
    CurrentFrame frame;
    switch (valid) {
        case 7:
            frame = CurrentFrame::AllMeasured;
            break;
        case 6:
            delta[0] = -(delta[1] + delta[2]);
            frame = CurrentFrame::RestoreU;
            break;
        case 5:
            delta[1] = -(delta[0] + delta[2]);
            frame = CurrentFrame::RestoreV;
            break;
        case 3:
            delta[2] = -(delta[0] + delta[1]);
            frame = CurrentFrame::RestoreW;
            break;
        default:
            return CurrentFrame::NoPair;
    }
    for (const int32_t value : delta)
        if (value > limit || value < -limit) return CurrentFrame::Overcurrent;
    return frame;
}
} // namespace ihm08
#endif
