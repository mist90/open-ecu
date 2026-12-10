/** @file phase_gain_estimator.hpp @brief Foreground least-squares fit of relative phase-current ADC gains. */
#ifndef LIBECU_PHASE_GAIN_ESTIMATOR_HPP
#define LIBECU_PHASE_GAIN_ESTIMATOR_HPP
#include <cstdint>
#include <cstring>

namespace libecu {
class PhaseGainEstimator {
public:
    static constexpr unsigned UNIT = 4096;
    struct Estimate {
        uint16_t gains[3]{}; // U/V/W in Q12; all zero if unavailable.
        uint8_t counts[4]{}; // U+, U-, V+, V-, capped at 64.
    };

    /** @brief One independent 12-bit triple (or x2 hardware sums); split only at a known ADC discontinuity. */
    void observe(const uint16_t raw[3], uint16_t split = UINT16_MAX, unsigned scale = 1) noexcept {
        if (scale != 1 && scale != 2) return;
        unsigned region = 0;
        for (unsigned i = 0; i < 3; ++i) {
            if (raw[i] <= 4 * scale || raw[i] >= 4091 * scale) return;
            region = 2 * region + (raw[i] >= split);
        }
        auto& last = anchors_[region];
        const bool known = last[0] != 0;
        const int du = int(raw[0]) - last[0], dv = int(raw[1]) - last[1], dw = int(raw[2]) - last[2];
        std::memcpy(last, raw, sizeof(last));
        // Accumulate in half-count units so x1 and unshifted x2 inputs have the same noise floor.
        const int factor = scale == 1 ? 2 : 1;
        const int x = factor * (du - dw), y = factor * (dv - dw), sum = factor * (du + dv + dw);
        if (!known || (!x && !y)) return;
        if (samples_ == 4096) {
            for (auto& m : moments_) m /= 2;
            samples_ /= 2;
        }
        const int products[]{x * x, x * y, y * y, x * sum, y * sum};
        for (unsigned i = 0; i < 5; ++i) moments_[i] += products[i];
        ++samples_;
        count(0, du);
        count(2, dv);
    }

    /** @brief Solve for k=(1+a,1+b,1-a-b) on demand, without changing the observation history. */
    Estimate estimate() const noexcept {
        Estimate out{};
        std::memcpy(out.counts, counts_, sizeof(counts_));
        for (auto n : counts_) if (n < 8) return out;
        float m[5];
        for (unsigned i = 0; i < 5; ++i) m[i] = static_cast<float>(moments_[i]);
        const auto& [xx, xy, yy, xs, ys] = m;
        const float det = xx * yy - xy * xy, trace = xx + yy;
        if (det <= trace * (trace / 64) || det <= trace * (64 * samples_)) return out;
        const float divisor = det / UNIT;
        const int u = int(UNIT + .5f + (xy * ys - yy * xs) / divisor);
        const int v = int(UNIT + .5f + (xy * xs - xx * ys) / divisor);
        const int w = 3 * int(UNIT) - u - v;
        const auto plausible = [](int k) { return k >= int(3 * UNIT / 4) && k <= int(5 * UNIT / 4); };
        if (plausible(u) && plausible(v) && plausible(w)) {
            out.gains[0] = u;
            out.gains[1] = v;
            out.gains[2] = w;
        }
        return out;
    }
private:
    void count(unsigned first, int delta) noexcept {
        auto& n = counts_[first + (delta < 0)];
        if (delta && n < 64) ++n;
    }
    int64_t moments_[5]{};
    uint16_t samples_{};
    uint8_t counts_[4]{};
    uint16_t anchors_[8][3]{};
};
}
#endif
