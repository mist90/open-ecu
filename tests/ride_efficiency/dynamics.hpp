/** @file dynamics.hpp @brief MOTOR_1 wheel and carrier-averaged electrical plant. */
#ifndef RIDE_EFFICIENCY_DYNAMICS_HPP
#define RIDE_EFFICIENCY_DYNAMICS_HPP

#include "../../libecu/include/motor_config.hpp"
#include <algorithm>
#include <cmath>

namespace dynamics {
constexpr unsigned pole_pairs = BLDC_NUM_POLES / 2, sectors = 6 * pole_pairs;
static_assert(pole_pairs == 20, "Build the wheel model with MOTOR_1");
constexpr double turn = 6.283185307179586, radius = .760 / turn;
constexpr double flux = BLDC_KE_V_S_PER_RAD_E, R = BLDC_R_PHASE_OHM, L = BLDC_L_PHASE_H;
constexpr double kt = 1.5 * pole_pairs * flux, viscous_a_per_rps = .0484;
constexpr double inertia(double kg) { return .00625 + kg * radius * radius; }
constexpr double rolling(double kg) { return .008 * kg * 9.80665 * radius; }
constexpr double motorDrag(double abs_rps) { return kt * (.656 + viscous_a_per_rps * abs_rps); }
inline int hallSector(double position) { return int(std::floor(position + .5)); }

struct PhaseFrame {
    double ia = 0, ib = 0, alpha_v = 0, beta_v = 0;
};

struct MeanCurrents {
    double mean_a, mean_b, mean_i2; // alpha, beta [A] and mean(alpha² + beta²) [A²]
};

struct Wheel {
    double n = 0, position, id = 0, iq = 0;
    Wheel(double kg, double initial, double dt_seconds)
        : position(initial), inertia_(inertia(kg)), drag_(motorDrag(0) + rolling(kg)), dt(dt_seconds),
          response(-std::expm1(-dt * R / L)), avg(response * L / (dt * R))
    {}
    int sector() const { return hallSector(position); }

    /** @brief Integrate the free wheel with an additional opposing brake load [N·m]. */
    void step(PhaseFrame& io, double load, MeanCurrents* measured = nullptr) {
        const auto mean = advanceCurrents(io, measured != nullptr);
        if (measured) *measured = mean;
        const double predicted = n + dt * kt * (iq - viscous_a_per_rps * n) / (turn * inertia_);
        const double loss = dt * (drag_ + load) / (turn * inertia_);
        const double next = predicted - std::clamp(predicted, -loss, loss);
        position += .5 * (n + next) * dt * sectors;
        n = next;
    }

    /** @brief Advance one carrier at the imposed mechanical n [RPS]; io.ia/ib become its endpoint. */
    MeanCurrents fixedSpeedFrame(PhaseFrame& io) {
        const auto mean = advanceCurrents(io, true);
        position += n * dt * sectors;
        return mean;
    }

private:
    const double inertia_, drag_, dt, response, avg;

    MeanCurrents advanceCurrents(PhaseFrame& io, bool measure_i2) {
        // Fixed alpha/beta voltages from one carrier's PWM. Over this short interval approximate
        // the sinusoidal EMF at its midpoint and integrate the RL response and its mean exactly.
        const double omega = n * turn * pole_pairs;
        const double theta = (position - 1) * turn / 6 + omega * dt * .5;
        const double s = std::sin(theta), c = std::cos(theta);
        const double a_eq = (io.alpha_v + flux * omega * s) / R, b_eq = (io.beta_v - flux * omega * c) / R;
        const double delta_a = io.ia - a_eq, delta_b = io.ib - b_eq;
        const double mean_a = a_eq + delta_a * avg, mean_b = b_eq + delta_b * avg;
        double mean_i2 = 0;
        if (measure_i2) {
            // Var(exp(-Rt/L)) = mean(exp(-2Rt/L)) - mean(exp(-Rt/L))².
            const double variance = avg * (1. - .5 * response - avg);
            mean_i2 = mean_a * mean_a + mean_b * mean_b + variance * (delta_a * delta_a + delta_b * delta_b);
        }
        io.ia += (a_eq - io.ia) * response;
        io.ib += (b_eq - io.ib) * response;
        id = c * mean_a + s * mean_b;
        iq = -s * mean_a + c * mean_b;
        return {mean_a, mean_b, mean_i2};
    }
};
} // namespace dynamics
#endif
