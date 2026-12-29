#include "mixer.hpp"
#include <algorithm>
#include <cmath>


// ---| Constructor |---

Mixer::Mixer(const ConfigDrone& config)
    : arm_u_(config.baseline_length * std::cos(config.baseline_angle)),
      arm_v_(config.baseline_length * std::sin(config.baseline_angle)),
      k_yaw_(config.k_yaw),
      F_limit_(config.F_max()) {}

// ---| Methods |---

MotorThrusts Mixer::individual_output(const TorqueCommand& M, const ThrustCommand& T) const {

    // Computing required thrust for each motor based on 4 constraints : 3 moments & total thrust
    const float fT = T.T / 4.0f;                // Collective part
    const float fu = M.Mu / (4.0f * arm_u_);    // Differential part creating Mu
    const float fv = M.Mv / (4.0f * arm_v_);    // Differential part creating Mv
    const float fw = M.Mw / (4.0f * k_yaw_);    // Differential part creating Mw (motors 1 & 3 vs 2 & 4)

    const std::array<float, 4> F = {fT + fu - fv + fw,
                                    fT + fu + fv - fw,
                                    fT - fu + fv + fw,
                                    fT - fu - fv - fw};

    // Applying saturation if required
    MotorThrusts out;
    out.F = saturation(F);
    return out;
}

TorqueCommand Mixer::applied_moments(const MotorThrusts& thrusts) const {

    const std::array<float, 4>& F = thrusts.F;

    TorqueCommand M;
    M.Mu = arm_u_ * (F[0] + F[1] - F[2] - F[3]);
    M.Mv = arm_v_ * (-F[0] + F[1] + F[2] - F[3]);
    M.Mw = k_yaw_ * (F[0] - F[1] + F[2] - F[3]);
    return M;
}

std::array<float, 4> Mixer::saturation(const std::array<float, 4>& F) const {

    // Computing collective and differential thrusts
    const float F_mean = (F[0] + F[1] + F[2] + F[3]) / 4.0f;

    std::array<float, 4> delta_F;
    for (int i = 0; i < 4; ++i) {
        delta_F[i] = F[i] - F_mean;
    }

    // Scaling differential thrusts if necessary
    const auto [min_it, max_it] = std::minmax_element(delta_F.begin(), delta_F.end());
    const float delta_range = *max_it - *min_it;

    float scale = 1.0f;
    if (delta_range > F_limit_) {
        scale = F_limit_ / delta_range;
    }

    std::array<float, 4> F_scaled;
    for (int i = 0; i < 4; ++i) {
        F_scaled[i] = F_mean + scale * delta_F[i];
    }

    // Applying a common offset to satisfy motor limits
    const float lower_shift = -*std::min_element(F_scaled.begin(), F_scaled.end());
    const float upper_shift = F_limit_ - *std::max_element(F_scaled.begin(), F_scaled.end());

    const float shift = std::max(lower_shift, std::min(0.0f, upper_shift));

    std::array<float, 4> F_sat;
    for (int i = 0; i < 4; ++i) {
        F_sat[i] = F_scaled[i] + shift;
    }

    return F_sat;
}
