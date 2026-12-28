#include "altitude_controller.hpp"
#include "../../common/math_utils.hpp"
#include <algorithm>
#include <cmath>


// ---| Constructor |---

AltitudeController::AltitudeController(const ConfigDrone& config, const ConfigAltitudeController& gains)
    : config_(config), gains_(gains) {}

// ---| Methods |---

ThrustCommand AltitudeController::controller_output(const AltitudeReference& ref, const AltitudeState& alt_state, const AttitudeState& att_state) {

    error_ = ref.alt_c - alt_state.alt;      // Altitude error [m]

    // Desired vertical acceleration [m/s^2]; derivative term acts on the estimated speed (no noisy derivative of the error)
    const float az = gains_.Kp * error_ + gains_.Ki * sum_error_ - gains_.Kd * alt_state.vz;

    // Thrust that would give this acceleration [N] (tilt factor bounded to avoid dividing by ~0 if the drone is almost sideways)
    const float tilt = std::max(std::cos(att_state.roll) * std::cos(att_state.pitch), 0.3f);
    T_raw_ = config_.m_drone * (az + kGravity) / tilt;

    ThrustCommand T;
    T.T = T_raw_;
    return T;
}

void AltitudeController::anti_windup(const ThrustCommand& T_applied, float dt) {

    // Tolerance: in float, the sum of the 4 motor thrusts differs from T_raw by a few 1e-6 N of rounding,
    // even without saturation. 1e-4 N stays far below any real saturation.
    const bool not_saturated = std::fabs(T_raw_ - T_applied.T) < 1e-4f;

    // Integrates only if not saturated, or if the error pulls the output back out of saturation
    if (not_saturated || (T_raw_ > T_applied.T && error_ < 0.0f) || (T_raw_ < T_applied.T && error_ > 0.0f)) {
        sum_error_ += error_ * dt;
    }
}
