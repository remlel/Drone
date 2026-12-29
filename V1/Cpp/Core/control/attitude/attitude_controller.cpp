#include "attitude_controller.hpp"
#include <algorithm>
#include <cmath>


// ---| Constructor |---

AttitudeController::AttitudeController(const ConfigAttitudeController& gains)
    : gains_(gains) {}

// ---| Methods |---

TorqueCommand AttitudeController::controller_output(const AttitudeReference& ref, const AttitudeState& att_state, const ImuMeasurement& imu, float dt) {

    // Measured body rates (gyroscope) [rad/s]
    const float p = imu.gu;
    const float q = imu.gv;
    const float r = imu.gw;

    // Trigonometry of the estimated attitude, computed once
    const float sr = std::sin(att_state.roll);
    const float cr = std::cos(att_state.roll);
    const float tp = std::tan(att_state.pitch);

    // Primary errors
    const float error_roll = ref.roll_c - att_state.roll;
    const float error_pitch = ref.pitch_c - att_state.pitch;

    // Desired Roll & Pitch rates to reach desired roll and pitch, deduced from PI (the rate loop below plays the role of the derivative term)
    const float roll_rate_c = gains_.Kp * error_roll + gains_.Ki * sum_error_roll_;
    const float pitch_rate_c = gains_.Kp * error_pitch + gains_.Ki * sum_error_pitch_;

    // Desired body rates to reach desired roll and pitch rates (inverse of the kinematic equations, with the measured yaw rate r)
    const float q_c = (pitch_rate_c + r * sr) / cr;
    const float p_c = roll_rate_c - tp * (q_c * sr + r * cr);

    // Secondary errors
    const float error_p = p_c - p;
    const float error_q = q_c - q;
    const float error_r = -r;           // Yaw rate command r_c = 0

    // Desired moments to reach desired body rates, deduced from PID (derivative term acts on the measured rate)
    const float Mu = gains_.Kp_rate * error_p + gains_.Ki_rate * sum_error_p_ - gains_.Kd_rate * (p - prev_p_) / dt;
    const float Mv = gains_.Kp_rate * error_q + gains_.Ki_rate * sum_error_q_ - gains_.Kd_rate * (q - prev_q_) / dt;
    const float Mw = gains_.Kp_yaw * error_r + gains_.Ki_yaw * sum_error_r_;

    // Angle loop integrators update (clamped), memory of the measured rates, and memory of the rate loop step for the anti-windup
    const float s = gains_.sum_max;
    sum_error_roll_ = std::clamp(sum_error_roll_ + error_roll * dt, -s, s);
    sum_error_pitch_ = std::clamp(sum_error_pitch_ + error_pitch * dt, -s, s);
    prev_p_ = p;
    prev_q_ = q;
    error_p_ = error_p;
    error_q_ = error_q;
    error_r_ = error_r;
    Mu_cmd_ = Mu;
    Mv_cmd_ = Mv;
    Mw_cmd_ = Mw;

    TorqueCommand M;
    M.Mu = Mu;
    M.Mv = Mv;
    M.Mw = Mw;
    return M;
}

void AttitudeController::anti_windup(const TorqueCommand& M_applied, float dt) {

    // Integrates only if not saturated, or if the error pulls the output back out of saturation (error * (commanded - applied) <= 0).
    // Tolerance: in float, applied and commanded moments differ by rounding even without saturation (1e-12 in the Python double version).
    if (error_p_ * (Mu_cmd_ - M_applied.Mu) <= 1e-6f) {
        sum_error_p_ += error_p_ * dt;
    }
    if (error_q_ * (Mv_cmd_ - M_applied.Mv) <= 1e-6f) {
        sum_error_q_ += error_q_ * dt;
    }
    if (error_r_ * (Mw_cmd_ - M_applied.Mw) <= 1e-6f) {
        sum_error_r_ += error_r_ * dt;
    }
}
