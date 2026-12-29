#pragma once
#include "attitude_controller_config.hpp"
#include "../../common/io_types.hpp"


// Cascade controller: angle loop (roll, pitch -> desired body rates p, q) then rate loop (p, q -> desired moments Mu, Mv).
// The yaw angle is not controlled, only the yaw rate: r -> 0 by a PI (yaw rate loop -> desired moment Mw).
// Each step: controller_output(), then Mixer, then anti_windup() with the moments really produced (Mixer::applied_moments).
class AttitudeController {
public:

    // Constructor
    explicit AttitudeController(const ConfigAttitudeController& gains);

    // Methods (not const: they update the internal state of the controller)
    TorqueCommand controller_output(const AttitudeReference& ref, const AttitudeState& att_state, const ImuMeasurement& imu, float dt);
    void anti_windup(const TorqueCommand& M_applied, float dt);

private:

    // ---| Member variables |---

    // Configuration
    ConfigAttitudeController gains_;

    // Integrators: angle loop [rad.s] and rate loop [rad]
    float sum_error_roll_ = 0.0f;
    float sum_error_pitch_ = 0.0f;
    float sum_error_p_ = 0.0f;
    float sum_error_q_ = 0.0f;
    float sum_error_r_ = 0.0f;

    // Previous measured rates, for the derivative term (acts on the measurement, no derivative kick) [rad/s]
    float prev_p_ = 0.0f;
    float prev_q_ = 0.0f;

    // Last step of the rate loop, kept for the anti-windup (errors [rad/s] and moments commanded before saturation [N.m])
    float error_p_ = 0.0f;
    float error_q_ = 0.0f;
    float error_r_ = 0.0f;
    float Mu_cmd_ = 0.0f;
    float Mv_cmd_ = 0.0f;
    float Mw_cmd_ = 0.0f;
};
