#pragma once


struct ConfigAttitudeController {

    // Gains of the angle loop (roll, pitch error -> desired roll/pitch rates)
    float Kp = 4.0f;              // [1/s]
    float Ki = 0.0f;              // [1/s^2]

    // Gains of the rate loop (body rate error -> desired moments)
    float Kp_rate = 0.06f;        // [N.m/(rad/s)]
    float Ki_rate = 0.1f;         // [N.m/rad]
    float Kd_rate = 0.001f;       // [N.m/(rad/s^2)]

    // Gains of the yaw rate loop (yaw rate error -> desired yaw moment)
    float Kp_yaw = 0.062f;        // [N.m/(rad/s)]
    float Ki_yaw = 0.18f;         // [N.m/rad]

    // Anti-windup
    float sum_max = 0.5f;         // Clamp on the integrators of the angle loop (|sum| <= sum_max)
};
