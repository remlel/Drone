#pragma once
#include "../common/math_utils.hpp"

// Physical parameters of the drone used by the control (mixer, altitude controller).
// Simulation-only parameters (inertias, motor lag, sensor noises...) stay in the Python.
struct ConfigDrone {
    float m_drone = 1.0f;                       // Mass of drone [kg]
    float baseline_angle = 45.0f * kDegToRad;   // Angle between motor 1 and V [rad]
    float baseline_length = 0.15f;              // Distance between motors and center of gravity [m]
    float k_yaw = 0.011f;                       // Yaw reaction torque / thrust of a propeller [m] (estimate)
    float T_max = 20.0f;                        // Maximum total thrust [N]

    // Maximum thrust of one motor [N]
    float F_max() const { return T_max / 4.0f; }
};
