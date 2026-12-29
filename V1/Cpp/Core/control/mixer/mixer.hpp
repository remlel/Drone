#pragma once
#include "../../common/io_types.hpp"
#include "../config_drone.hpp"
#include <array>


class Mixer {
public:

    // Constructor
    explicit Mixer(const ConfigDrone& config);

    // Methods
    MotorThrusts individual_output(const TorqueCommand& M, const ThrustCommand& T) const;
    TorqueCommand applied_moments(const MotorThrusts& F) const;

private:

    // Method
    std::array<float, 4> saturation(const std::array<float, 4>& F) const;

    // Member variables (computed once in the constructor: they never change)
    float arm_u_;       // Lever arm of the thrusts about U: d * cos(a) [m]
    float arm_v_;       // Lever arm of the thrusts about V: d * sin(a) [m]
    float k_yaw_;       // Yaw reaction torque / thrust of a propeller [m]
    float F_limit_;     // Maximum thrust of one motor [N]
};
