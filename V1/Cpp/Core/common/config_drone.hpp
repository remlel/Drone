#pragma once

struct ConfigDrone {
    float m_drone = 1.0f    // Mass of drone [kg]
    float baseline_angle = 
    float baseline_length = 
    ThrustCommand T_max = 
};

inline ThrustCommand F_max(const ThrustCommand& T){
    ThrustCommand F_max = T/4;
    return F_max;
}