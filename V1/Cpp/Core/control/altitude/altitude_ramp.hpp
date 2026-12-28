#pragma once
#include "../../common/io_types.hpp"


// Altitude command: ramp from 0 to the target altitude at a limited climb rate (a step would demand an unrealistic thrust).
// The ramp is relative: the caller adds the initial altitude (z_c = z_init + ramp), like in simu.py.
class AltitudeRamp {
public:

    // Constructor
    AltitudeRamp(float target, float climb_rate);

    // Methods
    AltitudeReference step_command(float t) const;

private:

    // Member variables
    float target_;          // Targeted altitude (relative to the start) [m]
    float climb_rate_;      // Maximum climb rate [m/s]
};
