#pragma once
#include "altitude_controller_config.hpp"
#include "../config_drone.hpp"
#include "../../common/io_types.hpp"


// Altitude PID (output = desired vertical acceleration), converted into a total thrust command, with anti-windup.
// Each step: controller_output(), then Mixer, then anti_windup() with the total thrust really commanded.
class AltitudeController {
public:

    // Constructor
    AltitudeController(const ConfigDrone& config, const ConfigAltitudeController& gains);

    // Methods 
    ThrustCommand controller_output(const AltitudeReference& ref, const AltitudeState& alt_state, const AttitudeState& att_state);
    void anti_windup(const ThrustCommand& T_applied, float dt);

private:

    // ---| Member variables |---

    // Configuration
    ConfigDrone config_;
    ConfigAltitudeController gains_;

    // Integrator
    float sum_error_ = 0.0f;    // Integral of the error [m.s]

    // Last step, kept for the anti-windup
    float error_ = 0.0f;        // Last altitude error [m]
    float T_raw_ = 0.0f;        // Last thrust command before any saturation [N]
};
