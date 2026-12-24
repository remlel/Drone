#pragma once
#include "../../common/io_types.hpp"
#include "altitude_config.hpp"


class CompFilterAltitude {
public: 

    // Constructor
    CompFilterAltitude(const AltitudeConfig& config, const AltitudeState& initial);

    // Method: update of estimated state (imu must already be calibrated)
    AltitudeState update(const AttitudeState& attitude, const ImuMeasurement& imu, const BaroMeasurement& baro, float dt);

    // Getter 
    const AltitudeState& state() const { return alt_state_; }

private:

    // ---| Member variables |---

    AltitudeConfig config_;
    AltitudeState alt_state_;
    int baro_rejects_ = 0;   

};
