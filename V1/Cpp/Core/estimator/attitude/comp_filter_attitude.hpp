#pragma once
#include "../../common/io_types.hpp"
#include "attitude_config.hpp"

// Complementary roll/pitch filter (gyro integration + accelerometer correction).
// Conventions: body frame U forward, V left, W up. Angles: [rad].

class CompFilterAttitude {
public:

    // Constructor: attitude filter
    CompFilterAttitude(const AttitudeConfig& config, const AttitudeState& initial);

    // Method: update of estimated state (imu must already be calibrated)
    AttitudeState update(const ImuMeasurement& imu, float dt);

    // Getter: current filter state
    const AttitudeState& state() const { return att_state_; }

private:

    // ---| Methods |---

    // Roll & pitch from the accelerometer alone (assumes the drone is at rest).
    static AttitudeState accelAngles(float au, float av, float aw);

    // Gyro integration, Euler angle kinematics.
    AttitudeState gyroEuler(float gu, float gv, float gw, float dt) const;

    // ---| Member variables |---

    AttitudeConfig config_;   
    AttitudeState att_state_;
};
