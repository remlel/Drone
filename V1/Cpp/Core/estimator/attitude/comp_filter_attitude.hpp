#pragma once
#include "../../common/io_types.hpp"
#include "attitude_config.hpp"

// Complementary roll/pitch filter (gyro integration + accelerometer correction).
// Conventions: body frame U forward, V left, W up. Angles: [rad].
class CompFilterAttitude {
public:
    CompFilterAttitude(const AttitudeConfig& config, const AttitudeState& initial);

    // One filter step. Returns the new estimate (unchanged if dt is inconsistent).
    AttitudeState update(const ImuMeasurement& imu, float dt);

    const AttitudeState& state() const { return state_; }

private:
    // Roll & pitch from the accelerometer alone (assumes the drone is at rest).
    static AttitudeState accelAngles(float au, float av, float aw);

    // Gyro integration, small-angle approximation.
    AttitudeState gyroSmallAngles(float gu, float gv, float dt) const;

    // Gyro integration, Euler angle kinematics.
    AttitudeState gyroEuler(float gu, float gv, float gw, float dt) const;

    AttitudeConfig config_;   // trailing underscore = member variable
    AttitudeState state_;
};