#include "comp_filter_attitude.hpp"
#include "../../common/math_utils.hpp"
#include <algorithm>
#include <cmath>



// ---| Constructor |---

CompFilterAttitude::CompFilterAttitude(const AttitudeConfig& config,
                                       const AttitudeState& initial)
    : config_(config), att_state_(initial) {}

// ---| Methods |---

AttitudeState CompFilterAttitude::accelAngles(float au, float av, float aw) {
    AttitudeState angles;
    angles.roll = std::atan2(av, aw);
    angles.pitch = std::atan2(-au, std::sqrt(av * av + aw * aw));
    return angles;
}

AttitudeState CompFilterAttitude::gyroEuler(float gu, float gv, float gw, float dt) const {
    const float sr = std::sin(att_state_.roll);
    const float cr = std::cos(att_state_.roll);
    const float tp = std::tan(att_state_.pitch);

    const float roll_rate = gu + gv * sr * tp + gw * cr * tp;
    const float pitch_rate = gv * cr - gw * sr;

    AttitudeState angles;
    angles.roll = att_state_.roll + roll_rate * dt;
    angles.pitch = att_state_.pitch + pitch_rate * dt;
    return angles;
}

AttitudeState CompFilterAttitude::update(const ImuMeasurement& imu, float dt) {
    // Refusing update if time step inconsistent
    if (dt <= 0.0f || dt > config_.dt_max) {
        return att_state_;
    }

    // Rates & accelerations (IMU already calibrated upstream, see applyCalibration)
    const float gu = imu.gu;
    const float gv = imu.gv;
    const float gw = imu.gw;
    const float au = imu.au;
    const float av = imu.av;
    const float aw = imu.aw;

    // Roll and pitch from the accelerometer
    const AttitudeState acc = accelAngles(au, av, aw);

    // Prediction with gyro integration
    const AttitudeState gyro = gyroEuler(gu, gv, gw, dt);

    // Accelerometer gating: is the total acceleration close to g?
    const float norm_acc = std::sqrt(au * au + av * av + aw * aw);
    const float num_g = norm_acc / kGravity;

    // Gyro weight: alpha at rest (num_g = 1), rising linearly to 1 at the gate
    const float dev = std::min(std::fabs(num_g - 1.0f) / (config_.accel_gate - 1.0f), 1.0f);
    const float a = config_.alpha + (1.0f - config_.alpha) * dev;

    att_state_.roll = a * gyro.roll + (1.0f - a) * acc.roll;
    att_state_.pitch = a * gyro.pitch + (1.0f - a) * acc.pitch;

    return att_state_;
}
