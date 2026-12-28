#include "comp_filter_altitude.hpp"
#include "../../common/math_utils.hpp"
#include <algorithm>
#include <cmath>

// ---| Constructor |---

CompFilterAltitude::CompFilterAltitude(const AltitudeConfig& config, const AltitudeState& initial)
    : config_(config), alt_state_(initial) {}

// ---| Method |---

AltitudeState CompFilterAltitude::update(const AttitudeState& attitude, const ImuMeasurement& imu, const BaroMeasurement& baro, float dt){
    // Refusing update if time step unconsistent
    if (dt <= 0.0f || dt > config_.dt_max){
        return alt_state_;
    }
        
    // Accelerations (IMU already calibrated upstream, see applyCalibration)
    const float au = imu.au;
    const float av = imu.av;
    const float aw = imu.aw;

    const float cr = std::cos(attitude.roll);
    const float sr = std::sin(attitude.roll);
    const float cp = std::cos(attitude.pitch);
    const float sp = std::sin(attitude.pitch);

    // Computing motion vertical acceleration (without gravity)
    float az = -au*sp + av * sr * cp + aw * cr * cp - kGravity;

    // Clipping aberrant values (large enough to keep free fall)
    az = std::clamp(az, -config_.az_max, config_.az_max);

    // Prediction (inertial integration)
    alt_state_.vz += az * dt;
    alt_state_.alt += alt_state_.vz * dt;

    // Computing relative altitude based on barometer
    const float alt_baro = (kBaroScaleHeight*(config_.p_ref - baro.p))/config_.p_ref;

    // Innovation
    const float e = alt_baro - alt_state_.alt;

    // Gating on innovation only: rejecting the barometer, never the whole state
    if (std::fabs(e) < config_.baro_gate || baro_rejects_ >= config_.max_baro_rejects){
        // Correction (barometer)
        const float w = config_.omega;
        alt_state_.alt += 2.0f * w * dt * e;
        alt_state_.vz += w * w * dt * e;
        baro_rejects_ = 0;
    }  
    else{
        baro_rejects_ += 1;
    }
        
    return alt_state_;
}
