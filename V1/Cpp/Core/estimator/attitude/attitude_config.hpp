#pragma once
#include "../../common/io_types.hpp"

enum class GyroIntegration {
    SmallAngles,
    EulerAngles
};

// All values are arbitrary defaults, to be calibrated with the real hardware.
struct AttitudeConfig {
    GyroIntegration integration_method = GyroIntegration::EulerAngles;
    float alpha = 0.98f;        // weight of gyro (tuning required)
    ImuMeasurement bias{};      // gyro bias [rad/s] & accel bias [m/s²] (tuning required)
    float accel_gate = 1.15f;   // gating: ‖a‖ / g (tuning required)
    float dt_max = 0.05f;       // gating of time steps [s] (tuning required)
};