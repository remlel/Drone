#pragma once

// All values are arbitrary defaults, to be calibrated with the real hardware.
struct AttitudeConfig {
    float alpha = 0.98f;        // weight of gyro (tuning required)
    float accel_gate = 1.15f;   // gating: ‖a‖ / g (tuning required)
    float dt_max = 0.05f;       // gating of time steps [s] (tuning required)
};
