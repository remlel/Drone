#pragma once

// All values are arbitrary defaults, to be calibrated with the real hardware.
struct AltitudeConfig {
    float omega = 1.5f;         // bandwidth of barometer correction [rad/s] (tuning required)
    float baro_gate = 2.0f;     // gating of barometer innovation m (Tuning required)
    float dt_max = 0.05f;       // gating of time steps [s] (tuning required)
    float p_ref = 101325.0f;     // reference pressure on ground Pa (Tuning required)
    int max_baro_rejects = 25;  // consecutive rejections before accepting barometer again (Tuning required)
    float az_max = 20.0f;        // clipping of vertical acceleration m/s² (Tuning required)
};
