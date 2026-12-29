#pragma once
#include <array>

// ---------- Sensor measurements (inputs of the estimators) ----------

struct ImuMeasurement {
    float gu = 0.0f;        // rad/s
    float gv = 0.0f;        // rad/s
    float gw = 0.0f;        // rad/s

    float au = 0.0f;        // m/s²
    float av = 0.0f;        // m/s²
    float aw = 0.0f;        // m/s²
};

struct BaroMeasurement {
    float p = 101325.0f;    // Pa
};

// ---------- Estimated states (outputs of the estimators) ----------

struct AttitudeState {
    float roll = 0.0f;      // rad
    float pitch = 0.0f;     // rad
};

struct AltitudeState {
    float alt = 0.0f;       // m
    float vz = 0.0f;        // m/s
};

// ---------- References (inputs of the controllers) ----------

struct AttitudeReference {
    float roll_c = 0.0f;    // rad
    float pitch_c = 0.0f;   // rad
};

struct AltitudeReference {
    float alt_c = 0.0f;     // m
};

// ---------- Controller outputs (inputs of the mixer) ----------

struct TorqueCommand {
    float Mu = 0.0f;        // N.m
    float Mv = 0.0f;        // N.m
    float Mw = 0.0f;        // N.m
};

struct ThrustCommand {
    float T = 0.0f;         // N
};

// ---------- Mixer output (inputs of the motor drivers) ----------

struct MotorThrusts {
    std::array<float, 4> F{};   // N, order F1..F4
};
