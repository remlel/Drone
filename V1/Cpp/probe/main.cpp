// Size probe (ARM build only): links the whole embedded chain of Core/ into an executable,
// to measure its real flash / RAM footprint (math library included) and to check that nothing forbidden is linked.
// It is NOT a firmware: generic linker script and startup of the toolchain, so it cannot run on the board.

#include "common/io_types.hpp"
#include "estimator/calibration/imu_calibration.hpp"
#include "estimator/attitude/comp_filter_attitude.hpp"
#include "estimator/altitude/comp_filter_altitude.hpp"
#include "control/config_drone.hpp"
#include "control/altitude/altitude_ramp.hpp"
#include "control/altitude/altitude_controller.hpp"
#include "control/attitude/attitude_controller.hpp"
#include "control/mixer/mixer.hpp"

// Inputs: volatile, so the compiler must read them at each step (it cannot assume constant values).
// In the real firmware, these values will come from the sensor drivers.
static volatile ImuMeasurement g_imu_raw;
static volatile float g_pressure = 101325.0f;

// Output: volatile, so the compiler must really write it (it cannot drop a result that nobody reads).
// In the real firmware, these thrusts will go to the ESC driver.
static volatile float g_thrust[4];

// The chain, as global objects: their size appears in .data / .bss, like in the future firmware.
// Their constructors are run by the startup code, before main().
static const ConfigDrone g_config{};
static ImuCalibration g_calib{};
static CompFilterAttitude g_att_filter(AttitudeConfig{}, AttitudeState{});
static CompFilterAltitude g_alt_filter(AltitudeConfig{}, AltitudeState{});
static AltitudeRamp g_ramp(2.0f, 0.5f);
static AltitudeController g_alt_ctrl(g_config, ConfigAltitudeController{});
static AttitudeController g_att_ctrl(ConfigAttitudeController{});
static Mixer g_mixer(g_config);

int main() {
    const float dt = 0.005f;            // 200 Hz
    float t = 0.0f;

    while (true) {                      // A firmware never returns from main
        // Read the inputs (field by field: a volatile struct cannot be copied as a whole)
        ImuMeasurement raw;
        raw.gu = g_imu_raw.gu;
        raw.gv = g_imu_raw.gv;
        raw.gw = g_imu_raw.gw;
        raw.au = g_imu_raw.au;
        raw.av = g_imu_raw.av;
        raw.aw = g_imu_raw.aw;
        BaroMeasurement baro;
        baro.p = g_pressure;

        // Same chain and order as replay_main.cpp
        const ImuMeasurement imu = applyCalibration(raw, g_calib);
        const AttitudeState att = g_att_filter.update(imu, dt);
        const AltitudeState alt = g_alt_filter.update(att, imu, baro, dt);

        const AltitudeReference alt_ref = g_ramp.step_command(t);
        const AttitudeReference att_ref{};
        const ThrustCommand T = g_alt_ctrl.controller_output(alt_ref, alt, att);
        const TorqueCommand M = g_att_ctrl.controller_output(att_ref, att, imu, dt);

        const MotorThrusts F = g_mixer.individual_output(M, T);
        ThrustCommand T_applied;
        T_applied.T = F.F[0] + F.F[1] + F.F[2] + F.F[3];
        g_alt_ctrl.anti_windup(T_applied, dt);
        g_att_ctrl.anti_windup(g_mixer.applied_moments(F), dt);

        // Write the outputs
        for (int i = 0; i < 4; ++i) {
            g_thrust[i] = F.F[i];
        }
        t += dt;
    }
}