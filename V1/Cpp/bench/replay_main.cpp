// Replay bench: runs the embedded chain of Core/ (calibration, estimators, references, controllers, mixer, anti-windup)
// on the sensor measurements recorded by simu.py, and writes its outputs to a CSV, compared afterwards
// with the Python outputs (compare.py). The physics (motors, dynamics, sensors) stays in Python: it is not replayed.
//
// Usage: replay <input.csv> <scenario.csv> <output.csv>
//   input.csv    : written by simu.py, one line per step (t, dt, IMU, pressure, then Python outputs, not used here)
//   scenario.csv : written by simu.py, one line (initial state and references, see export_bench)
//   output.csv   : written here, one line per step: t, then the C++ outputs, in the same order as the Python ones
//
// This program runs on the PC only: std::string, files and std::cout are allowed here (not in Core/).


// ---| Core/ |---
#include "common/io_types.hpp"                               // ImuMeasurement, BaroMeasurement, states, references, commands
#include "estimator/calibration/imu_calibration.hpp"                     // ImuCalibration, applyCalibration
#include "estimator/attitude/comp_filter_attitude.hpp"       // CompFilterAttitude
#include "estimator/altitude/comp_filter_altitude.hpp"       // CompFilterAltitude
#include "control/config_drone.hpp"                          // ConfigDrone
#include "control/altitude/altitude_ramp.hpp"                // AltitudeRamp
#include "control/altitude/altitude_controller.hpp"          // AltitudeController, ConfigAltitudeController
#include "control/attitude/attitude_controller.hpp"          // AttitudeController, ConfigAttitudeController
#include "control/mixer/mixer.hpp"                           // Mixer

// ---| Standard library |---
#include <fstream>      // std::ifstream (read a file), std::ofstream (write a file)
#include <iomanip>      // std::setprecision
#include <iostream>     // std::cout, std::cerr
#include <numeric>      // std::accumulate
#include <sstream>      // std::stringstream (cut a line into cells)
#include <string>       // std::string, std::getline, std::stof


// Reads the next cell of a CSV line (until the next comma) and converts it to a float.
static float nextFloat(std::stringstream& stream_line) {
    std::string cell;
    std::getline(stream_line, cell, ',');
    return std::stof(cell);
}

// Parameters of one simulation (same names and order as the scenario CSV written by simu.py) [m, rad, m/s]
struct Scenario {
    float z_init = 0.0f;
    float roll_init = 0.0f;
    float pitch_init = 0.0f;
    float z_target = 0.0f;
    float climb_rate = 0.0f;
    float roll_c = 0.0f;
    float pitch_c = 0.0f;
};

// Reads the scenario CSV (header line, then one line of values). Returns false if the file cannot be opened.
static bool readScenario(const char* path, Scenario& s) {
    std::ifstream file(path);
    if (!file.is_open()) {
        return false;
    }
    std::string line;
    std::getline(file, line);                           // header: skipped
    std::getline(file, line);                           // values
    std::stringstream stream_line(line);
    s.z_init = nextFloat(stream_line);
    s.roll_init = nextFloat(stream_line);
    s.pitch_init = nextFloat(stream_line);
    s.z_target = nextFloat(stream_line);
    s.climb_rate = nextFloat(stream_line);
    s.roll_c = nextFloat(stream_line);
    s.pitch_c = nextFloat(stream_line);
    return true;
}

int main(int argc, char* argv[]) {

    // ---| 1. Arguments and files |---
    if (argc != 4) {
        std::cerr << "Usage: replay <input.csv> <scenario.csv> <output.csv>\n";
        return 1;
    }

    Scenario scenario;
    if (!readScenario(argv[2], scenario)) {
        std::cerr << "Impossible to open scenario file: " << argv[2] << "\n";
        return 1;
    }
    std::ifstream input(argv[1]);
    if (!input.is_open()) {
        std::cerr << "Impossible to open input file: " << argv[1] << "\n";
        return 1;
    }
    std::ofstream output(argv[3]);
    if (!output.is_open()) {
        std::cerr << "Impossible to open output file: " << argv[3] << "\n";
        return 1;
    }
    output << std::setprecision(9);                     // same precision as the Python export
    output << "t,"
              "roll_cpp,pitch_cpp,z_cpp,vz_cpp,"
              "z_c_cpp,T_raw_cpp,Mu_cpp,Mv_cpp,Mw_cpp,F1_cpp,F2_cpp,F3_cpp,F4_cpp\n";

    // ---| 2. Creating calibration, estimators, references, controllers and mixer (once, before the loop) |---
    // Default configs = same values as the Python ones (to keep identical!)

    // Estimation (initial state = real initial state, like in simu.py)
    const ImuCalibration calib;                         // biases = 0, like in Python
    AttitudeState att_init;
    att_init.roll = scenario.roll_init;
    att_init.pitch = scenario.pitch_init;
    AltitudeState alt_init;
    alt_init.alt = scenario.z_init;
    CompFilterAttitude att_filter(AttitudeConfig{}, att_init);
    CompFilterAltitude alt_filter(AltitudeConfig{}, alt_init);

    // References: relative altitude ramp (z_c = z_init + ramp, like in simu.py) and constant attitude command
    const AltitudeRamp alt_ramp(scenario.z_target - scenario.z_init, scenario.climb_rate);
    AttitudeReference att_ref;
    att_ref.roll_c = scenario.roll_c;
    att_ref.pitch_c = scenario.pitch_c;

    // Control
    const ConfigDrone config_drone;
    AltitudeController alt_controller(config_drone, ConfigAltitudeController{});
    AttitudeController att_controller(ConfigAttitudeController{});
    const Mixer mixer(config_drone);

    // ---| 3. Loop over the lines: read -> embedded chain -> write |---
    std::string line;
    std::getline(input, line);                          // first line = header: read to skip it

    int n_lines = 0;                                    // number of steps replayed (sanity check)

    while (std::getline(input, line)) {
        std::stringstream stream_line(line);

        // Inputs (first columns of the input CSV): t,dt,gu,gv,gw,au,av,aw,p (the Python outputs after are not read)
        const float t = nextFloat(stream_line);
        const float dt = nextFloat(stream_line);

        ImuMeasurement raw_imu;
        raw_imu.gu = nextFloat(stream_line);
        raw_imu.gv = nextFloat(stream_line);
        raw_imu.gw = nextFloat(stream_line);
        raw_imu.au = nextFloat(stream_line);
        raw_imu.av = nextFloat(stream_line);
        raw_imu.aw = nextFloat(stream_line);

        BaroMeasurement baro;
        baro.p = nextFloat(stream_line);

        // Drone's main loop (same order as the loop of simu.py)
        // 1. Calibration and estimators
        const ImuMeasurement imu = applyCalibration(raw_imu, calib);
        const AttitudeState att_state = att_filter.update(imu, dt);
        const AltitudeState alt_state = alt_filter.update(att_state, imu, baro, dt);

        // 2. References
        AltitudeReference alt_ref = alt_ramp.step_command(t);
        alt_ref.alt_c += scenario.z_init;

        // 3. Controllers, thrust distribution and anti-windup
        const ThrustCommand T_raw = alt_controller.controller_output(alt_ref, alt_state, att_state);
        const TorqueCommand M_cmd = att_controller.controller_output(att_ref, att_state, imu, dt);
        const MotorThrusts F_cmd = mixer.individual_output(M_cmd, T_raw);

        ThrustCommand T_applied;
        T_applied.T = std::accumulate(F_cmd.F.begin(), F_cmd.F.end(), 0.0f);
        alt_controller.anti_windup(T_applied, dt);
        att_controller.anti_windup(mixer.applied_moments(F_cmd), dt);

        // Outputs (same order as the header)
        output << t << ','
               << att_state.roll << ',' << att_state.pitch << ',' << alt_state.alt << ',' << alt_state.vz << ','
               << alt_ref.alt_c << ',' << T_raw.T << ',' << M_cmd.Mu << ',' << M_cmd.Mv << ',' << M_cmd.Mw << ','
               << F_cmd.F[0] << ',' << F_cmd.F[1] << ',' << F_cmd.F[2] << ',' << F_cmd.F[3] << '\n';
        n_lines++;
    }

    std::cout << "Replayed " << n_lines << " steps: " << argv[1] << " -> " << argv[3] << "\n";
    return 0;
}
