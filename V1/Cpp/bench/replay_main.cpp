// Replay bench: runs the C++ estimators of Core/ on the inputs recorded by simu.py,
// and writes their outputs to a CSV, compared afterwards with the Python outputs (compare.py).
//
// Usage: replay <input.csv> <output.csv> [alt_init_m roll_init_deg pitch_init_deg]
//   The initial state must be the same as the Python filters' one (see main() of simu.py):
//   takeoff_nominal.csv -> 0 0 0      takeoff_tilted.csv -> 1 15 -10
//
// This program runs on the PC only: std::string, files and std::cout are allowed here: not embedded.


// ---| Core/ |---
#include "estimator/imu_calibration.hpp"                     // ImuCalibration, applyCalibration
#include "common/math_utils.hpp"                             // kDegToRad
#include "common/io_types.hpp"                               // ImuMeasurement, BaroMeasurement, AttitudeState, AltitudeState
#include "estimator/attitude/comp_filter_attitude.hpp"       // CompFilterAttitude
#include "estimator/altitude/comp_filter_altitude.hpp"       // CompFilterAltitude

// ---| Standard library |---
#include <fstream>      // std::ifstream (read a file), std::ofstream (write a file)
#include <iomanip>      // std::setprecision
#include <iostream>     // std::cout, std::cerr
#include <sstream>      // std::stringstream (cut a line into cells)
#include <string>       // std::string, std::getline, std::stof


// Reads the next cell of a CSV line (until the next comma) and converts it to a float.
static float nextFloat(std::stringstream& stream_line) {
    std::string cell;
    std::getline(stream_line, cell, ',');
    return std::stof(cell);
}

int main(int argc, char* argv[]) {

    // ---| 1. Arguments of the program |---
    // argv[0] is the program name, argv[1] the input CSV, argv[2] the output CSV.
    if (argc != 3 && argc != 6) {
        std::cerr << "Usage: replay <input.csv> <output.csv> [alt_init_m roll_init_deg pitch_init_deg]\n";
        return 1;
    }

    // Initial state of the filters (0 by default (written in io_types.hpp))
    AttitudeState att_init;      
    AltitudeState alt_init;     
    if (argc == 6) {
        alt_init.alt = std::stof(argv[3]);
        att_init.roll = std::stof(argv[4]) * kDegToRad;
        att_init.pitch = std::stof(argv[5]) * kDegToRad;
    }

    // ---| 2. Opening the files |---
    std::ifstream input(argv[1]);
    if (!input.is_open()) {
        std::cerr << "Impossible to open input file: " << argv[1] << "\n";
        return 1;
    }
    std::ofstream output(argv[2]);
    if (!output.is_open()) {
        std::cerr << "Impossible to open output file: " << argv[2] << "\n";
        return 1;
    }
    output << std::setprecision(9);                     // same precision as the Python export
    output << "t,roll_cpp,pitch_cpp,z_cpp,vz_cpp\n";    // header of the output CSV

    // ---| 3. Creating the calibration and the filters |---
    // Default configs = same values as the Python FilterConfig (to keep identical!)
    const ImuCalibration calib;                         // biases = 0 (like in Python simu)
    CompFilterAttitude att_filter(AttitudeConfig{}, att_init);
    CompFilterAltitude alt_filter(AltitudeConfig{}, alt_init);

    // ---| 4. Loop over the lines: read -> filters -> write |---
    std::string line;
    std::getline(input, line);                          // first line = header: read to skip it

    int n_lines = 0;                                    // number of steps replayed (sanity check)

    while (std::getline(input, line)) {
        std::stringstream stream_line(line);

        // Columns of the input CSV: t,dt,gu,gv,gw,au,av,aw,p,(& Python outputs, not used here)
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

        // Same sequence as the drone's main loop
        const ImuMeasurement imu = applyCalibration(raw_imu, calib);
        const AttitudeState att = att_filter.update(imu, dt);
        const AltitudeState alt = alt_filter.update(att, imu, baro, dt);

        output << t << ',' << att.roll << ',' << att.pitch << ',' << alt.alt << ',' << alt.vz << '\n';
        n_lines++;
    }

    std::cout << "Replayed " << n_lines << " steps: " << argv[1] << " -> " << argv[2] << "\n";
    return 0;
}
