#pragma once
#include "../../common/io_types.hpp"

// IMU calibration, shared by all estimators: applied once, upstream of the filters.
// All values are arbitrary defaults, to be calibrated with the real hardware.
struct ImuCalibration {
    ImuMeasurement bias{};      // gyro bias [rad/s] & accel bias [m/s²] (tuning required)
};

// Returns the IMU measurement corrected from its biases.
inline ImuMeasurement applyCalibration(const ImuMeasurement& raw, const ImuCalibration& calib) {
    ImuMeasurement imu;
    imu.gu = raw.gu - calib.bias.gu;
    imu.gv = raw.gv - calib.bias.gv;
    imu.gw = raw.gw - calib.bias.gw;
    imu.au = raw.au - calib.bias.au;
    imu.av = raw.av - calib.bias.av;
    imu.aw = raw.aw - calib.bias.aw;
    return imu;
}
