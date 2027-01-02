"""
IMU calibration (same role as Cpp/Core/estimator/imu_calibration.hpp):
biases removed once, upstream of the estimators AND of the controllers (the rate loops use the gyro too).
"""

from dataclasses import dataclass



@dataclass
class ImuCalibration:
    gyro_bias: tuple = (0.0, 0.0, 0.0)      # rad/s, measured at each arming (ArmingCalibration)
    accel_bias: tuple = (0.0, 0.0, 0.0)     # m/s², measured once and for all (6-face method, with the firmware)

    def apply_calibration(self, gyro_raw: tuple, accel_raw: tuple):
        """Returns the gyro (gu, gv, gw) [rad/s] and accelerometer (au, av, aw) [m/s²] measurements corrected from their biases."""

        gyro = tuple(g - b for g, b in zip(gyro_raw, self.gyro_bias))
        accel = tuple(a - b for a, b in zip(accel_raw, self.accel_bias))

        return gyro, accel
