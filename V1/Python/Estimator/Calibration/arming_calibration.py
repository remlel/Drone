"""
Arming calibration: measures the gyro bias and the reference pressure p_ref while the drone sits still on the ground, motors off.
Done at each arming, as late as possible before take-off (thermal drift of the gyro, weather drift of the pressure).
The same window also gives the initial roll & pitch (ground not perfectly level), from the mean accelerometer.

Usage: call update() at each time step with the measurements until it returns True, then read gyro_bias, p_ref, roll_init and pitch_init.
Deciding when to start and giving up if it never succeeds is the job of the caller (state machine in the firmware).
"""

from dataclasses import dataclass
import math

from comp_filter_roll_pitch import ComplementaryFilter as AttitudeFilter     # accel_angles(): roll & pitch of a still accelerometer



@dataclass
class ConfigArmingCalibration:
    n_samples: int = 200              # Number of still samples averaged (200 x 5 ms = 1 s)
    gyro_spread_max: float = 0.05     # Max spread (max - min) of each gyro axis over the window to consider the drone still [rad/s]
                                      # (noise 0.005 rad/s -> spread ~0.03 rad/s over 200 samples) (Tuning required)



class ArmingCalibration:
    """Measures the gyro bias and the ground pressure while the drone sits still, motors off."""

    def __init__(self, config: ConfigArmingCalibration):
        self.config = config

        # Results, valid once update() returned True
        self.gyro_bias = (0.0, 0.0, 0.0)    # rad/s
        self.p_ref = 0.0                    # Pa
        self.roll_init = 0.0                # rad
        self.pitch_init = 0.0               # rad

        self.reset()

    def reset(self):
        """Restarts the averaging window (at creation, and each time the drone moves)."""
        self.n = 0                                      # Number of samples in the window
        self.sum_gyro = [0.0, 0.0, 0.0]                 # Sums of gu, gv, gw [rad/s]
        self.min_gyro = [math.inf, math.inf, math.inf]  # Min of gu, gv, gw over the window [rad/s]
        self.max_gyro = [-math.inf, -math.inf, -math.inf]
        self.sum_accel = [0.0, 0.0, 0.0]                # Sums of au, av, aw [m/s²]
        self.sum_p = 0.0                                # Sum of the pressures [Pa]

    def update(self, gyro: tuple, accel: tuple, p: float):
        """gyro = raw (gu, gv, gw) [rad/s]; accel = (au, av, aw) already corrected from its bias [m/s²]; p = raw pressure [Pa].
        Returns True once n_samples consecutive still samples have been averaged, False before."""

        # Spread of each gyro axis over the window, this sample included.
        lo = [min(m, g) for m, g in zip(self.min_gyro, gyro)]
        hi = [max(m, g) for m, g in zip(self.max_gyro, gyro)]

        # Drone moved: the window restarts, with this sample as its first one
        if any(h - l > self.config.gyro_spread_max for l, h in zip(lo, hi)):
            self.reset()
            lo, hi = list(gyro), list(gyro)

        self.min_gyro, self.max_gyro = lo, hi

        # Accumulating the new sample
        self.sum_gyro = [s + g for s, g in zip(self.sum_gyro, gyro)]
        self.sum_accel = [s + a for s, a in zip(self.sum_accel, accel)]
        self.sum_p += p
        self.n += 1

        if self.n < self.config.n_samples:
            return False

        # Window complete: the mean of a still gyro is its bias, the mean pressure on the ground is p_ref
        self.gyro_bias = tuple(s / self.n for s in self.sum_gyro)
        self.p_ref = self.sum_p / self.n

        # Mean accelerometer = gravity seen in the body frame: gives the tilt of the ground (mean first, then 2 atan2 only)
        au, av, aw = (s / self.n for s in self.sum_accel)
        self.roll_init, self.pitch_init = AttitudeFilter.accel_angles(au, av, aw)

        return True
