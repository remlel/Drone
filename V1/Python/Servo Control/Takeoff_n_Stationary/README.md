# Take-off and Stationary Flight – V1 Simulation

## Introduction

This folder contains the first version (V1) of the flight control of the drone: take off to a given altitude, then hold it with a stable attitude. The theory (models, control laws, anti-windup) is detailed in [formulas.md](formulas.md).

`simu.py` runs the **complete closed loop**, each block being the one implemented for the drone:

> simulated sensors → IMU calibration (bias removal) → complementary filters (attitude and altitude) → altitude and attitude controllers → thrust distribution and saturation → motors → vertical and attitude dynamics

Unlike the previous variant, which only controlled the altitude with no stabilisation and no estimation, the controllers here only see the **estimated** state, produced by our own complementary filters from noisy gyroscope, accelerometer and barometer measurements.

The roll, the pitch and the altitude are regulated. The yaw angle is not (no magnetometer), but the yaw rate measured by the gyroscope is held at zero, so that a reaction torque mismatch between the propellers (simulated by a constant yaw disturbance) does not make the drone spin. The target altitude is reached through a ramp of limited climb rate.

Before each flight, an **arming calibration** runs on the ground, drone still and motors off (`calibrate_on_ground`, class `ArmingCalibration` in [Estimator/Calibration](../../Estimator/Calibration)): it averages 1 s of measurements to get the gyro bias and the reference pressure `p_ref`, restarting the window if the drone moves. The simulated sensors have the defects it must correct (`ConfigDrone`): a constant gyro bias (about 0.01 rad/s per axis) and a ground pressure of 100 800 Pa instead of the standard 101 325 Pa. The same window also gives the initial roll and pitch of the attitude filter: at rest, the mean accelerometer points along gravity, which gives the tilt of the ground.

## Simulation 1 – Nominal take-off

The drone starts on the ground, level, with the motors off, and takes off to the target altitude.

![Nominal take-off](Uploads/nominal_takeoff.png)

- **Altitude**: the drone follows the ramp with about one second of lag, overshoots the target by roughly 0.4 m, then comes back to it slowly. The overshoot comes from the integral term, which accumulates while the drone lags behind the ramp. The estimated altitude and vertical speed follow the real ones closely.
- **Attitude**: the roll and pitch stay within about ±0.1°. At this scale, the estimated curves are mostly the **noise of the estimator**, the real angles moving much less.
- **Thrust**: the total thrust goes slightly above the weight during the climb, then settles around it. The motors are far from their limits, so no saturation occurs. Their commands form two pairs (1 & 3, 2 & 4) about 0.2 N apart: this is the differential thrust that produces the yaw moment cancelling the disturbance.
- **Yaw rate**: a short peak of about 3.5°/s while the integral builds up, then the yaw rate stays at zero, the commanded yaw moment settling on the opposite of the disturbance.

## Simulation 2 – Take-off from a tilted ground

The drone starts on the ground, motors off, on a slope giving a roll of 15° and a pitch of −10°. It must level itself while taking off to the target altitude.

![Take-off from a tilted ground](Uploads/tilted_ground.png)

- **Attitude**: both angles are brought back to zero in about half a second, with an overshoot of about 1°, and then stay there. The estimated angles follow the real ones from the start, the attitude filter being initialised by the calibration.
- **Motors**: the four commands differ at the beginning to create the correcting moments, then settle on the two pairs of the yaw compensation. They stay within the limits.
- **Altitude**: the levelling is over before the drone has really left the ground, so the altitude behaves as in the nominal case.

## Conclusion

These two simulations complete the first step of phase 1: **take-off, stabilisation and altitude hold**, with the whole chain running on our own implementations (control laws, estimators, motor and dynamics models). The loop is stable in the nominal case, levels itself quickly from a large initial tilt, and rejects a constant yaw disturbance.

Limits to keep in mind: the simulation is idealised (inertias, motor constants, propeller torque coefficient $k_\psi$ and noise levels are estimates, no aerodynamics, no horizontal motion), the yaw disturbance is constant (even on the ground), the ground contact is only vertical (on the slope, the drone can already rotate before leaving the ground), the saturations and anti-windup are not stressed in these scenarios, and the altitude overshoot could be reduced (lower integral gain or feedforward of the ramp speed).