from pathlib import Path
import sys
import math
import numpy as np
import matplotlib.pyplot as plt



V1 = Path(__file__).resolve().parent         # .../Servo Control/Takeoff_n_Stationary
ROOT = V1.parent.parent                      # Folder containing "Servo Control" and "Estimator" folder
ESTIMATOR_DIR =  ROOT / "Estimator"          # Path to "Estimator folder"
BENCH_DATA_DIR = ROOT.parent / "Cpp" / "bench" / "data"   # CSV exports replayed by the C++ bench (V1/Cpp/bench/data)


# Every sub-folder of the estimator folder is added to the search path
for d in [ESTIMATOR_DIR, *ESTIMATOR_DIR.rglob("*")]:
    if d.is_dir() and d.name != "__pycache__":
        sys.path.append(str(d))

from command_loop import *
from comp_filter_roll_pitch import (ComplementaryFilter as AttitudeFilter, FilterConfig as AttitudeConfig)     # Estimates roll & pitch (gyro + accelerometer)
from comp_filter_altitude import (ComplementaryFilter as AltitudeFilter, FilterConfig as AltitudeConfig)       # Estimates altitude (accelerometer + barometer)
from arming_calibration import (ArmingCalibration, ConfigArmingCalibration)                                    # Measures gyro bias & reference pressure before take-off
from imu_calibration import ImuCalibration                                                                     # Removes the IMU biases from the raw measurements



# ------------------------------------------------------------------------------------------------------------
# Simulation parameters
# ------------------------------------------------------------------------------------------------------------

DT = 0.005                         # Time step [s] (200 Hz loop)
T_END = 15.0                       # Duration of each simulation [s]
Z_TARGET = 3.0                     # Targeted altitude [m]
ROLL_TARGET = 0                    # Targeted roll [rad]
PITCH_TARGET = 0                   # Targeted pitch [rad]
CLIMB_RATE = 1.0                   # Maximum climb rate of the altitude reference [m/s]

CALIB_TIMEOUT = 5.0                # Arming calibration abandoned if the drone is not still during this time [s]



def calibrate_on_ground(sensors: Sensors, imu_calib: ImuCalibration, roll_ground: float, pitch_ground: float):
    """Phase 1, before the flight: drone still on the ground (true rates = 0, z = 0, tilted as the ground), motors off.
    Feeds the arming calibration until it is done and returns it (gyro_bias, p_ref, roll_init, pitch_init).
    The accelerometer is corrected from its bias (known beforehand), the gyro not yet (its bias is what is measured).
    In the firmware, this phase will be started by the ARM command and supervised by the state machine."""

    calib = ArmingCalibration(ConfigArmingCalibration())

    for _ in range(int(CALIB_TIMEOUT / DT)):
        gyro_raw = sensors.gyroscope(0.0, 0.0, 0.0)
        accel_raw = sensors.accelerometer(roll_ground, pitch_ground, 0.0)
        pressure = sensors.barometer(0.0)
        _, accel = imu_calib.apply_calibration(gyro_raw, accel_raw)
        if calib.update(gyro_raw, accel, pressure):
            return calib

    raise RuntimeError("Arming calibration failed: the drone never stayed still long enough")



def build_estimators(calib: ArmingCalibration):
    """Creates the two complementary filters from the results of the arming calibration:
    initial roll & pitch measured on the ground, altitude 0 at p_ref."""
    attitude_cfg = AttitudeConfig()
    altitude_cfg = AltitudeConfig(p_ref=calib.p_ref)
    return AttitudeFilter(attitude_cfg, calib.roll_init, calib.pitch_init), AltitudeFilter(altitude_cfg, 0.0)



def run_simulation(roll_ground: float, pitch_ground: float):
    """The drone starts on the ground, motors off, tilted as the ground (roll_ground, pitch_ground) [rad].
    Phase 1: arming calibration. Phase 2: closed loop (sensors -> calibration -> estimators -> controllers -> motors -> dynamics).
    Returns the logged signals of phase 2 (t = 0 at the start of the flight)."""

    config = ConfigDrone()

    # Reference: ramp from the ground to Z_TARGET
    ref_alt = AltitudeReference(Z_TARGET, CLIMB_RATE)
    ref_att = AttitudeReference(ROLL_TARGET, PITCH_TARGET)

    # Real system
    sensors = Sensors(config)
    motors = MotorModel(config)
    vertical = VerticalDynamics(config)
    attitude = AttitudeDynamics(config, roll_init=roll_ground, pitch_init=pitch_ground)

    # Control
    alt_ctrl = AltitudeController(config, ConfigAltitudeController())
    att_ctrl = AttitudeController(config, ConfigAttitudeController())
    mixer = IndividualThrust(config)

    # Phase 1: arming calibration. The accelerometer bias is known beforehand (6-face method, zero here),
    # the gyro bias is stored once measured. The estimators are then created once, from the calibration results
    imu_calib = ImuCalibration()
    arming_calib = calibrate_on_ground(sensors, imu_calib, roll_ground, pitch_ground)
    imu_calib.gyro_bias = arming_calib.gyro_bias
    att_filter, alt_filter = build_estimators(arming_calib)

    # Logs
    n = int(T_END / DT)
    names = ["t", "z_c", "z", "z_est", "vz", "vz_est", "roll", "roll_est", "pitch", "pitch_est",
             "T_raw", "T_app", "T_real", "Mu", "Mv", "Mw", "r"]
    log = {name: np.zeros(n) for name in names}
    log["F_cmd"] = np.zeros((n, 4))
    log["F_real"] = np.zeros((n, 4))
    log["gyro"] = np.zeros((n, 3))     # gu, gv, gw [rad/s] (raw measurements, before calibration)
    log["accel"] = np.zeros((n, 3))    # au, av, aw [m/s²] (raw measurements, before calibration)
    log["p"] = np.zeros(n)             # pressure [Pa] (raw measurement given to the altitude estimator)

    # Simulation loop
    for k in range(n):
        t = k * DT

        # 1. Sensors (measurements of the real state)
        gyro_raw = sensors.gyroscope(attitude.p, attitude.q, attitude.r)
        accel_raw = sensors.accelerometer(attitude.roll, attitude.pitch, vertical.az)
        pressure = sensors.barometer(vertical.z)

        # 2. Calibration (biases removed once, for the estimators and the controllers) and estimators
        gyro, accel = imu_calib.apply_calibration(gyro_raw, accel_raw)
        roll_est, pitch_est = att_filter.update(gyro, accel, DT)
        z_est = alt_filter.update(roll_est, pitch_est, accel, pressure, DT)
        vz_est = alt_filter.vz
        
        # 3. Controllers, thrust distribution and anti-windup
        z_c = ref_alt.step_command(t)
        roll_c = ref_att.step_command(t)[0]
        pitch_c = ref_att.step_command(t)[1]
        T_raw = alt_ctrl.controller_output(z_c, z_est, vz_est, roll_est, pitch_est, DT)
        Mu, Mv, Mw = att_ctrl.controller_output(roll_c, roll_est, pitch_c, pitch_est, DT, *gyro)
        F_cmd = mixer.individual_output(Mu, Mv, Mw, T_raw)
        alt_ctrl.anti_windup(sum(F_cmd), DT)
        att_ctrl.anti_windup(*mixer.applied_moments(*F_cmd), DT)

        # Logs of this step (real state before the step, estimates and commands computed from it)
        log["t"][k] = t
        log["gyro"][k], log["accel"][k], log["p"][k] = gyro_raw, accel_raw, pressure
        log["z_c"][k], log["z"][k], log["z_est"][k] = z_c, vertical.z, z_est
        log["vz"][k], log["vz_est"][k] = vertical.vz, vz_est
        log["roll"][k], log["roll_est"][k] = attitude.roll, roll_est
        log["pitch"][k], log["pitch_est"][k] = attitude.pitch, pitch_est
        log["r"][k] = attitude.r
        log["T_raw"][k], log["T_app"][k] = T_raw, sum(F_cmd)
        log["Mu"][k], log["Mv"][k], log["Mw"][k] = Mu, Mv, Mw
        log["F_cmd"][k] = F_cmd

        # 4. Motors and real dynamics
        F_real = motors.thrust_output(*F_cmd, DT)
        roll, pitch = attitude.resulting_attitude(*F_real, DT)
        vertical.resulting_motion(sum(F_real), roll, pitch, DT)

        log["T_real"][k] = sum(F_real)
        log["F_real"][k] = F_real

    log["config"] = config

    # Scenario parameters, needed by the C++ replay to build the same filters and references [m, rad, m/s]
    # roll_init & pitch_init = initial state of the filters (measured by the calibration), not the real tilt of the ground
    log["scenario"] = {"z_init": 0.0, "roll_init": arming_calib.roll_init, "pitch_init": arming_calib.pitch_init,
                       "z_target": Z_TARGET, "climb_rate": CLIMB_RATE, "roll_c": ROLL_TARGET, "pitch_c": PITCH_TARGET,
                       "bu": imu_calib.gyro_bias[0], "bv": imu_calib.gyro_bias[1], "bw": imu_calib.gyro_bias[2],
                       "p_ref": alt_filter.config.p_ref}     # results of the arming calibration [rad/s, Pa]

    return log



def export_bench(log: dict, name: str):
    """Writes one simulation for the C++ replay bench, in BENCH_DATA_DIR:
    - <name>.csv          : one line per step = inputs of the embedded code, then Python outputs (suffix _py)
    - <name>_scenario.csv : one line = initial state and references of the simulation
    The output columns (roll .. F4) are in the same order as the C++ ones (suffix _cpp) written by replay_main.cpp."""

    BENCH_DATA_DIR.mkdir(parents=True, exist_ok=True)
    n = len(log["t"])

    columns = np.column_stack([
        log["t"], np.full(n, DT),                                           # time [s], time step [s]
        log["gyro"], log["accel"], log["p"],                                # inputs: gu, gv, gw, au, av, aw, p
        log["roll_est"], log["pitch_est"], log["z_est"], log["vz_est"],     # Python outputs: estimators
        log["z_c"], log["T_raw"], log["Mu"], log["Mv"], log["Mw"], log["F_cmd"],  # Python outputs: control (F_cmd = 4 columns)
    ])
    header = ("t,dt,gu,gv,gw,au,av,aw,p,"
              "roll_py,pitch_py,z_py,vz_py,"
              "z_c_py,T_raw_py,Mu_py,Mv_py,Mw_py,F1_py,F2_py,F3_py,F4_py")
    np.savetxt(BENCH_DATA_DIR / f"{name}.csv", columns, delimiter=",", fmt="%.9g", header=header, comments="")

    scenario = log["scenario"]
    np.savetxt(BENCH_DATA_DIR / f"{name}_scenario.csv", [list(scenario.values())], delimiter=",", fmt="%.9g",
               header=",".join(scenario.keys()), comments="")



def plot_results(log: dict, title: str, filename: str):
    """Plots the real state, the estimates and the commands of one simulation."""

    config = log["config"]
    t = log["t"]
    deg = 180.0 / math.pi

    fig, axs = plt.subplots(4, 2, figsize=(14, 12), sharex=True)
    fig.suptitle(title, fontsize=14, weight="bold")

    # Altitude
    ax = axs[0, 0]
    ax.plot(t, log["z_c"], "k--", label="command $z_c$")
    ax.plot(t, log["z"], label="real $z$")
    ax.plot(t, log["z_est"], alpha=0.7, label="estimated $\\hat z$")
    ax.set_ylabel("Altitude [m]")

    # Vertical speed
    ax = axs[0, 1]
    ax.plot(t, log["vz"], label="real $v_z$")
    ax.plot(t, log["vz_est"], alpha=0.7, label="estimated $\\hat v_z$")
    ax.set_ylabel("Vertical speed [m/s]")

    # Roll
    ax = axs[1, 0]
    ax.axhline(0.0, color="k", ls="--", label="command")
    ax.plot(t, log["roll"] * deg, label="real roll")
    ax.plot(t, log["roll_est"] * deg, alpha=0.7, label="estimated roll")
    ax.set_ylabel("Roll [deg]")

    # Pitch
    ax = axs[1, 1]
    ax.axhline(0.0, color="k", ls="--", label="command")
    ax.plot(t, log["pitch"] * deg, label="real pitch")
    ax.plot(t, log["pitch_est"] * deg, alpha=0.7, label="estimated pitch")
    ax.set_ylabel("Pitch [deg]")

    # Individual motor thrusts: the commands (after the mixer and its saturation) are the setpoints of each motor
    ax = axs[2, 0]
    for i in range(4):
        ax.plot(t, log["F_cmd"][:, i], label=f"$F_{i + 1}$ command")
    ax.axhline(config.F_max, color="r", ls=":", label="$F_{max}$")
    ax.axhline(0.0, color="r", ls=":")
    ax.set_ylabel("Motor thrusts [N]")

    # Total thrust: what the altitude controller asks, what the saturated motors are commanded, what they really deliver
    ax = axs[2, 1]
    ax.plot(t, log["T_raw"], alpha=0.6, label="asked $T^{raw}$")
    ax.plot(t, log["T_app"], label="commanded $\\sum F_i^{sat}$")
    ax.plot(t, log["T_real"], label="real (after motor lag)")
    ax.axhline(config.m_drone * G, color="k", ls="--", label="weight $mg$")
    ax.axhline(config.T_max, color="r", ls=":", label="$T_{max}$")
    ax.set_ylabel("Total thrust [N]")

    # Yaw rate: commanded to 0 (the yaw angle is free, only its rate is damped)
    ax = axs[3, 0]
    ax.axhline(0.0, color="k", ls="--", label="command")
    ax.plot(t, log["r"] * deg, label="real yaw rate $r$")
    ax.set_ylabel("Yaw rate [deg/s]")
    ax.set_xlabel("Time [s]")

    # Yaw moment commanded by the yaw rate loop; at steady state it should cancel the disturbance (-Mw_dist)
    ax = axs[3, 1]
    ax.plot(t, log["Mw"], label="commanded $M_w$")
    ax.axhline(-config.Mw_dist, color="r", ls="--", label="$-M_w^{dist}$ (cancels the disturbance)")
    ax.set_ylabel("Yaw moment [N.m]")
    ax.set_xlabel("Time [s]")

    for ax in axs.flat:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc="best")

    fig.tight_layout()



def main():

    # Simulation 1: nominal take-off, drone level on the ground, motors off, no disturbance
    log_1 = run_simulation(roll_ground=0.0, pitch_ground=0.0)
    export_bench(log_1, "takeoff_nominal")
    plot_results(log_1, "Simulation 1 - Nominal take-off (level, on the ground)", "simu_takeoff_nominal.png")

    # Simulation 2: take-off from a tilted ground. The drone must level itself while climbing
    log_2 = run_simulation(roll_ground=math.radians(15), pitch_ground=math.radians(-10))
    export_bench(log_2, "takeoff_tilted")
    plot_results(log_2, "Simulation 2 - Take-off from a tilted ground (roll 15°, pitch -10°)", "simu_takeoff_tilted.png")

    plt.show()



if __name__ == "__main__":
    main()