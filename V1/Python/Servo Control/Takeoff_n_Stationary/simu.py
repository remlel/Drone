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



# ------------------------------------------------------------------------------------------------------------
# Simulation parameters
# ------------------------------------------------------------------------------------------------------------

DT = 0.005                         # Time step [s] (200 Hz loop)
T_END = 15.0                       # Duration of each simulation [s]
Z_TARGET = 3.0                     # Targeted altitude [m]
ROLL_TARGET = 0                    # Targeted roll [rad]
PITCH_TARGET = 0                   # Targeted pitch [rad]
CLIMB_RATE = 1.0                   # Maximum climb rate of the altitude reference [m/s]

INIT_ESTIMATORS_AT_TRUTH = True    # True: the estimators start at the real initial state (isolates the controller behaviour)



def build_estimators(alt_init, roll_init, pitch_init):
    """Creates the two complementary filters. Adapt here if their constructors take arguments."""
    attitude_cfg = AttitudeConfig()
    altitude_cfg = AltitudeConfig()
    return AttitudeFilter(attitude_cfg, roll_init, pitch_init), AltitudeFilter(altitude_cfg, alt_init)



def run_simulation(z_init: float, roll_init: float, pitch_init: float, airborne: bool):
    """Runs the closed loop (sensors -> estimators -> controllers -> motors -> dynamics) and returns the logged signals."""

    config = ConfigDrone()

    # Reference: ramp from z_init to Z_TARGET
    ref_alt = AltitudeReference(Z_TARGET - z_init, CLIMB_RATE)
    ref_att = AttitudeReference(ROLL_TARGET, PITCH_TARGET)

    # Real system
    sensors = Sensors(config)
    motors = MotorModel(config)
    vertical = VerticalDynamics(config, z_init=z_init)
    attitude = AttitudeDynamics(config, roll_init=roll_init, pitch_init=pitch_init)
    if airborne:
        motors.F_real = [config.m_drone * G / 4] * 4       # Motors already spinning at the hover thrust

    # Control
    alt_ctrl = AltitudeController(config, ConfigAltitudeController())
    att_ctrl = AttitudeController(config, ConfigAttitudeController())
    mixer = IndividualThrust(config)

    # Estimation
    att_filter, alt_filter = build_estimators(z_init, roll_init, pitch_init)

    # Logs
    n = int(T_END / DT)
    names = ["t", "z_c", "z", "z_est", "vz", "vz_est", "roll", "roll_est", "pitch", "pitch_est",
             "T_raw", "T_app", "T_real", "Mu", "Mv", "Mw", "r"]
    log = {name: np.zeros(n) for name in names}
    log["F_cmd"] = np.zeros((n, 4))
    log["F_real"] = np.zeros((n, 4))
    log["gyro"] = np.zeros((n, 3))     # gu, gv, gw [rad/s] (raw measurements given to the estimators)
    log["accel"] = np.zeros((n, 3))    # au, av, aw [m/s²] (raw measurements given to the estimators)
    log["p"] = np.zeros(n)             # pressure [Pa] (raw measurement given to the altitude estimator)

    # Simulation loop
    for k in range(n):
        t = k * DT

        # 1. Sensors (measurements of the real state)
        gyro = sensors.gyroscope(attitude.p, attitude.q, attitude.r)
        accel = sensors.accelerometer(attitude.roll, attitude.pitch, vertical.az)
        pressure = sensors.barometer(vertical.z)

        # 2. Estimators
        roll_est, pitch_est = att_filter.update(gyro, accel, DT)
        z_est = alt_filter.update(roll_est, pitch_est, accel, pressure, DT)
        vz_est = alt_filter.vz
        
        # 3. Controllers, thrust distribution and anti-windup
        z_c = z_init + ref_alt.step_command(t)
        roll_c = ref_att.step_command(t)[0]
        pitch_c = ref_att.step_command(t)[1]
        T_raw = alt_ctrl.controller_output(z_c, z_est, vz_est, roll_est, pitch_est, DT)
        Mu, Mv, Mw = att_ctrl.controller_output(roll_c, roll_est, pitch_c, pitch_est, DT, *gyro)
        F_cmd = mixer.individual_output(Mu, Mv, Mw, T_raw)
        alt_ctrl.anti_windup(sum(F_cmd), DT)
        att_ctrl.anti_windup(*mixer.applied_moments(*F_cmd), DT)

        # Logs of this step (real state before the step, estimates and commands computed from it)
        log["t"][k] = t
        log["gyro"][k], log["accel"][k], log["p"][k] = gyro, accel, pressure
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
    log["scenario"] = {"z_init": z_init, "roll_init": roll_init, "pitch_init": pitch_init,
                       "z_target": Z_TARGET, "climb_rate": CLIMB_RATE, "roll_c": ROLL_TARGET, "pitch_c": PITCH_TARGET}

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
    log_1 = run_simulation(z_init=0.0, roll_init=0.0, pitch_init=0.0, airborne=False)
    export_bench(log_1, "takeoff_nominal")
    plot_results(log_1, "Simulation 1 - Nominal take-off (level, on the ground)", "simu_takeoff_nominal.png")

    # Simulation 2: recovery during the climb. The drone starts already in the air (1 m), tilted, at rest, motors at hover thrust
    log_2 = run_simulation(z_init=1.0, roll_init=math.radians(15), pitch_init=math.radians(-10), airborne=True)
    export_bench(log_2, "takeoff_tilted")
    plot_results(log_2, "Simulation 2 - Recovery from a tilted attitude while climbing", "simu_takeoff_tilted.png")

    plt.show()



if __name__ == "__main__":
    main()