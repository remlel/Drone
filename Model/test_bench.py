from quad_model import *
import matplotlib.pyplot as plt

#-----------------| Test Bench |-----------------#

DT = 0.001          # simulation time step (s)


def no_drag():
    """Parameters without air drag, so that the results can be compared with exact formulas"""
    return QuadParams(drag_lin=0.0, drag_rot=0.0)


def perfect_sensors():
    """Sensors without bias nor noise, to read the true specific force"""
    return SensorConfig(gyro_bias=(0.0, 0.0, 0.0), accel_bias=(0.0, 0.0, 0.0),
                        sigma_gyro=0.0, sigma_accel=0.0, sigma_baro=0.0)


def run(model, commands, T):
    """Runs the model for T seconds. commands(t) returns the 4 motor commands.
    Returns a dict of lists: t, pos, vel, euler, rates, accel (accelerometer reading)."""
    log = dict(t=[], pos=[], vel=[], euler=[], rates=[], accel=[])
    for _ in range(int(round(T / DT))):
        model.step(commands(model.t), DT)
        _, accel, _ = model.sensors()
        log["t"].append(model.t)
        log["pos"].append(list(model.pos))
        log["vel"].append(list(model.vel))
        log["euler"].append(list(model.euler))
        log["rates"].append(list(model.rates))
        log["accel"].append(accel)
    return log


def check(name, ok, details):
    print(f"{name:<40} {details:<60} -> {'OK' if ok else 'FAILED'}")



# ---| Tests |--- #

def test_hover():
    """1) Hover: 4 motors at the hover speed -> the drone must stay still in the air"""
    quad = QuadModel(no_drag(), perfect_sensors())
    w_h = quad.hover_speed()
    quad.reset(pos=(0.0, 0.0, 10.0), motor_speeds=(w_h,) * 4)
    u_h = quad.hover_command()
    log = run(quad, lambda t: (u_h,) * 4, T=5.0)
    dz = max(abs(p[2] - 10.0) for p in log["pos"])
    dang = max(max(abs(a) for a in e) for e in log["euler"])
    check("[1] Hover", dz < 1e-6 and dang < 1e-9,
          f"u_hover = {u_h:.3f}, max |dz| = {dz:.1e} m, max |angle| = {dang:.1e} rad")


def test_free_fall():
    """2) Free fall: motors off -> z = z0 - g t² / 2, accelerometer measures 0"""
    quad = QuadModel(no_drag(), perfect_sensors())
    quad.reset(pos=(0.0, 0.0, 100.0))
    log = run(quad, lambda t: (0.0,) * 4, T=2.0)
    z_theory = [100.0 - 0.5 * G * t * t for t in log["t"]]
    err = max(abs(p[2] - zt) for p, zt in zip(log["pos"], z_theory))
    acc = max(max(abs(a) for a in f) for f in log["accel"])
    # Semi-implicit Euler error on the position: g dt t / 2 (about 1 cm after 2 s)
    check("[2] Free fall", err < 0.5 * G * DT * 2.0 + 1e-6 and acc < 1e-9,
          f"max |z - z_theory| = {err * 100:.2f} cm, max |accel| = {acc:.1e} m/s²")
    return log, z_theory


def test_ground_and_takeoff():
    """3) On the ground below hover: stays at z = 0 and the accelerometer measures (0, 0, g).
       Takeoff with 1.2 x weight: vertical acceleration converges to 0.2 g"""
    quad = QuadModel(no_drag(), perfect_sensors())
    u_h = quad.hover_command()
    log_ground = run(quad, lambda t: (0.5 * u_h,) * 4, T=1.0)
    z_max = max(p[2] for p in log_ground["pos"])
    acc = log_ground["accel"][-1]
    check("[3a] Ground, half hover command", z_max == 0.0 and abs(acc[2] - G) < 1e-9 and abs(acc[0]) + abs(acc[1]) < 1e-9,
          f"max z = {z_max:.1e} m, accel = ({acc[0]:.2f}, {acc[1]:.2f}, {acc[2]:.2f}) m/s²")

    # Thrust is proportional to w², so 1.2 x weight needs sqrt(1.2) x hover command
    quad.reset()
    u_up = math.sqrt(1.2) * u_h
    log = run(quad, lambda t: (u_up,) * 4, T=2.0)
    a_end = quad.acc[2]
    check("[3b] Takeoff, 1.2 x weight", abs(a_end - 0.2 * G) < 0.01 * 0.2 * G,
          f"final vertical acceleration = {a_end:.3f} m/s² (theory {0.2 * G:.3f})")
    return log


def test_torque_signs():
    """4) Signs and values of the torques: speed difference +/- dw on pairs of motors from hover.
       Theory (formulas.md, section 3): roll and pitch: 8 d k_thrust w dw / I, yaw: 8 k_torque w dw / Izz"""
    params = no_drag()
    dw = 10.0
    quad = QuadModel(params, perfect_sensors())
    w_h = quad.hover_speed()
    d = params.arm_length / math.sqrt(2)
    Ixx, Iyy, Izz = params.inertia
    cases = (
        ("[4a] Left motors faster", (+1, -1, -1, +1), 0, +8 * d * params.k_thrust * w_h * dw / Ixx),
        ("[4b] Front motors faster", (+1, +1, -1, -1), 1, -8 * d * params.k_thrust * w_h * dw / Iyy),
        ("[4c] Clockwise motors faster", (+1, -1, +1, -1), 2, +8 * params.k_torque * w_h * dw / Izz),
    )
    for name, signs, axis, theory in cases:
        speeds = tuple(w_h + s * dw for s in signs)
        quad.reset(pos=(0.0, 0.0, 10.0), motor_speeds=speeds)
        _, w_dot, _ = quad.dynamics()
        others = max(abs(w_dot[i]) for i in range(3) if i != axis)
        ok = abs(w_dot[axis] - theory) < 1e-3 * abs(theory) and others < 1e-9
        check(name, ok, f"angular acceleration = {w_dot[axis]:+.3f} rad/s² (theory {theory:+.3f}), others {others:.1e}")


def test_tilted_flight():
    """5) Tilted by 10° in roll, thrust raised to keep the altitude: the drone accelerates sideways,
       and the accelerometer measures (0, 0, g / cos(roll)): its roll angle is 0 (limitation of the attitude filter)"""
    roll0 = math.radians(10.0)
    quad = QuadModel(no_drag(), perfect_sensors())
    w = quad.hover_speed() / math.sqrt(math.cos(roll0))
    quad.reset(pos=(0.0, 0.0, 10.0), euler=(roll0, 0.0, 0.0), motor_speeds=(w,) * 4)
    u = w / quad.params.omega_max
    log = run(quad, lambda t: (u,) * 4, T=2.0)
    au, av, aw = log["accel"][-1]
    roll_acc = math.atan2(av, aw)       # roll from the accelerometer, as in the attitude filter
    a_side = quad.acc[1]
    dz = abs(log["pos"][-1][2] - 10.0)
    ok = abs(aw - G / math.cos(roll0)) < 1e-6 and abs(roll_acc) < 1e-9 and abs(a_side + G * math.tan(roll0)) < 1e-6 and dz < 1e-6
    check("[5] Tilted flight (roll 10°)", ok,
          f"accel W = {aw:.3f} (theory {G / math.cos(roll0):.3f}), roll from accel = {math.degrees(roll_acc):.1f}°")
    print(f"{'':<40} lateral acceleration = {a_side:.3f} m/s² (theory {-G * math.tan(roll0):.3f}), |dz| = {dz:.1e} m")
    return log


def test_open_loop_pulse():
    """6) Open loop: short roll pulse from hover, then hover command again.
       Without control the rate p stays, the roll keeps growing and the drone falls: a controller is needed"""
    quad = QuadModel(QuadParams(), perfect_sensors())
    w_h = quad.hover_speed()
    quad.reset(pos=(0.0, 0.0, 10.0), motor_speeds=(w_h,) * 4)
    u_h = quad.hover_command()
    k = 1.02    # +/- 2 % command on the left / right motors

    def commands(t):
        if t < 0.1:
            return (k * u_h, u_h / k, u_h / k, k * u_h)
        return (u_h,) * 4

    log = run(quad, commands, T=3.0)
    i_1s = int(round(1.0 / DT)) - 1
    print(f"[6] Open loop pulse: roll at 1 s = {math.degrees(log['euler'][i_1s][0]):.1f}°, "
          f"at 3 s = {math.degrees(log['euler'][-1][0]):.1f}°, altitude at 3 s = {log['pos'][-1][2]:.2f} m "
          f"(start 10 m), lateral position = {log['pos'][-1][1]:.2f} m")
    return log



# ---| Displays |--- #

def plot_free_fall_takeoff(log_ff, z_theory, log_to):
    fig, axs = plt.subplots(2, 1, figsize=(9, 7))
    axs[0].plot(log_ff["t"], [p[2] for p in log_ff["pos"]], "r", label="model")
    axs[0].plot(log_ff["t"], z_theory, "k--", label="theory: z0 - g t² / 2")
    axs[0].set_title("Free fall")
    axs[0].set_ylabel("altitude (m)")
    axs[0].legend()
    axs[0].grid(True)
    axs[1].plot(log_to["t"], [p[2] for p in log_to["pos"]], "r", label="altitude (m)")
    axs[1].plot(log_to["t"], [v[2] for v in log_to["vel"]], "b", label="vertical velocity (m/s)")
    axs[1].set_title("Takeoff with 1.2 x weight (motor lag at the start)")
    axs[1].set_xlabel("time (s)")
    axs[1].legend()
    axs[1].grid(True)
    fig.tight_layout()
    return fig


def plot_tilted_flight(log):
    fig, axs = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
    fig.suptitle("Tilted flight: roll 10°, altitude kept, accelerating sideways")
    axs[0].plot(log["t"], [math.degrees(e[0]) for e in log["euler"]], "k--", label="true roll")
    axs[0].plot(log["t"], [math.degrees(math.atan2(a[1], a[2])) for a in log["accel"]], "r",
                label="roll from the accelerometer")
    axs[0].set_ylabel("roll (°)")
    axs[0].legend()
    axs[0].grid(True)
    axs[1].plot(log["t"], [p[1] for p in log["pos"]], "b", label="lateral position Y (m)")
    axs[1].plot(log["t"], [p[2] - 10.0 for p in log["pos"]], "g", label="altitude change (m)")
    axs[1].set_xlabel("time (s)")
    axs[1].legend()
    axs[1].grid(True)
    fig.tight_layout()
    return fig


def plot_open_loop(log):
    fig, axs = plt.subplots(3, 1, figsize=(9, 9), sharex=True)
    fig.suptitle("Open loop: roll pulse of 0.1 s from hover, no control")
    axs[0].plot(log["t"], [math.degrees(e[0]) for e in log["euler"]], "r", label="roll (°)")
    axs[0].plot(log["t"], [math.degrees(w[0]) for w in log["rates"]], "b", label="p (°/s)")
    axs[0].legend()
    axs[0].grid(True)
    axs[1].plot(log["t"], [p[1] for p in log["pos"]], "b", label="lateral position Y (m)")
    axs[1].legend()
    axs[1].grid(True)
    axs[2].plot(log["t"], [p[2] for p in log["pos"]], "g", label="altitude (m)")
    axs[2].set_xlabel("time (s)")
    axs[2].legend()
    axs[2].grid(True)
    fig.tight_layout()
    return fig



# ---| Main |--- #

def main():
    test_hover()
    log_ff, z_theory = test_free_fall()
    log_to = test_ground_and_takeoff()
    test_torque_signs()
    log_tilt = test_tilted_flight()
    log_pulse = test_open_loop_pulse()

    plot_free_fall_takeoff(log_ff, z_theory, log_to)
    plot_tilted_flight(log_tilt)
    plot_open_loop(log_pulse)
    plt.show()


if __name__ == "__main__":
    main()
