"""
Quadrotor model (simulator):
1) core model
    Inputs: motor commands (0 to 1), time step
    Outputs: true state (position, velocity, attitude, body rates) and simulated sensors (gyro, accelerometer, barometer)
2) synthetic test bench (see test_bench.py).

Conventions:
-> reference frame: X forward, Y left, Z up.
-> body frame: U forward, V left, W up.
Angles in radians, angular velocities in rad/s, accelerations in m/s², altitude in m, pressure in Pa.
All parameters are estimates for an F450 frame, 2212 920KV motors, 1045 propellers and a 3S battery.
They have to be measured on the hardware (see formulas.md, section 9).
"""

from dataclasses import dataclass
import math
import random

G = 9.81

# Quad X seen from above, motor index -> (sign of U position, sign of V position, spin)
# spin = +1: propeller turns counter-clockwise seen from above (spin vector along +W)
# Diagonal motors turn in the same direction so that the reaction torques cancel at equal speeds
MOTOR_LAYOUT = (
    (+1, +1, -1),   # 0: front-left,  clockwise
    (+1, -1, +1),   # 1: front-right, counter-clockwise
    (-1, -1, -1),   # 2: back-right,  clockwise
    (-1, +1, +1),   # 3: back-left,   counter-clockwise
)



@dataclass
class QuadParams:
    mass: float = 1.3                           # take-off mass with battery kg (Measurement required)
    arm_length: float = 0.225                   # center to motor axis m (F450)
    inertia: tuple = (0.011, 0.011, 0.020)      # (Ixx, Iyy, Izz) kg·m² (Measurement required)
    k_thrust: float = 1.06e-5                   # thrust = k_thrust * w² N/(rad/s)² (Measurement required)
    k_torque: float = 1.7e-7                    # reaction torque = k_torque * w² N·m/(rad/s)² (Measurement required)
    omega_max: float = 840.0                    # propeller speed at full command rad/s (Measurement required)
    tau_motor: float = 0.04                     # motor time constant s (Measurement required)
    drag_lin: float = 0.3                       # linear air drag N/(m/s) (Tuning required)
    drag_rot: float = 0.002                     # rotational air drag N·m/(rad/s) (Tuning required)


@dataclass
class SensorConfig:
    gyro_bias: tuple = (0.02, -0.015, 0.01)     # rad/s (same values as the attitude test bench)
    accel_bias: tuple = (0.15, -0.10, 0.20)     # m/s² (same values as the attitude test bench)
    sigma_gyro: float = 0.005                   # rad/s
    sigma_accel: float = 0.25                   # m/s²
    sigma_baro: float = 0.3                     # barometer noise, as an altitude m
    p_ref: float = 101325.0                     # ground pressure Pa
    scale_height: float = 8436.0                # scale height of the atmosphere m
    seed: int = 0



# ---| Geometry helpers |--- #

def rotation(roll, pitch, yaw):
    """Body -> world rotation matrix R = Rz(yaw) Ry(pitch) Rx(roll), as nested lists."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp,     cp * sr,                cp * cr]]


def mat_vec(R, v):
    """R v"""
    return [R[i][0] * v[0] + R[i][1] * v[1] + R[i][2] * v[2] for i in range(3)]


def mat_T_vec(R, v):
    """R^T v (world -> body)"""
    return [R[0][i] * v[0] + R[1][i] * v[1] + R[2][i] * v[2] for i in range(3)]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]]


def euler_rates(euler, rates):
    """Euler angle derivatives (ZYX) from body rates (p, q, r). Singular at pitch = ±90°."""
    roll, pitch, _ = euler
    p, q, r = rates
    roll_rate = p + (q * math.sin(roll) + r * math.cos(roll)) * math.tan(pitch)
    pitch_rate = q * math.cos(roll) - r * math.sin(roll)
    yaw_rate = (q * math.sin(roll) + r * math.cos(roll)) / math.cos(pitch)
    return roll_rate, pitch_rate, yaw_rate



class QuadModel:
    """Simulates the true motion of the quadrotor and what its sensors measure."""

    def __init__(self, params: QuadParams, sensors: SensorConfig = None):
        self.params = params
        self.sensor_config = sensors if sensors is not None else SensorConfig()
        self.rnd = random.Random(self.sensor_config.seed)
        d = params.arm_length / math.sqrt(2)
        self.motor_pos = [(su * d, sv * d) for su, sv, _ in MOTOR_LAYOUT]
        self.reset()

    def reset(self, pos=(0.0, 0.0, 0.0), vel=(0.0, 0.0, 0.0), euler=(0.0, 0.0, 0.0),
              rates=(0.0, 0.0, 0.0), motor_speeds=(0.0, 0.0, 0.0, 0.0)):
        """Sets the true state. pos, vel in world frame; euler = (roll, pitch, yaw); rates = (p, q, r)."""
        self.pos = list(pos)
        self.vel = list(vel)
        self.euler = list(euler)
        self.rates = list(rates)
        self.w_motors = list(motor_speeds)
        self.t = 0.0
        self.grounded = self.pos[2] <= 0.0
        if self.grounded:
            self.acc = [0.0, 0.0, 0.0]
            self.specific_force = mat_T_vec(rotation(*self.euler), [0.0, 0.0, G])
        else:
            self.acc, _, self.specific_force = self.dynamics()

    def hover_speed(self):
        """Propeller speed at which the 4 motors together carry the weight (rad/s)."""
        p = self.params
        return math.sqrt(p.mass * G / (4 * p.k_thrust))

    def hover_command(self):
        """Motor command (0 to 1) for hover, the same on the 4 motors."""
        return self.hover_speed() / self.params.omega_max

    def forces_torques(self, w_motors):
        """Total thrust (N, along body W) and torques (N·m, body frame) produced by the propellers."""
        p = self.params
        thrust = 0.0
        tau_u, tau_v, tau_w = 0.0, 0.0, 0.0
        for (u, v), (_, _, spin), w in zip(self.motor_pos, MOTOR_LAYOUT, w_motors):
            f = p.k_thrust * w * w
            thrust += f
            tau_u += v * f                          # thrust on the left (v > 0) rolls positive
            tau_v -= u * f                          # thrust at the front (u > 0) pitches negative (nose up)
            tau_w -= spin * p.k_torque * w * w      # reaction torque opposite to the propeller spin
        return thrust, (tau_u, tau_v, tau_w)

    def dynamics(self):
        """Accelerations of the current state.
        Returns world acceleration (m/s²), body angular acceleration (rad/s²), specific force in body frame (m/s²)."""
        p = self.params
        thrust, torque = self.forces_torques(self.w_motors)
        R = rotation(*self.euler)

        # Translation (world frame): thrust along body W, linear drag, gravity
        f_world = [R[i][2] * thrust - p.drag_lin * self.vel[i] for i in range(3)]
        acc = [f / p.mass for f in f_world]
        acc[2] -= G

        # Rotation (body frame), Euler's equation: J dw/dt = torque - drag - w x (J w)
        J = p.inertia
        w = self.rates
        gyro_term = cross(w, [J[i] * w[i] for i in range(3)])
        w_dot = [(torque[i] - p.drag_rot * w[i] - gyro_term[i]) / J[i] for i in range(3)]

        # What the accelerometer measures: non-gravitational forces / mass, in body frame
        specific_force = mat_T_vec(R, [f / p.mass for f in f_world])
        return acc, w_dot, specific_force

    def step(self, u, dt):
        """Advances the simulation by dt. u = 4 motor commands in [0, 1] (index: see MOTOR_LAYOUT)."""
        p = self.params

        # Motors: first-order response to the command (exact discretization)
        k = 1.0 - math.exp(-dt / p.tau_motor)
        for i in range(4):
            u_i = min(max(u[i], 0.0), 1.0)
            self.w_motors[i] += (u_i * p.omega_max - self.w_motors[i]) * k

        acc, w_dot, specific_force = self.dynamics()

        # Semi-implicit Euler: velocities first, then positions and angles with the new velocities
        for i in range(3):
            self.vel[i] += acc[i] * dt
            self.pos[i] += self.vel[i] * dt
            self.rates[i] += w_dot[i] * dt
        roll_rate, pitch_rate, yaw_rate = euler_rates(self.euler, self.rates)
        self.euler[0] += roll_rate * dt
        self.euler[1] += pitch_rate * dt
        self.euler[2] = math.atan2(math.sin(self.euler[2] + yaw_rate * dt), math.cos(self.euler[2] + yaw_rate * dt))

        # Ground: the drone rests level on its landing gear (no bounce, no tipping over)
        self.grounded = self.pos[2] < 0.0
        if self.grounded:
            self.pos[2] = 0.0
            self.vel = [0.0, 0.0, 0.0]
            self.rates = [0.0, 0.0, 0.0]
            self.euler[0] = self.euler[1] = 0.0
            acc = [0.0, 0.0, 0.0]
            specific_force = [0.0, 0.0, G]

        self.acc = acc
        self.specific_force = specific_force
        self.t += dt

    def sensors(self):
        """Simulated measurements of the current state (sensor = truth + bias + noise).
        Returns gyro (p, q, r) rad/s, accel (au, av, aw) m/s² (specific force, body frame), pressure Pa."""
        c = self.sensor_config
        gauss = self.rnd.gauss
        gyro = tuple(self.rates[i] + c.gyro_bias[i] + gauss(0.0, c.sigma_gyro) for i in range(3))
        accel = tuple(self.specific_force[i] + c.accel_bias[i] + gauss(0.0, c.sigma_accel) for i in range(3))
        z_meas = self.pos[2] + gauss(0.0, c.sigma_baro)
        pressure = c.p_ref * math.exp(-z_meas / c.scale_height)
        return gyro, accel, pressure
