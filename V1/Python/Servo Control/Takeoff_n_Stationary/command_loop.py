from dataclasses import dataclass
import math
import numpy as np

G = 9.81



@dataclass
class ConfigDrone:

    # Drone global
    m_drone: float = 1.0                        # Mass of drone [kg]
    Iu: float = 0.006                           # Moment of inertia about U (roll axis) [kg.m^2]  (estimate: ~0.6 kg central body + 4 x 0.1 kg motors/ESC/props)
    Iv: float = 0.006                           # Moment of inertia about V (pitch axis) [kg.m^2]
    Iw: float = 0.011                           # Moment of inertia about W (yaw axis) [kg.m^2]
    baseline_angle: float = math.radians(45)    # Angle between motor 1 and V
    baseline_length: float = 0.15               # Distance between motors and center of gravity [m] (6-8 inch propellers need at least ~0.14 m)
    k_yaw: float = 0.011                        # Yaw reaction torque / thrust of a propeller [m]: k = D * C_P / (2*pi*C_T), with D = 0.127 m and C_P/C_T ~ 0.55 for a 5x4.3 propeller (estimate, 0.01 to 0.015)
    Mw_dist: float = 0.005                      # External yaw disturbance [N.m] (simulation only: motor/propeller mismatch)

    # Drone motors
    T_max: float = 20.0           # Maximum total thrust [N] (thrust-to-weight ratio of about 2)
    tau_motor: float = 0.05       # Motor time constant (first-order lag) [s]

    # Drone sensors
    sigma_gyro: float = 0.005                   # Gyroscope noise std [rad/s]
    sigma_acce: float = 0.05                    # Accelerometer noise std [m/s^2]
    sigma_baro: float = 3.0                     # Barometer noise std [Pa] (about 0.25 m of altitude)
    gyro_bias: tuple = (0.01, -0.008, 0.005)    # True gyro bias [rad/s] (ICM-42688-P: up to ~0.5 deg/s = 0.009 rad/s), measured by the arming calibration
    p_ground: float = 100800.0                  # True pressure at z = 0 [Pa] (depends on the weather, not 101325): measured by the arming calibration as p_ref
    seed: int = 0                               # Seed of the noise generator (reproducible runs)

    @property
    def F_max(self):
        """Maximum thrust of one motor [N]."""
        return self.T_max / 4



@dataclass
class ConfigAttitudeController:

    # Gains of the angle loop (roll, pitch error -> desired roll/pitch rates)
    Kp: float = 4.0               # [1/s]  (angle loop bandwidth ~4 rad/s, about half of the rate loop one)
    Ki: float = 0.0               # [1/s^2] (not needed: the integral of the rate loop already rejects constant disturbances)

    # Gains of the rate loop (body rate error -> desired moments)
    Kp_rate: float = 0.06         # [N.m/(rad/s)]  (= Iu * 10 rad/s: rate loop bandwidth ~10 rad/s, limited by the motor lag)
    Ki_rate: float = 0.1          # [N.m/rad]
    Kd_rate: float = 0.001        # [N.m/(rad/s^2)]
    # Gains of the yaw rate loop (yaw rate error -> desired yaw moment), PI sized as a 2nd order: wn = 4 rad/s, damping 0.7
    Kp_yaw: float = 0.062         # [N.m/(rad/s)]  (= 2 * 0.7 * wn * Iw)
    Ki_yaw: float = 0.18          # [N.m/rad]      (= wn^2 * Iw)

    # Anti-windup
    sum_max: float = 0.5          # Clamp on the integrators of the angle loop (|sum| <= sum_max). The rate loop uses the conditional anti-windup instead



@dataclass
class ConfigAltitudeController:

    # Gains of the altitude PID
    Kp: float = 4.0               # wn = 2 rad/s
    Kd: float = 2.8               # damping ratio = 0.7
    Ki: float = 1.0



class AttitudeReference:
    """Attitude command: roll_c & pitch_c (yaw not controlled)"""

    def __init__(self, roll_c: float, pitch_c: float):
        self.roll_c = roll_c
        self.pitch_c = pitch_c

    def step_command(self, t: float):
        """Returns attitude command (roll_c, pitch_c) for a given time stamp [s]."""
        return self.roll_c, self.pitch_c



class AltitudeReference:
    """Altitude command: ramp from 0 to z_c at a limited climb rate (a step would demand an unrealistic thrust)."""

    def __init__(self, z_c: float, climb_rate: float):
        self.z_c = z_c                  # Targeted altitude [m]
        self.climb_rate = climb_rate    # Maximum climb rate [m/s]

    def step_command(self, t: float):
        """Returns altitude command [m] for a given time stamp [s]."""
        return min(self.climb_rate * t, self.z_c)



class AttitudeController:
    """Cascade controller: angle loop (roll, pitch -> desired body rates p, q) then rate loop (p, q -> desired moments Mu, Mv).
    The yaw angle is not controlled, only the yaw rate: r -> 0 by a PI (yaw rate loop -> desired moment Mw).
    Each step: controller_output(), then IndividualThrust, then anti_windup() with the moments really produced."""
    
    def __init__(self, config: ConfigDrone, gains: ConfigAttitudeController):

        # Configuration
        self.config = config
        self.gains = gains

        # Integrators: angle loop [rad.s] and rate loop [rad]
        self.sum_error_roll = 0.0
        self.sum_error_pitch = 0.0
        self.sum_error_p = 0.0
        self.sum_error_q = 0.0
        self.sum_error_r = 0.0

        # Previous measured rates, for the derivative term (acts on the measurement, no derivative kick)
        self.prev_p = 0.0
        self.prev_q = 0.0

        # Last step of the rate loop, kept for the anti-windup (errors and moments commanded before saturation)
        self.error_p = 0.0
        self.error_q = 0.0
        self.error_r = 0.0
        self.Mu_cmd = 0.0
        self.Mv_cmd = 0.0
        self.Mw_cmd = 0.0 

    def controller_output(self, roll_c: float, roll_est: float, pitch_c: float, pitch_est: float, dt: float, p: float, q: float, r: float):
        """Returns the desired moments Mu, Mv, Mw [N.m] from the attitude command, the attitude estimates and the measured body rates."""

        # Primary errors
        error_roll = roll_c - roll_est
        error_pitch = pitch_c - pitch_est

        # Desired Roll & Pitch rates to reach desired roll and pitch, deduced from PI (the rate loop below plays the role of the derivative term)
        roll_rate_c = self.gains.Kp * error_roll + self.gains.Ki * self.sum_error_roll
        pitch_rate_c = self.gains.Kp * error_pitch + self.gains.Ki * self.sum_error_pitch

        # Desired body rates to reach desired roll and pitch rates (inverse of the kinematic equations, with the measured yaw rate r)
        q_c = (pitch_rate_c + r * math.sin(roll_est)) / math.cos(roll_est)
        p_c = roll_rate_c - math.tan(pitch_est) * (q_c * math.sin(roll_est) + r * math.cos(roll_est))

        # Secondary errors
        error_p = p_c - p
        error_q = q_c - q
        error_r = - r                   # Yaw rate command r_c = 0

        # Desired moments to reach desired body rates, deduced from PID (derivative term acts on the measured rate)
        Mu = self.gains.Kp_rate * error_p + self.gains.Ki_rate * self.sum_error_p - self.gains.Kd_rate * (p - self.prev_p)/dt
        Mv = self.gains.Kp_rate * error_q + self.gains.Ki_rate * self.sum_error_q - self.gains.Kd_rate * (q - self.prev_q)/dt
        Mw = self.gains.Kp_yaw * error_r + self.gains.Ki_yaw * self.sum_error_r

        # Angle loop integrators update (clamped), memory of the measured rates, and memory of the rate loop step for the anti-windup
        s = self.gains.sum_max
        self.sum_error_roll = min(max(self.sum_error_roll + error_roll * dt, -s), s)
        self.sum_error_pitch = min(max(self.sum_error_pitch + error_pitch * dt, -s), s)
        self.prev_p = p
        self.prev_q = q
        self.error_p = error_p
        self.error_q = error_q
        self.error_r = error_r
        self.Mu_cmd = Mu
        self.Mv_cmd = Mv
        self.Mw_cmd = Mw

        return Mu, Mv, Mw

    def anti_windup(self, Mu_applied: float, Mv_applied: float, Mw_applied: float, dt: float):
        """Updates the rate loop integrals, knowing the moments really produced by the saturated thrusts [N.m] (IndividualThrust.applied_moments).
        Integrates only if not saturated, or if the error pulls the output back out of saturation (error * (commanded - applied) <= 0)."""

        if self.error_p * (self.Mu_cmd - Mu_applied) <= 1e-12:
            self.sum_error_p += self.error_p * dt
        if self.error_q * (self.Mv_cmd - Mv_applied) <= 1e-12:
            self.sum_error_q += self.error_q * dt
        if self.error_r * (self.Mw_cmd - Mw_applied) <= 1e-12:
            self.sum_error_r += self.error_r * dt



class AltitudeController:
    """Contains error summer, PID regulator (output = desired acceleration), associated thrust command and anti-windup.
    Each step: controller_output(), then IndividualThrust, then anti_windup() with the total thrust really commanded."""

    def __init__(self, config: ConfigDrone, gains: ConfigAltitudeController):

        # Configuration
        self.config = config
        self.gains = gains

        # Integrator
        self.sum_error = 0.0     # Integral of the error [m.s], for the integral correction

        # Last step, kept for the anti-windup
        self.error = 0.0         # Last altitude error [m]
        self.T_raw = 0.0         # Last thrust command before any saturation [N]

    def controller_output(self, z_c: float, z_est: float, vz_est: float, roll_est: float, pitch_est: float, dt: float):
        """Returns the total thrust command [N] (not saturated) from the altitude command and the estimates (z_est, vz_est)."""

        self.error = z_c - z_est                                              # Altitude error [m]

        # Desired vertical acceleration [m/s^2]; derivative term acts on the estimated speed (no noisy derivative of the error)
        az = self.gains.Kp * self.error + self.gains.Ki * self.sum_error - self.gains.Kd * vz_est

        # Thrust that would give this acceleration [N] (tilt factor bounded to avoid dividing by ~0 if the drone is almost sideways)
        tilt = max(math.cos(roll_est) * math.cos(pitch_est), 0.3)
        self.T_raw = self.config.m_drone * (az + G) / tilt

        return self.T_raw

    def anti_windup(self, T_applied: float, dt: float):
        """Updates the integral term, knowing the total thrust really commanded to the motors [N] (sum of the thrusts after IndividualThrust saturation).
        Integrates only if not saturated, or if the error pulls the output back out of saturation."""

        not_saturated = abs(self.T_raw - T_applied) < 1e-9

        if not_saturated or (self.T_raw > T_applied and self.error < 0.0) or (self.T_raw < T_applied and self.error > 0.0):
            self.sum_error += self.error * dt



class IndividualThrust:

    def __init__(self, config: ConfigDrone):

        self.config = config
        self.d = self.config.baseline_length
        self.a = self.config.baseline_angle

    def individual_output(self, Mu: float, Mv: float, Mw: float, T_total: float):
        """Assigns the desired thrust for each motor individually based on the desired moments, total thrust and saturation."""

        # Computing required thrust for each motor based on 4 constraints : 3 moments & total thrust
        F1 = T_total/4 + Mu/(4*self.d*math.cos(self.a)) - Mv/(4*self.d*math.sin(self.a)) + Mw/(4*self.config.k_yaw)
        F2 = T_total/4 + Mu/(4*self.d*math.cos(self.a)) + Mv/(4*self.d*math.sin(self.a)) - Mw/(4*self.config.k_yaw)
        F3 = T_total/4 - Mu/(4*self.d*math.cos(self.a)) + Mv/(4*self.d*math.sin(self.a)) + Mw/(4*self.config.k_yaw)
        F4 = T_total/4 - Mu/(4*self.d*math.cos(self.a)) - Mv/(4*self.d*math.sin(self.a)) - Mw/(4*self.config.k_yaw)

        # Applying saturation if required
        F1, F2, F3, F4 = self.saturation(F1, F2, F3, F4)

        return F1, F2, F3, F4

    def applied_moments(self, F1: float, F2: float, F3: float, F4: float):
        """Moments [N.m] really produced by the (saturated) thrusts, for the anti-windup of the attitude controller."""

        Mu = self.d*math.cos(self.a)*(F1 + F2 - F3 - F4)
        Mv = self.d*math.sin(self.a)*(-F1 + F2 + F3 - F4)
        Mw = self.config.k_yaw * (F1 - F2 + F3 - F4)

        return Mu, Mv, Mw

    def saturation(self, F1: float, F2: float, F3: float, F4: float):
        """Saturation handling method. Constraint : 0 <= Fi <= F_max (limit of one motor). This method prioritizes the moments over total thrust."""

        F = [F1, F2, F3, F4]
        F_limit = self.config.F_max

        # Computing collective and differential thrusts
        F_mean = sum(F) / 4
        delta_F = [Fi - F_mean for Fi in F]

        # Scaling differential thrusts if necessary
        delta_range = max(delta_F) - min(delta_F)

        if delta_range > F_limit:
            scale = F_limit / delta_range
        else:
            scale = 1.0

        F_scaled = [
            F_mean + scale * delta
            for delta in delta_F
        ]

        # Applying a common offset to satisfy motor limits
        lower_shift = -min(F_scaled)
        upper_shift = F_limit - max(F_scaled)

        shift = max(lower_shift, min(0.0, upper_shift))

        F_sat = [Fi + shift for Fi in F_scaled]

        return tuple(F_sat)


class MotorModel:
    """Thrust response of each motor to its thrust command: saturation and first-order lag (time constant tau_motor)."""

    def __init__(self, config: ConfigDrone):
        self.config = config
        self.F_real = [0.0, 0.0, 0.0, 0.0]        # Real thrust of each motor [N] (motors are off at start)

    def thrust_output(self, F1_cmd: float, F2_cmd: float, F3_cmd: float, F4_cmd: float, dt: float):
        """Returns the real thrust [N] of each motor after dt seconds. The real total thrust is the sum of the four."""

        F_cmd = [min(max(F, 0.0), self.config.F_max) for F in (F1_cmd, F2_cmd, F3_cmd, F4_cmd)]     # Motors cannot exceed their limits
        alpha = 1.0 - math.exp(-dt / self.config.tau_motor)          # Exact discretization of the lag (= dt/tau for small dt)
        self.F_real = [Fr + alpha * (Fc - Fr) for Fr, Fc in zip(self.F_real, F_cmd)]

        return tuple(self.F_real)



class VerticalDynamics:
    """Vertical motion of the drone, with the ground as a floor."""

    def __init__(self, config: ConfigDrone, z_init: float = 0.0, v_init: float = 0.0):
        self.config = config
        self.z = z_init           # Altitude of the drone [m]
        self.vz = v_init          # Vertical speed of the drone [m/s]
        self.az = 0.0             # Vertical acceleration [m/s^2], kept for the accelerometer model

    def resulting_motion(self, T_real: float, roll_real: float, pitch_real: float, dt: float):
        """Returns the real altitude [m] and vertical speed [m/s] after dt seconds (T_real = real total thrust [N])."""

        T_real_z = T_real * math.cos(roll_real)*math.cos(pitch_real)      # Vertical component of total thrust
        az = T_real_z / self.config.m_drone - G                             # Vertical acceleration from Newton's law [m/s^2]

        if self.z <= 0.0 and az < 0.0:                         # On the ground and thrust below the weight: the ground carries the rest
            self.z, self.vz, az = 0.0, 0.0, 0.0
        else:
            self.z += self.vz * dt + az * dt**2 / 2            # Exact for a constant acceleration over dt
            self.vz += az * dt
            if self.z < 0.0:                                   # Touching down during this step
                self.z, self.vz, az = 0.0, 0.0, 0.0

        self.az = az

        return self.z, self.vz



class AttitudeDynamics:
    """Evolution of the attitude of the drone."""

    def __init__(self, config: ConfigDrone, roll_init: float = 0, pitch_init: float = 0):

        # Real attitude [rad] and real body rates [rad/s] (the rates are kept for the gyroscope model)
        self.roll = roll_init
        self.pitch = pitch_init
        self.p = 0.0
        self.q = 0.0
        self.r = 0.0

        # Geometry of the motors and yaw torque coefficient
        self.d = config.baseline_length
        self.a = config.baseline_angle
        self.k = config.k_yaw
        self.Mw_dist = config.Mw_dist

        # Moments of inertia [kg.m^2]
        self.Iu = config.Iu
        self.Iv = config.Iv
        self.Iw = config.Iw

    def resulting_attitude(self, T1: float, T2: float, T3: float, T4: float, dt: float):
        """Resulting attitude based on previous attitude and current thrusts on each motors."""

        # Calculating associated moments (yaw moment = reaction torque of the propellers, motors 1 & 3 turn one way, 2 & 4 the other way)
        Mu = self.d*math.cos(self.a)*(T1 + T2 - T3 - T4)
        Mv = self.d*math.sin(self.a)*(-T1 + T2 + T3 - T4)
        Mw = self.k*(T1 - T2 + T3 - T4) + self.Mw_dist

        # Calculating real body speeds based on angular momentum theorem
        p = self.p + (Mu - (self.Iw-self.Iv)*self.q*self.r)*dt/self.Iu
        q = self.q + (Mv - (self.Iu-self.Iw)*self.r*self.p)*dt/self.Iv
        r = self.r + (Mw - (self.Iv-self.Iu)*self.p*self.q)*dt/self.Iw
        self.p = p
        self.q = q
        self.r = r

        # Calculating real roll & pitch rates 
        roll_rate = self.p + math.sin(self.roll)*math.tan(self.pitch)*self.q + math.cos(self.roll)*math.tan(self.pitch)*self.r
        pitch_rate = math.cos(self.roll)*self.q - math.sin(self.roll)*self.r

        # Calculating new real roll & pitch angles
        self.roll += roll_rate*dt
        self.pitch += pitch_rate*dt

        return self.roll, self.pitch



class Sensors:
    """Simulated sensors: they turn the real state into noisy measurements (simulation only, not ported to C++)."""

    def __init__(self, config: ConfigDrone):
        self.config = config
        self.rng = np.random.default_rng(config.seed)

    def gyroscope(self, p: float, q: float, r: float):
        """Returns the measured angular rates along the three body axis [rad/s].

        A gyroscope directly measures the body rates (p, q, r), which are states of AttitudeDynamics: no need for roll/pitch rates nor inverse kinematics.
        """

        gu = p + self.config.gyro_bias[0] + self.rng.normal(0.0, self.config.sigma_gyro)
        gv = q + self.config.gyro_bias[1] + self.rng.normal(0.0, self.config.sigma_gyro)
        gw = r + self.config.gyro_bias[2] + self.rng.normal(0.0, self.config.sigma_gyro)

        return gu, gv, gw

    def accelerometer(self, roll: float, pitch: float, az: float):
        """Returns the measured acceleration along the three body axis [m/s^2].

        An accelerometer measures the specific force (thrust / mass), not the acceleration: it reads +g at rest,
        so measurement = a_real + g + noise. The real acceleration is the vertical one (az = VerticalDynamics.az):
        the drone is assumed to have no horizontal acceleration, consistently with the simulated dynamics.
        The vector (0, 0, az + g) of the world frame is projected on the body axis with roll and pitch.
        """

        f = az + G                                                         # Vertical specific force [m/s^2]

        au = -math.sin(pitch) * f + self.rng.normal(0.0, self.config.sigma_acce)
        av = math.sin(roll) * math.cos(pitch) * f + self.rng.normal(0.0, self.config.sigma_acce)
        aw = math.cos(roll) * math.cos(pitch) * f + self.rng.normal(0.0, self.config.sigma_acce)

        return au, av, aw  

    def barometer(self, z_real: float):
        """Returns the measured pressure [Pa] for a given real altitude [m]."""

        p_real = self.config.p_ground * (1 - z_real / 8436)                       # First-order expansion of p0 * exp(-z/H), H ~ 8.4 km
        p_meas = p_real + self.rng.normal(0.0, self.config.sigma_baro)         # Real pressure + noise

        return p_meas