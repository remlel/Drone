# Control Loop – Formulas

Theory of the V1 flight control: take-off to a given altitude, then stable hover, with roll and pitch stabilised, the yaw rate damped and the yaw angle left free (no magnetometer). 

![Control loop](uploads/control_loop.png)

## 1. Frames and notation

The body frame $(U, V, W)$ points forward, left and up. The attitude is described by the roll $\phi$ (about $U$) and the pitch $\theta$ (about $V$) of a ZYX Euler sequence. The body angular rates measured along $(U, V, W)$ are $(p, q, r)$. A hat denotes an estimated quantity, a tilde a measured one, and the superscript $c$ a commanded one.

| Symbol | Meaning |
|---|---|
| $m$, $g$ | Mass of the drone, gravity |
| $I_u, I_v, I_w$ | Moments of inertia about the body axes |
| $d$, $\alpha$ | Distance between a motor and the centre of gravity, angle between motor 1 and axis $V$ |
| $k_\psi$ | Reaction torque to thrust ratio of a propeller |
| $F_i$ | Thrust of motor $i$ |
| $T$ | Total thrust |
| $M_u, M_v, M_w$ | Moments about the body axes |
| $\tau$ | Motor time constant |

## 2. Plant models

### 2.1 Motors

Each motor is a saturated first-order lag. With $F_{max} = T_{max}/4$:

$$\dot F_i = \frac{\operatorname{sat}(F_i^{cmd}) - F_i}{\tau}, \qquad \operatorname{sat}(x) = \min\left(\max(x, 0),\, F_{max}\right)$$

Exact discretisation over a step $\Delta t$:

$$F_i[k+1] = F_i[k] + \left(1 - e^{-\Delta t/\tau}\right)\left(\operatorname{sat}(F_i^{cmd}) - F_i[k]\right)$$

### 2.2 Thrusts to total thrust and moments

Motors 1 and 2 are on the left, 3 and 4 on the right, 1 and 4 in front, 2 and 3 behind. Motors 1 and 3 spin in one direction, 2 and 4 in the other.

$$\begin{aligned}
T &= F_1 + F_2 + F_3 + F_4 \\
M_u &= d\cos\alpha\,(F_1 + F_2 - F_3 - F_4) \\
M_v &= d\sin\alpha\,(-F_1 + F_2 + F_3 - F_4) \\
M_w &= k_\psi\,(F_1 - F_2 + F_3 - F_4)
\end{aligned}$$

### 2.3 Vertical dynamics

The thrust is along $W$, so its vertical component is $T\cos\phi\cos\theta$:

$$\ddot z = \frac{T\cos\phi\cos\theta}{m} - g$$

with the ground as a floor ($z \ge 0$, and $\dot z = \ddot z = 0$ while the thrust is below the weight on the ground). Over a step, assuming a constant acceleration:

$$z[k+1] = z[k] + \dot z[k]\,\Delta t + \tfrac{1}{2}\ddot z\,\Delta t^2, \qquad \dot z[k+1] = \dot z[k] + \ddot z\,\Delta t$$

### 2.4 Attitude dynamics

The angular momentum theorem $\dot{\mathbf L} = \mathbf M$, written in the rotating body frame with the inertia tensor diagonal (principal axes), gives Euler's equations $\mathbf I\,\dot{\boldsymbol\omega} + \boldsymbol\omega \times \mathbf I\,\boldsymbol\omega = \mathbf M$, i.e. component by component:

$$\begin{aligned}
I_u\,\dot p &= M_u - (I_w - I_v)\,q\,r \\
I_v\,\dot q &= M_v - (I_u - I_w)\,r\,p \\
I_w\,\dot r &= M_w - (I_v - I_u)\,p\,q
\end{aligned}$$

Kinematics linking the body rates to the Euler angle rates:

$$\begin{aligned}
\dot\phi &= p + \sin\phi\tan\theta\; q + \cos\phi\tan\theta\; r \\
\dot\theta &= \cos\phi\; q - \sin\phi\; r
\end{aligned}$$

The yaw angle is not integrated, since nothing depends on it.

### 2.5 Sensors

The gyroscope measures the body rates directly, the accelerometer measures the specific force (thrust over mass, so it reads $+g$ at rest), and the barometer measures the pressure, which depends on the altitude. $n$ denotes a white Gaussian noise.

$$\tilde{\boldsymbol\omega} = \begin{pmatrix} p \\ q \\ r \end{pmatrix} + \mathbf{n}_g$$

$$\tilde{\mathbf a} = (\ddot z + g)\begin{pmatrix} -\sin\theta \\ \sin\phi\cos\theta \\ \cos\phi\cos\theta \end{pmatrix} + \mathbf{n}_a$$

$$\tilde P = P_0\left(1 - \frac{z}{H}\right) + n_b$$

The accelerometer model assumes no horizontal acceleration, consistently with the vertical-only dynamics above. The barometer is the first-order expansion of $P_0 e^{-z/H}$.

## 3. Altitude control

### 3.1 Reference

A ramp limited in climb rate $v_c$ (a step would demand an unrealistic thrust):

$$z_c(t) = \min\left(v_c\,t,\ z_{target}\right)$$

### 3.2 PID and thrust command

The derivative term acts on the estimated vertical speed, which avoids differentiating a noisy error:

$$e_z = z_c - \hat z, \qquad a_z^c = K_p\,e_z + K_i\int e_z\,dt - K_d\,\hat v_z$$

The thrust that produces this acceleration, compensating gravity and the tilt:

$$T^{raw} = \frac{m\,(a_z^c + g)}{\cos\hat\phi\,\cos\hat\theta}$$

The tilt factor in the denominator is bounded from below to avoid a division by zero.

### 3.3 Nominal closed loop

With a perfect estimation, small angles and instantaneous motors, $\ddot z = a_z^c$, hence:

$$\frac{Z(s)}{Z_c(s)} = \frac{K_p\,s + K_i}{s^3 + K_d\,s^2 + K_p\,s + K_i}$$

The loop is stable if $K_d K_p > K_i$ (Routh criterion). Without the integral term, $K_p$ and $K_d$ set the natural frequency and the damping ratio:

$$\omega_n = \sqrt{K_p}, \qquad \zeta = \frac{K_d}{2\sqrt{K_p}}$$

## 4. Attitude control

### 4.1 Why a cascade

A moment produces an angular acceleration, so the roll goes through two integrators (moment to rate, rate to angle). The loop is split accordingly:

- an **inner rate loop** regulates $(p, q)$, measured directly by the gyroscope: the plant seen by this loop is a single integrator divided by the inertia, $\dot p = M_u / I_u$;
- an **outer angle loop** regulates $(\phi, \theta)$: the plant seen by this loop is a single integrator ($\dot\phi \approx p$), so a proportional action is enough, and the rate loop provides the damping.

The inner loop must be faster than the outer one (time-scale separation).

### 4.2 Angle loop

$$e_\phi = \phi_c - \hat\phi, \qquad \dot\phi^c = K_p^{\angle}\,e_\phi + K_i^{\angle}\int e_\phi\,dt$$

and the same for the pitch $\theta$.

### 4.3 From Euler angle rates to body rates

The kinematic equations of section 2.4 are inverted, the measured yaw rate $\tilde r$ being used since the yaw angle is not controlled:

$$\begin{aligned}
q^c &= \frac{\dot\theta^c + \tilde r\sin\hat\phi}{\cos\hat\phi} \\
p^c &= \dot\phi^c - \tan\hat\theta\left(q^c\sin\hat\phi + \tilde r\cos\hat\phi\right)
\end{aligned}$$

These formulas are valid for $|\phi| < 90°$ and $|\theta| < 90°$.

### 4.4 Rate loop

With $e_p = p^c - \tilde p$, the derivative acting on the measured rate (no derivative kick when the command changes):

$$M_u = K_p^{\omega}\,e_p + K_i^{\omega}\int e_p\,dt - K_d^{\omega}\,\dot{\tilde p}$$

and the same for $M_v$ with $e_q = q^c - \tilde q$.

**Sizing.** The plant is $I_u\,\dot p = M_u$. With the proportional term alone, the closed loop is a first order of time constant $I_u / K_p^{\omega}$, so its bandwidth is

$$\omega_c = \frac{K_p^{\omega}}{I_u}$$

It must stay well below the motor bandwidth $1/\tau$ (the motor lag is neglected in this model) and well above the angle loop bandwidth $K_p^{\angle}$ (time-scale separation). $K_i^{\omega}$ rejects constant disturbances, with $K_i^{\omega}/K_p^{\omega} \ll \omega_c$ so as not to degrade the response. $K_d^{\omega}$ is a small damping term against the motor lag.

### 4.5 Yaw rate loop

The yaw angle cannot be estimated without a heading reference, but the yaw rate $r$ is measured by the gyroscope. Without control, any mismatch between the reaction torques of the propellers makes the drone spin. The yaw rate is therefore regulated to $r^c = 0$ (the yaw angle drifts slowly but is not held), with a PI:

$$e_r = r^c - \tilde r, \qquad M_w = K_p^{\psi}\,e_r + K_i^{\psi}\int e_r\,dt$$

There is no derivative term: the yaw axis does not need to be fast (see the authority limit below).

**Sizing.** The plant is $I_w\,\dot r = M_w + M_w^{dist}$, where $M_w^{dist}$ is an unknown, roughly constant disturbance. The closed loop gives

$$\frac{R(s)}{M_w^{dist}(s)} = \frac{s}{I_w\,s^2 + K_p^{\psi}\,s + K_i^{\psi}}, \qquad \omega_n = \sqrt{\frac{K_i^{\psi}}{I_w}}, \qquad \zeta = \frac{K_p^{\psi}}{2\sqrt{K_i^{\psi}\,I_w}}$$

- The integral cancels a constant disturbance at steady state ($r \to 0$). With $K_p^{\psi}$ alone, $r_\infty = M_w^{dist}/K_p^{\psi}$.
- The yaw authority is small, since the yaw moment only comes from the reaction torques ($k_\psi \ll d$). Around a collective thrust $\bar F$, the largest yaw moment the motors can produce is

$$M_w^{max} = 4\,k_\psi\,\min\left(\bar F,\ F_{max} - \bar F\right)$$

The disturbance can only be rejected if $|M_w^{dist}| < M_w^{max}$, and the gains are chosen so that the transients do not ask for much more than $M_w^{max}$: the yaw loop is slower than the roll and pitch rate loops.

## 5. Thrust distribution

### 5.1 Mixer

The four equations of section 2.2 are inverted:

$$\begin{aligned}
F_1 &= \frac{T}{4} + \frac{M_u}{4\,d\cos\alpha} - \frac{M_v}{4\,d\sin\alpha} + \frac{M_w}{4\,k_\psi} \\
F_2 &= \frac{T}{4} + \frac{M_u}{4\,d\cos\alpha} + \frac{M_v}{4\,d\sin\alpha} - \frac{M_w}{4\,k_\psi} \\
F_3 &= \frac{T}{4} - \frac{M_u}{4\,d\cos\alpha} + \frac{M_v}{4\,d\sin\alpha} + \frac{M_w}{4\,k_\psi} \\
F_4 &= \frac{T}{4} - \frac{M_u}{4\,d\cos\alpha} - \frac{M_v}{4\,d\sin\alpha} - \frac{M_w}{4\,k_\psi}
\end{aligned}$$

The yaw parts $\pm M_w/(4k_\psi)$ have a zero sum and produce no $M_u$ nor $M_v$. An error on $k_\psi$ therefore only changes the effective gain of the yaw loop, which the feedback tolerates.

### 5.2 Saturation with moment priority

The constraint is $0 \le F_i \le F_{max}$. The thrusts are split into a collective part and differential parts, which carry the moments:

$$\bar F = \frac{1}{4}\sum_i F_i, \qquad \Delta_i = F_i - \bar F$$

1. The differential parts are scaled down only if their range exceeds the motor range:

$$s = \min\left(1,\ \frac{F_{max}}{\max_i \Delta_i - \min_i \Delta_i}\right), \qquad F_i' = \bar F + s\,\Delta_i$$

2. A common offset brings all thrusts in the limits, as close as possible to no offset (so as to keep the total thrust):

$$\delta = \min\left(\max\left(0,\ -\min_i F_i'\right),\ F_{max} - \max_i F_i'\right), \qquad F_i^{sat} = F_i' + \delta$$

The offset changes the total thrust only, never the moments. The moments are therefore degraded only when $s < 1$, and the altitude is sacrificed first. The yaw parts are differential parts like the others: when $s < 1$, the three moments are reduced in the same proportion.

## 6. Anti-windup

Let $u^{raw}$ be what the controller asks and $u^{app}$ what the saturated thrusts really produce. The integral term is updated only if it does not push further into saturation:

$$\text{integrate} \iff e\,\left(u^{raw} - u^{app}\right) \le 0$$

This reads as follows: without saturation $u^{raw} = u^{app}$ and the integral runs normally; during a saturation, the integral runs only if the error has the sign that brings the command back towards the feasible domain.

- **Altitude**: $u = T$, with $T^{app} = \sum_i F_i^{sat}$ and $e = e_z$.
- **Rate loop**: $u = M_u$ (resp. $M_v$), with the applied moments computed from $F_i^{sat}$ using section 2.2, and $e = e_p$ (resp. $e_q$).
- **Yaw rate loop**: $u = M_w$, with $M_w^{app} = k_\psi(F_1 - F_2 + F_3 - F_4)$ computed from the final thrusts, and $e = e_r$.

Unlike a simple clamp of the integral, this method does not limit the integral when the motors are not saturated, so it can still compensate a large constant disturbance.

## 7. Execution order at each time step

1. Altitude reference $z_c(t)$.
2. Altitude controller gives $T^{raw}$.
3. Attitude controller gives $(M_u, M_v, M_w)$.
4. Mixer and saturation give $F_i^{sat}$.
5. Anti-windup updates the integrals of the altitude, rate and yaw rate loops.
6. Motors give $F_i^{real}$.
7. Dynamics give the new real state.
8. Sensors give the measurements.
9. Estimation gives $(\hat z, \hat v_z, \hat\phi, \hat\theta)$ for the next step.