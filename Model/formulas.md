# Quadrotor model

Physics of the drone used as a simulator: given the 4 motor commands, it computes how the drone moves and what its sensors measure. It replaces the real drone to develop and test the estimators and the controllers.

## 1. Conventions

- Reference frame: $X$ forward, $Y$ left, $Z$ up. Body frame: $U$ forward, $V$ left, $W$ up (same as the estimators).
- Euler angles ZYX: yaw $\psi$, pitch $\theta$, roll $\varphi$. Body to world rotation:

$$R = R_z(\psi)\,R_y(\theta)\,R_x(\varphi)$$

- Body rates $\boldsymbol{\omega} = (p, q, r)$: rotation speed about $U$, $V$, $W$.
- $\varphi > 0$: right side down. $\theta > 0$: nose down.

**Motor layout** (quad X seen from above, $d = L/\sqrt{2}$ with $L$ the arm length):

```
        front (U)
   0 (CW)     1 (CCW)
        \     /
         \   /
          [ ]        V to the left
         /   \
        /     \
   3 (CCW)    2 (CW)
```

| Index | Position $(u, v)$ | Spin seen from above | $s_i$ |
|---|---|---|---|
| 0 | front-left $(+d, +d)$ | clockwise | $-1$ |
| 1 | front-right $(+d, -d)$ | counter-clockwise | $+1$ |
| 2 | back-right $(-d, -d)$ | clockwise | $-1$ |
| 3 | back-left $(-d, +d)$ | counter-clockwise | $+1$ |

Diagonal motors turn in the same direction: at equal speeds the reaction torques cancel and the drone does not yaw.

## 2. State and inputs

- Inputs: motor commands $u_i \in [0, 1]$, $i = 0..3$.
- State: position $\mathbf{x}$ and velocity $\mathbf{v}$ (world), Euler angles $(\varphi, \theta, \psi)$, body rates $\boldsymbol{\omega}$, propeller speeds $w_i$ (rad/s).

## 3. Motors, thrust and torques

**Motor speed.** The motor does not reach the commanded speed instantly. First-order response with time constant $\tau_m$:

$$\dot w_i = \frac{u_i\,w_{max} - w_i}{\tau_m}$$

Exact discretization over a step $dt$ (constant command during the step):

$$w_i \leftarrow w_i + \big(u_i\,w_{max} - w_i\big)\big(1 - e^{-dt/\tau_m}\big)$$

**Thrust and reaction torque of one propeller.** Both grow with the square of the speed:

$$F_i = k_T\,w_i^2, \qquad Q_i = k_Q\,w_i^2$$

$F_i$ is along $+W$. $Q_i$ is the torque that the air applies on the propeller, transmitted to the body, opposite to the spin: $-s_i\,Q_i$ about $W$.

**Total thrust and torques (body frame).** Torque of a force $F_i$ along $W$ applied at $(u_i, v_i, 0)$: $\mathbf{r}_i \times (0, 0, F_i) = (v_i F_i,\ -u_i F_i,\ 0)$. Summing:

$$T = \sum_i F_i, \qquad \tau_U = \sum_i v_i F_i, \qquad \tau_V = -\sum_i u_i F_i, \qquad \tau_W = -\sum_i s_i\,Q_i$$

In matrix form, with $\kappa = k_Q / k_T$:

$$\begin{pmatrix} T \\ \tau_U \\ \tau_V \\ \tau_W \end{pmatrix} =
\begin{pmatrix} 1 & 1 & 1 & 1 \\ d & -d & -d & d \\ -d & -d & d & d \\ \kappa & -\kappa & \kappa & -\kappa \end{pmatrix}
\begin{pmatrix} F_0 \\ F_1 \\ F_2 \\ F_3 \end{pmatrix}$$

- Left motors (0, 3) faster: $\tau_U > 0$, roll positive (right side down).
- Front motors (0, 1) faster: $\tau_V < 0$, nose up.
- Clockwise motors (0, 2) faster: $\tau_W > 0$, yaw to the left.

The controller will need the inverse of this matrix (the **mixer**): from the wanted $(T, \tau_U, \tau_V, \tau_W)$ to the 4 thrusts.

**Small changes around hover.** With speeds $w_h \pm \Delta w$ on two pairs ($w^2$ differences: $(w_h + \Delta w)^2 - (w_h - \Delta w)^2 = 4 w_h \Delta w$, summed over 2 motors on each side):

$$\dot p = \frac{8\,d\,k_T\,w_h\,\Delta w}{I_{xx}}, \qquad \dot r = \frac{8\,k_Q\,w_h\,\Delta w}{I_{zz}}$$

With the default values: 6.7 rad/s² against 0.37 rad/s² for $\Delta w = 10$ rad/s. Yaw is about 20 times weaker than roll and pitch, as on every quadrotor.

## 4. Translation (world frame)

Newton's law with thrust along body $W$, gravity and a linear air drag:

$$m\,\dot{\mathbf{v}} = R\begin{pmatrix}0\\0\\T\end{pmatrix} - c_d\,\mathbf{v} - m\begin{pmatrix}0\\0\\G\end{pmatrix}, \qquad \dot{\mathbf{x}} = \mathbf{v}$$

$R\,(0, 0, T)$ is the third column of $R$ times $T$: the thrust points where the body $W$ axis points. Tilting the drone tilts the thrust, which is how a quadrotor moves horizontally.

**Hover.** $\mathbf{v} = 0$, level: $T = mG$, so

$$w_h = \sqrt{\frac{m G}{4 k_T}}, \qquad u_h = \frac{w_h}{w_{max}}$$

**Tilted at constant altitude** (roll $\varphi$, no drag): the vertical component must carry the weight, $T\cos\varphi = mG$, and the horizontal component accelerates the drone:

$$T = \frac{mG}{\cos\varphi}, \qquad a_Y = -G\tan\varphi$$

## 5. Rotation (body frame)

**Euler's equation** for a rigid body with inertia matrix $J = \mathrm{diag}(I_{xx}, I_{yy}, I_{zz})$ (symmetric quadrotor):

$$J\,\dot{\boldsymbol{\omega}} = \boldsymbol{\tau} - c_r\,\boldsymbol{\omega} - \boldsymbol{\omega} \times (J\boldsymbol{\omega})$$

- $\boldsymbol{\tau}$: propeller torques (section 3). $c_r\,\boldsymbol{\omega}$: rotational air drag.
- $\boldsymbol{\omega} \times (J\boldsymbol{\omega})$: gyroscopic coupling between axes. It is zero when the drone turns about a single axis, and small at the rates of normal flight.
- Neglected: the gyroscopic effect of the propellers themselves.

**Attitude kinematics** (same as the attitude filter, plus yaw):

$$\dot\varphi = p + (q\sin\varphi + r\cos\varphi)\tan\theta, \qquad \dot\theta = q\cos\varphi - r\sin\varphi, \qquad \dot\psi = \frac{q\sin\varphi + r\cos\varphi}{\cos\theta}$$

Singular at $\theta = \pm 90°$: the model is valid for normal flight, not for flips.

**Without control the drone is not stable.** At hover, a short torque gives a rate $p$ that stays when the torque stops: the roll keeps growing, the thrust tilts, the drone slides sideways and falls (test 6). Nothing in the physics brings it back level: the controller has to do it.

## 6. Sensors

Same models as the estimators: truth + bias + white noise.

**Gyro:** $\boldsymbol{\omega}_m = \boldsymbol{\omega} + \mathbf{b}_g + \mathbf{n}_g$.

**Accelerometer:** it measures the specific force (non-gravitational forces / mass) in body frame:

$$\mathbf{f}_b = R^\top\big(\dot{\mathbf{v}} + G\,\mathbf{e}_Z\big) = \begin{pmatrix}0\\0\\T/m\end{pmatrix} - \frac{c_d}{m}\,R^\top\mathbf{v}, \qquad \mathbf{f}_m = \mathbf{f}_b + \mathbf{b}_a + \mathbf{n}_a$$

Consequences, checked by the tests:

- Hover: $\mathbf{f}_b = (0, 0, G)$. Free fall: $\mathbf{f}_b = 0$. On the ground: $(0, 0, G)$ (reaction of the ground).
- In flight, without drag, the accelerometer **only sees the thrust**, along $W$: $\mathbf{f}_b = (0, 0, T/m)$ whatever the tilt. Tilted by $\varphi$ at constant altitude it measures $(0, 0, G/\cos\varphi)$, and the roll computed from it, $\operatorname{atan2}(a_v, a_w)$, is 0 (test 5). This is the main limitation of the attitude filter (accelerated flight).
- At constant velocity ($\dot{\mathbf{v}} = 0$) the measurement is again $R^\top(0, 0, G)$ and gives the right tilt: the drag term is what makes the difference with $(0, 0, T/m)$. The tilt is observable from the accelerometer only when the drone does not accelerate.

**Barometer:** altitude with noise, converted to pressure with the exact exponential law (as in the altitude test bench):

$$p = p_{ref}\,e^{-(z + n)/H}, \qquad n \sim \mathcal{N}(0, \sigma_{baro}^2)$$

## 7. Ground

Simple model: if the altitude becomes negative, the drone rests on its landing gear.

- $z = 0$, velocity and body rates set to 0, roll and pitch set to 0 (level), yaw kept.
- The accelerometer measures $(0, 0, G)$.
- The drone takes off as soon as the thrust exceeds the weight.
- Not modelled: bounce, tipping over, ground effect (extra thrust close to the ground).

## 8. Numerical integration

Semi-implicit Euler with $dt = 1$ ms: velocities are updated first, positions and angles then use the new velocities.

$$\mathbf{v} \leftarrow \mathbf{v} + \dot{\mathbf{v}}\,dt, \quad \mathbf{x} \leftarrow \mathbf{x} + \mathbf{v}\,dt, \quad \boldsymbol{\omega} \leftarrow \boldsymbol{\omega} + \dot{\boldsymbol{\omega}}\,dt, \quad (\varphi, \theta, \psi) \leftarrow (\varphi, \theta, \psi) + (\dot\varphi, \dot\theta, \dot\psi)\,dt$$

- More stable than explicit Euler for oscillating systems, same cost.
- Error on the position in free fall: $\tfrac12 G\,dt\,t$, about 1 cm after 2 s (test 2).
- $dt$ must be much smaller than the fastest dynamics: motor $\tau_m = 40$ ms, and the rate loop of the future controller (around 1 kHz). With $dt = 1$ ms the model can run at the same rate as the controller.
- Yaw is wrapped to $(-\pi, \pi]$.

## 9. Parameters

Estimated values for an F450 frame, A2212 920KV motors, 1045 propellers, 3S battery. All of them must be measured on the hardware.

| Parameter | Value | Where it comes from | How to measure it |
|---|---|---|---|
| $m$ | 1.3 kg | sum of the parts list | kitchen scale |
| $L$ | 0.225 m | F450: 450 mm between opposite motors | ruler |
| $w_{max}$ | 840 rad/s | 920 KV × 11.1 V = 10 200 rpm without load, about 80 % with the propeller | tachometer, or rpm telemetry of the ESC |
| $k_T$ | 1.06e-5 N/(rad/s)² | about 7.5 N (760 g) per motor at full throttle: $k_T = F_{max}/w_{max}^2$ | thrust stand: motor fixed on a kitchen scale, thrust and rpm for several commands, fit $F = k_T w^2$ |
| $k_Q$ | 1.7e-7 N·m/(rad/s)² | torque / thrust ratio about 0.016 m for 10" propellers | same stand with the motor on a lever arm: force on the scale × arm length |
| $I_{xx}, I_{yy}, I_{zz}$ | 0.011, 0.011, 0.020 kg·m² | motors and propellers at $d$: $4 \cdot 0.065 \cdot 0.159^2 = 0.0066$; center (0.8 kg box) about 0.002; arms and ESCs about 0.002 | bifilar pendulum: $I = \dfrac{m G D^2 T^2}{16\pi^2 \ell}$ ($D$ wire spacing, $\ell$ wire length, $T$ oscillation period) |
| $\tau_m$ | 0.04 s | typical for this motor size (20 to 60 ms) | rpm step response: time to reach 63 % |
| $c_d$, $c_r$ | 0.3, 0.002 | rough guesses | flight data (later) |

Derived values: hover speed $w_h = 548$ rad/s, hover command $u_h = 0.65$, thrust-to-weight ratio $4 \cdot 7.5 / (1.3 \cdot 9.81) = 2.35$.

**Note on $u$.** The model assumes that the propeller speed is proportional to the command. A real ESC is only approximately linear: the thrust stand gives the true curve $w(u)$, to be used instead of $u\,w_{max}$ if needed.

## 10. Algorithm (one step)

1. Clip the commands to $[0, 1]$, update the motor speeds (section 3).
2. Compute thrust and torques (section 3).
3. Compute $\dot{\mathbf{v}}$ (section 4), $\dot{\boldsymbol{\omega}}$ (section 5) and the specific force (section 6) from the current state.
4. Integrate (section 8).
5. Ground contact (section 7).
6. Sensors are read on request from the new state (section 6).
