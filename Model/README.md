# Quadrotor model (simulator)

Simulated physics of the drone: given the 4 motor commands, it computes the true motion (position, velocity, attitude, body rates) and what the sensors measure (gyro, accelerometer, barometer).
Implemented in Python (standard library only) and checked against exact formulas.

It is the "virtual drone" on which the controllers will be developed: the controller decides the motor commands, the model computes the motion, the simulated sensors feed the estimators, and the loop closes. A controller cannot be tested with an invented trajectory, because the trajectory depends on what the controller does.

Theory and equations: see [`formulas.md`](formulas.md).

## Principle

At each step ($dt = 1$ ms):

```
motor commands -> motor speeds (first-order lag) -> thrust and torques of the 4 propellers
              -> Newton (translation) and Euler (rotation) -> new state -> simulated sensors
```

## Code

| File | Component | Type | Role |
|---|---|---|---|
| `quad_model.py` | `QuadParams` | dataclass | Physical parameters: mass, arm length, inertia, propeller coefficients, motor time constant, drag |
| `quad_model.py` | `SensorConfig` | dataclass | Sensor biases and noise (same defaults as the attitude test bench), ground pressure |
| `quad_model.py` | `MOTOR_LAYOUT` | constant | Quad X: index, position and spin direction of each motor |
| `quad_model.py` | `QuadModel` | class | `reset(...)` sets the state, `step(u, dt)` advances the simulation, `sensors()` returns gyro, accel and pressure, `hover_command()` gives the command for hover |
| `test_bench.py` | `test_*`, `plot_*` | functions | 6 tests against exact formulas, plots |

Motor indices: 0 front-left (CW), 1 front-right (CCW), 2 back-right (CW), 3 back-left (CCW).

Minimal use:

```python
from quad_model import *

quad = QuadModel(QuadParams())
quad.reset(pos=(0.0, 0.0, 10.0), motor_speeds=(quad.hover_speed(),) * 4)   # in the air at 10 m, motors at hover speed
u_h = quad.hover_command()
for _ in range(1000):                       # 1 s
    quad.step((u_h, u_h, u_h, u_h), 0.001)
    gyro, accel, pressure = quad.sensors()  # what the estimators will receive
print(quad.pos, quad.euler)                 # true state, to compare with the estimates
```

## Results

Output of `test_bench.py` (air drag and sensor errors disabled where the test compares with an exact formula):

| Test | What is checked | Result |
|---|---|---|
| 1. Hover | 4 motors at the hover command: the drone stays still | $u_h = 0.653$, drift 0 |
| 2. Free fall | $z = z_0 - \tfrac12 G t^2$, accelerometer measures 0 | 0.98 cm after 2 s (integration error, theory $\tfrac12 G\,dt\,t$), accel 0 |
| 3a. Ground | Below hover command: stays at $z = 0$, accelerometer measures $(0, 0, G)$ | OK |
| 3b. Takeoff | 1.2 × weight: vertical acceleration $0.2\,G$ | 1.962 m/s² |
| 4. Torque signs | Left / front / clockwise motors faster: sign and value of the angular acceleration | roll +6.727, pitch −6.727, yaw +0.373 rad/s², equal to theory |
| 5. Tilted flight | Roll 10° at constant altitude: lateral acceleration $-G\tan\varphi$, accelerometer $(0, 0, G/\cos\varphi)$ | −1.730 m/s², 9.961 m/s², roll from the accelerometer 0° |
| 6. Open loop | Roll pulse of 0.1 s from hover, then hover command | roll 35° after 1 s and 95° after 3 s, the drone slides 19 m sideways and falls to 0.9 m |

Two results are important for what comes next:

- **Test 5** shows the limitation of the attitude filter: in accelerated flight the accelerometer only sees the thrust and gives a roll of 0° while the drone is tilted by 10°.
- **Test 6** shows that the drone is not stable on its own: a small disturbance is never corrected. This is what the controllers have to do.

## Pros and cons

**Pros**
- Standard library only, same style as the estimators: easy to read and to run anywhere.
- Every block is checked against an exact formula (tests 1 to 5).
- The simulated sensors use the same error models as the estimator test benches, so the estimators can be plugged in directly.

**Cons / limitations**
- **Parameters are estimates**, not measurements: mass, inertia, propeller coefficients and motor time constant must be measured (methods in `formulas.md`, section 9).
- Simplified aerodynamics: linear drag, no ground effect, no wind, no blade flapping.
- Motor speed assumed proportional to the command, no battery voltage drop.
- No vibrations: real accelerometer noise in flight will be larger and not white.
- Euler angles: singular at pitch = ±90°, so no flips.
- Simple ground contact: no bounce, no tipping over.
