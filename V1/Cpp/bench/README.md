# Replay bench: C++ vs Python

Validates that the C++ port of `Core/` (embedded code) computes the same thing as the Python reference, already validated in simulation.

## Principle

The Python simulation (`V1/Python/Servo Control/Takeoff_n_Stationary/simu.py`) records, at each step, what the embedded code **receives** (IMU, pressure, `dt`) and what the Python version **produces**. The C++ replays the same inputs through the same chain, and the outputs are compared.

```
simu.py  ──►  data/<scenario>.csv           inputs + Python outputs (*_py)
         ──►  data/<scenario>_scenario.csv  initial state and references
                        │
replay_main.cpp  ───────┘──►  data/cpp_<scenario>.csv   C++ outputs (*_cpp)
                                        │
compare.py  ◄───────────────────────────┘   errors |X_py - X_cpp| + verdict
```

Replayed chain (same order as `simu.py`): IMU calibration → attitude & altitude estimators → altitude ramp → altitude & attitude controllers → mixer → anti-windup.
The physics (sensors, motors, dynamics) stays in Python: it does not run on the drone, so it is not ported. Recording the sensor measurements (noise included) means that the only difference between both runs is the code under test.

## Files

| File | Role |
|---|---|
| `replay_main.cpp` | Runs the embedded chain of `Core/` on a recorded simulation (PC only) |
| `compare.py` | Compares Python and C++ outputs by column name: summary table + one figure per scenario (saved in `Uploads/`) |
| `data/` | CSV generated at each run (not versioned) |

## Usage

From `V1/Cpp`, after building (`cmake --build build`):

```powershell
python "..\Python\Servo Control\Takeoff_n_Stationary\simu.py"
.\build\replay.exe bench\data\takeoff_nominal.csv bench\data\takeoff_nominal_scenario.csv bench\data\cpp_takeoff_nominal.csv
.\build\replay.exe bench\data\takeoff_tilted.csv  bench\data\takeoff_tilted_scenario.csv  bench\data\cpp_takeoff_tilted.csv
python bench\compare.py
```

## Results

Two scenarios of `simu.py`, 15 s at 200 Hz (3000 steps): nominal take-off, and recovery from a tilted attitude (roll 15°, pitch -10°) while climbing.

| Signal | Max error (tilted) | Relative to signal range |
|---|---|---|
| Roll / Pitch | 4.8e-6 / 1.3e-6 deg | < 1e-6 |
| Altitude / Vertical velocity | 6.7e-5 m / 4.4e-5 m/s | ~3e-5 |
| Raw total thrust | 4.2e-4 N | 1.8e-4 |
| Moments Mu / Mv / Mw | 3.1e-8 / 1.6e-8 / 7.4e-9 N.m | < 1e-6 |
| Motor thrusts F1..F4 | 1.1e-4 N | < 2e-4 |

Nominal take-off: same orders of magnitude or lower. All signals pass the verdict (relative error < 1e-3).

![Errors, tilted take-off](Uploads/compare_takeoff_tilted.png)

![Errors, nominal take-off](Uploads/compare_takeoff_nominal.png)

## Analysis

- **Origin of the differences: float (C++, ~7 significant digits) vs double (Python, ~16).** The main source is the pressure (~101 325 Pa): in float, few digits remain for its variations, which gives ~6e-5 m on the estimated altitude.
- **The differences propagate, they are not created.** The altitude controller amplifies the altitude error by its gains (Kp·6e-5 + Kd·4e-5 ≈ 3.5e-4 N on the thrust), then the mixer splits it on the 4 motors (~1e-4 N each). No block adds an error of its own.
- **No divergence.** The errors stay bounded over the whole run, despite the integrators (filters, PIDs, anti-windup).
- **Negligible compared to the sensors.** The simulated barometer noise (3 Pa) is worth ~0.25 m of altitude, i.e. ~3500 times the float difference on the altitude (7e-5 m). Same for the gyroscope (noise 0.005 rad/s) and the accelerometer (0.05 m/s²).

## Conclusion

The C++ embedded chain reproduces the Python reference within float precision: the port of the estimators and of the control is **validated**.
