"""
Compares the outputs of the C++ embedded chain (replay_main.cpp) with the Python reference (simu.py).
For each scenario: a summary table in the terminal (with a verdict) and one figure of the errors |X_py - X_cpp|.

Columns are read by name: Python outputs end with "_py" (takeoff_<x>.csv), C++ outputs with "_cpp" (cpp_takeoff_<x>.csv),
with the same base names. Adding a signal = adding one line to SIGNALS.
"""

from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

DATA = Path(__file__).resolve().parent / "data"         # bench/data (CSV, not versioned)
FIGURES = Path(__file__).resolve().parent / "Uploads"   # bench/Uploads (figures used by the README, versioned)

SCENARIOS = ["takeoff_nominal", "takeoff_tilted"]

# Compared signals: (base name, label, unit, scale applied to the error for display)
SIGNALS = [
    # Estimators
    ("roll",  "Roll",              "deg", np.degrees(1.0)),
    ("pitch", "Pitch",             "deg", np.degrees(1.0)),
    ("z",     "Altitude",          "m",   1.0),
    ("vz",    "Vertical velocity", "m/s", 1.0),
    # Control
    ("z_c",   "Altitude command",  "m",   1.0),
    ("T_raw", "Raw total thrust",  "N",   1.0),
    ("Mu",    "Moment Mu",         "N.m", 1.0),
    ("Mv",    "Moment Mv",         "N.m", 1.0),
    ("Mw",    "Moment Mw",         "N.m", 1.0),
    ("F1",    "Thrust F1",         "N",   1.0),
    ("F2",    "Thrust F2",         "N",   1.0),
    ("F3",    "Thrust F3",         "N",   1.0),
    ("F4",    "Thrust F4",         "N",   1.0),
]

# Verdict: max error relative to the range of the signal
REL_TOLERANCE = 1e-3



def load(name: str):
    """Returns the Python and C++ tables of one scenario (columns accessible by name, e.g. py["roll_py"])."""
    py = np.genfromtxt(DATA / f"{name}.csv", delimiter=",", names=True)
    cpp = np.genfromtxt(DATA / f"cpp_{name}.csv", delimiter=",", names=True)
    if len(py) != len(cpp):
        raise ValueError(f"{name}: {len(py)} Python steps but {len(cpp)} C++ steps (replay not re-run?)")
    return py, cpp



def compute_errors(py, cpp):
    """Returns {base name: |X_py - X_cpp|} (in the units of the CSV: rad, m, N...)."""
    return {base: np.abs(py[f"{base}_py"] - cpp[f"{base}_cpp"]) for base, *_ in SIGNALS}



def print_summary(name: str, py, errors: dict):
    """Prints the max absolute and relative error of each signal, and the verdict."""

    print(f"\n=== {name} ===")
    print(f"{'signal':<20}{'max error':>14}{'relative':>12}   verdict")

    all_ok = True
    for base, label, unit, scale in SIGNALS:
        max_err = errors[base].max()
        signal_range = max(np.ptp(py[f"{base}_py"]), 1e-12)     # ptp = max - min of the Python signal
        rel = max_err / signal_range
        ok = rel < REL_TOLERANCE
        all_ok &= ok
        print(f"{label:<20}{max_err * scale:>10.2e} {unit:<3}{rel:>12.1e}   {'OK' if ok else 'FAIL'}")

    print(f"--> {'C++ = Python (within tolerance)' if all_ok else 'DIFFERENCES ABOVE TOLERANCE'}")



def plot_errors(name: str, t, errors: dict):
    """One figure per scenario: grid of the errors over time (top row: estimators, then control)."""

    n_cols = 3
    n_rows = -(-len(SIGNALS) // n_cols)                 # ceiling division
    fig, axes = plt.subplots(n_rows, n_cols, figsize=(15, 2.4 * n_rows), sharex=True)
    axes = axes.flatten()

    for ax, (base, label, unit, scale) in zip(axes, SIGNALS):
        err = errors[base] * scale
        ax.plot(t, err, lw=0.8)
        ax.set_title(f"{label} (max {err.max():.1e} {unit})", fontsize=9)
        ax.set_ylabel(f"|error| [{unit}]", fontsize=8)
        ax.ticklabel_format(axis="y", style="sci", scilimits=(0, 0))
        ax.grid(alpha=0.3)

    # Unused cells hidden; time axis labelled on the last used cell of each column
    for ax in axes[len(SIGNALS):]:
        ax.set_visible(False)
    for ax in axes[len(SIGNALS) - n_cols:len(SIGNALS)]:
        ax.xaxis.set_tick_params(labelbottom=True)
        ax.set_xlabel("Time [s]")

    fig.suptitle(f"{name}: |Python - C++|", fontsize=13, weight="bold")
    fig.tight_layout()

    FIGURES.mkdir(exist_ok=True)
    fig.savefig(FIGURES / f"compare_{name}.png", dpi=110)



if __name__ == "__main__":

    for name in SCENARIOS:
        py, cpp = load(name)
        errors = compute_errors(py, cpp)
        print_summary(name, py, errors)
        plot_errors(name, py["t"], errors)

    plt.show()
