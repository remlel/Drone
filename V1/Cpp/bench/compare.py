from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

DATA = Path(__file__).resolve().parent / "data"     # bench/data

# Nominal takeoff simu
takeoff_nominal_ref = np.loadtxt(DATA / "takeoff_nominal.csv", delimiter=",", skiprows=1)
takeoff_nominal_cpp = np.loadtxt(DATA / "cpp_takeoff_nominal.csv", delimiter=",", skiprows=1)

# Tilted takeoff simu
takeoff_tilted_ref = np.loadtxt(DATA / "takeoff_tilted.csv", delimiter=",", skiprows=1)
takeoff_tilted_cpp = np.loadtxt(DATA / "cpp_takeoff_tilted.csv", delimiter=",", skiprows=1)

# Columns:  ref = t,dt,gu,gv,gw,au,av,aw,p,roll_est,pitch_est,z_est,vz_est   (Python)
#           cpp = t,roll_cpp,pitch_cpp,z_cpp,vz_cpp                          (C++)

def compute_error(ref, cpp):

    N = np.size(ref,0)
    error = np.zeros((N,4))
    error[:,0] = np.degrees(abs(ref[:,9] - cpp[:,1]))       # roll [rad -> deg]
    error[:,1] = np.degrees(abs(ref[:,10] - cpp[:,2]))      # pitch [rad -> deg]
    error[:,2] = abs(ref[:,11] - cpp[:,3])                  # altitude [m]
    error[:,3] = abs(ref[:,12] - cpp[:,4])                  # vertical velocity [m/s]

    return error

def plot_error(time, error, title):

    labels = ["Roll", "Pitch", "Altitude", "Vertical velocity"]
    units = ["deg", "deg", "m", "m/s"]

    fig, axes = plt.subplots(4, 1, figsize=(12, 10), sharex=True)

    for i, ax in enumerate(axes):
        ax.plot(time, error[:, i])
        ax.set_ylabel(f"Error ({units[i]})")
        ax.set_title(f"{labels[i]} - max error: {error[:, i].max():.2e} {units[i]}")
        ax.grid(True)
    axes[-1].set_xlabel("Time (s)")

    fig.suptitle(title)
    fig.tight_layout()

if __name__ == "__main__":

    error_nominal = compute_error(takeoff_nominal_ref, takeoff_nominal_cpp)
    error_tilted = compute_error(takeoff_tilted_ref, takeoff_tilted_cpp)
    plot_error(takeoff_nominal_ref[:, 0], error_nominal, "Nominal takeoff")
    plot_error(takeoff_tilted_ref[:, 0], error_tilted, "Tilted takeoff")
    plt.show()
