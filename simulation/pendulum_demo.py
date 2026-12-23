"""Independent, illustrative local balancing simulation for a rotary pendulum.

The inertia, torque limit and 10 ms sample period are demonstration
assumptions. The model is linearized near upright and uses LQR with
estimation from two noisy angle measurements.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete


def discrete_plant(sample_time: float):
    """Simplified coupled-inertia mechanical model near upright.

    State order: arm angle, pendulum angle from upright, arm angular
    velocity, pendulum angular velocity. Input: arm torque.
    """
    inertia = np.array([[0.045, 0.008], [0.008, 0.006]])
    damping = np.diag([0.020, 0.004])
    gravity = np.diag([0.0, 0.19])
    a = np.block([
        [np.zeros((2, 2)), np.eye(2)],
        [np.linalg.solve(inertia, gravity), -np.linalg.solve(inertia, damping)],
    ])
    b = np.vstack((np.zeros((2, 1)), np.linalg.solve(inertia, [[1.0], [0.0]])))
    c = np.hstack((np.eye(2), np.zeros((2, 2))))
    d = np.zeros((2, 1))
    ad, bd, cd, _, _ = cont2discrete((a, b, c, d), sample_time, method="zoh")
    return ad, bd, cd


def controller_gain(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    q = np.diag([4.0, 120.0, 0.2, 2.0])
    r = np.array([[0.6]])
    p = solve_discrete_are(a, b, q, r)
    return np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)


def estimator_gain(a: np.ndarray, c: np.ndarray, measurement_variance: float):
    process_cov = np.diag([1e-8, 1e-8, 2e-4, 2e-4])
    measurement_cov = np.eye(2) * measurement_variance
    p = solve_discrete_are(a.T, c.T, process_cov, measurement_cov)
    return np.linalg.solve(c @ p @ c.T + measurement_cov, c @ p).T


def spectral_radius(matrix: np.ndarray) -> float:
    return float(np.max(np.abs(np.linalg.eigvals(matrix))))


def simulate():
    sample_time = 0.01
    torque_limit = 1.2
    sensor_std = 0.002
    time = np.arange(0.0, 6.0 + sample_time / 2, sample_time)
    a, b, c = discrete_plant(sample_time)
    gain = controller_gain(a, b)
    observer = estimator_gain(a, c, sensor_std ** 2)
    rng = np.random.default_rng(420)

    states = np.zeros((len(time), 4))
    estimates = np.zeros_like(states)
    torque = np.zeros(len(time))
    disturbance = np.where((time >= 1.8) & (time < 1.92), 0.15, 0.0)
    states[0, :2] = np.deg2rad([3.0, 6.0])
    predicted = np.zeros(4)

    for k in range(len(time)):
        measured = c @ states[k] + rng.normal(0, sensor_std, 2)
        estimates[k] = predicted + observer @ (measured - c @ predicted)
        requested_torque = (-gain @ estimates[k]).item()
        torque[k] = np.clip(requested_torque, -torque_limit, torque_limit)
        if k + 1 < len(time):
            states[k + 1] = a @ states[k] + b[:, 0] * (torque[k] + disturbance[k])
            predicted = a @ estimates[k] + b[:, 0] * torque[k]

    metrics = {
        "sample_time_s": sample_time,
        "open_loop_spectral_radius": spectral_radius(a),
        "closed_loop_spectral_radius": spectral_radius(a - b @ gain),
        "observer_error_spectral_radius": spectral_radius(a @ (np.eye(4) - observer @ c)),
        "initial_pendulum_angle_deg": float(np.rad2deg(states[0, 1])),
        "peak_absolute_torque_nm": float(np.max(np.abs(torque))),
        "terminal_pendulum_angle_deg": float(np.rad2deg(states[-1, 1])),
        "final_second_pendulum_rms_deg": float(
            np.sqrt(np.mean(np.rad2deg(states[time >= 5.0, 1]) ** 2))
        ),
    }
    return time, states, estimates, torque, disturbance, metrics


def plot_result(time, states, estimates, torque, disturbance, output: Path):
    navy, blue, orange, gray = "#16344f", "#1565a8", "#cb6025", "#526476"
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "font.size": 11,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "grid.color": "#e3eaf0",
        "grid.linewidth": 0.7,
        "legend.frameon": False,
    })
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(10, 7.4))
    fig.subplots_adjust(left=.10, right=.96, top=.84, bottom=.09, hspace=.22)
    fig.text(.10, .96, "Upright rotary pendulum stabilization",
             color=navy, fontsize=19, weight="bold", va="top")
    fig.text(.10, .90, "Illustrative simulation  |  Discrete LQR and angle-based state estimation",
             color=gray, fontsize=11, va="top")
    for index, axis in enumerate(axes[:2]):
        axis.plot(time, np.rad2deg(states[:, index]), lw=1.8, color=blue, label="True state")
        axis.plot(time, np.rad2deg(estimates[:, index]), lw=1.1,
                  linestyle="--", color=gray, label="Estimate")
        axis.axhline(0, color=gray, lw=.8)
        axis.set_ylabel(["Arm angle (deg)", "Pendulum angle (deg)"][index])
    axes[0].legend(loc="upper right", fontsize=9)
    axes[2].plot(time, torque, color=orange, lw=1.5, label="Command torque")
    axes[2].plot(time, disturbance, color=gray, linestyle="--", lw=1.1,
                 label="Added disturbance")
    axes[2].set_ylabel("Torque (N·m)")
    axes[2].set_xlabel("Time (s)")
    axes[2].legend(loc="lower right", fontsize=9, ncol=2)
    for axis in axes:
        axis.axvspan(1.8, 1.92, color=orange, alpha=.12)
        axis.set_xlim(0, time[-1])
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=155, facecolor="white")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path,
                        default=Path("docs/figures/simulated-balance.png"))
    args = parser.parse_args()
    time, states, estimates, torque, disturbance, metrics = simulate()
    plot_result(time, states, estimates, torque, disturbance, args.output)
    print(json.dumps(metrics, indent=2))


if __name__ == "__main__":
    main()
