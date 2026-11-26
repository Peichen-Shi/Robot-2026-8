#!/usr/bin/env python3
"""Plot the MH_01_easy results from the packaged trajectories."""

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data"
FIGURES = ROOT / "results" / "figures"
SYSTEMS = {
    "ORB-SLAM3": ("orbslam/orb_slam3.txt", "#137453", False),
    "Kimera-VIO": ("kimera/kimera.txt", "#225ba8", False),
    "LDSO": ("ldso/ldso_body.txt", "#bd4b38", True),
}


def align(estimate, reference, correct_scale):
    """Match timestamps within 10 ms and fit a rigid or similarity transform."""
    times = estimate[:, 0]
    ref_times = reference[:, 0]
    right = np.searchsorted(ref_times, times).clip(1, len(ref_times) - 1)
    left = right - 1
    nearest = np.where(abs(ref_times[left] - times) <= abs(ref_times[right] - times),
                       left, right)
    keep = abs(ref_times[nearest] - times) <= 0.01
    source = estimate[keep, 1:4]
    target = reference[nearest[keep], 1:4]
    source_mean = source.mean(axis=0)
    target_mean = target.mean(axis=0)
    x = source - source_mean
    y = target - target_mean
    u, singular, vt = np.linalg.svd(y.T @ x)
    signs = np.array([1., 1., np.linalg.det(u @ vt)])
    rotation = (u * signs) @ vt
    scale = (singular @ signs) / np.sum(x * x) if correct_scale else 1.
    aligned = scale * (x @ rotation.T) + target_mean
    errors = np.linalg.norm(aligned - target, axis=1)
    print(f"{len(source)} matches, scale={scale:.8f}, APE RMSE={np.sqrt(np.mean(errors**2)):.6f} m")
    return aligned, times[keep] - ref_times[0], errors


def draw_trajectory(lines, destination, title, mode):
    fig = plt.figure(figsize=(9, 7.4), layout="constrained")
    ax = fig.add_subplot(projection="3d") if mode == "xyz" else fig.add_subplot()
    for name, positions, color in lines:
        dims = 3 if mode == "xyz" else 2
        ax.plot(*positions[:, :dims].T, label=name, color=color,
                linestyle="--" if name == "Ground truth" else "-", linewidth=1.45)
    ax.set(xlabel="X (m)", ylabel="Y (m)")
    ax.set_title(title, pad=15)
    if mode == "xyz":
        ax.set_zlabel("Z (m)")
        ax.set_box_aspect(np.ptp(np.vstack([item[1] for item in lines]), axis=0))
        ax.view_init(elev=32, azim=-64)
    else:
        ax.set_aspect("equal")
        ax.grid(alpha=0.25)
    ax.legend(loc="upper right")
    fig.savefig(destination, dpi=180)
    plt.close(fig)


def main():
    reference = np.loadtxt(DATA / "groundtruth.tum")
    estimates = {name: np.loadtxt(DATA / spec[0]) for name, spec in SYSTEMS.items()}
    aligned = {}
    for name, (_, color, correct_scale) in SYSTEMS.items():
        print(name, end=": ")
        aligned[name] = align(estimates[name], reference, correct_scale)
    for group, names in (("two_systems", list(SYSTEMS)[:2]),
                         ("three_systems", list(SYSTEMS))):
        folder = FIGURES / group
        folder.mkdir(parents=True, exist_ok=True)
        lines = [("Ground truth", reference[:, 1:4], "#353535")]
        lines.extend((name, aligned[name][0], SYSTEMS[name][1]) for name in names)
        for mode in ("xy", "xyz"):
            draw_trajectory(lines, folder / f"aligned_{mode}.png",
                            f"MH_01_easy | Aligned trajectories ({mode.upper()})", mode)
        fig, ax = plt.subplots(figsize=(9, 4), layout="constrained")
        for name in names:
            _, times, errors = aligned[name]
            ax.plot(times, errors, label=name, color=SYSTEMS[name][1], linewidth=1.2)
        ax.set(title="MH_01_easy | Position error after alignment",
               xlabel="Time since start of ground truth (s)", ylabel="Position error (m)")
        ax.grid(alpha=0.25)
        ax.legend()
        fig.savefig(folder / "position_error.png", dpi=180)
        plt.close(fig)
    draw_trajectory([(name, estimates[name][:, 1:4], SYSTEMS[name][1])
                     for name in list(SYSTEMS)[:2]],
                    FIGURES / "two_systems" / "unaligned_xy.png",
                    "MH_01_easy | Original trajectories (XY)", "xy")


if __name__ == "__main__":
    main()
