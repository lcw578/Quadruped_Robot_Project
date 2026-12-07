"""Generate trot foot-path, joint-angle, and 3-D pose visualizations."""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from .gait import DIAGONAL_PHASE, PERIOD, solve_trot_ik, standing_angles
from .kinematics import LEG_NAMES, forward_leg


def main():
    output_dir = Path(__file__).resolve().parents[1]
    feet, angles = solve_trot_ik()
    samples = len(feet[LEG_NAMES[0]])
    time = np.arange(samples) * PERIOD / samples

    fig, axes = plt.subplots(1, 2, figsize=(13, 5))
    for leg in LEG_NAMES:
        points = feet[leg]
        axes[0].plot(points[:, 0], points[:, 2], label=leg)
        axes[0].scatter(points[0, 0], points[0, 2], s=25)
    axes[0].set(title="Trot foot paths (X-Z plane)", xlabel="X forward (mm)", ylabel="Z up (mm)")
    axes[0].axis("equal")
    axes[0].grid(True)
    axes[0].legend()
    for leg in LEG_NAMES:
        phase = (time / PERIOD + DIAGONAL_PHASE[leg]) % 1
        axes[1].plot(time, phase, label=leg)
    axes[1].set(title="Diagonal trot phases", xlabel="Time (s)", ylabel="Normalized phase", ylim=(0, 1))
    axes[1].grid(True)
    axes[1].legend(ncol=2)
    fig.tight_layout()
    path_plot = output_dir / "trot_foot_trajectory.png"
    fig.savefig(path_plot, dpi=160)

    fig2, axes2 = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
    labels = ("Shoulder", "Thigh", "Shank")
    for i, ax in enumerate(axes2):
        for leg, q in angles.items():
            ax.plot(time, np.rad2deg(q[:, i]), label=leg)
        ax.set_ylabel(f"{labels[i]} (deg)")
        ax.grid(True)
        ax.legend(ncol=4)
    axes2[-1].set_xlabel("Time (s)")
    fig2.suptitle("Trot joint angles relative to the CAD assembly pose")
    fig2.tight_layout()
    angle_plot = output_dir / "trot_joint_angles.png"
    fig2.savefig(angle_plot, dpi=160)

    fig3 = plt.figure(figsize=(9, 7))
    ax3 = fig3.add_subplot(111, projection="3d")
    colors = ("tab:blue", "tab:orange", "tab:green", "tab:red")
    for leg, color in zip(LEG_NAMES, colors):
        # Show the shared natural stance, independent of each leg's gait phase.
        q = standing_angles(leg)
        pose = forward_leg(leg, q)
        pts = np.vstack([pose.shoulder, pose.hip, pose.knee, pose.foot])
        ax3.plot(pts[:, 0], pts[:, 1], pts[:, 2], "o-", color=color, label=leg)
    ax3.set(xlabel="X forward (mm)", ylabel="Y left (mm)", zlabel="Z up (mm)", title="Level stance from CAD geometry")
    ax3.legend()
    ax3.set_box_aspect([np.ptp(ax3.get_xlim()), np.ptp(ax3.get_ylim()), np.ptp(ax3.get_zlim())])
    fig3.tight_layout()
    pose_plot = output_dir / "trot_natural_pose.png"
    fig3.savefig(pose_plot, dpi=160)
    print(f"Saved: {path_plot}\nSaved: {angle_plot}\nSaved: {pose_plot}")


if __name__ == "__main__":
    main()
