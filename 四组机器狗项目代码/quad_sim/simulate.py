"""Plot the four CAD reference poses. Run: python -m quad_sim.simulate"""
import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path

try:
    from .kinematics import LEG_NAMES, forward_leg
except ImportError:  # Support direct execution by file path.
    from kinematics import LEG_NAMES, forward_leg


def main():
    fig = plt.figure(figsize=(10, 7))
    ax = fig.add_subplot(111, projection="3d")
    colors = ("tab:blue", "tab:orange", "tab:green", "tab:red")
    for leg, color in zip(LEG_NAMES, colors):
        pose = forward_leg(leg, [0, 0, 0])
        points = np.vstack((pose.shoulder, pose.hip, pose.knee, pose.foot))
        ax.plot(points[:, 0], points[:, 1], points[:, 2], "o-", color=color, label=leg)
        ax.text(*pose.foot, leg)
    ax.set_xlabel("X forward (mm)")
    ax.set_ylabel("Y left (mm)")
    ax.set_zlabel("Z up (mm)")
    ax.set_title("Quadruped CAD reference pose")
    ax.legend()
    ax.set_box_aspect([np.ptp(ax.get_xlim()), np.ptp(ax.get_ylim()), np.ptp(ax.get_zlim())])
    plt.tight_layout()
    output = Path(__file__).resolve().parents[1] / "quadruped_zero_pose.png"
    fig.savefig(output, dpi=160)
    print(f"Saved simulation plot: {output}")
    if plt.get_backend().lower() != "agg":
        plt.show()


if __name__ == "__main__":
    main()
