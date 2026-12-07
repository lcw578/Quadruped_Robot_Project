"""Create an animated 3-D trot visualization as a GIF."""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from .gait import DIAGONAL_PHASE, PERIOD, STEP_HEIGHT, STRIDE, solve_trot_ik
from .kinematics import LEG_NAMES, forward_leg


COLORS = {
    "left_front": "tab:blue",
    "right_front": "tab:orange",
    "left_rear": "tab:green",
    "right_rear": "tab:red",
}


def _body_vertices():
    # Bounding envelope of the central body part in the STEP export.
    x0, x1 = -151.0, 151.0
    y0, y1 = -79.0, 72.6
    z0, z1 = -35.14, 55.06
    return np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])


def _body_faces(vertices):
    # Vertex index: x*4 + y*2 + z.
    ids = lambda x, y, z: 4 * x + 2 * y + z
    return [
        [vertices[ids(0, 0, 0)], vertices[ids(0, 1, 0)], vertices[ids(0, 1, 1)], vertices[ids(0, 0, 1)]],
        [vertices[ids(1, 0, 0)], vertices[ids(1, 0, 1)], vertices[ids(1, 1, 1)], vertices[ids(1, 1, 0)]],
        [vertices[ids(0, 0, 0)], vertices[ids(1, 0, 0)], vertices[ids(1, 0, 1)], vertices[ids(0, 0, 1)]],
        [vertices[ids(0, 1, 0)], vertices[ids(0, 1, 1)], vertices[ids(1, 1, 1)], vertices[ids(1, 1, 0)]],
        [vertices[ids(0, 0, 0)], vertices[ids(1, 0, 0)], vertices[ids(1, 1, 0)], vertices[ids(0, 1, 0)]],
        [vertices[ids(0, 0, 1)], vertices[ids(1, 0, 1)], vertices[ids(1, 1, 1)], vertices[ids(0, 1, 1)]],
    ]


def create_animation(samples=50, stride=STRIDE, height=STEP_HEIGHT, output=None, fps=None):
    """Generate one trot cycle, at the simulated speed unless fps is supplied."""
    if fps is None:
        fps = samples / PERIOD
    if fps <= 0:
        raise ValueError("fps must be positive")
    output = Path(output or Path(__file__).resolve().parents[1] / "trot_animation.gif")
    feet, angles = solve_trot_ik(samples=samples, stride=stride, height=height)
    fig = plt.figure(figsize=(10, 7))
    ax = fig.add_subplot(111, projection="3d")
    vertices = _body_vertices()
    ax.add_collection3d(Poly3DCollection(_body_faces(vertices), alpha=0.18, facecolor="slategray"))
    ax.plot([0, 35], [0, 0], [0, 0], color="crimson", lw=2, label="+X forward")
    ax.set(xlim=(-210, 210), ylim=(-160, 160), zlim=(-225, 80),
           xlabel="X forward (mm)", ylabel="Y left (mm)", zlabel="Z up (mm)",
           title="12-DoF quadruped diagonal trot")
    ax.set_box_aspect([np.ptp(ax.get_xlim()), np.ptp(ax.get_ylim()), np.ptp(ax.get_zlim())])
    ax.view_init(elev=20, azim=-65)

    lines = {}
    trails = {}
    labels = {}
    for leg in LEG_NAMES:
        line, = ax.plot([], [], [], "o-", lw=3, color=COLORS[leg], label=leg)
        trail, = ax.plot([], [], [], "--", lw=1, alpha=0.35, color=COLORS[leg])
        lines[leg], trails[leg] = line, trail
        labels[leg] = ax.text2D(0.02, 0.95 - 0.04 * LEG_NAMES.index(leg), "", transform=ax.transAxes, color=COLORS[leg])
    ax.legend(loc="upper right")

    def update(frame):
        for leg in LEG_NAMES:
            pose = forward_leg(leg, angles[leg][frame])
            points = np.vstack((pose.shoulder, pose.hip, pose.knee, pose.foot))
            lines[leg].set_data(points[:, 0], points[:, 1])
            lines[leg].set_3d_properties(points[:, 2])
            trail_points = feet[leg][: frame + 1]
            trails[leg].set_data(trail_points[:, 0], trail_points[:, 1])
            trails[leg].set_3d_properties(trail_points[:, 2])
            phase = (frame / samples + DIAGONAL_PHASE[leg]) % 1.0
            state = "support" if phase < 0.5 else "swing"
            labels[leg].set_text(f"{leg}: {state}")
        ax.set_title(f"12-DoF quadruped diagonal trot  t={frame * PERIOD / samples:.2f} s")
        return (*lines.values(), *trails.values(), *labels.values())

    animation = FuncAnimation(fig, update, frames=samples, interval=1000 / fps, blit=False)
    output.parent.mkdir(parents=True, exist_ok=True)
    animation.save(output, writer=PillowWriter(fps=fps))
    plt.close(fig)
    return output


def main():
    output = create_animation()
    print(f"Saved animation: {output}")


if __name__ == "__main__":
    main()
