"""Offline, quasi-static crawl with one swinging leg at a time."""

import argparse
import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull

from .gait import STANCE_CENTERS, foot_trajectory, standing_angles
from .kinematics import LEG_NAMES, inverse_leg

PERIOD = 6.4
SWING_TIME = 0.8
TRANSFER_TIME = PERIOD / 4 - SWING_TIME
DUTY = 1 - SWING_TIME / PERIOD
STRIDE = 16.0
HEIGHT = 10.0
WALK_ORDER = ("left_front", "right_rear", "right_front", "left_rear")
LEG_LABELS = ("LF", "RF", "LR", "RR")
SWING_STARTS = {leg: i * PERIOD / 4 + TRANSFER_TIME for i, leg in enumerate(WALK_ORDER)}
# The modeled COM projects to the body origin. Shift partway toward each incenter.
CENTER_FRACTION = 0.35


@dataclass
class Crawl:
    time: np.ndarray
    swing: np.ndarray
    body: np.ndarray
    feet: np.ndarray  # Body-frame XYZ, mm
    angles: np.ndarray  # CAD-relative radians, shoulder/thigh/calf
    margin: np.ndarray  # Signed distance to the nearest support edge, mm


def simulate(*, stride=STRIDE / DUTY, height=HEIGHT, swing_time=SWING_TIME, fore_aft_shift=True):
    """Sample a steady cycle at 20 ms. Stride is world travel per cycle in mm."""
    slot_time = PERIOD / len(WALK_ORDER)
    if not 0 < swing_time < slot_time or stride <= 0 or height <= 0:
        raise ValueError("Stride and height must be positive and swing must fit within one leg's slot.")
    transfer_time = slot_time - swing_time
    duty = 1 - swing_time / PERIOD
    swing_starts = {leg: i * slot_time + transfer_time for i, leg in enumerate(WALK_ORDER)}
    starts_by_leg = np.array([swing_starts[leg] for leg in LEG_NAMES])

    def foot_targets(time):
        nominal = np.array([time * stride / PERIOD, 0.0, 0.0])
        elapsed = np.round((time - starts_by_leg) % PERIOD, 10) % PERIOD
        feet = [
            foot_trajectory(duty + elapsed[i] / PERIOD, STANCE_CENTERS[leg],
                            stride=stride * duty, height=height, duty=duty)
            for i, leg in enumerate(LEG_NAMES)
        ]
        return nominal, nominal + np.array(feet), elapsed < swing_time

    offsets = []
    for leg in WALK_ORDER:
        nominal, feet, swing = foot_targets(swing_starts[leg] + swing_time / 2)
        triangle = feet[~swing, :2]
        # A triangle's incenter weights each vertex by the opposite side length.
        sides = np.linalg.norm(np.roll(triangle, 1, axis=0) - np.roll(triangle, -1, axis=0), axis=1)
        incenter = np.average(triangle, weights=sides, axis=0)
        offset = CENTER_FRACTION * (incenter - nominal[:2])
        if not fore_aft_shift:
            offset[0] = 0.0
        offsets.append(offset)

    times = np.linspace(0, PERIOD, 321)
    body, feet, swing, margin = [], [], [], []
    for time in times:
        nominal, world_feet, swinging = foot_targets(time)
        segment = int(time / slot_time) % len(WALK_ORDER)
        elapsed = time % PERIOD - segment * slot_time
        blend = min(elapsed / transfer_time, 1.0)
        blend = blend**2 * (3 - 2 * blend)
        shift = (1 - blend) * offsets[segment - 1] + blend * offsets[segment]
        position = nominal + np.array([*shift, 0.0])
        edges = ConvexHull(world_feet[~swinging, :2]).equations
        margin.append(np.min(-(edges[:, :2] @ position[:2] + edges[:, 2])))
        body.append(position)
        feet.append(world_feet - position)
        swing.append(swinging)

    feet = np.array(feet)
    angles = np.empty_like(feet)
    for index, leg in enumerate(LEG_NAMES):
        seed = standing_angles(leg)
        for frame, target in enumerate(feet[:, index]):
            seed = inverse_leg(leg, target, initial=seed)
            angles[frame, index] = seed
    return Crawl(times, np.array(swing), np.array(body), feet, angles, np.array(margin))


def export_csv(motion, path):
    with path.open("w", newline="", encoding="utf-8-sig") as output:
        writer = csv.writer(output)
        fields = ("swing", "body_x_mm", "body_y_mm", "body_z_mm", "cad_q1_deg", "cad_q2_deg", "cad_q3_deg")
        writer.writerow(["time_s", "body_world_x_mm", "body_world_y_mm", "support_margin_mm",
                         *(f"{leg}_{field}" for leg in LEG_LABELS for field in fields)])
        for time, body, margin, swing, feet, angles in zip(
            motion.time, motion.body, motion.margin, motion.swing, motion.feet, np.degrees(motion.angles)
        ):
            joints = [value for active, foot, angle in zip(swing, feet, angles)
                      for value in (int(active), *foot.round(6), *angle.round(6))]
            writer.writerow([round(time, 2), *body[:2].round(6), round(margin, 6), *joints])


def export_plot(motion, path):
    import matplotlib.pyplot as plt

    fig, (timeline, margins) = plt.subplots(2, 1, figsize=(9, 5.7), sharex=True, layout="constrained")
    fig.suptitle("Quadruped crawl | one steady cycle", fontsize=18, fontweight="bold")
    for row, leg in enumerate(WALK_ORDER):
        start = SWING_STARTS[leg]
        timeline.barh(row, SWING_TIME, left=start, height=0.55, color="#087a67")
        timeline.axvspan(start - TRANSFER_TIME, start, color="#d9ece6", alpha=0.6, zorder=0)
    labels = [LEG_LABELS[LEG_NAMES.index(leg)] for leg in WALK_ORDER]
    timeline.set(yticks=range(len(labels)), yticklabels=labels, xlim=(0, PERIOD),
                 title="Teal: swing   |   Light green: four-foot weight transfer")
    timeline.invert_yaxis()
    margins.plot(motion.time, motion.margin, color="#087a67", linewidth=2)
    margins.axhline(0, color="#9e4b35", linestyle="--", linewidth=1)
    minimum = motion.margin.min()
    margins.axhline(minimum, color="#546761", linestyle=":", linewidth=1)
    margins.set(xticks=np.arange(0, PERIOD + 0.01, 0.8), xlabel="Time (s)", ylabel="Margin (mm)",
                title=f"Modeled support margin | minimum {minimum:.1f} mm", ylim=(0, None))
    for axis in (timeline, margins):
        axis.spines[["top", "right"]].set_visible(False)
        axis.grid(axis="x", alpha=0.22)
        axis.set_axisbelow(True)
    fig.savefig(path, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path(__file__).resolve().parents[2] / "output" / "crawl")
    args = parser.parse_args()
    motion = simulate()
    args.out.mkdir(parents=True, exist_ok=True)
    export_csv(motion, args.out / "crawl_trajectory.csv")
    export_plot(motion, args.out / "crawl_cycle.png")
    print(f"Saved {len(motion.time)} frames. Minimum support margin: {motion.margin.min():.2f} mm.")


if __name__ == "__main__":
    main()
