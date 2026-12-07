"""Generate a single calibrated walk from standing pose back to standing."""

import argparse
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.interpolate import interp1d
from scipy.spatial import ConvexHull

from .crawl import CENTER_FRACTION, HEIGHT, STRIDE, SWING_TIME, TRANSFER_TIME, WALK_ORDER, simulate
from .gait import STANCE_CENTERS, standing_angles
from .kinematics import LEG_NAMES, inverse_leg

FRAME_MS = 100
CONTROLLER_CYCLE_MS = 2500
CONTROLLER_STRIDE = 60
CONTROLLER_LIFT_HEIGHTS = (10, 20, 30, 35)
TRANSFER_FRAMES = round(TRANSFER_TIME * 1000 / FRAME_MS)
SWING_FRAMES = round(SWING_TIME * 1000 / FRAME_MS)
# Each joint has (channel, mechanical zero command, measured sign, CAD zero in degrees).
# Rows follow LEG_NAMES; joints are shoulder, thigh, calf.
CALIBRATION = (
    ((11, 95, 1, -0.45), (10, 93, 1, -41.84), (9, 96, 1, -19.91)),
    ((14, 86, -1, -2.40), (13, 97, -1, -44.39), (12, 83, -1, -43.84)),
    ((3, 90, -1, -4.31), (2, 88, 1, -24.66), (1, 97, 1, -50.98)),
    ((6, 89, 1, 1.18), (5, 95, -1, -34.77), (4, 96, -1, -16.16)),
)


@dataclass
class Walk:
    time: np.ndarray
    swing: np.ndarray  # Leg index, or -1 during four-foot support.
    body: np.ndarray
    feet: np.ndarray  # Body-frame XYZ, mm.
    angles: np.ndarray  # CAD-relative radians.
    margin: np.ndarray  # Signed distance to the nearest support edge, mm.


def _smoothstep(fraction):
    return fraction**2 * (3 - 2 * fraction)


def simulate_walk(height=HEIGHT):
    """Move each foot forward once with all other feet fixed in world coordinates."""
    world_feet = np.array([STANCE_CENTERS[leg] for leg in LEG_NAMES])
    body = np.zeros(3)
    positions, feet, swing, margins = [], [], [], []

    def record(position, world, swinging=-1):
        support = np.arange(len(LEG_NAMES)) != swinging
        edges = ConvexHull(world[support, :2]).equations
        margins.append(np.min(-(edges[:, :2] @ position[:2] + edges[:, 2])))
        positions.append(position.copy())
        feet.append(world - position)
        swing.append(swinging)

    def transfer(target):
        for frame in range(1, TRANSFER_FRAMES + 1):
            blend = _smoothstep(frame / TRANSFER_FRAMES)
            record(body + blend * (target - body), world_feet)

    record(body, world_feet)
    for leg in WALK_ORDER:
        index = LEG_NAMES.index(leg)
        triangle = np.delete(world_feet[:, :2], index, axis=0)
        sides = np.linalg.norm(np.roll(triangle, 1, axis=0) - np.roll(triangle, -1, axis=0), axis=1)
        incenter = np.average(triangle, weights=sides, axis=0)
        center = world_feet[:, :2].mean(axis=0)
        support_position = center + CENTER_FRACTION * (incenter - center)
        target = np.array([*support_position, 0.0])
        transfer(target)
        body = target

        start = world_feet[index].copy()
        for frame in range(1, SWING_FRAMES + 1):
            phase = frame / SWING_FRAMES
            world_feet[index] = start + [
                STRIDE * _smoothstep(phase),
                0.0,
                height * np.sin(np.pi * phase)**2,
            ]
            record(body, world_feet, index if frame < SWING_FRAMES else -1)

    transfer(np.array([STRIDE, 0.0, 0.0]))
    feet = np.array(feet)
    angles = np.empty_like(feet)
    for index, leg in enumerate(LEG_NAMES):
        seed = standing_angles(leg)
        for frame, target in enumerate(feet[:, index]):
            seed = inverse_leg(leg, target, initial=seed)
            angles[frame, index] = seed
    time = np.round(np.arange(len(feet)) * FRAME_MS / 1000, 3)
    return Walk(time, np.array(swing), np.array(positions), feet, angles, np.array(margins))


def playback(motion):
    channels = []
    command_columns = []
    for leg_index, joints in enumerate(CALIBRATION):
        for joint_index, (channel, reference, sign, cad_zero) in enumerate(joints):
            channels.append(channel)
            degrees = np.degrees(motion.angles[:, leg_index, joint_index])
            command_columns.append(np.rint(reference + sign * (degrees - cad_zero)).astype(int))
    frames = np.column_stack(command_columns)
    if motion.margin.min() <= 0 or frames.min() < 10 or frames.max() > 160:
        raise ValueError("The walk leaves the support polygon or exceeds the controller angle limits.")
    return {"frameMs": FRAME_MS, "channels": channels,
            "swing": motion.swing.tolist(), "frames": frames.tolist()}


def controller_walk(height):
    motion = simulate(stride=CONTROLLER_STRIDE, height=height, swing_time=1.0, fore_aft_shift=False)
    if motion.margin.min() <= 0:
        raise ValueError("The walk leaves the support polygon between controller frames.")
    intervals = CONTROLLER_CYCLE_MS // FRAME_MS
    phase = np.linspace(0, motion.time[-1], intervals + 1)
    phase_index = np.searchsorted(motion.time, phase, side="right") - 1
    swinging = motion.swing[phase_index]
    swing = np.where(swinging.any(axis=1), swinging.argmax(axis=1), -1)
    return Walk(
        np.arange(intervals + 1) * FRAME_MS / 1000,
        swing,
        interp1d(motion.time, motion.body, axis=0)(phase),
        interp1d(motion.time, motion.feet, axis=0)(phase),
        interp1d(motion.time, motion.angles, axis=0)(phase),
        interp1d(motion.time, motion.margin)(phase),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--controller", type=Path, help="Update the embedded trajectory in the controller page.")
    args = parser.parse_args()
    if args.controller is None:
        print(json.dumps(playback(simulate_walk())))
        return

    marker = '<script type="application/json" id="walk-trajectory">'
    with args.controller.open(encoding="utf-8", newline="") as source:
        html = source.read()
    prefix, found, remainder = html.partition(marker)
    if not found or "</script>" not in remainder:
        raise ValueError("The controller has no embedded walk trajectory element.")
    _, end, suffix = remainder.partition("</script>")
    newline = "\r\n" if "\r\n" in html else "\n"
    trajectories = {}
    for height in CONTROLLER_LIFT_HEIGHTS:
        motion = controller_walk(height)
        payload = playback(motion)
        rows = ("      " + json.dumps(frame) for frame in payload["frames"])
        trajectories[height] = (f'    "{height}": {{"frameMs": {payload["frameMs"]}, "frames": [\n'
                                + ",\n".join(rows) + "\n    ]}")
    metadata = {"channels": payload["channels"], "swing": payload["swing"]}
    embedded = (json.dumps(metadata)[:-1] + ',\n  "liftHeights": {\n'
                + ",\n".join(trajectories.values()) + "\n  }\n}").replace("\n", newline)
    with args.controller.open("w", encoding="utf-8", newline="") as output:
        output.write(prefix + found + newline + embedded + newline + end + suffix)
    print(f"{len(motion.time)} frames per lift height, minimum support margin {motion.margin.min():.1f} mm")


if __name__ == "__main__":
    main()
