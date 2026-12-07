"""Level standing pose and diagonal trot foot trajectory."""

import numpy as np

from .kinematics import LEG_NAMES, inverse_leg

PERIOD = 1.0
STRIDE = 30.0
STEP_HEIGHT = 20.0
DIAGONAL_PHASE = {
    "left_front": 0.0,
    "right_rear": 0.0,
    "right_front": 0.5,
    "left_rear": 0.5,
}
# The neutral simulation stance is a level, centered rectangle in body-frame
# mm. These are foot-hole targets and can be tuned for the physical foot pads.
STANCE_CENTERS = {
    "left_front": (115.0, 120.0, -200.0),
    "right_front": (115.0, -120.0, -200.0),
    "left_rear": (-115.0, 120.0, -200.0),
    "right_rear": (-115.0, -120.0, -200.0),
}


def standing_angles(leg):
    """Return CAD-relative angles for the level standing position of one leg."""
    return inverse_leg(leg, STANCE_CENTERS[leg])


def foot_trajectory(phase, center, stride=STRIDE, height=STEP_HEIGHT, duty=0.5):
    """Return XYZ foot target; phase is in [0, 1), support moves backward."""
    if not 0.0 < duty < 1.0:
        raise ValueError("duty must lie between 0 and 1")
    phase = float(phase) % 1.0
    x0, y0, z0 = np.asarray(center, dtype=float)
    if phase < duty:
        u = phase / duty
        return np.array([x0 + stride * (0.5 - u), y0, z0])

    u = (phase - duty) / (1.0 - duty)
    # Cubic Hermite interpolation matches the support velocity at both ends.
    swing_end_slope = -stride * (1.0 - duty) / duty
    x = x0 - stride / 2 + stride * u**2 * (3 - 2 * u)
    x += swing_end_slope * u * (1 - u) * (1 - 2 * u)
    z = z0 + height * (1 - np.cos(2 * np.pi * u)) / 2
    return np.array([x, y0, z])


def trot_trajectory(samples=201, stride=STRIDE, height=STEP_HEIGHT):
    """Sample one cycle of diagonal trot; returns dict of (samples, 3) arrays."""
    if samples < 1:
        raise ValueError("samples must be positive")
    phases = np.linspace(0.0, 1.0, samples, endpoint=False)
    result = {}
    for leg in LEG_NAMES:
        result[leg] = np.vstack([
            foot_trajectory(t + DIAGONAL_PHASE[leg], STANCE_CENTERS[leg], stride, height)
            for t in phases
        ])
    return result


def mirrored_angles(leg, q):
    """Copy model angle offsets, which already use an outward-positive shoulder."""
    if leg not in LEG_NAMES:
        raise ValueError(f"Unknown leg {leg!r}; expected one of {LEG_NAMES}")
    return np.array(q, dtype=float, copy=True)


def solve_trot_ik(samples=201, stride=STRIDE, height=STEP_HEIGHT):
    """Convert trot foot targets to continuous joint-angle trajectories."""
    feet = trot_trajectory(samples, stride, height)
    angles = {}
    for leg, targets in feet.items():
        q = standing_angles(leg)
        rows = []
        for target in targets:
            q = inverse_leg(leg, target, initial=q)
            rows.append(q)
        angles[leg] = np.vstack(rows)
    return feet, angles
