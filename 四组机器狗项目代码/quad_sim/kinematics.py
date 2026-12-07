from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

LEG_NAMES = ("left_front", "right_front", "left_rear", "right_rear")

# Measured from the assembly in 机器狗模型/狗.STEP (2026-11-16).
# Body axes: +X forward, +Y left, +Z up. Origin: midpoint of the four shoulder
# reference points. Each row is the position of the servo output-axis reference
# point, except for the foot, which is the midpoint of its mounting hole.
# The STEP export has a different joint configuration for each leg.
_CAD_POINTS = {
    "left_front": np.array([
        [142.5, 43.0, 0.0],
        [130.5, 108.421211, 10.370448],
        [40.569285, 124.704021, -89.956435],
        [102.626784, 112.604893, -205.534668],
    ]),
    "right_front": np.array([
        [142.5, -43.0, 0.0],
        [130.5, -108.029639, 12.593824],
        [36.152995, -127.550693, -83.034489],
        [40.193816, -120.044365, -214.400266],
    ]),
    "left_rear": np.array([
        [-142.5, 43.0, 0.0],
        [-130.5, 107.574485, 14.751838],
        [-186.726790, 132.231154, -106.231376],
        [-154.204907, 128.806869, -233.849758],
    ]),
    "right_rear": np.array([
        [-142.5, -43.0, 0.0],
        [-130.5, -108.688722, 8.511757],
        [-207.403004, -121.908627, -102.566437],
        [-124.839839, -106.821118, -203.983060],
    ]),
}
# The two parallel pitch axes at the CAD reference, oriented toward +Y.
_CAD_PITCH_AXES = {
    "left_front": np.array([0.0, 0.99996960, 0.00779766]),
    "right_front": np.array([0.0, 0.99912308, -0.04186977]),
    "left_rear": np.array([0.0, 0.99717527, 0.07510977]),
    "right_rear": np.array([0.0, 0.99978878, 0.02055208]),
}


@dataclass
class LegPose:
    shoulder: np.ndarray
    hip: np.ndarray
    knee: np.ndarray
    foot: np.ndarray


def _xyz(value, name):
    vector = np.asarray(value, dtype=float)
    if vector.shape != (3,) or not np.isfinite(vector).all():
        raise ValueError(f"{name} must contain three finite values")
    return vector


def forward_leg(leg, q):
    """Return CAD-based joint and foot points in body-frame mm.

    q contains angular offsets from this leg's exported pose, in radians.
    Positive shoulder rotation splays either side outward. Positive pitch
    follows the right-hand rule around the local pitch axis oriented toward +Y.
    """
    if leg not in LEG_NAMES:
        raise ValueError(f"Unknown leg {leg!r}; expected one of {LEG_NAMES}")
    q = _xyz(q, "q")
    shoulder, hip_ref, knee_ref, foot_ref = _CAD_POINTS[leg]
    side = 1.0 if leg.startswith("left") else -1.0
    shoulder_rot = Rotation.from_rotvec([side * q[0], 0.0, 0.0])
    pitch_axis = _CAD_PITCH_AXES[leg]
    thigh_rot = shoulder_rot * Rotation.from_rotvec(pitch_axis * q[1])
    shank_rot = shoulder_rot * Rotation.from_rotvec(pitch_axis * (q[1] + q[2]))

    hip = shoulder + shoulder_rot.apply(hip_ref - shoulder)
    knee = hip + thigh_rot.apply(knee_ref - hip_ref)
    foot = knee + shank_rot.apply(foot_ref - knee_ref)
    return LegPose(shoulder.copy(), hip, knee, foot)


def inverse_leg(leg, foot_target, initial=None, *, joint_limits=None):
    """Solve for CAD-relative angles, using initial to select a nearby branch.

    Optional joint_limits is a pair of lower and upper three-angle vectors
    in radians, converted from the calibrated travel of this leg.
    """
    target = _xyz(foot_target, "foot_target")
    q0 = np.zeros(3) if initial is None else _xyz(initial, "initial")
    bounds = (-np.inf, np.inf)
    if joint_limits is not None:
        lower, upper = joint_limits
        lower = _xyz(lower, "lower joint limits")
        upper = _xyz(upper, "upper joint limits")
        if np.any(lower >= upper):
            raise ValueError("Each lower joint limit must be below its upper limit")
        bounds = (lower, upper)
        q0 = np.clip(q0, lower, upper)

    result = least_squares(
        lambda q: forward_leg(leg, q).foot - target,
        q0,
        bounds=bounds,
        xtol=1e-12,
        ftol=1e-12,
        gtol=1e-12,
        max_nfev=200,
    )
    residual = np.linalg.norm(result.fun)
    if residual > 1e-4:
        raise ValueError(f"IK could not reach the target from this initial pose; residual={residual:.6g} mm")
    return result.x
