import numpy as np
import pytest

from quad_sim.kinematics import LEG_NAMES, forward_leg, inverse_leg


# STEP servo output axes and foot-hole midpoints in the shoulder-centered frame.
CAD_ZERO = {
    "left_front": [
        [142.5, 43.0, 0.0], [130.5, 108.421, 10.370],
        [40.569, 124.704, -89.956], [102.627, 112.605, -205.535],
    ],
    "right_front": [
        [142.5, -43.0, 0.0], [130.5, -108.030, 12.594],
        [36.153, -127.551, -83.034], [40.194, -120.044, -214.400],
    ],
    "left_rear": [
        [-142.5, 43.0, 0.0], [-130.5, 107.574, 14.752],
        [-186.727, 132.231, -106.231], [-154.205, 128.807, -233.850],
    ],
    "right_rear": [
        [-142.5, -43.0, 0.0], [-130.5, -108.689, 8.512],
        [-207.403, -121.909, -102.566], [-124.840, -106.821, -203.983],
    ],
}


@pytest.mark.parametrize("leg", LEG_NAMES)
def test_zero_pose_matches_cad_assembly(leg):
    pose = forward_leg(leg, [0.0, 0.0, 0.0])
    np.testing.assert_allclose(
        [pose.shoulder, pose.hip, pose.knee, pose.foot], CAD_ZERO[leg], atol=0.001,
    )


@pytest.mark.parametrize("leg", LEG_NAMES)
def test_positive_shoulder_angle_moves_foot_outward(leg):
    ref = forward_leg(leg, [0.0, 0.0, 0.0])
    moved = forward_leg(leg, np.deg2rad([12.0, 0.0, 0.0]))
    side = 1 if leg.startswith("left") else -1
    assert side * (moved.foot[1] - ref.foot[1]) > 0.0
    np.testing.assert_allclose(moved.foot[0], ref.foot[0], atol=1e-8)
    np.testing.assert_allclose(
        np.linalg.norm(moved.foot - moved.shoulder),
        np.linalg.norm(ref.foot - ref.shoulder),
        atol=1e-8,
    )


def test_knee_turns_about_the_tilted_cad_axis():
    pose = forward_leg("left_rear", np.deg2rad([0.0, 0.0, 10.0]))
    # Independent right-hand rotation of the STEP foot about its knee axis.
    np.testing.assert_allclose(pose.foot, [-176.7524, 129.0861, -237.5572], atol=0.003)


@pytest.mark.parametrize("leg", LEG_NAMES)
def test_inverse_kinematics_round_trip_from_cad_reference(leg):
    q = np.deg2rad([12.0, -15.0, 18.0])
    foot = forward_leg(leg, q).foot
    solved = inverse_leg(leg, foot)
    np.testing.assert_allclose(forward_leg(leg, solved).foot, foot, atol=1e-5)


def test_inverse_kinematics_respects_measured_angle_limits_when_supplied():
    leg = "left_front"
    q = np.deg2rad([4.0, -8.0, 12.0])
    foot = forward_leg(leg, q).foot
    lower, upper = np.deg2rad([[2.0, -12.0, 8.0], [6.0, -5.0, 16.0]])
    solved = inverse_leg(leg, foot, joint_limits=(lower, upper))
    np.testing.assert_allclose(solved, q, atol=1e-6)

    with pytest.raises(ValueError, match="residual"):
        inverse_leg(leg, forward_leg(leg, [0.0, 0.0, 0.0]).foot,
                    joint_limits=(lower, upper))
