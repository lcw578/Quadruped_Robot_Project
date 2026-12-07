import numpy as np
import pytest

from quad_sim.gait import foot_trajectory, mirrored_angles, solve_trot_ik, trot_trajectory
from quad_sim.kinematics import LEG_NAMES, forward_leg


def test_shoulder_command_is_applied_once_for_each_side():
    angles = np.deg2rad([12.0, 0.0, 0.0])
    neutral = forward_leg("right_front", np.zeros(3)).foot
    moved = forward_leg("right_front", mirrored_angles("right_front", angles)).foot
    assert moved[1] < neutral[1]


def test_support_midpoints_form_a_centered_level_stance():
    trajectory = trot_trajectory(samples=4)
    feet = np.array([trajectory[leg][frame] for leg, frame in zip(LEG_NAMES, [1, 3, 3, 1])])
    np.testing.assert_allclose(feet, [
        [115.0, 120.0, -200.0], [115.0, -120.0, -200.0],
        [-115.0, 120.0, -200.0], [-115.0, -120.0, -200.0],
    ])


def test_trot_swings_in_diagonal_pairs():
    feet = trot_trajectory(samples=4)
    np.testing.assert_allclose(feet["left_front"][:, 2], [-200.0, -200.0, -200.0, -180.0])
    np.testing.assert_allclose(feet["right_rear"][:, 2], feet["left_front"][:, 2])
    np.testing.assert_allclose(feet["left_rear"][:, 2], np.roll(feet["left_front"][:, 2], 2))
    np.testing.assert_allclose(feet["right_front"][:, 2], feet["left_rear"][:, 2])


@pytest.mark.parametrize("duty", [0.5, 0.65])
def test_foot_velocities_match_at_lift_off_and_touchdown(duty):
    dt = 1e-6
    for phase in (0.0, duty):
        previous, current, following = [
            foot_trajectory(t, np.zeros(3), duty=duty)
            for t in (phase - dt, phase, phase + dt)
        ]
        velocity = [-30.0 / duty, 0.0, 0.0]
        np.testing.assert_allclose((current - previous) / dt, velocity, atol=0.002)
        np.testing.assert_allclose((following - current) / dt, velocity, atol=0.002)


def test_trot_ik_tracks_all_four_foot_paths_without_branch_jumps():
    feet, angles = solve_trot_ik(samples=40)
    for leg in feet:
        foot_actual = np.array([forward_leg(leg, q).foot for q in angles[leg]])
        np.testing.assert_allclose(foot_actual, feet[leg], atol=1e-4)
        cycle = np.vstack([angles[leg], angles[leg][0]])
        assert np.max(np.abs(np.diff(cycle, axis=0))) < np.deg2rad(10)
