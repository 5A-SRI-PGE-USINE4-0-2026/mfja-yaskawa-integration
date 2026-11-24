from types import SimpleNamespace

from mfja_yaskawa_motoros2_sim import trajectory_checks as checks


def point(position, velocity, time):
    return SimpleNamespace(positions=[position], velocities=[velocity], time_from_start=time)


def result(points, lower=-1.0, upper=1.0, velocity=1.0):
    return checks.check_trajectory(
        ['joint_1'], points, ['joint_1'], {'joint_1': points[0].positions[0]},
        limits={'joint_1': (lower, upper, velocity)},
    )[0]


def test_spline_peak_velocity_is_checked_between_waypoints():
    assert result([point(0, 0, 0), point(0.8, 0, 1)]) == checks.INIT_TRAJ_INVALID_VELOCITY
    assert result([point(0, 0, 0), point(0.8, 0, 2)]) == checks.INIT_TRAJ_OK


def test_spline_position_overshoot_is_checked_between_waypoints():
    assert result([point(0.99, 0.4, 0), point(0.99, 0, 1)]) == checks.ROS_INVALID_GOAL


def test_nonfinite_position_and_negative_time_are_rejected():
    assert result([point(0, 0, 0), point(float('nan'), 0, 1)]) == checks.INIT_TRAJ_WRONG_NUMBER_OF_POSITIONS
    assert result([point(0, 0, -1), point(0, 0, 1)]) == checks.INIT_TRAJ_BACKWARD_TIME


def test_joint_list_must_not_repeat_a_valid_name():
    assert checks.check_trajectory(
        ['joint_1', 'joint_1'], [point(0, 0, 0), point(0, 0, 1)], ['joint_1'],
    )[0] == checks.INIT_TRAJ_INCOMPLETE_JOINTLIST
