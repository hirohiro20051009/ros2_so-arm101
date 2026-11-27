# Copyright 2026 hiro
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""Tests of t_move.py: the range, the floor, the rule of the start, the two stages, at T."""

import math
from pathlib import Path

import numpy as np
import pytest
from so_arm101_camera import auto_session as au
from so_arm101_camera import pose_selection as ps
from so_arm101_camera import t_move as tm
from so_arm101_ik import analytic_ik as ik

ROOT = Path(__file__).resolve().parents[3]
YAML = ROOT / 'src' / 'so_arm101_hardware' / 'config' / 'follower_calibration.yaml'
MOCK_FOLDED = np.array([0.0, -1.57, 1.57, 0.8, 0.0])  # initial_positions.yaml of the mock
T = np.radians(ps.T_POSE_DEG)


def _data(**joints):
    base = {n: {'center': 2000, 'min': 1000, 'max': 3000, 'direction': 1} for n in tm.JOINT_NAMES}
    base.update(joints)
    return {'conversion': {'angle_ticks': 4095}, 'joints': base}


@pytest.fixture(scope='module')
def limits():
    return tm.load_range(str(YAML))


def test_t_is_the_one_of_pose_selection():
    assert tm.T_Q_DEG == ps.T_POSE_DEG == au.T_Q_DEG
    assert np.allclose(tm.T_Q_RAD, T)


def test_yaml_range_of_the_real_yaml_elbow_has_the_zero_offset():
    lower, upper = tm.yaml_range(__import__('yaml').safe_load(YAML.read_text()))
    assert math.degrees(upper[2]) == pytest.approx(92.2, abs=0.05)
    assert math.degrees(lower[2]) == pytest.approx(-104.8, abs=0.05)
    assert math.degrees(upper[3]) == pytest.approx(104.0, abs=0.05)


def test_effective_range_is_the_narrower_of_urdf_and_yaml(limits):
    lower, upper = limits
    assert math.degrees(upper[2]) == pytest.approx(92.2, abs=0.05)  # yaml is narrower
    assert upper[3] == pytest.approx(ik.Q_MAX[3])  # urdf is narrower
    assert lower[0] == pytest.approx(ik.Q_MIN[0])


def test_yaml_range_direction_minus_one_and_zero_offset():
    lower, upper = tm.yaml_range(_data(elbow_flex={
        'center': 2000, 'min': 1000, 'max': 3000, 'direction': -1, 'zero_offset_deg': 5.0}))
    span = 1000 * 360.0 / 4095
    assert math.degrees(lower[2]) == pytest.approx(-span + 5.0)
    assert math.degrees(upper[2]) == pytest.approx(span + 5.0)


@pytest.mark.parametrize('bad', [{}, {'conversion': {'angle_ticks': 4095}},
                                 {'conversion': {'angle_ticks': 4095}, 'joints': {}}])
def test_yaml_range_incomplete_raises(bad):
    with pytest.raises(ValueError):
        tm.yaml_range(bad)


def test_yaml_range_not_a_number_raises():
    with pytest.raises(ValueError):
        tm.yaml_range(_data(shoulder_pan={'center': 'x', 'min': 1, 'max': 2, 'direction': 1}))


def test_t_is_inside_the_range_with_the_margin_for_the_real_yaml(limits):
    assert tm.check_goal(T, *limits) == []


def test_goal_outside_is_refused(limits):
    q = T.copy()
    q[3] = limits[1][3] - 0.01  # inside the range but not by the margin
    assert [c for c, _ in tm.check_goal(q, *limits)] == ['GOAL_RANGE']


# ------------------------------------------------------------------ the start (tolerance)

def test_start_tolerance_value_and_unit():
    assert tm.START_RANGE_TOL_RAD == pytest.approx(math.radians(1.0), abs=1e-3)
    assert tm.START_RANGE_TOL_RAD < 50 * 2 * math.pi / 4095  # inside the clamp of the driver


@pytest.mark.parametrize('joint', range(5))
def test_start_tolerance_boundary(limits, joint):
    lower, upper = limits
    q = T.copy()
    q[joint] = upper[joint] + tm.START_RANGE_TOL_RAD - 1e-6
    assert tm.check_start(q, lower, upper) == []
    q[joint] = upper[joint] + tm.START_RANGE_TOL_RAD + 1e-4
    assert [c for c, _ in tm.check_start(q, lower, upper)] == ['START_RANGE']
    q[joint] = lower[joint] - tm.START_RANGE_TOL_RAD - 1e-4
    assert [c for c, _ in tm.check_start(q, lower, upper)] == ['START_RANGE']


def test_start_slightly_over_the_elbow_limit_is_planned(limits):
    q = MOCK_FOLDED.copy()
    q[2] = limits[1][2] + 0.01  # over the range, within the tolerance
    plan = tm.make_plan(q, *limits)
    assert plan.ok
    # the path moves inwards only: no point is farther out than the start
    assert max(float(p[1][2]) for p in tm.trajectory(plan)) <= q[2] + 1e-9


def test_start_far_outside_is_refused(limits):
    q = MOCK_FOLDED.copy()
    q[2] = limits[1][2] + 0.05
    plan = tm.make_plan(q, *limits)
    assert not plan.ok and plan.reasons == ('START_RANGE',) and plan.stages == ()


@pytest.mark.parametrize('bad', [None, [0.0] * 4, [float('nan')] * 5, 'abc'])
def test_not_five_finite_numbers_is_refused_without_raising(limits, bad):
    plan = tm.make_plan(bad, *limits)
    assert not plan.ok and plan.reasons == ('NOT_FINITE',)
    assert tm.plan_lines(plan)  # the text can be made


# ------------------------------------------------------------------------ the two stages

def test_folded_arm_two_stages_elbow_first(limits):
    assert tm.tip_z(MOCK_FOLDED) < tm.FLOOR_Z_M  # the start is below the floor of a path
    plan = tm.make_plan(MOCK_FOLDED, *limits)
    assert plan.ok and plan.kind == tm.KIND_TWO_STAGE and len(plan.stages) == 2
    first, second = plan.stages
    moved = np.abs(first.q_to - first.q_from) > 1e-12
    assert moved.tolist() == [False, False, True, False, False]  # elbow only, lift is not first
    assert first.q_to[2] == pytest.approx(T[2])
    assert np.allclose(second.q_from, first.q_to) and np.allclose(second.q_to, T)
    assert second.q_to[2] == second.q_from[2]  # the elbow stays


def test_below_floor_start_only_rises(limits):
    plan = tm.make_plan(MOCK_FOLDED, *limits)
    z0 = tm.tip_z(MOCK_FOLDED)
    zs = [tm.tip_z(p[1]) for p in tm.trajectory(plan)]
    assert min(zs) >= z0 - tm.BELOW_FLOOR_SLACK_M
    assert plan.stages[1].check.min_z >= tm.FLOOR_Z_M - 1e-9


def test_lift_first_would_dive_and_is_not_what_the_plan_does(limits):
    dive = MOCK_FOLDED.copy()
    dive[1] = T[1]  # lift first
    check = tm.check_stage(MOCK_FOLDED, dive, *limits)
    assert not check.ok and 'PATH_FLOOR' in check.reasons
    plan = tm.make_plan(MOCK_FOLDED, *limits)
    assert plan.ok  # the plan does not move lift first


def test_below_floor_start_that_would_go_lower_is_refused(limits):
    start = MOCK_FOLDED.copy()
    goal = start.copy()
    goal[1] = -1.0  # lift only: the tip goes lower than the start
    check = tm.check_stage(start, goal, *limits)
    assert not check.ok and check.reasons == ('PATH_FLOOR',)


def test_elbow_already_at_t_skips_stage_one(limits):
    q = MOCK_FOLDED.copy()
    q[2] = T[2] + 0.005
    plan = tm.make_plan(q, *limits)
    assert plan.ok and len(plan.stages) == 1 and plan.stages[0].label == 'to T'


def test_a_start_where_the_elbow_alone_would_dive_is_refused_there_is_no_straight_line(limits):
    q = np.array([0.0, 0.5, -1.2, 0.5, 0.0])  # high; elbow first goes down to the table
    assert tm.tip_z(q) >= tm.FLOOR_Z_M
    plan = tm.make_plan(q, *limits)
    assert not plan.ok and plan.reasons == ('PATH_FLOOR',) and plan.stages == ()
    assert not hasattr(tm, 'KIND_DIRECT')


def test_a_dive_is_refused_with_the_floor_reason(limits):
    q = np.array([-0.493, 1.398, 0.887, 1.431, -1.472])
    plan = tm.make_plan(q, *limits)
    assert not plan.ok and plan.reasons == ('PATH_FLOOR',) and plan.stages == ()
    assert 'stage 1' in plan.details[0]


def test_check_stage_range_outside_the_path_is_found(limits):
    q_from = T.copy()
    q_to = T.copy()
    q_to[3] = limits[1][3] + 0.1
    check = tm.check_stage(q_from, q_to, *limits)
    assert not check.ok and 'PATH_RANGE' in check.reasons


def test_check_stage_points_are_at_most_the_step_apart(limits):
    check = tm.check_stage(MOCK_FOLDED, T, *limits)
    largest = float(np.max(np.abs(T - MOCK_FOLDED)))
    assert check.samples >= largest / tm.PATH_STEP_RAD


def test_too_long_plan_is_refused(limits, monkeypatch):
    monkeypatch.setattr(tm, 'MAX_TOTAL_SECONDS', 5.0)
    plan = tm.make_plan(MOCK_FOLDED, *limits)
    assert not plan.ok and plan.reasons == ('TOO_LONG',)


# ------------------------------------------------------------------- the trajectory, at T

def test_speed_is_fixed_and_not_over_0_1(limits):
    plan = tm.make_plan(MOCK_FOLDED, *limits)
    assert tm.MAX_SPEED_RAD_S <= 0.1
    points = tm.trajectory(plan)
    assert tm.peak_speed(points) <= tm.MAX_SPEED_RAD_S + 1e-6


def test_trajectory_ends_at_t_and_stage_one_end_exactly(limits):
    plan = tm.make_plan(MOCK_FOLDED, *limits)
    points = tm.trajectory(plan)
    assert np.allclose(points[-1][1], T, atol=1e-12)
    times = [t for t, _ in points]
    assert all(b > a for a, b in zip(times, times[1:]))
    assert times[-1] == pytest.approx(plan.seconds)
    stage_one_end = [q for t, q in points if abs(t - plan.stages[0].seconds) < 1e-9]
    assert stage_one_end and np.allclose(stage_one_end[0], plan.stages[0].q_to, atol=1e-12)


def test_trajectory_starts_gently(limits):
    plan = tm.make_plan(MOCK_FOLDED, *limits)
    first = tm.trajectory(plan)[0]
    assert float(np.max(np.abs(first[1] - MOCK_FOLDED))) < 0.001  # starts from rest


def test_gripper_is_not_in_the_joints():
    assert 'gripper' not in tm.JOINT_NAMES and len(tm.JOINT_NAMES) == 5


@pytest.mark.parametrize('delta, expected', [(0.0, True), (0.0599, True), (0.0601, False)])
def test_at_t_boundary_is_0_06_rad(delta, expected):
    q = T.copy()
    q[3] += delta
    assert tm.is_at_t(q) is expected
    assert tm.AT_T_TOL_RAD == 0.06


def test_at_t_in_every_joint():
    for joint in range(5):
        q = T.copy()
        q[joint] -= 0.0601
        assert not tm.is_at_t(q)
        q[joint] = T[joint] - 0.0599
        assert tm.is_at_t(q)


def test_plan_lines_show_the_stages_and_the_refusal(limits):
    text = '\n'.join(tm.plan_lines(tm.make_plan(MOCK_FOLDED, *limits), *limits))
    assert 'stage 1: elbow only' in text and 'stage 2' in text and 'peak speed 0.10' in text
    refused = '\n'.join(tm.plan_lines(tm.make_plan([0, 0, 3.0, 0, 0], *limits)))
    assert 'REFUSED' in refused and 'START_RANGE' in refused


# ----------------------------------------------------------------------- the tool (static)

TOOL = (ROOT / 'tools' / 'arm_to_t_run.py').read_text()


def test_tool_has_only_the_dry_run_argument():
    assert TOOL.count('add_argument(') == 1 and "'--dry-run'" in TOOL
    assert '--seconds' not in TOOL.split('"""', 2)[2]  # not in the code (the docstring is [1])


def test_tool_cancels_on_ctrl_c_and_returns_130():
    assert 'cancel_goal_async' in TOOL and 'EXIT_INTERRUPTED = 130' in TOOL
    assert 'SignalHandlerOptions.NO' in TOOL


def test_tool_does_not_use_moveit_or_the_gripper():
    code = TOOL.split('"""', 2)[2]
    assert 'moveit' not in code.lower() and 'gripper' not in code.lower().replace(
        'gripper is not', '')


def test_tool_exit_codes_equal_the_ones_of_step_runner():
    from so_arm101_ik import step_runner as sr
    values = {}
    for line in TOOL.split('\n'):
        if line.startswith('EXIT_'):
            name, _, rest = line.partition(' = ')
            values[name] = int(rest.split()[0])
    assert values == {'EXIT_OK': 0, 'EXIT_STOP': sr.EXIT_STOPPED,
                      'EXIT_START_REFUSED': sr.EXIT_START_REFUSED, 'EXIT_NO_INPUT': 5,
                      'EXIT_INTERRUPTED': sr.EXIT_INTERRUPTED}


def test_tool_chooses_the_calibration_yaml_like_the_other_tools():
    code = TOOL.split('"""', 2)[2]
    assert 'cc.resolve_calibration_yaml(None, installed)' in code
    assert "'follower_calibration.yaml'" in code and 'except ValueError' in code
    # the order argument > environment > install and the refusal of a missing file: camera_config
    from so_arm101_camera import camera_config as cc
    with pytest.raises(ValueError):
        cc.resolve_calibration_yaml(None, 'installed.yaml', {cc.CALIBRATION_ENV: '/no/such.yaml'})
    assert cc.resolve_calibration_yaml(None, 'installed.yaml', {}) == 'installed.yaml'
    assert cc.resolve_calibration_yaml(None, 'installed.yaml', {cc.CALIBRATION_ENV: str(YAML)}) \
        == str(YAML)


def test_tool_waits_for_the_action_server_only_a_short_time():
    code = TOOL.split('"""', 2)[2]
    assert 'wait_for_server(timeout_sec=5.0)' in code and 'no action server' in code
    assert 'wait_for_server()' not in code
