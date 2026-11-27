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

"""
Plan the move of the arm to T from any pose (pure logic of tools/arm_to_t_run.py; no ROS).

T is pose_selection.T_POSE_DEG (pan, lift, elbow, wrist_flex, roll in degrees; gripper not
included). The move is made in joint space and never uses the analytic IK:

* stage 1: the elbow alone goes to the elbow of T (the tip rises when the arm is folded; lift is
  never moved first, it would push the tip into the table);
* stage 2: the other joints go to T.

Every stage is a straight line in joint space with a smooth speed profile. A stage is checked at
points at most PATH_STEP_RAD apart for the joint range and for the floor of the tip (ik.fk).
A start from which the two stages do not pass the checks (for example an arm held high with the
elbow bent the other way, where the elbow alone would dive) is refused; there is no other route.

Range of a joint = the URDF limits (ik.Q_MIN, ik.Q_MAX) and the range of the calibration yaml
(center, min, max, direction, zero_offset_deg: the range that the driver clamps to), whichever is
narrower. The start is the one pose that may be a little outside it (START_RANGE_TOL_RAD): a
folded arm rests at an end of its range. The path may not go farther outside than the start.
"""

import dataclasses
import math
from typing import Tuple

import numpy as np
from so_arm101_ik import analytic_ik as ik
from so_arm101_ik import ik_move

from . import auto_session as au
from . import camera_config as cc
from . import pose_selection as ps

JOINT_NAMES = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll')
T_Q_DEG = ps.T_POSE_DEG
T_Q_RAD = np.radians(np.asarray(T_Q_DEG, dtype=float))
ELBOW = 2  # index of elbow_flex

# Speed: the PEAK joint speed of a stage (the same as DIRECT_MAX_SPEED of send_joint_delta.py).
MAX_SPEED_RAD_S = 0.1
# The profile is smoothstep 3u^2 - 2u^3 (zero speed at both ends); its peak is 1.5 times the mean.
PEAK_TO_MEAN = 1.5
MIN_STAGE_SECONDS = 2.0
POINT_SPACING_S = 0.1  # s between the points of the trajectory that is sent
MAX_TOTAL_SECONDS = 120.0  # s: a longer plan is refused (it means a wrong input)

# The start may be outside the range of a joint by this much: 0.0175 rad = 1.0 deg = about 11
# ticks (one tick is 2 pi / 4095 = 0.00153 rad). The driver clamps up to 50 ticks (0.077 rad)
# without a fault; W1 of 2026-11-13 measured the folded elbow 0.0001 rad over its limit.
START_RANGE_TOL_RAD = 0.0175
GOAL_MARGIN_RAD = 0.02  # a goal stays this far inside the range (margin_joint of ik_move)
PATH_STEP_RAD = ik_move.PATH_STEP  # rad between the points that are checked
FLOOR_Z_M = ik_move.PATH_FLOOR  # m, the floor of the tip on a path (0.045)
# A start that is below the floor (the folded arm: z 0.03 m) may not go lower than itself, within
# this slack, so that it can only rise.
BELOW_FLOOR_SLACK_M = 0.001
SKIP_STAGE_RAD = 0.01  # a stage that moves every joint less than this is not made

AT_T_TOL_RAD = au.AT_POSE_TOL_RAD  # "at T": every joint within this (0.06 rad)

KIND_TWO_STAGE = 'two-stage'


def is_at_t(q):
    """Return True if every joint of q [rad] is within AT_T_TOL_RAD of T (au.at_pose)."""
    return au.at_pose(q, T_Q_DEG)


# ------------------------------------------------------------------------------- the range

def yaml_range(data):
    """
    Return (lower, upper) in rad of the 5 arm joints from the calibration yaml (a mapping).

    angle = direction * (raw - center) * 360 / angle_ticks + zero_offset_deg, at raw min and max.
    ValueError if a joint or a value is missing or not a number.
    """
    try:
        ticks = float(data['conversion']['angle_ticks'])
        joints = data['joints']
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError('the calibration yaml has no conversion.angle_ticks or joints') from exc
    lower = []
    upper = []
    for name in JOINT_NAMES:
        try:
            j = joints[name]
            center = float(j['center'])
            ends = [float(j['min']), float(j['max'])]
            direction = float(j['direction'])
            offset = float(j.get('zero_offset_deg', 0.0))
        except (KeyError, TypeError, ValueError, AttributeError) as exc:
            raise ValueError('the calibration yaml: joint %s is not complete' % name) from exc
        angles = [direction * (raw - center) * 360.0 / ticks + offset for raw in ends]
        values = np.radians(angles)
        if not (np.all(np.isfinite(values)) and ticks > 0.0 and values[0] != values[1]):
            raise ValueError('the calibration yaml: the range of %s is not valid' % name)
        lower.append(float(min(values)))
        upper.append(float(max(values)))
    return np.array(lower), np.array(upper)


def effective_range(yaml_lower, yaml_upper):
    """Return (lower, upper): the narrower of the URDF limits and the yaml range, per joint."""
    return np.maximum(ik.Q_MIN, yaml_lower), np.minimum(ik.Q_MAX, yaml_upper)


def load_range(path):
    """Return the effective (lower, upper) from the calibration yaml at path."""
    lower, upper = yaml_range(cc.load_yaml_mapping(path))
    return effective_range(lower, upper)


# --------------------------------------------------------------------------------- checks

def _five(q):
    try:
        v = np.asarray(q, dtype=float)
    except (TypeError, ValueError):
        return None
    if v.shape != (5,) or not np.all(np.isfinite(v)):
        return None
    return v


def tip_z(q):
    """Return z [m] of the tip of q (ik.fk)."""
    return float(ik.fk(q)[0][2])


def floor_limit(z_start):
    """Return the lowest z that a stage from a tip at z_start may reach."""
    if z_start < FLOOR_Z_M:
        return z_start - BELOW_FLOOR_SLACK_M
    return FLOOR_Z_M


def check_start(q, lower, upper, tol=START_RANGE_TOL_RAD):
    """Return [(code, detail)] for the pose the arm is in: finite and within the range + tol."""
    v = _five(q)
    if v is None:
        return [('NOT_FINITE', 'the joint angles are not 5 finite numbers')]
    found = []
    for i, name in enumerate(JOINT_NAMES):
        if v[i] < lower[i] - tol or v[i] > upper[i] + tol:
            found.append(('START_RANGE', '%s %.4f rad is outside its range [%.4f, %.4f] by '
                          'more than %.4f rad' % (name, v[i], lower[i], upper[i], tol)))
    return found


def check_goal(q, lower, upper, margin=GOAL_MARGIN_RAD):
    """Return [(code, detail)] if the goal q is not inside the range by the margin."""
    v = _five(q)
    if v is None:
        return [('NOT_FINITE', 'the goal is not 5 finite numbers')]
    found = []
    for i, name in enumerate(JOINT_NAMES):
        if v[i] < lower[i] + margin or v[i] > upper[i] - margin:
            found.append(('GOAL_RANGE', '%s %.4f rad is within %.3f rad of its range [%.4f, %.4f]'
                          % (name, v[i], margin, lower[i], upper[i])))
    return found


@dataclasses.dataclass(frozen=True)
class StageCheck:
    """Result of check_stage(): ok, the reason codes, the lowest z and the number of points."""

    ok: bool
    reasons: Tuple[str, ...]
    min_z: float
    samples: int


def check_stage(q_from, q_to, lower, upper, step=PATH_STEP_RAD):
    """
    Check the straight line q_from to q_to in joint space: range and floor of the tip.

    Points are at most `step` rad apart. A joint may not leave [lower, upper] on the path, except
    that it may be where the start already is (outside by at most START_RANGE_TOL_RAD, and moving
    inwards). The tip may not go below floor_limit(z of q_from).
    """
    a = _five(q_from)
    b = _five(q_to)
    if a is None or b is None:
        return StageCheck(False, ('NOT_FINITE',), float('nan'), 0)
    low = np.minimum(lower, a)
    high = np.maximum(upper, a)
    count = max(1, int(math.ceil(float(np.max(np.abs(b - a))) / step - 1e-9)))
    limit = floor_limit(tip_z(a))
    reasons = []
    min_z = float('inf')
    for k in range(count + 1):
        q = a + (b - a) * (k / count)
        if np.any(q < low - 1e-9) or np.any(q > high + 1e-9):
            reasons.append('PATH_RANGE')
        z = tip_z(q)
        min_z = min(min_z, z)
        if z < limit - 1e-9:
            reasons.append('PATH_FLOOR')
    return StageCheck(not reasons, tuple(dict.fromkeys(reasons)), min_z, count + 1)


# ---------------------------------------------------------------------------------- the plan

def stage_seconds(q_from, q_to):
    """Return the time of a stage: the peak speed of the largest joint is MAX_SPEED_RAD_S."""
    largest = float(np.max(np.abs(np.asarray(q_to) - np.asarray(q_from))))
    return max(MIN_STAGE_SECONDS, PEAK_TO_MEAN * largest / MAX_SPEED_RAD_S)


@dataclasses.dataclass(frozen=True)
class Stage:
    """One straight stage: label, the two poses [rad], seconds and the check of its path."""

    label: str
    q_from: np.ndarray
    q_to: np.ndarray
    seconds: float
    check: StageCheck


@dataclasses.dataclass(frozen=True)
class TPlan:
    """The plan: ok, reason codes, details, kind, the stages (empty if refused) and the start."""

    ok: bool
    reasons: Tuple[str, ...]
    details: Tuple[str, ...]
    kind: str
    stages: Tuple[Stage, ...]
    q_start: np.ndarray

    @property
    def seconds(self):
        return float(sum(s.seconds for s in self.stages))


def _stages(start, lower, upper):
    """Return the Stage list: the elbow alone (if it has to move), then the other joints."""
    mid = start.copy()
    mid[ELBOW] = T_Q_RAD[ELBOW]
    poses = []
    current = start
    if abs(mid[ELBOW] - start[ELBOW]) > SKIP_STAGE_RAD:
        poses.append(('stage 1: elbow only', start, mid))
        current = mid
    poses.append(('stage 2: the other joints' if poses else 'to T', current, T_Q_RAD))
    return [Stage(label, np.array(q_from), np.array(q_to), stage_seconds(q_from, q_to),
                  check_stage(q_from, q_to, lower, upper)) for label, q_from, q_to in poses]


def make_plan(q_start, lower, upper):
    """
    Return the TPlan for an arm at q_start [rad] (never raises).

    Refused (ok False, stages empty) if the start or T is outside the range, a path leaves the
    range or goes below the floor, or the whole plan is longer than MAX_TOTAL_SECONDS.
    """
    start = _five(q_start)
    if start is None:
        return TPlan(False, ('NOT_FINITE',), ('NOT_FINITE: the joint angles are not 5 finite '
                                              'numbers',), KIND_TWO_STAGE, (), np.zeros(5))
    found = check_start(start, lower, upper) + check_goal(T_Q_RAD, lower, upper)
    stages = []
    if not found:
        stages = _stages(start, lower, upper)
        for s in stages:
            for code in s.check.reasons:
                found.append((code, '%s: %s (the lowest tip z %.4f m, floor limit %.4f m)' % (
                    s.label, code, s.check.min_z, floor_limit(tip_z(s.q_from)))))
    if not found and sum(s.seconds for s in stages) > MAX_TOTAL_SECONDS:
        found.append(('TOO_LONG', 'the plan is longer than %.0f s' % MAX_TOTAL_SECONDS))
    if found:
        stages = []
    reasons = tuple(dict.fromkeys(code for code, _ in found))
    details = tuple('%s: %s' % item for item in found)
    return TPlan(not found, reasons, details, KIND_TWO_STAGE, tuple(stages), start)


def trajectory(plan, spacing=POINT_SPACING_S):
    """
    Return [(time_s, positions)] of the whole plan for FollowJointTrajectory (positions only).

    Each stage has the profile 3u^2 - 2u^3, so it starts and ends at rest. The first point is
    one spacing after the start of the goal. The last point of a stage is exactly its q_to.
    """
    out = []
    t0 = 0.0
    for stage in plan.stages:
        n = max(1, int(math.ceil(stage.seconds / spacing - 1e-9)))
        for k in range(1, n + 1):
            u = k / n
            s = 3.0 * u * u - 2.0 * u * u * u
            out.append((t0 + stage.seconds * u, stage.q_from + (stage.q_to - stage.q_from) * s))
        t0 += stage.seconds
    return out


def peak_speed(points):
    """Return the largest joint speed [rad/s] between the points of trajectory() (a check)."""
    peak = 0.0
    previous = None
    for t, q in points:
        if previous is not None and t > previous[0]:
            peak = max(peak, float(np.max(np.abs(q - previous[1]))) / (t - previous[0]))
        previous = (t, q)
    return peak


# -------------------------------------------------------------------------------- the text

def degrees_text(q):
    return '[' + ', '.join('%+.1f' % math.degrees(v) for v in q) + ']'


def plan_lines(plan, lower=None, upper=None):
    """Return the text lines that show the plan (degrees)."""
    lines = []
    lines.append('joints: ' + ', '.join(JOINT_NAMES))
    lines.append('start (deg): ' + degrees_text(plan.q_start))
    lines.append('T     (deg): ' + degrees_text(T_Q_RAD) + '   gripper is not touched')
    if lower is not None:
        lines.append('range (deg) lower: ' + degrees_text(lower))
        lines.append('             upper: ' + degrees_text(upper))
    if np.all(np.isfinite(plan.q_start)):
        lines.append('tip z at the start: %.4f m (floor of a path %.3f m)' % (
            tip_z(plan.q_start), FLOOR_Z_M))
    if not plan.ok:
        lines.append('REFUSED: ' + ' / '.join(plan.details))
        return lines
    lines.append('plan: %s, %d stage(s), %.1f s in all, peak speed %.2f rad/s' % (
        plan.kind, len(plan.stages), plan.seconds, MAX_SPEED_RAD_S))
    for i, s in enumerate(plan.stages):
        lines.append('  %d. %s: %s -> %s, %.1f s, lowest tip z %.4f m (%d points checked)' % (
            i + 1, s.label, degrees_text(s.q_from), degrees_text(s.q_to), s.seconds, s.check.min_z,
            s.check.samples))
    return lines
