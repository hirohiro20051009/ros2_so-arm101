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
The pure part of the C4 automatic session (S3; docs/design/camera_c4_relative_plan.md 5.2).

No ROS and no clock. tools/camera_auto_run.py (coarse / id1 / auto) calls these functions; the arm
is moved only by so_arm101_ik.ik_move.MoveLoop, whose checks are not touched. What is here:
the approved list of moves and the gate that lets only the moves of that list through, the
route (via waypoints), the floor check, the choice of R, the choice of the poses, the ID 1
placement advice (directions in the frame of the base: front +x, back -x, left +y, right -y),
the session files (state.json, events.log, SHA256SUMS.txt).
"""

import dataclasses
import hashlib
import json
import math
import os
from pathlib import Path

import numpy as np

from . import extrinsics as ex
from . import joint_offsets as jo
from . import pose_selection as ps
from . import tag_mount as tm

DEG = 180.0 / math.pi

T_Q_DEG = ps.T_POSE_DEG
# "at T" / "at R" at the entrance of a command: every joint this close. 0.06 rad because the arm
# stops 0.03-0.05 rad off after a move (28 arrivals; decision L'). Not jo.R_Q_MAX_RAD, which is the
# tolerance of the r_drift comparison and does not refer to this value.
AT_POSE_TOL_RAD = 0.06
FLOOR_TCP_Z_M = ps.TCP_Z_MIN  # 0.058 m (decision 3); the checks of ik_move are not changed
NO_R_MESSAGE = ('no candidate for R (view margin, floor, ik_move limits). The camera is probably '
                'too near: move the camera farther away, put it again and start with a new '
                '--session. Stop and report')
CAMERA_WARNING_LINE = ('The camera warnings above do not stop this tool. If the camera is too '
                       'near, moving it farther away and putting it again is recommended; decide '
                       'whether to go on.')
COARSE_NORMAL_N = 4  # decision H: four normal points, four spare ones
COARSE_NEED = 3  # fewer detected than this: the spare points are used; fewer after them: stop
R_ROUND_DEG = 0.1  # the angles of R are rounded to this, so that the two commands agree
R_TRY_MAX = 4  # candidates of R that are tried before the tool gives up
PICK_MAIN_N = 14  # the poses that are taken in any case (the target of detections)
PICK_TOTAL_N = 20  # the approved list holds this many (the rest is used only for failures)
PICK_MIN_N = 7  # fewer picked points than this: the fit is not made (plan 3, the count rule)
TOTAL_MIN_N = 11  # fewer ID 0 points than this (coarse + picked): the fit is not made
FRAMES_R = 40  # the ID 0 at R (R1, R2, R3 and the stillness measurement): the same count
FRAMES_ID1 = 40
FRAMES_R_CHECK = 15  # only the check "R is seen" before ID 1 is put down
FRAMES_POINT = 15  # an ordinary point (coarse, picks): the default of record.py

SPOT_X_RANGE_M = (0.14, 0.35)  # where the centre of an ID 1 sheet can be put (user, 2026-11-24)
SPOT_Y_RANGE_M = (-0.15, 0.15)
ADVICE_STEP_M = 0.01
ADVICE_REACH_M = 0.40
STAGES = ('coarse', 'spot1', 'spot2', 'auto')
LAST_LOOK_REASON = 'ID 1 or R was not seen at the end'  # state.json reason of a failed last look
SHEET_LINE = ('Do not touch the ID 1 sheet until the last look (S2b) is done. It is compared with '
              'the first look at spot 2.')
HEIGHT_NOT_CHECKED = 'ID 1 の高さ: 未検査（最後の確認の前に台紙を外した）'
RLAST_MAX_RUNS = 3  # how many times rlast may measure R3 (the rounds are all in state.json)
# The scatter of the tag in depth (cam_std_z, optical z) of the points of S4. S5 had 2-3 times
# that, and step 7 does not use a point with more than 1 mm (extrinsics.CAM_STD_MAX_M). The median
# of the points of a session is compared with it; over WARN_FACTOR times it is one warning line.
# The session is not stopped. Source of the numbers: S4 (2026-11-25, daytime, one session):
# provisional until there are more sessions (update these two values together with the source).
# S4: C1-C4 0.13-0.18 mm (median 0.14), rstill 0.07-0.09 mm (median 0.08)
CAM_STD_Z_REF_M = {'coarse': 0.00014, 'rstill': 0.00008}
CAM_STD_Z_REF_SOURCE = 'S4, daytime, one session, provisional'
CAM_STD_Z_WARN_FACTOR = 1.5
SCHEMA = 1


class SessionFileError(RuntimeError):
    """A session file is missing, changed or in the wrong stage (nothing is done)."""


# ------------------------------------------------------------------------------ legs and gate

@dataclasses.dataclass(frozen=True)
class Leg:
    """One move of the approved list: joint angles [deg] (pan, lift, elbow, wrist_flex, roll)."""

    q_deg: tuple
    label: str
    kind: str  # coarse, spare, pick, extra, via, home
    optional: bool = False  # used only when needed ("足りないときだけ使う")

    @property
    def q_rad(self):
        return np.radians(np.asarray(self.q_deg, dtype=float))


class RouteError(ValueError):
    """A pose cannot be reached by one ik_move from the home pose."""


def _q(q_deg):
    return tuple(float(v) for v in q_deg)


def _is_at(q, home):
    return bool(np.allclose(q, home, atol=1e-9))


def _mid_legs(mids, label, optional, first=1):
    return [Leg(_q(np.degrees(q)), f'mid{"" if n == 1 else n}_{label}', 'mid', optional)
            for n, q in enumerate(mids, first)]


def _hop(a, b):
    """Return [] (direct), [via] (one via in between) or None (neither passes the checks)."""
    if ps.leg_ok(a, b):
        return []
    via = ps.via_between(a, b)
    return None if via is None else [via]


def _connect(previous, goal, home, label, optional):
    """
    Return the legs that lead from previous to goal (not the goal), or None.

    Decision Q, in this order: the move itself; through home (the pose R or T; each half that
    does not pass has one via of its own); one via between the two. The legs in between are
    optional if the goal is.
    """
    if ps.leg_ok(previous, goal):
        return []
    at_home = _is_at(previous, home) or _is_at(goal, home)
    if not at_home:
        first, second = _hop(previous, home), _hop(home, goal)
        if first is not None and second is not None:
            return (_mid_legs(first, f'via_{label}', optional)
                    + [Leg(_q(np.degrees(home)), f'via_{label}', 'via', optional)]
                    + _mid_legs(second, label, optional))
    via = ps.via_between(previous, goal)
    return None if via is None else _mid_legs([via], label, optional)


def _why(previous, goal):
    return ', '.join(code for code, _ in ps.leg_problems(previous, goal)) or 'no via passes'


def _last_home_via(candidates, home):
    """Return a via [rad] that every candidate for the last point can use on the way to home."""
    first, home_q = np.asarray(candidates[0], dtype=float), np.asarray(home, dtype=float)
    for fraction in ps.VIA_FRACTIONS:
        via = first + (home_q - first) * fraction
        if (float(ps.ik.fk(via)[0][2]) >= ps.TCP_Z_MIN and ps.leg_ok(via, home_q)
                and all(ps.leg_ok(np.asarray(c, dtype=float), via) for c in candidates)):
            return via
    return None


def make_route(chain, home_deg, targets, return_via_deg=None, dropped=None,
               drop_required=False):
    """
    Return the Leg list: every target, then the way back to home.

    return_via_deg: if given (decision L'), the route ends with home -> via -> home, so that the
    last arrival at home comes from the same direction as the first one (both from T).

    targets: [(q_deg, label, kind, optional)]. Every move is checked with the functions of
    ik_move at the start that is shifted by the way the arm stops (decision Q; pose_selection).
    A move that does not pass goes through home (a 'via' leg), and a half that does not pass
    gets a via of its own (a 'mid' leg); then one via between the two poses. Those legs are
    optional if the target is. The last move to home starts from the last target that was
    visited, and that is not known before (the optional ones are skipped): it is checked from
    each of them, and the optional ones that do not pass are left out.

    An optional target that cannot be reached is left out (and (label, why) is appended to
    `dropped` if that is a list). A required one is RouteError, unless drop_required is True: then
    it is left out the same way (the coarse points: it counts as "not seen").
    The last leg is home ('home'). Without targets the arm is at home already, so there is no
    'home' leg (decision N: auto goes on after a stop with every point recorded: the list is
    via_end, home_end).
    """
    home = np.radians(np.asarray(home_deg, dtype=float))

    def give_up(label, reason, optional):
        if not (optional or drop_required):
            raise RouteError(f'{label}: {reason}')
        if dropped is not None:
            dropped.append((label, reason))

    kept = []
    for target in targets:
        q = np.radians(np.asarray(target[0], dtype=float))
        if _connect(home, q, home, target[1], target[3]) is None:
            give_up(target[1], f'one ik_move cannot reach it from the home pose '
                    f'({_why(home, q)}; no via passes)', target[3])
        else:
            kept.append(target)
    last_via = None
    while kept:
        # the last point that is visited is the last required one, or an optional one after it
        required = [n for n, t in enumerate(kept) if not t[3]]
        tail = kept[required[-1]:] if required else kept
        bad = [t for t in tail if not ps.leg_ok(np.radians(np.asarray(t[0], dtype=float)), home)]
        if not bad:
            break
        gone = {id(t) for t in bad}
        if not required or id(tail[0]) not in gone:
            # only optional points do not pass: leave them out (no via: nobody knows where the
            # arm is when it goes home)
            for target in bad:
                q_bad = np.radians(np.asarray(target[0], dtype=float))
                give_up(target[1], 'the way back to the home pose does not pass '
                        f'({_why(q_bad, home)})', True)
            kept = [t for t in kept if id(t) not in gone]
            continue
        # the last required point does not pass: one via before home, for every point that can be
        # the last one; an optional point that cannot use it is left out
        last = np.radians(np.asarray(tail[0][0], dtype=float))
        last_via = _last_home_via([last], home)
        if last_via is None:
            give_up(tail[0][1], 'the way back to the home pose does not pass '
                    f'({_why(last, home)}; no via passes)', False)
            kept = [t for t in kept if t is not tail[0]]
            continue
        for target in tail[1:]:
            q_c = np.radians(np.asarray(target[0], dtype=float))
            if not ps.leg_ok(q_c, last_via):
                give_up(target[1], 'it cannot go on to the via before home '
                        f'({_why(q_c, last_via)})', True)
                kept = [t for t in kept if t is not target]
        break
    legs, previous = [], home
    at_home = True
    for q_deg, label, kind, optional in kept:
        q = np.radians(np.asarray(q_deg, dtype=float))
        between = _connect(previous, q, home, label, optional)
        if between is None:
            give_up(label, f'one ik_move cannot reach it from the previous pose '
                    f'({_why(previous, q)}; no via passes)', optional)
            continue
        legs += between
        legs.append(Leg(_q(q_deg), label, kind, optional))
        previous, at_home = q, False
    if not at_home:
        # no target: the arm already is at home, and a move to the pose it is at would stop
        # (ik_move: ALREADY_AT_GOAL), so there is no leg 'home' (decision N)
        if last_via is not None:
            legs.append(Leg(_q(np.degrees(last_via)), 'mid_home', 'mid', False))
        legs.append(Leg(_q(home_deg), 'home', 'home', False))
    if return_via_deg is not None:
        via = np.radians(np.asarray(return_via_deg, dtype=float))
        if not (ps.leg_ok(home, via) and ps.leg_ok(via, home)):
            raise RouteError('home -> via -> home does not pass the checks of ik_move '
                             f'({_why(home, via)} / {_why(via, home)})')
        legs.append(Leg(_q(return_via_deg), 'via_end', 'via', False))
        legs.append(Leg(_q(home_deg), 'home_end', 'home', False))
    return legs


def tcp_heights(chain, legs):
    """Return [(label, tcp z [m])] of the legs."""
    return [(leg.label, float(tm.fk_tcp(chain, leg.q_rad)[2])) for leg in legs]


def floor_violations(chain, legs, floor=FLOOR_TCP_Z_M):
    """Return [(label, z)] of the legs whose TCP is lower than the floor of the candidates."""
    return [(label, z) for label, z in tcp_heights(chain, legs) if z < floor - 1e-9]


def at_pose(q, q_deg, tol=AT_POSE_TOL_RAD):
    """Return True if every joint of q [rad] is within tol of q_deg [deg]."""
    if q is None:
        return False
    diff = np.abs(np.asarray(q, dtype=float) - np.radians(np.asarray(q_deg, dtype=float)))
    return bool(np.max(diff) <= tol)


EXIT_SHORT = 4  # so_arm101_ik.ik_move.EXIT_SHORT (a test keeps the two equal)


def accepted_short(result, tol=AT_POSE_TOL_RAD):
    """
    Return the largest joint error [rad] of a SHORT arrival that is within tol, else None.

    Decision M: result is the RunResult of ik_move.MoveLoop; the error is |q_meas - q_goal| of the
    arrival after the arm stopped, and every joint must be within tol of the goal.

    SHORT only says that FK(q_meas) is more than 10 mm from the target. The control of the arm has
    an error that cannot be removed (28 arrivals of S4: only 6 within 0.02 rad), and the estimate
    uses the measured joint angles (q_mean of the take), so the error of the arrival does not
    enter it. Any other result (ARM_MOVED, NOT_CONFIRMED, PLAN_REFUSED, ...) is None.
    """
    arrival = getattr(result, 'outcome', None)
    if getattr(result, 'reason', None) != 'SHORT' or result.exit_code != EXIT_SHORT:
        return None
    error = getattr(arrival, 'joint_error', None)
    if error is None:
        return None
    error = np.asarray(error, dtype=float)
    if error.shape != (5,) or not np.all(np.isfinite(error)):
        return None
    largest = float(np.max(np.abs(error)))
    return largest if largest <= tol else None


# The refusals that --skip-refused may skip (stage 2 of 4: the list and the judgement only;
# nothing calls it yet).
# The codes are those of so_arm101_ik.ik_move (goal_checks / check_path / check_plan). A refusal of
# the run (START_REFUSED, PLAN_REFUSED) is skipped only if every code in result.reasons is of the
# set of that refusal. Everything that is not named here is a stop: an unknown code is a stop.
SKIPPABLE_START_REASONS = frozenset({'BRANCH_SWITCH', 'MOVE_TIP_TOO_FAR', 'MOVE_JOINT_TOO_FAR'})
SKIPPABLE_PLAN_REASONS = frozenset({'PATH_RANGE', 'PATH_FLOOR', 'DURATION'})
SKIPPABLE_REASONS = {
    'START_REFUSED': SKIPPABLE_START_REASONS,
    'PLAN_REFUSED': SKIPPABLE_PLAN_REASONS,
}
SKIP_KINDS = frozenset({'pick', 'extra'})  # via, mid, home, coarse, spare: always a stop
# The stop side, named on purpose (a static test checks both sides against the source).
# Decided by the goal alone: the planning refuses them, so one at run time is not expected.
STOP_GOAL_ONLY_REASONS = frozenset({
    'JOINT_LIMIT', 'JOINT_RANGE', 'GOAL_FLOOR', 'SINGULAR', 'RADIAL', 'UNREACHABLE', 'NO_BRANCH'})
STOP_START_OTHER_REASONS = frozenset({'START_FLOOR_MEASURED', 'NOT_FINITE'})
STOP_PLAN_OTHER_REASONS = frozenset({
    'NAMES', 'EMPTY', 'LAST', 'FIRST_DESIRED', 'FIRST_MEASURED', 'SPEED', 'PATH_NOT_FINITE'})
STOP_REASONS = frozenset({
    'PLAN_FAILED', 'ARM_MOVED', 'STALE_INPUT', 'NOT_CONFIRMED', 'SEND_FAILED', 'NOT_SETTLED',
    'RUN_TIMEOUT', 'PLAN_RECHECK', 'DESIRED_CHANGED', 'OTHER_GOAL', 'NOT_IN_LIST',
    'ALREADY_AT_GOAL'})


def may_skip_refused(kind, result):
    """
    Return True only if the refusal of a move of this Leg.kind may be skipped (all of a-d).

    (a) kind is pick or extra, (b) result.reason is START_REFUSED or PLAN_REFUSED, (c)
    result.reasons is not empty (a refusal of the check before the send, which has no codes, is
    a stop), (d) every code of result.reasons is in the set of that reason. Anything else,
    including a result without these attributes, is False (a stop).
    """
    if kind not in SKIP_KINDS:
        return False
    allowed = SKIPPABLE_REASONS.get(getattr(result, 'reason', None))
    reasons = getattr(result, 'reasons', None)
    if allowed is None or not reasons:
        return False
    try:
        return all(code in allowed for code in reasons)
    except TypeError:
        return False


def auto_start_kind(state):
    """
    Return 'new' (the stage spot2 is finished) or 'resume' (auto was stopped and can go on).

    A stopped auto has the stage 'aborted'. It can be started again in the same session if the
    session is not invalid (load_state refused it already), both places of ID 1 and R1, R2 are
    recorded, and the candidate of R is there. SessionFileError otherwise.
    """
    stage = state.get('stage')
    if stage == 'spot2':
        return 'new'
    labels = [o.get('label') for o in state.get('r_obs', [])]
    if (stage == 'aborted' and not state.get('invalid') and len(state.get('spots', [])) == 2
            and labels[:2] == ['R1', 'R2'] and 'R3' not in labels
            and state.get('r_candidates') and 'rough' in state):
        return 'resume'
    raise SessionFileError(f'the stage "spot2" has not been finished (now: {stage})')


def last_look_state_check(state):
    """
    Raise SessionFileError unless the session stopped at the last look of auto (decision S).

    The last look is the second look at ID 1 spot 2 and the third R. The stage must be 'aborted'
    with the reason LAST_LOOK_REASON, both places of ID 1 and R1, R2 recorded, no R3, and the
    session not invalid. rlast is refused after RLAST_MAX_RUNS runs, and after a round in which
    r_drift R3 / R1 was over the limit (report and wait).
    """
    labels = [o.get('label') for o in state.get('r_obs', [])]
    if state.get('stage') != 'aborted' or state.get('reason') != LAST_LOOK_REASON:
        raise SessionFileError(
            f'the last look of auto did not fail (stage "{state.get("stage")}", reason '
            f'"{state.get("reason")}")')
    if (state.get('invalid') or len(state.get('spots', [])) != 2 or labels[:2] != ['R1', 'R2']
            or 'R3' in labels or not state.get('r_candidates') or 'rough' not in state):
        raise SessionFileError('R3 cannot be looked at alone: the session is invalid, ID 1 or R1, '
                               'R2 are not recorded, R3 is recorded already, or R is not chosen')
    if state.get('last_look_blocked'):
        raise SessionFileError(f'no more looks at R3: {state["last_look_blocked"]}. Report and '
                               'wait')
    if state.get('rlast_runs', 0) >= RLAST_MAX_RUNS:
        raise SessionFileError(f'rlast was run {RLAST_MAX_RUNS} times already (the rounds are in '
                               'events.log and state.json). Report and wait')


def noise_warning(kind, std_z_values_m):
    """
    Return one warning line if the scatter of the tag in depth is much more than that of S4.

    kind: 'coarse' (the points C1-C4) or 'rstill' (the takes at R). std_z_values_m: the cam_std_z
    of the points that were seen. The median is compared with CAM_STD_Z_REF_M[kind]; None if it
    is within CAM_STD_Z_WARN_FACTOR times, or there is no value. It only warns.
    """
    values = [float(v) for v in std_z_values_m]
    if not values:
        return None
    median = float(np.median(values))
    ref = CAM_STD_Z_REF_M[kind]
    if not median > ref * CAM_STD_Z_WARN_FACTOR:
        return None
    return (f'WARNING camera noise: the median cam_std_z of the {kind} points is '
            f'{median * 1000:.2f} mm, {median / ref:.1f} times the reference {ref * 1000:.2f} mm '
            f'({CAM_STD_Z_REF_SOURCE}). Light? Exposure? The session goes on; step 7 does not use '
            'a point over 1 mm.')


def row_usable(row):
    """
    Return (True, '') or (False, why) for the question: would step 7 use this row of id0.csv.

    It is extrinsics.select_rows, the function of the fit tool, applied to the row that is about
    to be written (the same text as the CSV): stable, still, tag_seen, cam_n, the incidence and
    the standard deviations.
    """
    points, rejected = ex.select_rows([row])
    return (True, '') if points else (False, rejected[0][1])


def last_look_round(state, kind, drift_text, usable, why, written):
    """
    Add one round of the last look to state['last_looks'] and return its line for events.log.

    kind: 'auto' or 'rlast'. drift_text: the r_drift R3 / R1 line (the raw value) or a text that
    says R3 was not seen. usable: True / False, or None if R3 was not seen.
    """
    rounds = state.setdefault('last_looks', [])
    number = len(rounds) + 1
    rounds.append({'round': number, 'kind': kind, 'drift': drift_text, 'usable': usable,
                   'why': why, 'written': bool(written)})
    answer = 'not measured' if usable is None else ('yes' if usable else f'no ({why})')
    return (f'last look round {number} ({kind}): {drift_text}; R3 usable by the fit: {answer}; '
            f'written: {"yes" if written else "no"}')


def last_look_failed_lines(id1, id0, needed, unusable=None):
    """
    Return the lines for a failed last look: what was not seen, what was written, what is next.

    id1, id0: (seen, matched frames, wanted frames) of the second look at ID 1 and of R3.
    needed: the matched frames that make a tag seen (record.MATCH_MIN). unusable: why the fit
    would not use R3 although it was seen (extrinsics.select_rows), or None.
    """
    def one(name, found, why=None):
        seen, matched, wanted = found
        state_text = 'not seen' if not seen else ('seen' if why is None else 'seen, but NOT '
                                                  f'usable by the fit ({why})')
        return (f'last look: {name}: {state_text} (matched {matched} of {wanted} frames; '
                f'{needed} are needed)')

    lines = [one('ID 1 (S2b)', id1), one('ID 0 at R (R3)', id0, unusable),
             'written: nothing (id0.csv and id1.csv are as they were; state.json: stage aborted, '
             f'reason "{LAST_LOOK_REASON}")',
             'next: the arm stays at R. Do not move it; report this and wait.']
    if id0[0] and not id1[0] and unusable is None:
        lines.append('(only ID 1 was not seen. If the sheet was taken away on purpose, '
                     '`camera_auto_run.py rlast` looks at R3 with ID 0 only; it moves nothing and '
                     'the height of ID 1 stays "not checked".)')
    if unusable is not None:
        lines.append('(R3 can be looked at again with `camera_auto_run.py rlast`; it measures R3 '
                     f'with ID 0 only, at most {RLAST_MAX_RUNS} times.)')
    return lines


def resume_targets(targets, recorded, measured, tol=AT_POSE_TOL_RAD):
    """
    Return the targets that auto still has to visit after a stop (decision N).

    targets: [(q_deg, label, kind, optional)] as chosen again now. recorded: the labels of the
    points already written (state 'picks'). measured: {label: q [rad]} the measured joint angles
    of those rows of id0.csv. A recorded point is not visited again (and no via leg is made for
    it); if PICK_MAIN_N points are recorded, no point is visited at all (the spares are not
    needed). SessionFileError (every label named, one per line) if a recorded label is not in the
    new choice, has no row, or its measured angles are not within tol of the new choice (the
    choice changed: the label would mean another pose).
    """
    by_label = {t[1]: t for t in targets}
    problems = []
    for label in recorded:
        if label not in by_label:
            problems.append(f'{label}: not in the choice of the poses now')
        elif measured.get(label) is None:
            problems.append(f'{label}: no row in id0.csv')
        else:
            diff = np.abs(np.asarray(measured[label], dtype=float)
                          - np.radians(np.asarray(by_label[label][0], dtype=float)))
            if not float(np.max(diff)) <= tol:
                problems.append(f'{label}: largest joint difference {float(np.max(diff)):.3f} rad '
                                f'(over {tol})')
    if problems:  # every label is named (not only the first)
        raise SessionFileError(
            'the recorded points do not match the choice of now, so auto is not started again '
            'in this session:\n' + '\n'.join(problems))
    if len(recorded) >= PICK_MAIN_N:
        return []
    return [t for t in targets if t[1] not in set(recorded)]


def list_lines(chain, legs):
    """Return the lines of the approved list (the user approves the whole list once)."""
    lines = ['No.  label        kind    pan   lift  elbow  wflex  roll   TCP z [mm]']
    for n, ((label, z), leg) in enumerate(zip(tcp_heights(chain, legs), legs), 1):
        angles = ' '.join(f'{v:6.1f}' for v in leg.q_deg)
        note = '  (足りないときだけ使う)' if leg.optional else ''
        lines.append(f'{n:3d}  {label:<12s} {leg.kind:<6s} {angles}  {z * 1000:7.1f}{note}')
    return lines


class ConfirmGate:
    """
    The `io` of MoveLoop: every call goes through to the real io except confirm().

    confirm() answers 'yes' only for the move that begin() accepted, and only twice (the two
    questions of MoveLoop). begin(index, q_deg) accepts the leg that the tool starts now: the
    leg of the list at `index` (decision N). It is accepted only if its angles are q_deg, it is
    not behind the legs already accepted, and every leg between the last accepted one and it is
    optional. The angles are never searched for in the list (several legs have the same angles:
    R is home, home_end and the vias). A move that does not pass, one that repeats or goes back,
    or a third question, is answered 'no' (MoveLoop then stops with NOT_CONFIRMED and nothing is
    sent). The checks of MoveLoop are not in this class.
    """

    QUESTIONS = 2

    def __init__(self, io, legs, tol_deg=1e-6):
        self.io = io
        self.legs = list(legs)
        self.next = 0
        self.armed = 0
        self.tol_deg = tol_deg
        self.accepted = []  # indices of the legs that were accepted
        self.rejected = []  # q_deg of the moves that were refused
        self.refused_legs = []  # indices of the legs that were accepted, then refused by ik_move

    def begin(self, index, q_deg):
        """Return the index of the accepted leg, or None (then every confirm() is 'no')."""
        self.armed = 0
        ok = (isinstance(index, int) and self.next <= index < len(self.legs)
              and all(leg.optional for leg in self.legs[self.next:index])
              and np.allclose(self.legs[index].q_deg, q_deg, rtol=0.0, atol=self.tol_deg))
        if not ok:
            self.rejected.append(tuple(q_deg))
            return None
        self.next = index + 1
        self.armed = self.QUESTIONS
        self.accepted.append(index)
        return index

    def skip(self, index):
        """
        Disarm and record the leg that begin() accepted last and that ik_move then refused.

        Return True, or False (nothing is changed). Only the leg that begin() accepted last is
        taken, and only while a question is still left (armed > 0): a leg that was answered twice
        was sent. The leg moves from accepted to refused_legs. begin() has already set next, so
        the next leg passes begin() as before; this only makes sure that no confirm() answers
        'yes' for the refused leg any more.
        """
        if not (isinstance(index, int) and self.accepted and self.accepted[-1] == index
                and self.armed > 0):
            return False
        self.armed = 0
        self.accepted.pop()
        self.refused_legs.append(index)
        return True

    def confirm(self, text, timeout):
        if self.armed > 0:
            self.armed -= 1
            return 'yes'
        return 'no'

    def __getattr__(self, name):  # now, wait, read_inputs, other_active_goals, say, log_row
        if name == 'io':
            raise AttributeError(name)
        return getattr(self.io, name)


def summary_line(recorded, this_run, not_seen, refused, not_tried, stop=None):
    """
    Return the line that says how the moves of auto ended (it is written in every run).

    recorded: the points recorded in the session (a resumed run counts the earlier ones too);
    this_run: how many of them this run recorded; not_seen: the labels (this run); refused:
    [(label, codes)] the points that were skipped after a refusal (this run); not_tried: the
    points (pick, extra) after the leg that stopped the run; stop: None, or (reason, label).
    """
    seen = f'{len(not_seen)} not seen' + (f' ({" ".join(not_seen)})' if not_seen else '')
    refused_text = f'{len(refused)} refused' + (
        ' (' + '; '.join(f'{label}: {",".join(codes)}' for label, codes in refused) + ')'
        if refused else '')
    stop_text = 'none' if stop is None else f'{stop[0]} at {stop[1]}'
    return (f'summary: {recorded} recorded ({this_run} this run), {seen}, {refused_text}, '
            f'{not_tried} not tried, stop {stop_text}')


# ------------------------------------------------------------------------------ choices

def rough_from_points(chain, tag_offset, rows):
    """
    Return (rotation, translation) of the optical frame from the coarse points.

    rows: [(q [rad], camera (3))]. The zero offsets are fixed (the angles are the corrected ones).
    """
    camera = [c for _, c in rows]
    fk = [tm.fk_tag(chain, q, tag_offset) for q, _ in rows]
    return ps.rough_extrinsics(camera, fk)


def r_options(chain, tag_offset, t, r, q_from_deg=T_Q_DEG):
    """
    Return the candidates of R, the largest view margin first, each a dict.

    The angles are rounded to R_ROUND_DEG; the tip and the tag are those of the rounded angles.
    A candidate is left out if ik_move cannot make the move from q_from_deg to it AND the move
    back, at the start that is shifted the way the arm stops (decision Q: a move by hand has no
    via).
    """
    cands = ps.build_candidates(chain, tag_offset)
    margin, incidence = ps.view_margins(cands.tag, cands.normal, t, r)
    start = np.radians(np.asarray(q_from_deg, dtype=float))
    out = []
    for i in ps.r_candidates(cands, margin, incidence):
        q_deg = np.round(np.degrees(cands.q[i]) / R_ROUND_DEG) * R_ROUND_DEG
        q = np.radians(q_deg)
        if not (ps.leg_ok(start, q) and ps.leg_ok(q, start)):
            continue
        out.append({'q_deg': [float(v) for v in q_deg], 'margin_deg': float(margin[i]),
                    'incidence_deg': float(incidence[i]),
                    'tip': [float(v) for v in tm.fk_tcp(chain, q)],
                    'tag': [float(v) for v in tm.fk_tag(chain, q, tag_offset)]})
    return out


def select_picks(chain, tag_offset, t, r, q_r_deg, used_q, spots, spot2_xy,
                 n_total=PICK_TOTAL_N):
    """
    Return the poses [q_deg] of the automatic shooting: n_total chosen assuming every pose is seen.

    The valid candidates (floor, view margin, away from ID 1 spot 2, and ik_move passes from R and
    back to it, directly or through one via) are taken by the greedy rule of pose_selection with
    the coarse points and R already counted. The first PICK_MAIN_N are put in the order of a short
    way from R; the rest stay in the order of the choice (they replace the poses that are not
    detected).
    """
    cands = ps.build_candidates(chain, tag_offset)
    margin, _ = ps.view_margins(cands.tag, cands.normal, t, r)
    q_r = np.radians(np.asarray(q_r_deg, dtype=float))
    valid = ps.valid_mask(cands, margin, spots=[spot2_xy])
    for i in np.where(valid)[0]:
        if not (ps.connectable(q_r, cands.q[i]) and ps.connectable(cands.q[i], q_r)):
            valid[i] = False
    index = np.where(valid)[0]
    if len(index) == 0:
        return []
    sub = ps.Candidates(cands.q[index], cands.pitch_deg[index], cands.tip[index],
                        cands.tag[index], cands.normal[index])
    blocks = ps.info_blocks(sub, chain, tag_offset, t)
    taken = np.array(list(used_q) + [q_r], dtype=float)
    base = ps.info_blocks(ps.candidates_from_q(chain, tag_offset, taken), chain, tag_offset,
                          t).sum(axis=0)
    chosen = ps.greedy_select(sub, blocks, base, np.ones(len(sub), dtype=bool), lambda i: True,
                              used_q=taken, n_max=n_total, max_tries=n_total,
                              height=ps.height_info(spots, t)).chosen
    main, extra = chosen[:PICK_MAIN_N], chosen[PICK_MAIN_N:]
    ordered, here = [], q_r[:4]
    left = list(main)
    while left:
        nearest = min(left, key=lambda i: float(np.linalg.norm(sub.q[i][:4] - here)))
        ordered.append(nearest)
        here = sub.q[nearest][:4]
        left = [i for i in left if i != nearest]
    return [[float(v) for v in np.degrees(sub.q[i])] for i in ordered + list(extra)]


# ------------------------------------------------------------------------------ ID 1 advice

PAIR_NAMES = ('SPOTS_CLOSE', 'DEPTH_DIFF_SMALL')
DIRECTIONS = {
    'front': ((1.0, 0.0), '前(+x。腕の先端の向き)'),
    'back': ((-1.0, 0.0), '後ろ(−x。台座寄り)'),
    'left': ((0.0, 1.0), '左(+y)'),
    'right': ((0.0, -1.0), '右(−y)'),
}
REASONS = {
    'NEAR_R': 'R の先端(腕の先)に近すぎます。',
    'IN_SHADOW': 'カメラから見て腕の陰になります。',
    'SPOTS_CLOSE': '2 か所が近すぎます。',
    'DEPTH_DIFF_SMALL': '2 か所の奥行き(x)の差が小さすぎます。',
    'TOO_NEAR_BASE': '台座に近すぎます。',
}
FRAME_SENTENCE = '台座から腕の前を向いて'


@dataclasses.dataclass
class Advice:
    """One warning with the move that removes it (direction key and metres), or None."""

    name: str
    detail: str
    move: object  # (direction key, metres) or None
    text: str


def _in_range(p):
    return (SPOT_X_RANGE_M[0] <= p[0] <= SPOT_X_RANGE_M[1]
            and SPOT_Y_RANGE_M[0] <= p[1] <= SPOT_Y_RANGE_M[1])


def _relevant(spots, k, r_tip, r_tag, shadow_fn):
    """Return [(name, detail)] of the warnings that the spot k can remove by moving."""
    shadowed = [bool(shadow_fn(s)) for s in spots]
    found = ps.id1_warnings(spots, r_tip, r_tag, shadowed)
    return [(n, d) for n, d in found if n in PAIR_NAMES or d.startswith(f'spot {k + 1} ')]


def _solve(spots, k, names, r_tip, r_tag, shadow_fn):
    """
    Return (direction key, metres) of the smallest move that removes the warnings ``names``.

    The directions are front, back, left, right. After the move the spot is inside the range and
    none of ``names`` is left; it must also be fine one more step on (a margin of ADVICE_STEP_M).
    Returns None if there is no such move.
    """
    best = None
    for key, ((dx, dy), _) in DIRECTIONS.items():
        n = 0
        while n * ADVICE_STEP_M <= ADVICE_REACH_M:
            ok = True
            for extra in (0, 1):
                d = (n + extra) * ADVICE_STEP_M
                p = (spots[k][0] + dx * d, spots[k][1] + dy * d)
                if not _in_range(p):
                    ok = False
                    break
                moved = list(spots)
                moved[k] = p
                left = {m for m, _ in _relevant(moved, k, r_tip, r_tag, shadow_fn)}
                if left & set(names):
                    ok = False
                    break
            if ok:
                candidate = (key, round((n + 1) * ADVICE_STEP_M, 4))
                if best is None or candidate[1] < best[1]:
                    best = candidate
                break
            n += 1
    return best


def _move_text(move):
    key, metres = move
    return f'{FRAME_SENTENCE}{DIRECTIONS[key][1]}へ {metres * 100:.0f} cm 動かしてください。'


def placement_advice(k, spots, r_tip, r_tag, shadow_fn):
    """
    Return (advices, summary): the warnings about the spot k (0 or 1) and a closing sentence.

    spots: [(x, y)] of the sheets that are down (1 or 2), k the one that was put down just now
    (the one that can be moved). Every warning says in which direction and how far to move; a
    warning that no move inside the range can remove says to put the sheets again. With several
    warnings the directions are searched for all of them together (the summary); the summary is
    the direction to follow if the single directions differ. (advices empty: nothing to do.)
    """
    found = _relevant(spots, k, r_tip, r_tag, shadow_fn)
    again = ('この置き方では条件を満たせません。台紙をどけて、1 か所目から置き直してください。'
             if k == 1 else 'この場所からは動かせません。台紙をどけて、別の場所に置き直してください。')
    # the safe move leaves NONE of the warnings, also those that the move itself could cause
    safe = _solve(spots, k, list(REASONS), r_tip, r_tag, shadow_fn) if found else None
    advices = []
    for name, detail in found:
        alone = _solve(spots, k, [name], r_tip, r_tag, shadow_fn)
        if safe is not None:
            body = _move_text(safe)
            if alone is not None and alone != safe:
                body += (f'(この警告だけなら{DIRECTIONS[alone[0]][1]}へ {alone[1] * 100:.0f} cm '
                         'ですが、ほかの警告が出るので、向きを変えました)')
        elif alone is not None:
            body = (f'この警告だけなら{DIRECTIONS[alone[0]][1]}へ {alone[1] * 100:.0f} cm ですが、'
                    f'ほかの警告が残ります。どの向きにも範囲内では動かせません。{again}')
        else:
            body = f'どの向きにも範囲内では動かせません。{again}'
        advices.append(Advice(name, detail, safe, f'{name}: {REASONS[name]}{body}'))
    summary = None
    if len(found) > 1:
        if safe is None:
            summary = f'まとめ: どの向きに動かしても警告が残ります。{again}'
        else:
            summary = 'まとめ: ' + _move_text(safe).replace(
                '動かしてください。', '動かすと、すべての警告が消えます。')
    return advices, summary


# ------------------------------------------------------------------------------ the session

def session_paths(directory):
    d = Path(directory)
    return {'dir': d, 'state': d / 'state.json', 'events': d / 'events.log',
            'id0': d / 'id0.csv', 'id1': d / 'id1.csv', 'moves': d / 'moves.csv',
            'rstill': d / 'rstill.csv', 'sums': d / 'SHA256SUMS.txt'}


def sha256_of(path):
    return tm.sha256_file(path)


def _plain(value):
    if isinstance(value, dict):
        return {str(k): _plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, np.ndarray)):
        return [_plain(v) for v in value]
    if isinstance(value, np.generic):
        return value.item()
    return value


def new_state(created):
    return {'schema': SCHEMA, 'created': created, 'stage': 'new', 'invalid': [], 'files': {}}


# The files that the tool writes. SHA256SUMS.txt lists these only: a log that `tee` is still
# writing (s2_coarse.log) or a launch log that grows would get a hash that is wrong at once. The
# sums of every file of the session are made at the end by hand (SHA256SUMS_all.txt, step 8).
SUMS_FILES = ('state.json', 'events.log', 'id0.csv', 'id0.csv.meta.yaml', 'id1.csv',
              'id1.csv.meta.yaml', 'rstill.csv', 'rstill.csv.meta.yaml', 'moves.csv')


def save_state(paths, state, files=('id0', 'id1', 'rstill', 'moves')):
    """
    Write state.json (a temporary file, then a replace) with the sha256 of the data files.

    SHA256SUMS.txt is written again: the files that the tool writes (SUMS_FILES), no others.
    """
    state = _plain(state)
    state['files'] = {name: sha256_of(paths[name]) for name in files if paths[name].exists()}
    tmp = paths['state'].with_suffix('.json.tmp')
    tmp.write_text(json.dumps(state, indent=1, sort_keys=True), encoding='utf-8')
    os.replace(tmp, paths['state'])
    lines = [f'{sha256_of(paths["dir"] / name)}  {name}' for name in sorted(SUMS_FILES)
             if (paths['dir'] / name).is_file()]
    paths['sums'].write_text('\n'.join(lines) + '\n', encoding='utf-8')


def load_state(paths, need_stage=None):
    """
    Read state.json and check that the data files are those it was written with.

    need_stage: the last stage that must have been finished (exactly this one: the commands run in
    the order of STAGES, once each); SessionFileError otherwise, or if a file changed since, or
    the session was made invalid.
    """
    try:
        state = json.loads(paths['state'].read_text(encoding='utf-8'))
    except (OSError, ValueError) as exc:
        raise SessionFileError(f'cannot read {paths["state"]}: {exc}') from exc
    if state.get('schema') != SCHEMA:
        raise SessionFileError('state.json has another schema')
    for name, digest in state.get('files', {}).items():
        if not paths[name].exists() or sha256_of(paths[name]) != digest:
            raise SessionFileError(f'{paths[name]} changed after state.json was written')
    if state.get('invalid'):
        raise SessionFileError('the session is INVALID: ' + ', '.join(state['invalid']))
    if need_stage is not None and state.get('stage') != need_stage:
        raise SessionFileError(f'the stage "{need_stage}" has not been finished '
                               f'(now: {state.get("stage")})')
    return state


def log_event(paths, text, stamp):
    """Append one line to events.log."""
    with open(paths['events'], 'a', encoding='utf-8') as f:
        f.write(f'{stamp} {text}\n')


def drift_lines(label, first_label, result):
    """Return the line of one R comparison; an unchecked one says why (decision of S3, item 7)."""
    if not result.comparable:
        return f'r_drift {label} / {first_label}: 未検査(R に着いていない、q の差 {result.note})'
    return (f'r_drift {label} / {first_label}: {result.drift_m * 1000:.2f} mm '
            f'({"ok" if result.ok else "OVER"}); {jo.drift_detail(result, "rough rotation")}')


def r_command(q_deg, dry_run):
    """Return the ik_move_run command line that moves the arm to q_deg."""
    angles = ' '.join(f'{v:.1f}' for v in q_deg)
    return (f'python3 tools/ik_move_run.py --joints-deg {angles}'
            + (' --dry-run' if dry_run else ''))


RSTILL_COUNT = 10  # the default number of takes of rstill
RSTILL_INTERVAL_S = 5.0  # the default wait between two takes
RSTILL_MIN_SEEN = 2  # fewer seen takes than this: no statistics


def joint_diff_max(q, q_deg):
    """Return the largest absolute difference [rad] between the joints q [rad] and q_deg [deg]."""
    return float(np.max(np.abs(np.asarray(q, dtype=float) - np.radians(
        np.asarray(q_deg, dtype=float)))))


def still_stats(positions):
    """
    Return the spread of the ID 0 positions [m] (optical frame) taken at one still pose.

    positions: n x 3. 'std' is the standard deviation of each axis (n - 1 in the divisor),
    'max_axis' the largest deviation from the mean on each axis, 'max_3d' the largest 3D one.
    """
    p = np.asarray(positions, dtype=float)
    if p.ndim != 2 or p.shape[1] != 3 or len(p) < RSTILL_MIN_SEEN:
        raise ValueError(f'at least {RSTILL_MIN_SEEN} positions (n x 3) are needed')
    d = p - p.mean(axis=0)
    return {'n': int(len(p)), 'std': np.std(p, axis=0, ddof=1),
            'max_axis': np.max(np.abs(d), axis=0),
            'max_3d': float(np.max(np.linalg.norm(d, axis=1)))}


RSTILL_SPREAD_AIM_RAD = 0.0031  # two encoder steps; shown only, nothing is stopped by it


def joint_spread(qs):
    """Return the largest over the joints of (max - min) [rad] of the takes qs (n x 5, rad)."""
    q = np.asarray(qs, dtype=float)
    return float(np.max(q.max(axis=0) - q.min(axis=0)))


def still_lines(stats, spread, joint_max, limit=jo.R_DRIFT_MAX_M):
    """Return the lines that rstill prints; the limits are only shown beside the values."""
    mm = 1000.0
    s, m = stats['std'], stats['max_axis']
    return [
        f'rstill: {stats["n"]} takes at R (optical frame x, y, z)',
        f'  standard deviation [mm]: x {s[0] * mm:.3f}  y {s[1] * mm:.3f}  z {s[2] * mm:.3f}',
        f'  largest deviation from the mean [mm]: x {m[0] * mm:.3f}  y {m[1] * mm:.3f}  '
        f'z {m[2] * mm:.3f}',
        f'  largest 3D deviation [mm]: {stats["max_3d"] * mm:.3f}  '
        f'(the threshold of r_drift now: {limit * mm:.1f} mm; it is not changed)',
        f'  joint spread between the takes (largest max - min of a joint): {spread:.4f} rad '
        f'(aim: {RSTILL_SPREAD_AIM_RAD} rad or less, two encoder steps; nothing is stopped by it)',
        f'  for reference, largest joint difference from the nominal R: {joint_max:.4f} rad '
        f'(the arm stops 0.03-0.05 rad off after a move)']


def digest_text(data):
    return hashlib.sha256(data).hexdigest()


def height_of(rotation, translation, camera):
    """Return z in base_link of a point given in the optical frame."""
    return float((np.asarray(rotation) @ np.asarray(camera) + np.asarray(translation))[2])


def verdict_lines(r_results, height_result):
    """
    Return (reasons, lines) of the session check: the R comparisons and the height of ID 1.

    height_result is (drift, ok), or None if the height was not checked (the sheet was taken away
    before the last look): then it is not counted as a reason, and the line says so.
    """
    reasons = jo.session_verdict([r for _, _, r in r_results],
                                 True if height_result is None else height_result[1])
    lines = [drift_lines(label, first, r) for label, first, r in r_results]
    if height_result is None:
        lines.append(HEIGHT_NOT_CHECKED)
    else:
        lines.append(f'ID 1 height drift: {height_result[0] * 1000:.2f} mm '
                     f'({"ok" if height_result[1] else "OVER"})')
    if reasons:
        names = {'CAMERA_MOVED': 'カメラが動いた(R の ID 0 がずれた)',
                 'ID1_MOVED': 'ID 1 が動いた(2 か所目の高さが変わった)'}
        lines.append('session INVALID: ' + ', '.join(f'{r} = {names[r]}' for r in reasons))
    return reasons, lines
