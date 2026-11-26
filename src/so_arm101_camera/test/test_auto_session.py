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

"""Tests of auto_session.py (no ROS, no arm): gate, route, advice and session files."""

import numpy as np
import pytest
from so_arm101_camera import auto_session as au
from so_arm101_camera import joint_offsets as jo
from so_arm101_camera import pose_selection as ps
from so_arm101_camera import record as rec
from so_arm101_ik import ik_move
from so_arm101_ik import step_runner as sr
from test_joint_offsets import camera_at, CHAIN, OFFSET, ROOT
from test_record import FakeIo, MOUNT, Q_T, _chain

T_DEG = au.T_Q_DEG


def coarse_targets():
    q = ps.coarse_poses()
    return [(np.degrees(row), f'C{n + 1}', 'coarse' if n < au.COARSE_NORMAL_N else 'spare',
             n >= au.COARSE_NORMAL_N) for n, row in enumerate(q)]


# ------------------------------------------------------------------------------ route and floor

def test_the_coarse_route_has_four_normal_four_spare_points_and_ends_at_t():
    legs = au.make_route(CHAIN, T_DEG, coarse_targets())
    points = [leg for leg in legs if leg.kind in ('coarse', 'spare')]
    assert [leg.kind for leg in points] == ['coarse'] * 4 + ['spare'] * 4
    assert [leg.optional for leg in points] == [False] * 4 + [True] * 4
    assert legs[-1].kind == 'home' and not legs[-1].optional
    assert np.allclose(legs[-1].q_deg, T_DEG)


def test_every_move_of_the_route_passes_the_checks_of_ik_move_at_the_shifted_start():
    legs = au.make_route(CHAIN, T_DEG, coarse_targets())
    here = np.radians(T_DEG)
    for leg in legs:
        assert ps.leg_ok(here, leg.q_rad), leg.label  # at every corner of the start shift
        here = leg.q_rad


def test_a_via_leg_before_an_optional_target_is_optional_and_goes_through_home():
    legs = au.make_route(CHAIN, T_DEG, coarse_targets())
    for n, leg in enumerate(legs):
        if leg.kind == 'via':
            assert np.allclose(leg.q_deg, T_DEG)
            assert leg.optional == legs[n + 1].optional


def test_a_target_that_one_ik_move_cannot_reach_from_home_is_refused():
    far = [(np.array(T_DEG) + [0.0, 80.0, 0.0, 0.0, 0.0], 'X1', 'coarse', False)]
    with pytest.raises(au.RouteError):
        au.make_route(CHAIN, T_DEG, far)


def test_the_floor_check_passes_the_whole_coarse_list_and_shows_the_heights(capsys):
    legs = au.make_route(CHAIN, T_DEG, coarse_targets())
    heights = au.tcp_heights(CHAIN, legs)
    with capsys.disabled():
        print('\nTCP z of the coarse list [mm] (T and the points):')
        seen = set()
        for label, z in heights:
            if label not in seen:
                print(f'  {label:<8s} {z * 1000:7.2f}')
                seen.add(label)
    assert au.floor_violations(CHAIN, legs) == []
    assert min(z for _, z in heights) >= au.FLOOR_TCP_Z_M


def test_a_leg_below_the_floor_limit_is_found():
    low = au.Leg((0.0, -22.0, 60.0, 83.0, 0.0), 'LOW', 'pick')
    z = dict(au.tcp_heights(CHAIN, [low]))['LOW']
    assert au.floor_violations(CHAIN, [low], floor=z + 0.001) == [('LOW', pytest.approx(z))]
    assert au.floor_violations(CHAIN, [low], floor=z - 0.001) == []


def test_at_pose_uses_a_tolerance_in_radians():
    q = np.radians(T_DEG)
    assert au.AT_POSE_TOL_RAD == 0.06  # decision L'
    assert au.AT_POSE_TOL_RAD != jo.R_Q_MAX_RAD  # two separate constants
    assert au.at_pose(q, T_DEG) and au.at_pose(q + 0.047, T_DEG)  # elbow +0.047: seen on the arm
    assert not au.at_pose(q + 0.07, T_DEG) and not au.at_pose(None, T_DEG)
    assert au.at_pose(q + 0.03, T_DEG, tol=0.02) is False  # the tolerance can be given


def test_the_list_lines_mark_the_optional_legs():
    legs = au.make_route(CHAIN, T_DEG, coarse_targets())
    lines = au.list_lines(CHAIN, legs)
    assert len(lines) == len(legs) + 1
    assert sum('足りないときだけ' in line for line in lines) == sum(leg.optional for leg in legs)


# ------------------------------------------------------------------------------ the gate

class Io:
    def __init__(self):
        self.said = []

    def say(self, text):
        self.said.append(text)


def legs3():
    return [au.Leg((0.0, 0.0, 0.0, 0.0, 0.0), 'A', 'pick'),
            au.Leg((1.0, 0.0, 0.0, 0.0, 0.0), 'B', 'extra', True),
            au.Leg((2.0, 0.0, 0.0, 0.0, 0.0), 'C', 'pick'),
            au.Leg((0.0, 0.0, 0.0, 0.0, 0.0), 'home', 'home')]


def test_the_gate_answers_yes_twice_for_the_next_leg_and_then_no():
    gate = au.ConfirmGate(Io(), legs3())
    assert gate.begin(0, (0.0, 0.0, 0.0, 0.0, 0.0)) == 0
    assert [gate.confirm('q', 1.0) for _ in range(3)] == ['yes', 'yes', 'no']


def test_the_gate_says_no_before_any_begin_and_for_a_move_that_is_not_in_the_list():
    gate = au.ConfirmGate(Io(), legs3())
    assert gate.confirm('q', 1.0) == 'no'
    assert gate.begin(0, (5.0, 0.0, 0.0, 0.0, 0.0)) is None  # the leg 0 has other angles
    assert gate.confirm('q', 1.0) == 'no'
    assert gate.rejected == [(5.0, 0.0, 0.0, 0.0, 0.0)]


def test_an_optional_leg_may_be_skipped():
    gate = au.ConfirmGate(Io(), legs3())
    assert gate.begin(0, (0.0, 0.0, 0.0, 0.0, 0.0)) == 0
    assert gate.begin(2, (2.0, 0.0, 0.0, 0.0, 0.0)) == 2
    assert gate.accepted == [0, 2]


def test_a_required_leg_may_not_be_skipped_and_a_jump_is_refused():
    gate = au.ConfirmGate(Io(), legs3())
    assert gate.begin(0, (0.0, 0.0, 0.0, 0.0, 0.0)) == 0
    assert gate.begin(2, (2.0, 0.0, 0.0, 0.0, 0.0)) == 2  # B is optional: fine
    assert gate.begin(3, (0.0, 0.0, 0.0, 0.0, 0.0)) == 3  # home
    other = au.ConfirmGate(Io(), legs3())
    assert other.begin(0, (0.0, 0.0, 0.0, 0.0, 0.0)) == 0
    assert other.begin(3, (0.0, 0.0, 0.0, 0.0, 0.0)) is None  # home: C is required first


def test_a_move_that_goes_back_or_repeats_is_refused():
    gate = au.ConfirmGate(Io(), legs3())
    assert gate.begin(0, (0.0, 0.0, 0.0, 0.0, 0.0)) == 0
    assert gate.begin(2, (2.0, 0.0, 0.0, 0.0, 0.0)) == 2
    assert gate.begin(2, (2.0, 0.0, 0.0, 0.0, 0.0)) is None
    assert gate.begin(1, (1.0, 0.0, 0.0, 0.0, 0.0)) is None  # B is behind
    assert gate.confirm('q', 1.0) == 'no'


def test_the_same_value_in_the_list_twice_is_matched_by_the_place_not_by_the_value():
    gate = au.ConfirmGate(Io(), legs3())
    # "home" has the same angles as "A": the place says which one is meant
    assert gate.begin(0, (0.0, 0.0, 0.0, 0.0, 0.0)) == 0
    assert gate.begin(2, (2.0, 0.0, 0.0, 0.0, 0.0)) == 2
    assert gate.begin(3, (0.0, 0.0, 0.0, 0.0, 0.0)) == 3
    assert gate.begin(3, (0.0, 0.0, 0.0, 0.0, 0.0)) is None  # a third time is not in the list
    assert gate.begin(0, (0.0, 0.0, 0.0, 0.0, 0.0)) is None  # the first one is behind


def test_a_place_with_other_angles_or_out_of_the_list_is_refused():
    gate = au.ConfirmGate(Io(), legs3())
    assert gate.begin(2, (0.0, 0.0, 0.0, 0.0, 0.0)) is None  # the place 2 is C, not these angles
    assert gate.begin(9, (0.0, 0.0, 0.0, 0.0, 0.0)) is None
    assert gate.begin(-1, (0.0, 0.0, 0.0, 0.0, 0.0)) is None
    assert gate.begin(None, (0.0, 0.0, 0.0, 0.0, 0.0)) is None
    assert gate.accepted == [] and gate.next == 0


def test_the_gate_passes_the_other_calls_through():
    io = Io()
    gate = au.ConfirmGate(io, legs3())
    gate.say('x')
    assert io.said == ['x']
    with pytest.raises(AttributeError):
        gate.not_there  # pylint: disable=pointless-statement


# ----------------------------------------------------------------------- the gate with MoveLoop

class MoveIo:
    """The io of MoveLoop: fresh inputs at T, a clock that moves when the code waits."""

    def __init__(self, q):
        self.t = 100.0
        self.q = np.asarray(q, dtype=float)
        self.said, self.rows = [], []

    def now(self):
        return self.t

    def wait(self, seconds):
        self.t += seconds

    def read_inputs(self):
        return sr.Inputs(self.q, self.t, self.q, self.t)

    def other_active_goals(self):
        return []

    def say(self, text):
        self.said.append(text)

    def log_row(self, row):
        self.rows.append(row)

    def confirm(self, text, timeout):
        raise AssertionError('the gate must answer, not the io')


class Sender:
    def __init__(self):
        self.planned = 0

    def plan(self, q_goal, tolerance):
        self.planned += 1
        return ik_move.PlanResult(False, 'stub: no plan')

    def execute(self, planned, seconds):
        raise AssertionError('nothing may be executed in this test')


def test_moveloop_stops_with_not_confirmed_when_the_move_is_not_in_the_list():
    legs = au.make_route(CHAIN, T_DEG, coarse_targets())
    io, sender = MoveIo(Q_T), Sender()
    gate = au.ConfirmGate(io, legs)
    goal = list(legs[0].q_deg)
    result = ik_move.MoveLoop(gate, sender, joints_deg=goal).run()  # begin() was not called
    assert result.reason == 'NOT_CONFIRMED' and result.sent == 0 and sender.planned == 0


def test_moveloop_goes_on_to_the_plan_for_the_move_that_begin_accepted():
    legs = au.make_route(CHAIN, T_DEG, coarse_targets())
    io, sender = MoveIo(Q_T), Sender()
    gate = au.ConfirmGate(io, legs)
    goal = list(legs[0].q_deg)
    assert gate.begin(0, goal) == 0
    result = ik_move.MoveLoop(gate, sender, joints_deg=goal).run()
    assert result.reason == 'PLAN_FAILED' and sender.planned == 1  # asked once, then the plan
    assert gate.armed == 1  # the second question (before sending) was not reached


def test_moveloop_still_refuses_a_goal_that_fails_its_own_checks_even_if_the_list_has_it():
    low = [au.Leg((0.0, 0.0, 120.0, 0.0, 0.0), 'BAD', 'pick')]  # far from T: the tip move limit
    io, sender = MoveIo(Q_T), Sender()
    gate = au.ConfirmGate(io, low)
    assert gate.begin(0, low[0].q_deg) == 0
    result = ik_move.MoveLoop(gate, sender, joints_deg=list(low[0].q_deg)).run()
    assert result.exit_code == sr.EXIT_START_REFUSED and sender.planned == 0


# ------------------------------------------------------------------------------ R and the picks

def venue():
    return camera_at(0.8, 0.0, 0.6)


def test_r_options_are_ordered_by_margin_rounded_and_pass_ik_move_from_t_and_back():
    t, r = venue()
    options = au.r_options(CHAIN, OFFSET, t, r)
    assert options, 'the venue camera should give candidates of R'
    margins = [o['margin_deg'] for o in options]
    assert margins == sorted(margins, reverse=True) and margins[-1] >= ps.MARGIN_MIN_DEG
    for o in options[:au.R_TRY_MAX]:
        q = np.array(o['q_deg'])
        assert np.allclose(q, np.round(q / au.R_ROUND_DEG) * au.R_ROUND_DEG)
        assert ps.leg_ok(np.radians(T_DEG), np.radians(q))
        assert ps.leg_ok(np.radians(q), np.radians(T_DEG))
        assert o['tip'][2] >= ps.R_TCP_Z_MIN - 1e-6 and o['incidence_deg'] <= ps.R_INC_MAX_DEG


def test_the_picks_are_valid_far_from_spot_2_and_connectable_with_r(capsys):
    t, r = venue()
    option = au.r_options(CHAIN, OFFSET, t, r)[0]
    spots = [(0.2, -0.1), (0.3, 0.1)]
    used = [np.radians(c) for c in ps.COARSE_Q_DEG[:4]]
    picks = au.select_picks(CHAIN, OFFSET, t, r, option['q_deg'], used, spots, spots[1])
    with capsys.disabled():
        print(f'\nstatic check: {len(picks)} picks chosen for R {option["q_deg"]}')
    assert len(picks) >= au.PICK_MIN_N
    q_r = np.radians(option['q_deg'])
    for pick in picks:
        q = np.radians(pick)
        tip = np.asarray(CHAIN.fk(q)[0])
        assert tip[2] >= au.FLOOR_TCP_Z_M - 1e-9
        assert np.hypot(tip[0] - spots[1][0], tip[1] - spots[1][1]) >= ps.EXCLUDE_RADIUS_M
        assert ps.connectable(q_r, q) and ps.connectable(q, q_r)
    assert len(picks) <= au.PICK_TOTAL_N
    # the list of auto, as the tool makes it: the end is R -> T -> R (decision L')
    targets = [(q, f'P{n + 1}', 'pick' if n < au.PICK_MAIN_N else 'extra', n >= au.PICK_MAIN_N)
               for n, q in enumerate(picks)]
    before = au.make_route(CHAIN, option['q_deg'], targets)
    legs = au.make_route(CHAIN, option['q_deg'], targets, return_via_deg=au.T_Q_DEG)
    with capsys.disabled():
        print(f'auto list: {len(before)} legs before, {len(legs)} legs with R -> T -> R '
              f'({len(picks)} picks; at most {2 * au.PICK_TOTAL_N + 3} legs by construction)')
    assert len(legs) == len(before) + 2 <= 2 * au.PICK_TOTAL_N + 3
    assert [leg.kind for leg in legs[-3:]] == ['home', 'via', 'home']
    assert np.allclose(legs[-2].q_deg, au.T_Q_DEG) and not legs[-2].optional
    assert np.allclose(legs[-1].q_deg, option['q_deg']) and not legs[-1].optional
    assert not au.floor_violations(CHAIN, legs)


def test_the_route_back_through_t_is_refused_when_one_ik_move_cannot_do_it():
    targets = [(ps.COARSE_Q_DEG[0], 'X1', 'pick', False)]
    legs = au.make_route(CHAIN, T_DEG, targets, return_via_deg=ps.COARSE_Q_DEG[2])
    assert [leg.label for leg in legs[-3:]] == ['home', 'via_end', 'home_end']
    far_via = np.array(T_DEG) + [0.0, 80.0, 0.0, 0.0, 0.0]
    with pytest.raises(au.RouteError, match='via'):
        au.make_route(CHAIN, T_DEG, targets, return_via_deg=far_via)


def test_auto_goes_back_through_t_and_checks_r_with_the_tolerance_of_r_drift():
    text = (ROOT / 'tools' / 'camera_auto_run.py').read_text(encoding='utf-8')
    assert 'return_via_deg=au.T_Q_DEG' in text
    assert "au.at_pose(ctx.joints(), cand['q_deg'])" in text
    assert 'tol=jo.R_Q_MAX_RAD' not in text  # the display uses the default; r_drift decides


def test_the_last_three_legs_of_the_route_are_home_via_end_home_end_and_not_optional():
    legs = au.make_route(CHAIN, T_DEG, [(ps.COARSE_Q_DEG[2], 'X1', 'pick', True)],
                         return_via_deg=au.T_Q_DEG)
    assert [leg.label for leg in legs[-3:]] == ['home', 'via_end', 'home_end']
    assert not legs[-2].optional and not legs[-1].optional


def test_an_elbow_0_03_rad_off_the_nominal_r_is_at_pose_by_default_not_with_r_q_max():
    q = np.radians(T_DEG)
    q[2] += 0.03
    assert au.at_pose(q, T_DEG)
    assert not au.at_pose(q, T_DEG, tol=jo.R_Q_MAX_RAD)


# ------------------------------------------------------------------------------ the advice

R_TIP = np.array([0.25, 0.0, 0.1])
R_TAG = np.array([0.25, -0.6, 0.1])  # far: only the TCP matters in these tests


def no_shadow(_xy):
    return False


def test_no_warning_gives_no_advice():
    advices, summary = au.placement_advice(0, [(0.25, 0.12)], R_TIP, R_TAG, no_shadow)
    assert advices == [] and summary is None


def test_too_near_base_is_moved_forward_with_the_amount_and_one_more_centimetre():
    advices, summary = au.placement_advice(0, [(0.095, 0.0)], R_TIP, R_TAG, no_shadow)
    assert [a.name for a in advices] == ['TOO_NEAR_BASE'] and summary is None
    assert advices[0].move == ('front', 0.06)
    assert advices[0].text.startswith('TOO_NEAR_BASE: ')
    assert '台座から腕の前を向いて前(+x。腕の先端の向き)へ 6 cm 動かしてください。' in advices[0].text


def test_near_r_picks_the_nearest_exit_inside_the_range_with_one_direction():
    advices, _ = au.placement_advice(0, [(0.25, 0.035)], R_TIP, R_TAG, no_shadow)
    assert [a.name for a in advices] == ['NEAR_R']
    assert advices[0].move == ('left', 0.07)
    assert '左(+y)へ 7 cm' in advices[0].text and 'または' not in advices[0].text


def test_a_shadow_is_left_by_the_direction_of_the_least_move_in_x_y():
    def shadow(xy):
        return xy[0] > 0.2  # the whole far side is in the shadow
    advices, _ = au.placement_advice(0, [(0.24, 0.12)], R_TIP, R_TAG, shadow)
    assert [a.name for a in advices] == ['IN_SHADOW']
    assert advices[0].move[0] == 'back' and '後ろ(−x。台座寄り)' in advices[0].text


def test_clashing_directions_follow_the_move_that_removes_all_warnings():
    def shadow(xy):
        # the left, the far front and the near back are in the shadow: only the right is free
        return xy[1] > 0.06 or xy[0] > 0.30 or xy[0] < 0.20

    advices, summary = au.placement_advice(0, [(0.25, 0.035)], R_TIP, R_TAG, shadow)
    assert [a.name for a in advices] == ['NEAR_R']
    assert advices[0].move == ('right', 0.14)  # the left (7 cm) would end in the shadow
    assert '右(−y)へ 14 cm' in advices[0].text
    assert '左(+y)へ 7 cm' in advices[0].text and 'ほかの警告が出る' in advices[0].text
    assert summary is None  # one warning: no summary


def test_several_warnings_get_one_summary_with_the_common_direction():
    # TOO_NEAR_BASE and NEAR_R at once (the TCP is at the front edge of the base range)
    tip = np.array([0.12, 0.0, 0.1])
    advices, summary = au.placement_advice(0, [(0.11, 0.0)], tip, R_TAG, no_shadow)
    assert {a.name for a in advices} == {'NEAR_R', 'TOO_NEAR_BASE'}
    assert summary.startswith('まとめ: ') and 'すべての警告が消えます' in summary
    directions = {a.move[0] for a in advices}
    assert len(directions) == 1


def test_no_direction_inside_the_range_says_to_put_the_sheet_again():
    advices, summary = au.placement_advice(0, [(0.25, 0.13)], R_TIP, R_TAG, lambda xy: True)
    assert [a.name for a in advices] == ['IN_SHADOW'] and advices[0].move is None
    assert 'どの向きにも範囲内では動かせません' in advices[0].text
    assert '台紙をどけて、別の場所に置き直してください' in advices[0].text


def test_the_second_spot_too_close_to_the_first_is_moved_away_in_depth():
    advices, summary = au.placement_advice(1, [(0.15, 0.0), (0.165, 0.0)], tip_far(), R_TAG,
                                           no_shadow)
    assert {a.name for a in advices} == {'SPOTS_CLOSE', 'DEPTH_DIFF_SMALL'}
    assert [a.move for a in advices] == [('front', 0.15)] * 2
    assert summary.startswith('まとめ: ') and '前(+x。腕の先端の向き)へ 15 cm' in summary


def tip_far():
    return np.array([0.25, -0.5, 0.1])


def test_the_second_spot_that_cannot_be_fixed_says_to_start_from_the_first_spot():
    # the first spot is in the middle of the range: no place for the second one near its depth
    advices, summary = au.placement_advice(1, [(0.14, -0.15), (0.14, -0.14)], tip_far(), R_TAG,
                                           lambda xy: True)
    assert any(a.move is None for a in advices)
    assert '1 か所目から置き直してください' in summary


def test_every_advice_names_a_direction_of_the_base_frame_and_never_the_camera():
    advices, _ = au.placement_advice(0, [(0.095, 0.0)], R_TIP, R_TAG, no_shadow)
    for word in ('カメラから見て', '右または', '左または', '前または', '後ろまたは'):
        assert word not in advices[0].text
    assert au.FRAME_SENTENCE in advices[0].text


# ------------------------------------------------------------------------------ session files

def make_files(tmp_path):
    paths = au.session_paths(tmp_path / 'session')
    paths['dir'].mkdir()
    paths['id0'].write_text('a,b\n1,2\n', encoding='utf-8')
    return paths


def test_the_state_round_trips_with_the_sha256_of_the_files(tmp_path):
    paths = make_files(tmp_path)
    state = au.new_state('now')
    state.update(stage='coarse', rough={'rotation': np.eye(3), 'translation': np.zeros(3)})
    au.save_state(paths, state)
    loaded = au.load_state(paths, 'coarse')
    assert loaded['rough']['rotation'][0] == [1.0, 0.0, 0.0]
    assert loaded['files']['id0'] == au.sha256_of(paths['id0'])
    sums = paths['sums'].read_text(encoding='utf-8')
    assert 'id0.csv' in sums and 'state.json' in sums and 'SHA256SUMS' not in sums


def test_the_sums_list_only_the_files_that_the_tool_writes(tmp_path):
    paths = make_files(tmp_path)
    session = paths['dir']
    for name in ('s2_coarse.log', 'a_arm_launch.log', 'SHA256SUMS_before_rlast.txt',
                 's3_r2_move.csv'):
        (session / name).write_text('a log that is still being written\n', encoding='utf-8')
    (session / 'id0.csv.meta.yaml').write_text('schema: 1\n', encoding='utf-8')
    (session / 'events.log').write_text('a line\n', encoding='utf-8')
    state = au.new_state('now')
    state.update(stage='coarse', rough={'rotation': np.eye(3), 'translation': np.zeros(3)})
    au.save_state(paths, state)
    names = [line.split('  ')[1] for line in paths['sums'].read_text(encoding='utf-8').split('\n')
             if line]
    assert names == sorted(n for n in names)
    assert set(names) <= set(au.SUMS_FILES)
    assert {'state.json', 'events.log', 'id0.csv', 'id0.csv.meta.yaml'} <= set(names)
    assert not {'s2_coarse.log', 'a_arm_launch.log', 'SHA256SUMS_before_rlast.txt',
                's3_r2_move.csv'} & set(names)
    # a log that grows afterwards does not make the sums wrong
    (session / 's2_coarse.log').write_text('more\n', encoding='utf-8')
    au.save_state(paths, state)
    assert 's2_coarse.log' not in paths['sums'].read_text(encoding='utf-8')


def test_a_changed_data_file_is_refused(tmp_path):
    paths = make_files(tmp_path)
    au.save_state(paths, dict(au.new_state('now'), stage='coarse'))
    paths['id0'].write_text('a,b\n1,3\n', encoding='utf-8')
    with pytest.raises(au.SessionFileError, match='changed'):
        au.load_state(paths, 'coarse')


def test_the_wrong_stage_and_an_invalid_session_are_refused(tmp_path):
    paths = make_files(tmp_path)
    au.save_state(paths, dict(au.new_state('now'), stage='coarse'))
    with pytest.raises(au.SessionFileError, match='not been finished'):
        au.load_state(paths, 'spot1')
    au.save_state(paths, dict(au.new_state('now'), stage='spot2', invalid=['CAMERA_MOVED']))
    with pytest.raises(au.SessionFileError, match='INVALID'):
        au.load_state(paths, 'spot2')


def test_a_missing_state_is_refused(tmp_path):
    with pytest.raises(au.SessionFileError):
        au.load_state(au.session_paths(tmp_path / 'none'))


def test_events_are_appended_with_a_stamp(tmp_path):
    paths = make_files(tmp_path)
    au.log_event(paths, 'one', 'T1')
    au.log_event(paths, 'two', 'T2')
    assert paths['events'].read_text(encoding='utf-8').splitlines() == ['T1 one', 'T2 two']


# ------------------------------------------------------------------------------ the session check

def drift(comparable=True, ok=True, mm=0.5, note=''):
    return jo.DriftResult(comparable, mm / 1000.0 if comparable else float('nan'), ok, note)


def test_an_unchecked_r_drift_is_said_plainly():
    line = au.drift_lines('R3', 'R1', drift(False, False, note='a joint differs by 0.0300 rad'))
    assert line.startswith('r_drift R3 / R1: 未検査(R に着いていない、q の差 a joint differs')


def test_the_verdict_names_which_one_made_the_session_invalid():
    reasons, lines = au.verdict_lines([('R2', 'R1', drift(True, False, 3.0))], (0.001, True))
    assert reasons == ['CAMERA_MOVED'] and 'CAMERA_MOVED = カメラが動いた' in lines[-1]
    reasons, lines = au.verdict_lines([('R2', 'R1', drift())], (0.004, False))
    assert reasons == ['ID1_MOVED'] and 'ID1_MOVED = ID 1 が動いた' in lines[-1]
    both, _ = au.verdict_lines([('R2', 'R1', drift(True, False, 3.0))], (0.004, False))
    assert both == ['CAMERA_MOVED', 'ID1_MOVED']


def test_an_unchecked_r_does_not_invalidate_the_session():
    reasons, lines = au.verdict_lines([('R3', 'R1', drift(False, False, note='x'))], (0.001, True))
    assert reasons == [] and any('未検査' in line for line in lines)


def test_the_r_command_is_the_ik_move_run_line_with_and_without_dry_run():
    q = [1.0, -22.0, 30.0, 83.0, 0.0]
    assert au.r_command(q, True) == (
        'python3 tools/ik_move_run.py --joints-deg 1.0 -22.0 30.0 83.0 0.0 --dry-run')
    assert not au.r_command(q, False).endswith('--dry-run')


# ------------------------------------------------------------------------------ record.py frames

def test_record_frames_default_is_unchanged_and_forty_can_be_asked_for(tmp_path):
    def many(index):
        from test_record import _frames
        return _frames(1, start=index)
    assert rec.RecordLoop(FakeIo(many), _chain(), MOUNT, None, {}).frames == rec.FRAMES_WANTED
    default = rec.RecordLoop(FakeIo(many), _chain(), MOUNT, None, {}).measure()
    forty = rec.RecordLoop(FakeIo(many), _chain(), MOUNT, None, {}, frames=40).measure()
    assert len(default.match.matched) == rec.FRAMES_WANTED
    assert len(forty.match.matched) == 40
    also = rec.RecordLoop(FakeIo(many), _chain(), MOUNT, None, {}).measure(frames=40)
    assert len(also.match.matched) == 40


def test_the_messages_ask_for_the_camera_to_be_moved_farther_away():
    assert 'farther away' in au.NO_R_MESSAGE and 'put it again' in au.NO_R_MESSAGE
    assert 'no candidate for R' in au.NO_R_MESSAGE
    line = au.CAMERA_WARNING_LINE
    assert 'farther away' in line and 'decide whether to go on' in line
    assert 'do not stop' in line


def test_the_tool_prints_those_messages():
    text = (ROOT / 'tools' / 'camera_auto_run.py').read_text(encoding='utf-8')
    assert 'au.NO_R_MESSAGE' in text and 'au.CAMERA_WARNING_LINE' in text


# ------------------------------------------------------------------------------ rstill

def test_still_stats_of_known_positions():
    p = np.array([[0.0, 0.0, 0.0], [0.002, 0.0, 0.0], [0.0, 0.0, 0.0], [0.002, 0.0, 0.0]])
    stats = au.still_stats(p)
    assert stats['n'] == 4
    assert stats['std'] == pytest.approx([0.002 / np.sqrt(3.0), 0.0, 0.0])  # ddof = 1
    assert stats['max_axis'] == pytest.approx([0.001, 0.0, 0.0])
    assert stats['max_3d'] == pytest.approx(0.001)
    same = au.still_stats(np.tile([0.1, 0.2, 0.7], (5, 1)))
    assert same['max_3d'] == 0.0 and not same['std'].any()


def test_still_stats_needs_two_takes_and_three_columns():
    with pytest.raises(ValueError):
        au.still_stats(np.zeros((1, 3)))
    with pytest.raises(ValueError):
        au.still_stats(np.zeros((4, 2)))


def test_joint_difference_from_r_is_the_largest_one():
    r_deg = [1.0, -22.0, 30.0, 83.0, 0.0]
    q = np.radians(r_deg)
    assert au.joint_diff_max(q, r_deg) == 0.0
    q[2] += 0.013
    q[4] -= 0.004
    assert au.joint_diff_max(q, r_deg) == pytest.approx(0.013)
    assert au.at_pose(q, r_deg) and not au.at_pose(q + 0.07, r_deg)  # the entrance: 0.06 rad


def test_joint_spread_is_the_largest_max_minus_min_of_a_joint():
    takes = np.array([[0.0, 0.1, 0.2, 0.3, 0.0],
                      [0.001, 0.1, 0.2031, 0.3, 0.0],
                      [0.0, 0.0985, 0.2, 0.3, 0.002]])
    assert au.joint_spread(takes) == pytest.approx(0.0031)
    assert au.joint_spread(np.tile([0.0, 0.1, 0.2, 0.3, 0.4], (5, 1))) == 0.0


def test_still_lines_show_the_values_and_the_unchanged_threshold():
    stats = au.still_stats(np.array([[0.0, 0.0, 0.0], [0.0004, 0.0, 0.0], [0.0, 0.0002, 0.0]]))
    text = '\n'.join(au.still_lines(stats, 0.0031, 0.031))
    assert 'standard deviation [mm]' in text and 'largest deviation from the mean' in text
    assert 'largest 3D deviation [mm]: 0.2' in text or 'largest 3D deviation [mm]: 0.3' in text
    assert 'the threshold of r_drift now: 2.0 mm; it is not changed' in text
    # the main joint line is the spread between the takes; the nominal R is only for reference
    lines = au.still_lines(stats, 0.0031, 0.031)
    assert 'joint spread between the takes' in lines[-2] and '0.0031 rad' in lines[-2]
    assert 'aim: 0.0031 rad or less' in lines[-2] and 'nothing is stopped' in lines[-2]
    assert 'for reference' in lines[-1] and 'nominal R: 0.0310 rad' in lines[-1]
    assert au.RSTILL_COUNT == 10 and au.RSTILL_INTERVAL_S == 5.0  # the defaults


def test_rstill_rows_have_the_c2_form_in_their_own_csv(tmp_path):
    from test_record import _frames, IDENTITY
    paths = au.session_paths(tmp_path / 'session')
    paths['dir'].mkdir()
    assert paths['rstill'].name == 'rstill.csv' and paths['rstill'] not in (paths['id0'],)
    loop = rec.RecordLoop(FakeIo(lambda index: _frames(1, start=index)), _chain(), MOUNT, None,
                          IDENTITY, frames=40)
    found = loop.measure()
    for n in (1, 2):
        row = rec.build_row(f'S{n}', 1.0, found.q_mean, found.q_span, (0.1, 0.0, 0.1),
                            (0.2, 0.0, 0.2), found.match, found.window, found.still)
        meta = rec.build_meta(IDENTITY, MOUNT, (-0.055, 0.0, 0.035), '2026-11-24')
        rec.write_point(paths['rstill'], f'S{n}', IDENTITY, meta, row)
    lines = paths['rstill'].read_text(encoding='utf-8').splitlines()
    assert lines[0].split(',') == list(rec.COLUMNS)
    assert [line.split(',')[rec.COLUMNS.index('label')] for line in lines[1:]] == ['S1', 'S2']
    assert not paths['id0'].exists()  # the fit never reads these takes


def test_rstill_files_are_in_the_state_and_the_sums(tmp_path):
    paths = make_files(tmp_path)
    paths['rstill'].write_text('label\nS1\n', encoding='utf-8')
    au.save_state(paths, dict(au.new_state('now'), stage='coarse'))
    assert au.load_state(paths, 'coarse')['files']['rstill'] == au.sha256_of(paths['rstill'])
    assert 'rstill.csv' in paths['sums'].read_text(encoding='utf-8')
    paths['rstill'].write_text('label\nS9\n', encoding='utf-8')
    with pytest.raises(au.SessionFileError, match='changed'):
        au.load_state(paths, 'coarse')


def test_rstill_is_parsed_with_the_defaults_and_the_stage_is_kept():
    text = (ROOT / 'tools' / 'camera_auto_run.py').read_text(encoding='utf-8')
    assert "'rstill': cmd_rstill" in text
    assert 'default=au.RSTILL_COUNT' in text and 'default=au.RSTILL_INTERVAL_S' in text
    body = text.split('def cmd_rstill', 1)[1].split('# ----', 1)[0]
    assert "state['stage']" not in body  # id1 --spot 1 still needs the stage "coarse"
    assert "load_state(paths, 'coarse')" in body and 'require_at(ctx, cand' in body


# ------------------------------------------------------------------------------ decision M

def _arrival(joint_error, error_mm=11.2):
    return ik_move.Arrival('SHORT', ik_move.EXIT_SHORT, np.asarray(joint_error, dtype=float),
                           np.array([0.0, 0.0, -error_mm / 1000.0]), error_mm, float('nan'),
                           None, False)


def _short(joint_error, error_mm=11.2):
    return sr.RunResult(ik_move.EXIT_SHORT, 'SHORT', _arrival(joint_error, error_mm), 1)


# the two arrivals of S4 (11-25, at home): T -> R and T -> P1
S4_R = [0.005, 0.029, 0.037, 0.013, 0.007]
S4_P1 = [0.00240, 0.03222, 0.00428, 0.01580, 0.00690]


def test_the_exit_code_of_short_is_the_one_of_ik_move():
    assert au.EXIT_SHORT == ik_move.EXIT_SHORT


def test_short_with_every_joint_within_the_tolerance_is_accepted_and_shows_the_largest():
    assert au.accepted_short(_short(S4_P1)) == pytest.approx(0.03222)
    assert au.accepted_short(_short(S4_R)) == pytest.approx(0.037)
    assert au.accepted_short(_short([0.0, -0.06, 0.0, 0.0, 0.0])) == pytest.approx(0.06)


def test_short_with_one_joint_over_the_tolerance_is_not_accepted():
    assert au.accepted_short(_short([0.0, 0.0, 0.0601, 0.0, 0.0])) is None
    assert au.accepted_short(_short([0.0, 0.0, 0.0, -0.07, 0.0])) is None
    assert au.accepted_short(_short([0.0, float('nan'), 0.0, 0.0, 0.0])) is None


@pytest.mark.parametrize('reason', ['ARM_MOVED', 'NOT_CONFIRMED', 'PLAN_REFUSED', 'OTHER_GOAL',
                                    'START_REFUSED', 'NOT_IN_LIST', 'SEND_FAILED'])
def test_every_other_result_is_not_accepted_even_with_small_joint_errors(reason):
    for code in (sr.EXIT_STOPPED, ik_move.EXIT_SHORT, sr.EXIT_START_REFUSED):
        result = sr.RunResult(code, reason, _arrival([0.0] * 5), 0)
        assert au.accepted_short(result) is None
    assert au.accepted_short(sr.RunResult(sr.EXIT_STOPPED, 'PLAN_REFUSED', None, 0)) is None
    assert au.accepted_short(sr.RunResult(sr.EXIT_INTERRUPTED, 'INTERRUPTED', None, 0)) is None


def _tool():
    import importlib
    import sys
    pytest.importorskip('rclpy')
    sys.path.insert(0, str(ROOT / 'tools'))
    try:
        return importlib.import_module('camera_auto_run')
    finally:
        sys.path.remove(str(ROOT / 'tools'))


class _Ctx:
    def __init__(self):
        self.events = []

    def event(self, text):
        self.events.append(text)


class _Gate:
    skip_answer = True  # what skip() answers (a test sets False)
    skipped_indices = []

    def __init__(self, io, legs):
        pass

    def begin(self, index, q_deg):
        return index

    def skip(self, index):
        _Gate.skipped_indices.append(index)
        return _Gate.skip_answer


def _run_move_legs(monkeypatch, results, legs=None, skip_refused=None, refused=None):
    tool = _tool()
    results = list(results)
    _Gate.skip_answer, _Gate.skipped_indices = True, []

    class Loop:
        def __init__(self, io, sender, joints_deg=None):
            pass

        def run(self):
            return results.pop(0)

    monkeypatch.setattr(tool.ik_move, 'MoveLoop', Loop)
    monkeypatch.setattr(tool.au, 'ConfirmGate', _Gate)
    monkeypatch.setattr(tool.ik_move_run, 'MoveItSender', lambda node: None)
    if legs is None:
        legs = [au.Leg(tuple(T_DEG), 'P1', 'pick', False),
                au.Leg(tuple(T_DEG), 'P2', 'pick', False)]
    ctx, called = _Ctx(), []
    if skip_refused is None:  # the old call: the arguments are not given
        stopped = tool.move_legs(ctx, None, legs, lambda leg: called.append(leg.label),
                                 lambda leg: False)
    else:
        stopped = tool.move_legs(ctx, None, legs, lambda leg: called.append(leg.label),
                                 lambda leg: False, skip_refused, refused)
    _run_move_legs.ctx = ctx
    return stopped, called, ctx.events


def test_move_legs_calls_the_handler_after_a_short_within_the_tolerance(monkeypatch):
    ok = sr.RunResult(sr.EXIT_OK, 'REACHED', None, 1)
    stopped, called, events = _run_move_legs(monkeypatch, [_short(S4_P1), ok])
    assert stopped is None and called == ['P1', 'P2']
    assert events[0] == 'move to P1 (pick)'
    assert events[1].startswith('P1: SHORT 11.2 mm accepted (every joint within 0.06 rad')
    assert 'largest 0.0322 rad' in events[1]


def test_move_legs_stops_at_a_short_over_the_tolerance_and_does_not_call_the_handler(monkeypatch):
    stopped, called, events = _run_move_legs(
        monkeypatch, [_short([0.0, 0.0, 0.0, 0.0, 0.061]), sr.RunResult(sr.EXIT_OK, 'R', None, 1)])
    assert stopped.reason == 'SHORT' and called == []
    assert stopped.exit_code == ik_move.EXIT_SHORT  # returned as it is: auto and coarse give 4
    assert events[-1].startswith('STOP at P1: SHORT')


@pytest.mark.parametrize('reason', ['ARM_MOVED', 'NOT_CONFIRMED', 'PLAN_REFUSED', 'OTHER_GOAL'])
def test_move_legs_stops_at_any_other_result(monkeypatch, reason):
    bad = sr.RunResult(sr.EXIT_STOPPED, reason, _arrival([0.0] * 5), 0, 'detail')
    stopped, called, events = _run_move_legs(monkeypatch, [bad])
    assert stopped.reason == reason and called == []
    assert events[-1] == f'STOP at P1: {reason} detail'


# --- decision N: the gate checks the leg that move_legs starts now (its place in the list)

R_S4 = (-22.9, -25.7, 19.4, 56.3, 0.0)  # the R of S4 (11-25): the same angles as 3 optional vias
_S4_LIST = [  # s6_auto_2.log, the approved list of 27 legs (label, kind, angles, optional)
    ('P1', 'pick', (-51.6, -25.7, 41.5, 14.2, 0.0), False),
    ('P2', 'pick', (-51.6, -25.7, 52.6, 13.1, 0.0), False),
    ('P3', 'pick', (-51.6, -25.7, 52.6, 3.1, 0.0), False),
    ('P4', 'pick', (-40.1, -25.7, 52.6, 3.1, 0.0), False),
    ('P5', 'pick', (-40.1, -25.7, 52.6, 13.1, 0.0), False),
    ('P6', 'pick', (-51.6, -54.3, 58.1, 56.2, 0.0), False),
    ('P7', 'pick', (-40.1, -77.1, 63.6, 73.5, 0.0), False),
    ('P8', 'pick', (-40.1, -82.9, 69.2, 53.7, 0.0), False),
    ('P9', 'pick', (-45.8, -82.9, 74.7, 38.2, 0.0), False),
    ('via_P10', 'via', R_S4, False),
    ('P10', 'pick', (-51.6, -2.9, -24.9, 77.8, 0.0), False),
    ('P11', 'pick', (-51.6, 2.9, -36.0, 83.1, 0.0), False),
    ('P12', 'pick', (-40.1, 2.9, -36.0, 83.1, 0.0), False),
    ('P13', 'pick', (-28.6, -2.9, -30.4, 93.3, 0.0), False),
    ('P14', 'pick', (-22.9, 2.9, -36.0, 73.1, 0.0), False),
    ('P15', 'extra', (-51.6, -8.6, -13.8, 72.4, 0.0), True),
    ('via_P16', 'via', R_S4, True),
    ('P16', 'extra', (-45.8, -37.1, 47.0, 50.1, 0.0), True),
    ('P17', 'extra', (-34.4, -82.9, 74.7, 38.2, 0.0), True),
    ('via_P18', 'via', R_S4, True),
    ('P18', 'extra', (-51.6, -8.6, -13.8, 62.4, 0.0), True),
    ('via_P19', 'via', R_S4, True),
    ('P19', 'extra', (-51.6, -25.7, 47.0, 28.7, 0.0), True),
    ('P20', 'extra', (-28.6, -77.1, 63.6, 73.5, 0.0), True),
    ('home', 'home', R_S4, False),
    ('via_end', 'via', (0.0, -22.0, 30.0, 83.0, 0.0), False),
    ('home_end', 'home', R_S4, False),
]


def s4_legs():
    return [au.Leg(q, label, kind, optional) for label, kind, q, optional in _S4_LIST]


def _run_with_the_real_gate(monkeypatch, legs, skip):
    """move_legs with the real ConfirmGate; the loop asks the two questions like MoveLoop."""
    tool = _tool()
    started = []

    class Loop:
        def __init__(self, io, sender, joints_deg=None):
            self.io, self.goal = io, joints_deg

        def run(self):
            if [self.io.confirm('q1', 1.0), self.io.confirm('q2', 1.0)] != ['yes', 'yes']:
                return sr.RunResult(sr.EXIT_STOPPED, 'NOT_CONFIRMED', None, 0)
            started.append(tuple(self.goal))
            return sr.RunResult(sr.EXIT_OK, 'REACHED', None, 1)

    monkeypatch.setattr(tool.ik_move, 'MoveLoop', Loop)
    monkeypatch.setattr(tool.ik_move_run, 'MoveItSender', lambda node: None)
    ctx, called = _Ctx(), []
    stopped = tool.move_legs(ctx, Io(), legs, lambda leg: called.append(leg.label), skip)
    return stopped, called, ctx.events, started


def test_s4_list_with_every_spare_skipped_runs_to_via_end_and_home_end(monkeypatch):
    """The list of s6_auto_2.log: home was matched with via_P16 and via_end was refused."""
    legs = s4_legs()
    assert len(legs) == 27
    stopped, called, events, started = _run_with_the_real_gate(
        monkeypatch, legs, lambda leg: leg.optional)
    assert stopped is None, events[-1]
    expected = [leg.label for leg in legs if not leg.optional]
    assert called == expected and called[-3:] == ['home', 'via_end', 'home_end']
    assert started == [leg.q_deg for leg in legs if not leg.optional]
    assert not any('REFUSED' in e for e in events)


def test_every_leg_of_the_s4_list_passes_the_gate_in_order_with_the_same_angles_as_r():
    legs = s4_legs()
    gate = au.ConfirmGate(Io(), legs)
    for index, leg in enumerate(legs):
        assert gate.begin(index, leg.q_deg) == index, leg.label
    assert gate.accepted == list(range(27))


def test_the_s4_list_the_spares_skipped_the_required_legs_are_the_ones_that_pass():
    legs = s4_legs()
    gate = au.ConfirmGate(Io(), legs)
    required = [i for i, leg in enumerate(legs) if not leg.optional]
    for index in required:
        assert gate.begin(index, legs[index].q_deg) == index
    assert gate.accepted == required and required[-3:] == [24, 25, 26]


def test_a_required_leg_between_is_not_skipped_even_if_the_angles_are_those_of_an_optional_one():
    legs = s4_legs()
    gate = au.ConfirmGate(Io(), legs)
    for index in range(15):  # up to P14
        assert gate.begin(index, legs[index].q_deg) == index
    # via_end (25) while home (24) is required and not done: refused, although the angles of
    # the optional via_P16 (16) are those of home
    assert gate.begin(25, legs[25].q_deg) is None
    assert gate.begin(16, legs[16].q_deg) == 16  # an optional leg is accepted by its place
    assert gate.begin(25, legs[25].q_deg) is None  # home (24) is still required
    assert gate.begin(24, legs[24].q_deg) == 24


def test_the_coarse_list_has_legs_with_the_same_angles_and_runs_with_the_spares_skipped(
        monkeypatch):
    legs = au.make_route(CHAIN, T_DEG, coarse_targets())
    same = [leg.label for leg in legs if np.allclose(leg.q_deg, T_DEG)]
    assert 'home' in same and any(label.startswith('via_') for label in same)
    stopped, called, events, started = _run_with_the_real_gate(
        monkeypatch, legs, lambda leg: leg.optional)
    assert stopped is None, events[-1]
    assert called == [leg.label for leg in legs if not leg.optional] and called[-1] == 'home'


def test_a_route_without_targets_has_no_home_leg_and_goes_t_and_back():
    legs = au.make_route(CHAIN, R_S4, [], return_via_deg=T_DEG)
    assert [leg.label for leg in legs] == ['via_end', 'home_end']
    assert [leg.optional for leg in legs] == [False, False]
    assert au.make_route(CHAIN, R_S4, []) == []


def test_with_every_point_recorded_the_resume_goes_r_to_t_to_r_only(monkeypatch):
    targets = [(q, label, kind, optional) for label, kind, q, optional in _S4_LIST
               if kind in ('pick', 'extra')]
    recorded = [t[1] for t in targets[:14]]
    measured = {t[1]: np.radians(t[0]) + 0.03 for t in targets[:14]}  # arrivals: 0.03 rad off
    remaining = au.resume_targets(targets, recorded, measured)
    assert remaining == []
    legs = au.make_route(CHAIN, R_S4, remaining, return_via_deg=T_DEG)
    assert [leg.label for leg in legs] == ['via_end', 'home_end']
    stopped, called, events, started = _run_with_the_real_gate(
        monkeypatch, legs, lambda leg: leg.optional)
    assert stopped is None and called == ['via_end', 'home_end']
    assert started == [tuple(T_DEG), R_S4]


def test_a_resume_with_some_recorded_points_visits_only_the_others_and_their_vias():
    targets = [(q, label, kind, optional) for label, kind, q, optional in _S4_LIST
               if kind in ('pick', 'extra')]
    recorded = [t[1] for t in targets[:5]]
    measured = {t[1]: np.radians(t[0]) for t in targets[:5]}
    remaining = au.resume_targets(targets, recorded, measured)
    assert [t[1] for t in remaining] == [t[1] for t in targets[5:]]  # the spares stay
    legs = au.make_route(CHAIN, R_S4, remaining, return_via_deg=T_DEG)
    labels = [leg.label for leg in legs]
    assert not set(recorded) & set(labels) and labels[0] == 'P6'
    assert not {f'via_{label}' for label in recorded} & set(labels)


def test_a_resume_is_refused_if_a_recorded_label_has_other_angles_or_no_row_or_is_not_chosen():
    targets = [(q, label, kind, optional) for label, kind, q, optional in _S4_LIST
               if kind in ('pick', 'extra')]
    ok = {t[1]: np.radians(t[0]) for t in targets[:3]}
    labels = [t[1] for t in targets[:3]]
    assert au.resume_targets(targets, labels, ok)  # fine
    off = dict(ok, P2=ok['P2'] + np.array([0.0, 0.0, 0.0, 0.07, 0.0]))  # over 0.06 rad
    with pytest.raises(au.SessionFileError, match='P2: largest joint difference 0.070 rad'):
        au.resume_targets(targets, labels, off)
    near = dict(ok, P2=ok['P2'] + np.array([0.0, 0.0, 0.0, 0.05, 0.0]))
    assert au.resume_targets(targets, labels, near)
    with pytest.raises(au.SessionFileError, match='P3: no row in id0.csv'):
        au.resume_targets(targets, labels, {k: v for k, v in ok.items() if k != 'P3'})
    with pytest.raises(au.SessionFileError, match='P99: not in the choice'):
        au.resume_targets(targets, labels + ['P99'], ok)


def _resume_inputs():
    targets = [(q, label, kind, optional) for label, kind, q, optional in _S4_LIST
               if kind in ('pick', 'extra')]
    measured = {t[1]: np.radians(t[0]) for t in targets[:5]}
    return targets, [t[1] for t in targets[:5]], measured


def test_a_resume_names_every_label_without_a_row_and_every_label_with_other_angles():
    targets, labels, measured = _resume_inputs()
    measured = dict(measured, P2=measured['P2'] + np.array([0.0, 0.0, 0.0, 0.071, 0.0]),
                    P4=measured['P4'] + np.array([0.0, -0.08, 0.0, 0.0, 0.0]))
    del measured['P3'], measured['P5']
    with pytest.raises(au.SessionFileError) as info:
        au.resume_targets(targets, labels, measured)
    lines = str(info.value).splitlines()[1:]
    assert lines == ['P2: largest joint difference 0.071 rad (over 0.06)',
                     'P3: no row in id0.csv',
                     'P4: largest joint difference 0.080 rad (over 0.06)',
                     'P5: no row in id0.csv']


def test_a_resume_names_a_recorded_label_that_is_not_chosen_now_with_the_others():
    targets, labels, measured = _resume_inputs()
    with pytest.raises(au.SessionFileError) as info:
        au.resume_targets(targets, labels + ['P99'], dict(measured))
    assert str(info.value).splitlines()[1:] == ['P99: not in the choice of the poses now']


def test_a_no_row_message_does_not_say_the_angles_differ():
    targets, labels, measured = _resume_inputs()
    del measured['P1']
    with pytest.raises(au.SessionFileError) as info:
        au.resume_targets(targets, labels, measured)
    text = str(info.value)
    assert 'P1: no row in id0.csv' in text and 'joint difference' not in text


# --- the answer of the approval (printf 'n\n' | camera_auto_run.py coarse ...)

def _approve_with_input(chunks):
    """Run the real approve() with the real LineReader and confirm_answer (chunks: stdin)."""
    tool = _tool()
    reader, chunks = sr.LineReader(), list(chunks)

    class Node:
        def confirm(self, text, timeout):
            return sr.confirm_answer(reader, lambda: chunks.pop(0) if chunks else '',
                                     lambda: 0.0, timeout)

    class Ctx:
        chain = CHAIN

        def event(self, text):
            pass

    return tool.approve(Ctx(), Node(), au.make_route(CHAIN, T_DEG, coarse_targets()))


def test_the_approval_is_no_for_n_for_a_pipe_that_ends_and_for_an_empty_pipe():
    assert _approve_with_input(['n\n']) is False
    assert _approve_with_input(['n\n', '']) is False
    assert _approve_with_input(['']) is False  # EOF before any answer: no EOFError, no
    assert _approve_with_input(['no']) is False  # no newline, then EOF
    assert _approve_with_input(['\n']) is True  # only an Enter is a yes


def test_coarse_goes_back_before_any_move_when_the_approval_is_no():
    import ast
    import inspect
    tool = _tool()
    text = inspect.getsource(tool.cmd_coarse)
    tree = ast.parse(text)
    ifs = [n for n in ast.walk(tree) if isinstance(n, ast.If)
           and 'approve' in ast.unparse(n.test) and ast.unparse(n.test).startswith('not ')]
    assert len(ifs) == 1 and isinstance(ifs[0].body[0], ast.Return)
    assert text.index('if not approve(') < text.index('move_legs(')
    assert 'new_state' in text and text.index('if not approve(') < text.index('new_state')


# --- auto goes on in the same session after a stop (decision M, item 4)

def _stopped_state(**changes):
    state = {'schema': au.SCHEMA, 'stage': 'aborted', 'reason': 'SHORT ', 'invalid': [],
             'spots': [{'label': 'S1'}, {'label': 'S2'}],
             'r_obs': [{'label': 'R1'}, {'label': 'R2'}], 'r_candidates': [{'q_deg': T_DEG}],
             'rough': {'rotation': [], 'translation': []}, 'picks': ['P1'], 'skipped': []}
    state.update(changes)
    return state


def test_an_auto_that_was_stopped_can_be_started_again_and_a_new_one_is_new():
    assert au.auto_start_kind(_stopped_state()) == 'resume'
    assert au.auto_start_kind(_stopped_state(stage='spot2')) == 'new'


@pytest.mark.parametrize('changes', [
    {'invalid': ['CAMERA_MOVED']}, {'spots': [{'label': 'S1'}]},
    {'r_obs': [{'label': 'R1'}]}, {'r_obs': [{'label': 'R1'}, {'label': 'R2'}, {'label': 'R3'}]},
    {'stage': 'auto'}, {'stage': 'coarse'}, {'r_candidates': []}])
def test_a_session_that_is_not_ready_for_auto_is_refused(changes):
    with pytest.raises(au.SessionFileError, match='has not been finished'):
        au.auto_start_kind(_stopped_state(**changes))


def test_an_aborted_coarse_without_id_1_cannot_resume_auto():
    state = {'schema': au.SCHEMA, 'stage': 'aborted', 'invalid': [],
             'reason': 'no candidate for R'}
    with pytest.raises(au.SessionFileError):
        au.auto_start_kind(state)


def test_the_stopped_state_is_read_by_load_state_without_a_stage(tmp_path):
    paths = au.session_paths(tmp_path)
    au.save_state(paths, _stopped_state())
    assert au.auto_start_kind(au.load_state(paths)) == 'resume'
    with pytest.raises(au.SessionFileError):
        au.load_state(paths, 'spot2')  # the old way: refused after a stop


def test_auto_does_not_write_a_label_of_the_stopped_run_again():
    text = (ROOT / 'tools' / 'camera_auto_run.py').read_text(encoding='utf-8')
    assert "au.load_state(paths)\n" in text and "au.auto_start_kind(state) == 'resume'" in text
    assert "recorded = list(state.get('picks', [])) if resumed else []" in text
    assert 'targets = au.resume_targets(targets, recorded, rows)' in text
    assert 'picked = list(recorded)' in text
    assert 'if leg.label in done:' not in text  # the recorded points are not in the route


# ------------------------------------------------------------------------ may_skip_refused

def _refused(reason, reasons):
    return sr.RunResult(sr.EXIT_START_REFUSED, reason, None, 0, '', tuple(reasons))


SKIP_CASES = ([('START_REFUSED', c) for c in sorted(au.SKIPPABLE_START_REASONS)]
              + [('PLAN_REFUSED', c) for c in sorted(au.SKIPPABLE_PLAN_REASONS)])


def test_the_six_codes_are_skipped_for_pick_and_extra():
    assert len(SKIP_CASES) == 6
    for kind in ('pick', 'extra'):
        for reason, code in SKIP_CASES:
            assert au.may_skip_refused(kind, _refused(reason, [code])), (kind, reason, code)


def test_several_skippable_codes_of_one_reason_are_skipped():
    assert au.may_skip_refused('pick', _refused('PLAN_REFUSED', ['PATH_RANGE', 'PATH_FLOOR']))
    every_start_code = sorted(au.SKIPPABLE_START_REASONS)
    assert au.may_skip_refused('extra', _refused('START_REFUSED', every_start_code))


def test_a_kind_other_than_pick_and_extra_is_a_stop():  # (a)
    for kind in ('coarse', 'spare', 'via', 'mid', 'home', 'other', '', None):
        for reason, code in SKIP_CASES:
            assert not au.may_skip_refused(kind, _refused(reason, [code])), (kind, code)


def test_a_reason_that_is_not_in_the_table_is_a_stop():  # (b)
    for reason in sorted(au.STOP_REASONS) + ['SHORT', 'INTERRUPTED', 'DRY_RUN', 'OK', '', None]:
        assert not au.may_skip_refused('pick', _refused(reason, ['PATH_RANGE'])), reason
        assert not au.may_skip_refused('pick', _refused(reason, ['BRANCH_SWITCH'])), reason


def test_empty_reasons_are_a_stop_even_for_a_reason_in_the_table():  # (c)
    for reason in ('START_REFUSED', 'PLAN_REFUSED'):
        assert not au.may_skip_refused('pick', _refused(reason, []))
    # recheck_before_send (the check before the send) gives BRANCH_SWITCH as the reason, no codes
    assert not au.may_skip_refused('pick', _refused('BRANCH_SWITCH', []))
    assert not au.may_skip_refused('pick', _refused('MOVE_TIP_TOO_FAR', ['MOVE_TIP_TOO_FAR']))


def test_one_code_outside_the_set_of_the_reason_is_a_stop():  # (d)
    stops = (au.STOP_GOAL_ONLY_REASONS | au.STOP_START_OTHER_REASONS | au.STOP_PLAN_OTHER_REASONS)
    for code in sorted(stops):
        assert not au.may_skip_refused('pick', _refused('START_REFUSED', [code])), code
        assert not au.may_skip_refused('pick', _refused('PLAN_REFUSED', [code])), code
        assert not au.may_skip_refused('pick', _refused('START_REFUSED', ['BRANCH_SWITCH', code]))
        assert not au.may_skip_refused('pick', _refused('PLAN_REFUSED', ['PATH_RANGE', code]))
    # a skippable code of the other reason
    assert not au.may_skip_refused('pick', _refused('START_REFUSED', ['PATH_RANGE']))
    assert not au.may_skip_refused('pick', _refused('PLAN_REFUSED', ['BRANCH_SWITCH']))
    mixed = ['DURATION', 'MOVE_TIP_TOO_FAR']
    assert not au.may_skip_refused('pick', _refused('PLAN_REFUSED', mixed))


def test_a_result_without_the_attributes_or_with_a_text_is_a_stop():
    assert not au.may_skip_refused('pick', object())
    assert not au.may_skip_refused('pick', None)

    class Text:
        reason = 'PLAN_REFUSED'
        reasons = 'PATH_RANGE'  # a text, not a tuple of codes

    assert not au.may_skip_refused('pick', Text())


def test_the_names_of_the_skip_list_do_not_overlap_the_stop_names():
    skip = au.SKIPPABLE_START_REASONS | au.SKIPPABLE_PLAN_REASONS
    stop = (au.STOP_GOAL_ONLY_REASONS | au.STOP_START_OTHER_REASONS | au.STOP_PLAN_OTHER_REASONS
            | au.STOP_REASONS)
    assert not skip & stop
    assert not au.SKIPPABLE_START_REASONS & au.SKIPPABLE_PLAN_REASONS
    assert not au.STOP_GOAL_ONLY_REASONS & au.STOP_REASONS
    assert not au.STOP_PLAN_OTHER_REASONS & au.STOP_REASONS
    assert not set(au.SKIPPABLE_REASONS) & stop


# ------------------------------------------------------ skip of a refused leg (--skip-refused)

A_DEG = (0.0, 0.0, 0.0, 0.0, 0.0)
B_DEG = (1.0, 0.0, 0.0, 0.0, 0.0)
C_DEG = (2.0, 0.0, 0.0, 0.0, 0.0)


def test_skip_disarms_the_refused_leg_and_records_it():
    gate = au.ConfirmGate(Io(), legs3())
    assert gate.begin(0, A_DEG) == 0
    assert gate.skip(0) is True
    assert gate.confirm('q', 1.0) == 'no'  # no question is answered 'yes' any more
    assert gate.accepted == [] and gate.refused_legs == [0]
    assert gate.rejected == []  # it was not refused by the gate


def test_skip_works_after_the_first_question_too_but_not_after_both():
    gate = au.ConfirmGate(Io(), legs3())
    assert gate.begin(0, A_DEG) == 0
    assert gate.confirm('start', 1.0) == 'yes'  # PLAN_REFUSED: only the first one was asked
    assert gate.skip(0) is True and gate.confirm('send', 1.0) == 'no'
    sent = au.ConfirmGate(Io(), legs3())
    assert sent.begin(0, A_DEG) == 0
    assert [sent.confirm('q', 1.0) for _ in range(2)] == ['yes', 'yes']  # it was sent
    assert sent.skip(0) is False and sent.accepted == [0] and sent.refused_legs == []


def test_a_refused_required_leg_then_the_next_leg_is_accepted():
    gate = au.ConfirmGate(Io(), legs3())
    assert gate.begin(0, A_DEG) == 0
    assert gate.skip(0) is True
    assert gate.begin(2, C_DEG) == 2  # B is optional; A (required) is behind us, not NOT_IN_LIST
    assert gate.accepted == [2] and gate.refused_legs == [0]
    assert [gate.confirm('q', 1.0) for _ in range(3)] == ['yes', 'yes', 'no']


def test_skip_takes_only_the_leg_that_begin_accepted_last():
    gate = au.ConfirmGate(Io(), legs3())
    assert gate.skip(0) is False  # nothing was accepted
    assert gate.begin(0, A_DEG) == 0
    for other in (1, 2, -1, None, '0', 0.0):
        assert gate.skip(other) is False
    assert gate.armed == au.ConfirmGate.QUESTIONS  # a refused skip does not disarm
    assert gate.confirm('q', 1.0) == 'yes'
    assert gate.accepted == [0] and gate.refused_legs == []


def test_skip_twice_is_refused_the_second_time():
    gate = au.ConfirmGate(Io(), legs3())
    assert gate.begin(0, A_DEG) == 0
    assert gate.skip(0) is True and gate.skip(0) is False
    assert gate.refused_legs == [0]


def test_a_skipped_leg_cannot_be_begun_again_and_a_wrong_skip_keeps_the_order_rules():
    gate = au.ConfirmGate(Io(), legs3())
    assert gate.begin(0, A_DEG) == 0 and gate.skip(0)
    assert gate.begin(0, A_DEG) is None  # not behind the legs already accepted
    assert gate.begin(1, B_DEG) == 1  # the next leg (optional) passes as before
    jump = au.ConfirmGate(Io(), legs3())
    assert jump.begin(0, A_DEG) == 0 and jump.skip(0)
    assert jump.begin(3, A_DEG) is None  # home: C (required) was never accepted or skipped


def test_the_gate_without_skip_works_as_before():
    gate = au.ConfirmGate(Io(), legs3())
    assert gate.refused_legs == []
    assert gate.begin(0, A_DEG) == 0 and gate.begin(2, C_DEG) == 2
    assert gate.accepted == [0, 2]


# ------------------------------------------------------------------------------ summary_line

def test_the_summary_line_of_a_run_that_went_to_the_end():
    assert au.summary_line(14, 14, [], [], 0) == (
        'summary: 14 recorded (14 this run), 0 not seen, 0 refused, 0 not tried, stop none')


def test_the_summary_line_of_a_resumed_run_names_every_point():
    refused = [('P7', ('MOVE_TIP_TOO_FAR',)), ('P10', ('PATH_RANGE',))]
    line = au.summary_line(12, 3, ['P3'], refused, 0)
    assert line == ('summary: 12 recorded (3 this run), 1 not seen (P3), '
                    '2 refused (P7: MOVE_TIP_TOO_FAR; P10: PATH_RANGE), 0 not tried, stop none')


def test_the_summary_line_of_a_stop_says_the_reason_and_the_leg():
    line = au.summary_line(9, 9, ['P3', 'P4'], [('P8', ('BRANCH_SWITCH', 'MOVE_TIP_TOO_FAR'))], 6,
                           ('PLAN_FAILED', 'P12'))
    assert line == ('summary: 9 recorded (9 this run), 2 not seen (P3 P4), '
                    '1 refused (P8: BRANCH_SWITCH,MOVE_TIP_TOO_FAR), 6 not tried, '
                    'stop PLAN_FAILED at P12')
    assert au.summary_line(0, 0, [], [], 0, ('START_REFUSED', 'mid_via_P8')).endswith(
        'stop START_REFUSED at mid_via_P8')


# ------------------------------------------------------------------------------ --skip-refused

def _refusal(reason, codes, detail='d'):
    code = sr.EXIT_START_REFUSED if reason == 'START_REFUSED' else sr.EXIT_STOPPED
    return sr.RunResult(code, reason, None, 0, detail, tuple(codes))


_OK = sr.RunResult(sr.EXIT_OK, 'REACHED', None, 1)


def _legs_of(*kinds):
    return [au.Leg(tuple(T_DEG), f'{k[0].upper()}{n + 1}' if k in ('pick', 'extra') else k, k,
                   k == 'extra') for n, k in enumerate(kinds)]


@pytest.mark.parametrize('result, line', [
    (_refusal('START_REFUSED', ['MOVE_TIP_TOO_FAR', 'BRANCH_SWITCH']),
     'P1: REFUSED (skipped): START_REFUSED MOVE_TIP_TOO_FAR,BRANCH_SWITCH; detail d; '
     'nothing was sent'),
    (_refusal('PLAN_REFUSED', ['PATH_RANGE']),
     'P1: REFUSED (skipped): PLAN_REFUSED PATH_RANGE; detail d; nothing was sent')])
def test_skip_refused_skips_the_refused_point_and_goes_on(monkeypatch, result, line):
    refused = []
    legs = _legs_of('pick', 'pick')
    stopped, called, events = _run_move_legs(monkeypatch, [result, _OK], legs, True, refused)
    assert stopped is None and called == ['P2']
    assert events[1] == line
    assert refused == [{'label': 'P1', 'reason': result.reason, 'codes': list(result.reasons),
                        'detail': 'd'}]
    assert _Gate.skipped_indices == [0]


def test_skip_refused_works_for_an_extra_leg_too(monkeypatch):
    refused = []
    legs = [au.Leg(tuple(T_DEG), 'P15', 'extra', True)]
    stopped, called, events = _run_move_legs(
        monkeypatch, [_refusal('PLAN_REFUSED', ['DURATION'])], legs, True, refused)
    assert stopped is None and called == [] and refused[0]['label'] == 'P15'


@pytest.mark.parametrize('result', [
    _refusal('START_REFUSED', ['JOINT_LIMIT']),  # not in the list
    _refusal('START_REFUSED', ['BRANCH_SWITCH', 'NOT_FINITE']),  # mixed
    _refusal('PLAN_REFUSED', ['PATH_RANGE', 'SPEED']),  # mixed
    _refusal('START_REFUSED', ['PATH_RANGE']),  # a code of the other refusal
    _refusal('START_REFUSED', []),  # no codes
    _refusal('PLAN_REFUSED', [])])
def test_skip_refused_still_stops_for_other_refusals(monkeypatch, result):
    refused = []
    stopped, called, events = _run_move_legs(
        monkeypatch, [result], _legs_of('pick'), True, refused)
    assert stopped is result and refused == [] and called == []
    assert events[-1] == f'STOP at P1: {result.reason} d'
    assert _Gate.skipped_indices == []


@pytest.mark.parametrize('kind', ['via', 'mid', 'home'])
def test_skip_refused_never_skips_via_mid_and_home(monkeypatch, kind):
    refused = []
    result = _refusal('START_REFUSED', ['BRANCH_SWITCH'])
    legs = [au.Leg(tuple(T_DEG), kind, kind, False)]
    stopped, called, events = _run_move_legs(monkeypatch, [result], legs, True, refused)
    assert stopped is result and refused == [] and _Gate.skipped_indices == []


@pytest.mark.parametrize('result, exit_code', [
    (_refusal('START_REFUSED', ['BRANCH_SWITCH']), sr.EXIT_START_REFUSED),
    (_refusal('PLAN_REFUSED', ['PATH_RANGE']), sr.EXIT_STOPPED)])
def test_without_the_flag_a_refusal_stops_as_before(monkeypatch, result, exit_code):
    for args in ((), (False, [])):
        refused = []
        stopped, called, events = _run_move_legs(
            monkeypatch, [result], _legs_of('pick', 'pick'),
            *([False, refused] if args else [None]))
        assert stopped is result and stopped.exit_code == exit_code and refused == []
        assert events[-1] == f'STOP at P1: {result.reason} d' and called == []
        assert _Gate.skipped_indices == []


def test_the_stop_index_is_set_on_a_stop_and_none_otherwise(monkeypatch):
    stopped, _, _ = _run_move_legs(monkeypatch, [_OK, _refusal('PLAN_REFUSED', ['SPEED'])],
                                   _legs_of('pick', 'pick'), True, [])
    assert _run_move_legs.ctx.stop_index == 1
    _run_move_legs(monkeypatch, [_refusal('PLAN_REFUSED', ['SPEED'])], _legs_of('pick'), True, [])
    _, _, _ = _run_move_legs(monkeypatch, [_OK, _OK])
    assert _run_move_legs.ctx.stop_index is None


def test_when_gate_skip_says_no_the_run_stops_instead(monkeypatch):
    refused = []
    result = _refusal('START_REFUSED', ['BRANCH_SWITCH'])
    tool = _tool()
    legs = _legs_of('pick', 'pick')
    import types
    monkeypatch.setattr(tool.au, 'ConfirmGate', type('G', (_Gate,), {
        'skip': lambda self, index: False}))
    monkeypatch.setattr(tool.ik_move, 'MoveLoop', lambda io, sender, joints_deg=None: types.
                        SimpleNamespace(run=lambda: result))
    monkeypatch.setattr(tool.ik_move_run, 'MoveItSender', lambda node: None)
    ctx = _Ctx()
    stopped = tool.move_legs(ctx, None, legs, lambda leg: None, lambda leg: False, True, refused)
    assert stopped is result and refused == [] and ctx.stop_index == 0
    assert ctx.events[-1] == 'STOP at P1: START_REFUSED d'


def _real_gate_run(monkeypatch, legs, results, skip_refused=True):
    """Run with the real ConfirmGate; the loop asks the two questions unless it refuses."""
    tool = _tool()
    results = list(results)
    started = []

    class Loop:
        def __init__(self, io, sender, joints_deg=None):
            self.io, self.goal = io, joints_deg

        def run(self):
            result = results.pop(0)
            if result is not _OK:
                return result  # a refusal comes before any question
            if [self.io.confirm('q1', 1.0), self.io.confirm('q2', 1.0)] != ['yes', 'yes']:
                return sr.RunResult(sr.EXIT_STOPPED, 'NOT_CONFIRMED', None, 0)
            started.append(tuple(self.goal))
            return _OK

    class Sender:
        executed = 0

        def execute(self, *a, **k):
            Sender.executed += 1

    monkeypatch.setattr(tool.ik_move, 'MoveLoop', Loop)
    monkeypatch.setattr(tool.ik_move_run, 'MoveItSender', lambda node: Sender())
    ctx, called, refused = _Ctx(), [], []
    stopped = tool.move_legs(ctx, Io(), legs, lambda leg: called.append(leg.label),
                             lambda leg: False, skip_refused, refused)
    return stopped, called, refused, ctx, started, Sender.executed


def test_a_required_leg_that_was_skipped_does_not_make_the_next_leg_not_in_list(monkeypatch):
    legs = [au.Leg((float(n), 0.0, 0.0, 0.0, 0.0), f'P{n + 1}', 'pick', False) for n in range(3)]
    stopped, called, refused, ctx, started, executed = _real_gate_run(
        monkeypatch, legs, [_OK, _refusal('START_REFUSED', ['MOVE_TIP_TOO_FAR']), _OK])
    assert stopped is None and called == ['P1', 'P3']
    assert [r['label'] for r in refused] == ['P2']
    assert started == [legs[0].q_deg, legs[2].q_deg] and executed == 0
    assert not any('NOT_IN_LIST' in e or 'not the next move' in e for e in ctx.events)


def test_after_a_skipped_point_a_later_refusal_continues_for_a_pick_and_stops_for_home(
        monkeypatch):
    legs = [au.Leg((float(n), 0.0, 0.0, 0.0, 0.0), f'P{n + 1}', 'pick', False) for n in range(3)]
    legs.append(au.Leg((9.0, 0.0, 0.0, 0.0, 0.0), 'home', 'home', False))
    first = _refusal('START_REFUSED', ['MOVE_JOINT_TOO_FAR'])
    # pick: the check from the real position refuses the next pick as well: skipped too
    stopped, called, refused, ctx, started, _ = _real_gate_run(
        monkeypatch, legs, [first, first, _OK, _OK])
    assert stopped is None and called == ['P3', 'home']
    assert [r['label'] for r in refused] == ['P1', 'P2']
    # home: the same refusal at home is a stop
    stopped, called, refused, ctx, started, _ = _real_gate_run(
        monkeypatch, legs, [_OK, _OK, _OK, first])
    assert stopped is first and called == ['P1', 'P2', 'P3'] and ctx.stop_index == 3


def test_the_real_gate_refuses_to_skip_a_leg_that_was_sent(monkeypatch):
    legs = _legs_of('pick', 'pick')
    gate = au.ConfirmGate(Io(), legs)
    assert gate.begin(0, T_DEG) == 0
    assert gate.confirm('a', 1.0) == 'yes' and gate.confirm('b', 1.0) == 'yes'
    assert gate.skip(0) is False and gate.refused_legs == [] and gate.accepted == [0]


def test_a_refused_point_is_tried_again_on_resume():
    targets = [(q, f'P{n + 1}', 'pick', False) for n, q in enumerate(
        [(float(n), 0.0, 0.0, 0.0, 0.0) for n in range(3)])]
    recorded = ['P1', 'P3']  # P2 was skipped after a refusal: it is not in picks
    measured = {'P1': np.radians(targets[0][0]), 'P3': np.radians(targets[2][0])}
    assert [t[1] for t in au.resume_targets(targets, recorded, measured)] == ['P2']


# --- the summary line of cmd_auto (auto_summary) and the static shape of the tool

def test_auto_summary_for_a_run_that_went_to_the_end_and_for_a_stop():
    tool = _tool()
    legs = _legs_of('pick', 'pick', 'extra', 'home')
    refused = [{'label': 'P2', 'reason': 'PLAN_REFUSED', 'codes': ['PATH_RANGE'], 'detail': 'd'}]
    line = tool.auto_summary(legs, ['P1'], 0, ['P4'], refused, None, None, lambda leg: False)
    assert line == ('summary: 1 recorded (1 this run), 1 not seen (P4), '
                    '1 refused (P2: PATH_RANGE), 0 not tried, stop none')
    stopped = sr.RunResult(sr.EXIT_STOPPED, 'PLAN_FAILED', None, 0)
    line = tool.auto_summary(legs, ['P0', 'P1'], 1, [], [], stopped, 1, lambda leg: False)
    assert line == ('summary: 2 recorded (1 this run), 0 not seen, 0 refused, '
                    '1 not tried, stop PLAN_FAILED at P2')
    # the extra after the stop is not counted if it is not needed now
    line = tool.auto_summary(legs, ['P1'], 0, [], [], stopped, 0, lambda leg: True)
    assert '1 not tried' in line and 'stop PLAN_FAILED at P1' in line


def test_the_skip_refused_flag_is_in_auto_only_and_the_order_of_the_condition_is_fixed():
    import ast
    tool_path = ROOT / 'tools' / 'camera_auto_run.py'
    text = tool_path.read_text(encoding='utf-8')
    assert 'skip_refused and au.may_skip_refused(leg.kind, result)' in text
    assert text.count("'--skip-refused'") == 1
    tree = ast.parse(text)
    # the flag is added to the parser of auto (pa) only
    adds = [n for n in ast.walk(tree) if isinstance(n, ast.Call)
            and getattr(n.func, 'attr', '') == 'add_argument' and n.args
            and getattr(n.args[0], 'value', '') == '--skip-refused']
    assert len(adds) == 1 and adds[0].func.value.id == 'pa'
    # cmd_coarse calls move_legs with the old arguments
    coarse = next(n for n in tree.body
                  if isinstance(n, ast.FunctionDef) and n.name == 'cmd_coarse')
    calls = [n for n in ast.walk(coarse) if isinstance(n, ast.Call)
             and getattr(n.func, 'id', '') == 'move_legs']
    assert len(calls) == 1 and len(calls[0].args) == 5 and not calls[0].keywords


def test_cmd_auto_and_cmd_coarse_return_the_exit_code_of_the_stopped_move_as_it_is():
    import ast
    tool_path = ROOT / 'tools' / 'camera_auto_run.py'
    tree = ast.parse(tool_path.read_text(encoding='utf-8'))
    for name in ('cmd_auto', 'cmd_coarse'):
        func = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == name)
        stopped = [n for n in ast.walk(func) if isinstance(n, ast.Assign)
                   and getattr(n.targets[0], 'id', '') == 'stopped'
                   and getattr(getattr(n.value, 'func', None), 'id', '') == 'move_legs']
        returns = [ast.unparse(n.value) for n in ast.walk(func)
                   if isinstance(n, ast.Return) and n.value is not None
                   and 'stopped' in ast.unparse(n.value)]
        # the result of move_legs is bound once, and the only return that uses it is its code
        assert len(stopped) == 1 and returns == ['stopped.exit_code'], name


def test_auto_summary_does_not_raise_when_the_line_cannot_be_built(monkeypatch):
    tool = _tool()

    def broken(*args, **kwargs):
        raise ValueError('boom')

    monkeypatch.setattr(tool.au, 'summary_line', broken)
    legs = _legs_of('pick')
    assert tool.auto_summary(legs, ['P1'], 0, [], [], None, None, lambda leg: False) == (
        'summary: unavailable (ValueError: boom)')
    # a stop whose leg number is wrong is a failure of the building as well
    stopped = sr.RunResult(sr.EXIT_STOPPED, 'PLAN_FAILED', None, 0)
    line = tool.auto_summary(legs, ['P1'], 0, [], [], stopped, 5, lambda leg: False)
    assert line.startswith('summary: unavailable (')
