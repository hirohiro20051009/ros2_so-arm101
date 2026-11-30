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

"""Tests of decision Q: the planning checks every leg with the functions of ik_move (no ROS)."""

import json
from pathlib import Path
import types

import numpy as np
import pytest
from so_arm101_camera import auto_session as au
from so_arm101_camera import pose_selection as ps
from so_arm101_ik import ik_move
from test_auto_session import _tool
from test_joint_offsets import camera_at, CHAIN, OFFSET, ROOT
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'camera_extrinsics.yaml'
T = np.radians(au.T_Q_DEG)
# the rough camera pose of the session S5 (2026-11-25, state.json)
S5_ROTATION = np.array([[-0.662633, 0.647282, -0.376755], [0.748821, 0.563444, -0.348996],
                        [-0.013618, -0.513378, -0.858055]])
S5_TRANSLATION = np.array([0.423232, 0.313751, 0.650039])
S5_FIRST_OLD = [-28.6, -25.7, 19.4, 56.3, 0.0]  # 147.8 mm from T (planned), 152.1 mm (measured)
R_OF_S4 = [-22.9, -25.7, 19.4, 56.3, 0.0]  # 138.0 mm from T
R_149 = [-34.4, -31.4, 24.9, 56.5, 0.0]  # 149.5 mm from T (planned)
SPOTS = [(0.2, -0.1), (0.3, 0.1)]
_CANDIDATES = []


def _quat_matrix(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def home_camera():
    """Return the camera pose of camera_extrinsics.yaml (the optical frame in base_link)."""
    data = yaml.safe_load(CONFIG.read_text())
    r_link = _quat_matrix(data['quaternion_xyzw'])
    r_optical_in_link = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
    return np.array(data['translation_m'], dtype=float), r_link @ r_optical_in_link


@pytest.fixture(scope='module', autouse=True)
def one_grid_for_the_module():
    """Build the grid of poses once (the same call without arguments gives the same grid)."""
    real = ps.build_candidates

    def cached(chain, tag_offset, *args, **kwargs):
        if args or kwargs:
            return real(chain, tag_offset, *args, **kwargs)
        if not _CANDIDATES:
            _CANDIDATES.append(real(chain, tag_offset))
        return _CANDIDATES[0]

    ps.build_candidates = cached
    yield
    ps.build_candidates = real


def cameras():
    out = {'S5 rough': (S5_TRANSLATION, S5_ROTATION), 'home camera': home_camera()}
    for y in (-0.30, -0.15, 0.0, 0.15, 0.30):
        out[f'venue y{y:+.2f}'] = camera_at(0.80, y, 0.60)
    return out


def refused_by_ik_move(start, goal):
    """Return the reasons of ik_move itself (all the functions of the loop), whole path."""
    found = [c for c, _ in ik_move.goal_checks(goal, start) + ik_move.start_checks(start)]
    return found + list(ik_move.check_path([start, goal]).reasons)


def assert_legs_pass_at_every_corner(legs, home_deg):
    previous = np.radians(home_deg)
    for leg in legs:
        goal = np.radians(leg.q_deg)
        for shift in ps.start_offsets():
            assert not refused_by_ik_move(previous + shift, goal), (leg.label, shift)
        previous = goal


def assert_every_last_move_home_passes(legs, home_deg):
    """Check the way home from each point that can be the last one (it is not known before)."""
    home = np.radians(home_deg)
    index = max(n for n, leg in enumerate(legs) if leg.label == 'home')
    mid = [legs[index - 1]] if legs[index - 1].label == 'mid_home' else []
    before = legs[:index - len(mid)]
    required = max(n for n, leg in enumerate(before) if not leg.optional
                   and leg.kind in ('coarse', 'pick'))
    lasts = [leg for leg in before[required:] if leg.kind in ('coarse', 'spare', 'pick', 'extra')]
    assert lasts
    for last in lasts:
        previous = np.radians(last.q_deg)
        for leg in mid + [legs[index]]:
            goal = np.radians(leg.q_deg)
            for shift in ps.start_offsets():
                assert not refused_by_ik_move(previous + shift, goal), (last.label, leg.label)
            previous = goal
    assert np.allclose(np.radians(legs[index].q_deg), home)


def coarse_targets():
    return [(np.degrees(row), f'C{n + 1}', 'coarse' if n < au.COARSE_NORMAL_N else 'spare',
             n >= au.COARSE_NORMAL_N) for n, row in enumerate(ps.coarse_poses())]


# ------------------------------------------------------------------------------ coarse

def test_the_coarse_list_passes_at_every_corner_and_avoids_the_legs_that_do_not_with_a_via():
    legs = au.make_route(CHAIN, au.T_Q_DEG, coarse_targets())
    assert_legs_pass_at_every_corner(legs, au.T_Q_DEG)
    assert_every_last_move_home_passes(legs, au.T_Q_DEG)
    labels = [leg.label for leg in legs]
    assert labels[:6] == ['mid_C1', 'C1', 'mid_via_C2', 'via_C2', 'mid_C2', 'C2']
    assert len(legs) == 13  # 10 before (decision Q)
    assert [leg.kind for leg in legs if leg.label.startswith('mid')] == ['mid'] * 3
    assert all(not leg.optional for leg in legs[:6])
    # the points themselves are the fixed ones (decision Q does not change the constants)
    assert np.allclose([leg.q_deg for leg in legs if leg.kind in ('coarse', 'spare')],
                       ps.COARSE_Q_DEG)


def test_a_coarse_point_that_no_via_can_make_pass_counts_as_not_seen_and_the_spares_stay(
        monkeypatch):
    # a false box (the wrist may be 0.2 rad off) and no via that passes: C1 cannot be reached
    monkeypatch.setattr(ps, 'START_OFFSET_MAX_RAD', (0.0, 0.0, 0.0, 0.2, 0.0))
    monkeypatch.setattr(ps, 'via_between', lambda q_from, q_to: None)
    ps.start_offsets.cache_clear()
    ps._problems.cache_clear()  # pylint: disable=protected-access
    try:
        left_out = []
        legs = au.make_route(CHAIN, au.T_Q_DEG, coarse_targets(), dropped=left_out,
                             drop_required=True)
        assert 'C1' in [label for label, _ in left_out]
        why = dict(left_out)['C1']
        assert 'MOVE_JOINT_TOO_FAR' in why and 'C1' not in [leg.label for leg in legs]
        points = [leg for leg in legs if leg.kind in ('coarse', 'spare')]
        assert sum(leg.kind == 'spare' for leg in points) >= 1  # the spares are in the list
        assert sum(not leg.optional for leg in points) < au.COARSE_NORMAL_N
        with pytest.raises(au.RouteError, match='C1'):
            au.make_route(CHAIN, au.T_Q_DEG, coarse_targets())  # without drop_required
    finally:
        monkeypatch.undo()
        ps.start_offsets.cache_clear()
        ps._problems.cache_clear()  # pylint: disable=protected-access


def test_the_tool_counts_a_dropped_coarse_point_as_not_seen_and_says_why():
    text = (ROOT / 'tools' / 'camera_auto_run.py').read_text('utf-8')
    assert 'drop_required=True' in text and 'counted as not seen' in text


# ---------------------------------------------------------------------------- R and picks

def test_the_candidate_of_s5_that_was_refused_and_the_one_of_149_mm_are_out_of_the_choice():
    for q in (S5_FIRST_OLD, R_149):
        assert ps.leg_ok(T, np.radians(q), nominal=True)  # planned: inside 150 mm
        assert not ps.leg_ok(T, np.radians(q))  # with the start shift: not
    assert ps.leg_ok(T, np.radians(R_OF_S4)) and ps.leg_ok(np.radians(R_OF_S4), T)
    options = au.r_options(CHAIN, OFFSET, S5_TRANSLATION, S5_ROTATION)
    qs = [o['q_deg'] for o in options]
    assert S5_FIRST_OLD not in qs and R_149 not in qs
    assert np.allclose(qs[0], R_OF_S4)  # the first one is the R of S4 (margin 5.79 deg)
    for q in qs:
        assert ps.leg_ok(T, np.radians(q)) and ps.leg_ok(np.radians(q), T)
    assert 20 <= len(options) <= 40  # 26 on 2026-11-25 (61 before)


@pytest.mark.parametrize('name', ['S5 rough', 'home camera', 'venue y-0.30', 'venue y-0.15',
                                  'venue y+0.00', 'venue y+0.15', 'venue y+0.30'])
def test_every_leg_that_is_made_before_passes_ik_move_at_every_corner_of_the_shift(name):
    t, r = cameras()[name]
    options = au.r_options(CHAIN, OFFSET, t, r)
    assert options, name
    for option in options[:au.R_TRY_MAX]:  # the way by hand: T -> R and R -> T
        q = np.radians(option['q_deg'])
        for start, goal in ((T, q), (q, T)):
            for shift in ps.start_offsets():
                assert not refused_by_ik_move(start + shift, goal), (name, option['q_deg'])
    q_r = options[0]['q_deg']
    used = [np.radians(c) for c in ps.COARSE_Q_DEG[:4]]
    picks = au.select_picks(CHAIN, OFFSET, t, r, q_r, used, SPOTS, SPOTS[1])
    assert len(picks) >= au.PICK_MIN_N
    targets = [(q, f'P{n + 1}', 'pick' if n < au.PICK_MAIN_N else 'extra', n >= au.PICK_MAIN_N)
               for n, q in enumerate(picks)]
    left_out = []
    legs = au.make_route(CHAIN, q_r, targets, return_via_deg=au.T_Q_DEG, dropped=left_out)
    assert_legs_pass_at_every_corner(legs, q_r)  # the list of auto, the whole of it
    assert_every_last_move_home_passes(legs[:-2], q_r)  # a point is skipped: home from each
    assert [leg.label for leg in legs[-2:]] == ['via_end', 'home_end']
    main = [leg.label for leg in legs if leg.kind == 'pick']
    assert main == [f'P{n}' for n in range(1, au.PICK_MAIN_N + 1)]  # no main point is lost
    # a resume: the first points are recorded, the others are visited again
    remaining = targets[5:]
    again = au.make_route(CHAIN, q_r, remaining, return_via_deg=au.T_Q_DEG)
    assert_legs_pass_at_every_corner(again, q_r)
    assert not {'P1', 'P2', 'P3', 'P4', 'P5'} & {leg.label for leg in again}
    print(f'\n{name}: R {q_r}, {len(options)} candidates, {len(picks)} picks, {len(legs)} legs, '
          f'{sum(leg.kind == "mid" for leg in legs)} mid vias, left out {left_out}')


def test_the_s4_list_is_made_again_and_passes_at_every_corner():
    from test_auto_session import _S4_LIST, R_S4
    targets = [(q, label, kind, optional) for label, kind, q, optional in _S4_LIST
               if kind in ('pick', 'extra')]
    legs = au.make_route(CHAIN, R_S4, targets, return_via_deg=au.T_Q_DEG, dropped=[])
    assert_legs_pass_at_every_corner(legs, R_S4)
    assert_every_last_move_home_passes(legs[:-2], R_S4)


# ------------------------------------------------------------------------------ rechoose

def _session(tmp_path, **changes):
    paths = au.session_paths(tmp_path)
    state = au.new_state('2026-11-25T00:00:00Z')
    old = [{'q_deg': S5_FIRST_OLD, 'margin_deg': 5.9, 'incidence_deg': 27.6, 'tip': [0, 0, 0.12],
            'tag': [0, 0, 0.19]},
           {'q_deg': R_OF_S4, 'margin_deg': 5.79, 'incidence_deg': 29.7, 'tip': [0, 0, 0.12],
            'tag': [0, 0, 0.19]}]
    state.update(dir=str(tmp_path), stage='coarse', coarse=[], spots=[], r_obs=[], picks=[],
                 rough={'rotation': S5_ROTATION.tolist(), 'translation': S5_TRANSLATION.tolist()},
                 r_candidates=old, r_index=0)
    state.update(changes)
    au.save_state(paths, state)
    (tmp_path / 'events.log').write_text('first line\n', encoding='utf-8')
    return paths


class Ctx:
    def __init__(self, paths):
        self.paths = paths
        self.events = []
        self.chain = CHAIN
        self.mount = types.SimpleNamespace(offset=OFFSET)

    def event(self, text):
        self.events.append(text)


def test_rechoose_writes_the_new_candidates_one_event_line_and_keeps_the_old_sums(tmp_path):
    tool = _tool()
    paths = _session(tmp_path)
    before_sums = paths['sums'].read_text(encoding='utf-8')
    ctx = Ctx(paths)
    assert tool.cmd_rechoose(ctx, None) == tool.EXIT_OK
    state = json.loads(paths['state'].read_text(encoding='utf-8'))
    assert state['r_index'] == 0 and len(state['r_candidates']) == au.R_TRY_MAX
    assert np.allclose(state['r_candidates'][0]['q_deg'], R_OF_S4)
    assert S5_FIRST_OLD not in [c['q_deg'] for c in state['r_candidates']]
    assert len(ctx.events) == 1 and ctx.events[0].startswith('R candidates chosen again')
    assert 'old [' in ctx.events[0] and '-> new [' in ctx.events[0] and '\n' not in ctx.events[0]
    kept = tmp_path / 'SHA256SUMS_before_rechoose.txt'
    assert kept.read_text(encoding='utf-8') == before_sums
    new_sums = paths['sums'].read_text(encoding='utf-8')
    assert new_sums != before_sums and 'state.json' in new_sums
    assert state['stage'] == 'coarse'  # the stage and the rough pose are not touched


@pytest.mark.parametrize('changes, fragment', [
    ({'stage': 'spot1'}, 'has not been finished'),
    ({'spots': [{'x': 0.3, 'y': 0.0}]}, 'already recorded'),
    ({'r_obs': [{'label': 'R1'}]}, 'already recorded'),
])
def test_rechoose_refuses_and_changes_nothing_after_id1_or_r_was_recorded(
        tmp_path, capsys, changes, fragment):
    tool = _tool()
    paths = _session(tmp_path, **changes)
    state_before = paths['state'].read_bytes()
    ctx = Ctx(paths)
    assert tool.cmd_rechoose(ctx, None) == tool.EXIT_STOP
    assert fragment in capsys.readouterr().out
    assert paths['state'].read_bytes() == state_before and ctx.events == []
    assert not (tmp_path / 'SHA256SUMS_before_rechoose.txt').exists()


def test_rechoose_refuses_if_an_id1_file_exists_or_the_session_has_no_coarse_result(
        tmp_path, capsys):
    tool = _tool()
    paths = _session(tmp_path)
    paths['id1'].write_text('x', encoding='utf-8')
    assert tool.cmd_rechoose(Ctx(paths), None) == tool.EXIT_STOP
    assert 'already recorded' in capsys.readouterr().out
    empty = au.session_paths(tmp_path / 'other')
    (tmp_path / 'other').mkdir()
    assert tool.cmd_rechoose(Ctx(empty), None) == tool.EXIT_STOP
    assert 'refused' in capsys.readouterr().out
