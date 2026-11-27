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

"""Tests of the last look of auto (decision S): rlast, the same look in auto (no ROS)."""

import json
import types

import numpy as np
import pytest
from so_arm101_camera import auto_session as au
from so_arm101_camera import joint_offsets as jo
from so_arm101_camera import record as rec
from test_auto_session import _tool
from test_joint_offsets import CHAIN, OFFSET

R_DEG = [-22.9, -25.7, 19.4, 56.3, 0.0]
S5_ROTATION = [[-0.662633, 0.647282, -0.376755], [0.748821, 0.563444, -0.348996],
               [-0.013618, -0.513378, -0.858055]]
D415_INFO = {'k': [612.6334838867188, 0.0, 308.64361572265625, 0.0, 612.3994140625,
                   243.0388946533203, 0.0, 0.0, 1.0], 'd': [0.0] * 5, 'width': 640, 'height': 480}
CAMERA = [-0.0449, 0.0042, 0.5490]  # the ID 0 at R in the optical frame


def _state(tmp_path, **changes):
    paths = au.session_paths(tmp_path)
    q = [float(v) for v in np.radians(R_DEG)]
    state = au.new_state('2026-11-25T00:00:00Z')
    state.update(
        dir=str(tmp_path), stage='aborted', reason=au.LAST_LOOK_REASON, invalid=[],
        rough={'rotation': S5_ROTATION, 'translation': [0.4232, 0.3138, 0.6500]},
        r_candidates=[{'q_deg': R_DEG, 'tip': [0.25, 0.09, 0.12], 'tag': [0.25, 0.09, 0.19],
                       'margin_deg': 5.8, 'incidence_deg': 29.8}], r_index=0,
        coarse=[{'label': f'C{n}', 'q': q} for n in range(1, 5)],
        spots=[{'x': 0.3, 'y': -0.02, 'camera': [0.0, 0.0, 0.7]},
               {'x': 0.17, 'y': -0.13, 'camera': [0.0, 0.0, 0.8]}],
        r_obs=[{'label': 'R1', 'q': q, 'camera': CAMERA},
               {'label': 'R2', 'q': q, 'camera': CAMERA}],
        picks=[f'P{n}' for n in range(1, 14)], skipped=['P3'])
    state.update(changes)
    au.save_state(paths, state)
    (tmp_path / 'events.log').write_text('first line\n', encoding='utf-8')
    return paths


def good_row(**changes):
    """Return a row of id0.csv that step 7 uses (the text of the columns, as build_row)."""
    row = {name: '' for name in rec.COLUMNS}
    row.update(label='R3', tag_seen='1', still='1', stable='1', cam_n='40', incidence_deg='31.0',
               cam_std_x='0.000020', cam_std_y='0.000010', cam_std_z='0.000270',
               cam_tag_x='-0.0449', cam_tag_y='0.0042', cam_tag_z='0.5490',
               fk_tag_x='0.25', fk_tag_y='0.09', fk_tag_z='0.19')
    row.update(changes)
    return row


TAG_LINE = 'apriltag node (read from the node, same as tags.yaml): a fake line'


class Ctx:
    def __init__(self, paths, matched=40, shift=0.0, joints_shift=0.0, id1_matched=40, **row):
        q = np.radians(R_DEG)
        self.paths, self.events, self.written = paths, [], []
        self.chain, self.extra = CHAIN, None
        self.mount = types.SimpleNamespace(offset=OFFSET, tag_id=0)
        self.tags, self.id1 = None, 1
        self.cam = types.SimpleNamespace(
            fetch_camera_extra=lambda timeout: {'camera_info': D415_INFO},
            fetch_exposure=lambda timeout: (None, 'no service'),
            fetch_tag_node=lambda tags, timeout: ('', {'tag.sizes': [0.059598]}, TAG_LINE))
        self.q_now = q + joints_shift
        self.row = row

        def found(count, position):
            return types.SimpleNamespace(match=types.SimpleNamespace(matched=list(range(count))),
                                         q_mean=q, window=types.SimpleNamespace(position=position))

        self.r3 = found(matched, [CAMERA[0] + shift, CAMERA[1], CAMERA[2]])
        self.s2b = found(id1_matched, [0.0, 0.0, 0.8])

    def event(self, text):
        self.events.append(text)

    def joints(self):
        return self.q_now

    def measure(self, tag_id, frames):
        return self.r3 if tag_id == 0 else self.s2b

    def seen(self, found, tag_id=None):
        return found is not None and len(found.match.matched) >= 8

    def camera_of(self, found):
        return list(found.window.position)

    def row_of(self, tag_id, label, found):
        return good_row(**self.row)

    def write(self, key, tag_id, label, found, frames):
        self.written.append((key, label))


def _state_of(paths):
    return json.loads(paths['state'].read_text(encoding='utf-8'))


def test_rlast_records_r3_with_id0_only_and_says_the_height_is_not_checked(tmp_path, capsys):
    tool = _tool()
    paths = _state(tmp_path)
    old_sums = paths['sums'].read_text(encoding='utf-8')
    ctx = Ctx(paths)
    assert tool.cmd_rlast(ctx, None) == tool.EXIT_OK
    assert ctx.written == [('id0', 'R3')]  # no ID 1 row, no S2b
    state = _state_of(paths)
    assert state['stage'] == 'auto' and [o['label'] for o in state['r_obs']] == ['R1', 'R2', 'R3']
    assert state['id1_height'].startswith('not_checked') and not state['invalid']
    assert any(line.startswith('r_drift R3 / R1: ') and '(ok)' in line for line in ctx.events)
    assert au.HEIGHT_NOT_CHECKED in ctx.events
    assert not any('ID 1 height drift' in line for line in ctx.events)
    assert (tmp_path / 'SHA256SUMS_before_rlast.txt').read_text(encoding='utf-8') == old_sums
    out = capsys.readouterr().out
    assert 'FAILED' in out and 'do not touch the arm or the desk' in out
    assert state['rlast_runs'] == 1 and state['last_looks'][0]['written'] is True


@pytest.mark.parametrize('row, reason', [
    ({'stable': '0'}, 'stable is 0'),
    ({'cam_n': '9'}, 'cam_n 9 is under 10'),
    ({'cam_std_z': '0.002400'}, 'cam_std_z 0.002400 m is over 0.001'),
])
def test_an_unusable_r3_is_not_written_and_is_exit_3_and_the_retry_may_pass(tmp_path, row, reason):
    tool = _tool()
    paths = _state(tmp_path)
    ctx = Ctx(paths, **row)
    assert tool.cmd_rlast(ctx, None) == tool.EXIT_NOT_SEEN == 3
    assert ctx.written == []
    state = _state_of(paths)
    assert state['stage'] == 'aborted' and state['reason'] == au.LAST_LOOK_REASON
    assert [o['label'] for o in state['r_obs']] == ['R1', 'R2'] and state['rlast_runs'] == 1
    assert f'R3 is not usable by the fit ({reason}): nothing was written' in ctx.events
    assert any(line.startswith('last look round 1 (rlast): r_drift R3 / R1: ')
               and f'usable by the fit: no ({reason})' in line and line.endswith('written: no')
               for line in ctx.events)
    au.last_look_state_check(state)  # rlast may be run again
    again = Ctx(paths)
    assert tool.cmd_rlast(again, None) == tool.EXIT_OK and again.written == [('id0', 'R3')]
    state = _state_of(paths)
    assert [r['written'] for r in state['last_looks']] == [False, True]
    assert state['rlast_runs'] == 2
    assert any(line.startswith('last look round 2 (rlast)') and line.endswith('written: yes')
               for line in again.events)


def test_the_same_function_as_step_7_decides_what_is_usable():
    assert au.row_usable(good_row()) == (True, '')
    ok, why = au.row_usable(good_row(stable='0', cam_n='9'))
    assert not ok and 'stable is 0' in why and 'cam_n 9 is under 10' in why


def test_every_round_is_in_events_and_state_and_the_fourth_run_is_refused(tmp_path, capsys):
    tool = _tool()
    paths = _state(tmp_path)
    for number in (1, 2, 3):
        ctx = Ctx(paths, stable='0')
        assert tool.cmd_rlast(ctx, None) == 3
        lines = [line for line in ctx.events if line.startswith(f'last look round {number} ')]
        assert len(lines) == 1 and '(rlast)' in lines[0]
    state = _state_of(paths)
    assert state['rlast_runs'] == 3 and len(state['last_looks']) == 3
    assert all(not r['written'] for r in state['last_looks'])
    capsys.readouterr()
    before = paths['state'].read_bytes()
    ctx = Ctx(paths)  # a usable R3 would pass, but the fourth run is refused
    assert tool.cmd_rlast(ctx, None) == tool.EXIT_STOP
    out = capsys.readouterr().out
    assert 'rlast was run 3 times' in out and 'Report and wait' in out
    assert ctx.written == [] and ctx.events == [] and paths['state'].read_bytes() == before


def test_a_round_over_2_mm_with_an_unusable_r3_blocks_every_later_look(tmp_path, capsys):
    tool = _tool()
    paths = _state(tmp_path)
    ctx = Ctx(paths, shift=0.005, stable='0')
    assert tool.cmd_rlast(ctx, None) == tool.EXIT_STOP
    assert ctx.written == []
    state = _state_of(paths)
    assert state['stage'] == 'aborted' and not state['invalid']  # a person decides
    assert 'over 2 mm' in state['last_look_blocked']
    assert any('no more looks at R3. Report and wait' in line for line in ctx.events)
    capsys.readouterr()
    later = Ctx(paths)  # a usable R3
    assert tool.cmd_rlast(later, None) == tool.EXIT_STOP
    assert 'no more looks at R3' in capsys.readouterr().out and later.written == []


def test_a_usable_round_over_2_mm_is_camera_moved_and_the_session_is_invalid(tmp_path):
    tool = _tool()
    paths = _state(tmp_path)
    ctx = Ctx(paths, shift=0.005)
    assert tool.cmd_rlast(ctx, None) == tool.EXIT_STOP
    state = _state_of(paths)
    assert state['invalid'] == ['CAMERA_MOVED'] and state['stage'] == 'auto'
    assert any('OVER' in line for line in ctx.events)
    assert any(line.startswith('session INVALID: CAMERA_MOVED') for line in ctx.events)
    assert ctx.written == [('id0', 'R3')]  # as in auto: the value is written, the session is not


def test_rlast_not_seen_writes_no_row_counts_the_run_and_is_exit_3(tmp_path):
    tool = _tool()
    paths = _state(tmp_path)
    ctx = Ctx(paths, matched=3)
    assert tool.cmd_rlast(ctx, None) == tool.EXIT_NOT_SEEN == 3
    assert ctx.written == []
    state = _state_of(paths)
    assert state['rlast_runs'] == 1 and state['stage'] == 'aborted'
    assert state['last_looks'][0]['drift'] == 'R3 not seen'
    assert any('matched 3 of 40 frames' in line and 'rlast may be run 2 more times' in line
               for line in ctx.events)


@pytest.mark.parametrize('changes', [
    {'stage': 'auto'},
    {'reason': 'STOP at P3'},
    {'invalid': ['CAMERA_MOVED']},
    {'spots': []},
    {'r_obs': [{'label': 'R1', 'q': [0] * 5, 'camera': CAMERA}]},
    {'r_obs': [{'label': 'R1', 'q': [0] * 5, 'camera': CAMERA},
               {'label': 'R2', 'q': [0] * 5, 'camera': CAMERA},
               {'label': 'R3', 'q': [0] * 5, 'camera': CAMERA}]},
])
def test_rlast_is_refused_unless_the_last_look_of_auto_failed(tmp_path, capsys, changes):
    tool = _tool()
    paths = _state(tmp_path, **changes)
    before = paths['state'].read_bytes()
    ctx = Ctx(paths)
    assert tool.cmd_rlast(ctx, None) == tool.EXIT_STOP
    assert capsys.readouterr().out.startswith('refused:')
    assert ctx.written == [] and paths['state'].read_bytes() == before


def test_rlast_needs_the_arm_at_r(tmp_path):
    tool = _tool()
    paths = _state(tmp_path)
    before = paths['state'].read_bytes()
    ctx = Ctx(paths, joints_shift=0.08)  # over 0.06 rad
    assert tool.cmd_rlast(ctx, None) == tool.EXIT_STOP
    assert ctx.written == [] and paths['state'].read_bytes() == before
    assert 'the arm is not at R' in ctx.events[0]


# ------------------------------------------------------------------ the last look inside auto

def _auto_state(tmp_path, **changes):
    paths = _state(tmp_path, stage='auto_running', reason='', **changes)
    return paths, _state_of(paths)


def test_auto_with_everything_usable_writes_s2b_and_r3_and_logs_the_round(tmp_path):
    tool = _tool()
    paths, state = _auto_state(tmp_path)
    ctx = Ctx(paths)
    code = tool.auto_last_look(ctx, state, np.array(S5_ROTATION), np.array([0.4232, 0.3138, 0.65]),
                               state['picks'])
    assert code == tool.EXIT_OK
    assert ctx.written == [('id1', 'S2b'), ('id0', 'R3')]
    assert _state_of(paths)['stage'] == 'auto'
    assert any(line.startswith('last look round 1 (auto)') and line.endswith('written: yes')
               for line in ctx.events)


def test_auto_with_an_unusable_r3_writes_nothing_stops_aborted_and_rlast_may_follow(tmp_path):
    tool = _tool()
    paths, state = _auto_state(tmp_path)
    ctx = Ctx(paths, stable='0')
    code = tool.auto_last_look(ctx, state, np.array(S5_ROTATION), np.array([0.4232, 0.3138, 0.65]),
                               state['picks'])
    assert code == tool.EXIT_NOT_SEEN
    assert ctx.written == []  # neither R3 nor S2b
    saved = _state_of(paths)
    assert saved['stage'] == 'aborted' and saved['reason'] == au.LAST_LOOK_REASON
    assert [o['label'] for o in saved['r_obs']] == ['R1', 'R2']
    au.last_look_state_check(saved)  # the condition of rlast
    text = '\n'.join(ctx.events)
    assert 'ID 0 at R (R3): seen, but NOT usable by the fit (stable is 0)' in text
    assert 'written: nothing' in text and 'next: the arm stays at R. Do not move it' in text
    assert 'last look round 1 (auto)' in text and 'rlast' in text
    assert (tmp_path / 'SHA256SUMS_before_rlast.txt').exists()


def test_auto_with_a_round_over_2_mm_and_an_unusable_r3_blocks_rlast(tmp_path):
    tool = _tool()
    paths, state = _auto_state(tmp_path)
    ctx = Ctx(paths, shift=0.005, stable='0')
    tool.auto_last_look(ctx, state, np.array(S5_ROTATION), np.array([0.4232, 0.3138, 0.65]),
                        state['picks'])
    saved = _state_of(paths)
    assert 'over 2 mm' in saved['last_look_blocked']
    with pytest.raises(au.SessionFileError, match='Report and wait'):
        au.last_look_state_check(saved)


def test_auto_with_only_id1_missing_keeps_the_old_lines_and_the_rlast_hint(tmp_path):
    tool = _tool()
    paths, state = _auto_state(tmp_path)
    ctx = Ctx(paths, id1_matched=0)
    assert tool.auto_last_look(ctx, state, np.array(S5_ROTATION),
                               np.array([0.4232, 0.3138, 0.65]), state['picks']) == 3
    text = '\n'.join(ctx.events)
    assert 'ID 1 (S2b): not seen (matched 0 of 40 frames; 8 are needed)' in text
    assert 'ID 0 at R (R3): seen (matched 40 of 40' in text and 'only ID 1 was not seen' in text
    assert ctx.written == []


def test_the_lines_of_a_failed_last_look_say_what_was_not_seen_written_and_next():
    lines = au.last_look_failed_lines((False, 0, 40), (True, 40, 40), 8)
    assert lines[0] == 'last look: ID 1 (S2b): not seen (matched 0 of 40 frames; 8 are needed)'
    assert lines[1].startswith('last look: ID 0 at R (R3): seen (matched 40 of 40')
    assert lines[2].startswith('written: nothing') and au.LAST_LOOK_REASON in lines[2]
    assert lines[3].startswith('next: the arm stays at R. Do not move it; report')
    assert 'rlast' in lines[4] and 'not checked' in lines[4]
    both = au.last_look_failed_lines((False, 0, 40), (False, 2, 40), 8)
    assert len(both) == 4 and 'rlast' not in ' '.join(both)  # R3 failed too: no hint


def test_the_verdict_without_the_height_does_not_count_it_and_says_so():
    ok = jo.DriftResult(True, 0.0005, True)
    reasons, lines = au.verdict_lines([('R3', 'R1', ok)], None)
    assert reasons == [] and lines[-1] == au.HEIGHT_NOT_CHECKED
    reasons, lines = au.verdict_lines([('R3', 'R1', ok)], (0.001, True))
    assert lines[-1] == 'ID 1 height drift: 1.00 mm (ok)'
    reasons, _ = au.verdict_lines([('R3', 'R1', ok)], (0.003, False))
    assert reasons == ['ID1_MOVED']
