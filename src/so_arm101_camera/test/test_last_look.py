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

"""Tests of the last look of auto (decision S): rlast, the lines of a failed look (no ROS)."""

import json
import types

import numpy as np
import pytest
from so_arm101_camera import auto_session as au
from so_arm101_camera import joint_offsets as jo
from test_auto_session import _tool
from test_joint_offsets import CHAIN, OFFSET

R_DEG = [-22.9, -25.7, 19.4, 56.3, 0.0]
S5_ROTATION = [[-0.662633, 0.647282, -0.376755], [0.748821, 0.563444, -0.348996],
               [-0.013618, -0.513378, -0.858055]]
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
    return paths


class Ctx:
    def __init__(self, paths, matched=40, shift=0.0, joints_shift=0.0):
        q = np.radians(R_DEG)
        self.paths, self.events, self.written = paths, [], []
        self.chain, self.extra = CHAIN, None
        self.mount = types.SimpleNamespace(offset=OFFSET, tag_id=0)
        self.cam = types.SimpleNamespace(fetch_camera_extra=lambda timeout: {'camera_info': {}})
        self.q_now = q + joints_shift
        position = [CAMERA[0] + shift, CAMERA[1], CAMERA[2]]
        self.found = types.SimpleNamespace(
            match=types.SimpleNamespace(matched=list(range(matched))), q_mean=q,
            window=types.SimpleNamespace(position=position))

    def event(self, text):
        self.events.append(text)

    def joints(self):
        return self.q_now

    def measure(self, tag_id, frames):
        return self.found

    def seen(self, found, tag_id=None):
        return found is not None and len(found.match.matched) >= 8

    def camera_of(self, found):
        return list(found.window.position)

    def write(self, key, tag_id, label, found, frames):
        self.written.append((key, label))


def test_rlast_records_r3_with_id0_only_and_says_the_height_is_not_checked(tmp_path, capsys):
    tool = _tool()
    paths = _state(tmp_path)
    old_sums = paths['sums'].read_text(encoding='utf-8')
    ctx = Ctx(paths)
    assert tool.cmd_rlast(ctx, None) == tool.EXIT_OK
    assert ctx.written == [('id0', 'R3')]  # no ID 1 row, no S2b
    state = json.loads(paths['state'].read_text(encoding='utf-8'))
    assert state['stage'] == 'auto' and [o['label'] for o in state['r_obs']] == ['R1', 'R2', 'R3']
    assert state['id1_height'].startswith('not_checked') and not state['invalid']
    assert any(line.startswith('r_drift R3 / R1: ') and '(ok)' in line for line in ctx.events)
    assert au.HEIGHT_NOT_CHECKED in ctx.events
    assert not any('ID 1 height drift' in line for line in ctx.events)
    assert (tmp_path / 'SHA256SUMS_before_rlast.txt').read_text(encoding='utf-8') == old_sums
    assert 'FAILED' in capsys.readouterr().out  # it says what the fit will say


def test_rlast_over_2_mm_is_camera_moved_and_the_session_is_invalid(tmp_path):
    tool = _tool()
    paths = _state(tmp_path)
    ctx = Ctx(paths, shift=0.005)
    assert tool.cmd_rlast(ctx, None) == tool.EXIT_STOP
    state = json.loads(paths['state'].read_text(encoding='utf-8'))
    assert state['invalid'] == ['CAMERA_MOVED'] and state['stage'] == 'auto'
    assert any('OVER' in line for line in ctx.events)
    assert any(line.startswith('session INVALID: CAMERA_MOVED') for line in ctx.events)
    assert ctx.written == [('id0', 'R3')]  # as in auto: the value is written, the session is not


def test_rlast_not_seen_writes_nothing_and_is_exit_3(tmp_path, capsys):
    tool = _tool()
    paths = _state(tmp_path)
    before = paths['state'].read_bytes()
    ctx = Ctx(paths, matched=3)
    assert tool.cmd_rlast(ctx, None) == tool.EXIT_NOT_SEEN == 3
    assert ctx.written == [] and ctx.events == []
    assert paths['state'].read_bytes() == before
    assert not (tmp_path / 'SHA256SUMS_before_rlast.txt').exists()
    assert 'matched 3 of 40 frames' in capsys.readouterr().out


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
