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

"""Tests of tag_node.py and of the stop of camera_auto_run.py when the apriltag node is wrong."""

from pathlib import Path
import types

import pytest
from so_arm101_camera import tag_node as tn
from so_arm101_camera import tags as tg
from test_auto_session import _tool
from test_joint_offsets import ROOT

TAGS = tg.load_tags(Path(__file__).resolve().parents[1] / 'config' / 'tags.yaml')
GOOD = {'size': 0.059598, 'tag.ids': [0, 1], 'tag.frames': ['tag36h11_0', 'tag36h11_1'],
        'tag.sizes': [0.059598, 0.059598]}


def _value(kind, **fields):
    values = dict(double_value=0.0, integer_array_value=[], double_array_value=[],
                  string_array_value=[])
    values.update(fields)
    return types.SimpleNamespace(type=kind, **values)


def test_the_parameter_values_become_numbers_and_lists_and_what_is_not_set_is_left_out():
    values = [_value(3, double_value=1.0), _value(7, integer_array_value=[0, 1]),
              _value(9, string_array_value=['a', 'b']), _value(8, double_array_value=[0.05]),
              _value(0), _value(4)]
    names = ['size', 'ids', 'frames', 'sizes', 'unset', 'text']
    assert tn.values_to_dict(names, values) == {
        'size': 1.0, 'ids': [0, 1], 'frames': ['a', 'b'], 'sizes': [0.05]}


def test_a_node_that_has_what_tags_yaml_says_is_accepted():
    assert tn.mismatch(TAGS, GOOD) == ''
    assert tn.used_line(TAGS).startswith('apriltag node (read from the node, same as tags.yaml): '
                                         'arm: id 0 frame tag36h11_0 nominal 0.0600 m x scale '
                                         '0.9933 = 0.059598 m; ground: id 1')


@pytest.mark.parametrize('name, value', [
    ('size', 1.0), ('tag.sizes', [0.06, 0.06]), ('tag.sizes', [0.059598]), ('tag.sizes', []),
    ('tag.ids', [1, 0]), ('tag.frames', ['tag36h11_0', 'other']),
    ('tag.sizes', [0.059598, 0.0596])])
def test_a_node_with_another_value_is_refused_with_the_name_and_both_values(name, value):
    reason = tn.mismatch(TAGS, dict(GOOD, **{name: value}))
    assert name in reason and str(value) in reason and 'tags.yaml says' in reason
    assert 'camera.launch.py' in reason and 'use_apriltag:=true' in reason


def test_the_node_that_was_started_from_apriltag_yaml_alone_is_refused():
    # the defaults of apriltag_node when there is no side: size 1.0 m and no tags (case A)
    assert 'size 1.0' in tn.mismatch(TAGS, {'size': 1.0, 'tag.ids': [0, 1],
                                            'tag.frames': ['tag36h11_0', 'tag36h11_1'],
                                            'tag.sizes': []})


def test_a_parameter_that_the_node_does_not_have_is_refused():
    reason = tn.mismatch(TAGS, {k: v for k, v in GOOD.items() if k != 'tag.sizes'})
    assert 'no value for tag.sizes' in reason


def test_a_side_that_differs_by_a_nanometre_is_the_same_and_by_a_micrometre_is_not():
    assert tn.mismatch(TAGS, dict(GOOD, **{'tag.sizes': [0.059598 + 5e-10, 0.059598]})) == ''
    assert tn.mismatch(TAGS, dict(GOOD, **{'tag.sizes': [0.059598 + 1e-6, 0.059598]})) != ''


def test_a_node_that_cannot_be_read_says_why_and_what_to_check():
    line = tn.not_readable('the service /apriltag/get_parameters is not there')
    assert 'cannot be read (the service /apriltag/get_parameters is not there)' in line
    assert 'use_apriltag:=true' in line and 'tags.yaml' in line


class FakeNode:
    def __init__(self, found, why=''):
        self.found, self.why = found, why

    def create_client(self, *args):
        raise RuntimeError('the check goes through read_params, replaced below')


def test_check_returns_the_reason_the_node_values_and_the_line(monkeypatch):
    monkeypatch.setattr(tn, 'read_params', lambda node, timeout: (dict(GOOD), ''))
    reason, found, line = tn.check(None, TAGS, 3.0)
    assert (reason, found) == ('', GOOD) and line == tn.used_line(TAGS)
    monkeypatch.setattr(tn, 'read_params', lambda node, timeout: (dict(GOOD, size=1.0), ''))
    reason, found, line = tn.check(None, TAGS, 3.0)
    assert 'size 1.0' in reason and found == dict(GOOD, size=1.0) and line == ''
    monkeypatch.setattr(tn, 'read_params', lambda node, timeout: (None, 'no answer within 3 s'))
    reason, found, line = tn.check(None, TAGS, 3.0)
    assert 'no answer within 3 s' in reason and found is None and line == ''


def test_the_module_only_reads_parameters():
    text = (ROOT / 'src' / 'so_arm101_camera' / 'so_arm101_camera' / 'tag_node.py'
            ).read_text(encoding='utf-8')
    assert 'GetParameters' in text and 'SetParameters' not in text
    assert 'set_parameters' not in text.lower()


# --- the tool: it stops (nothing moved or written) and records what the node has -----------------

class Cam:
    def __init__(self, reason, found, line='the line'):
        self.answer = (reason, found, line)
        self.asked = []

    def fetch_tag_node(self, tags, timeout):
        self.asked.append((tags, timeout))
        return self.answer


def _ctx(cam):
    return types.SimpleNamespace(cam=cam, tags=TAGS, extra={'camera_info': {}})


def test_the_tool_stops_with_one_line_if_the_node_is_wrong_and_records_nothing(capsys):
    tool = _tool()
    ctx = _ctx(Cam('the apriltag node has size 1.0 but tags.yaml says 0.059598; start again',
                   GOOD))
    assert tool.check_tag_node(ctx) == (tool.EXIT_STOP, '')
    assert capsys.readouterr().out == (
        'refused: the apriltag node has size 1.0 but tags.yaml says 0.059598; start again\n')
    assert ctx.extra == {'camera_info': {}}  # nothing was added


def test_the_tool_stops_if_the_node_cannot_be_read(capsys):
    tool = _tool()
    ctx = _ctx(Cam(tn.not_readable('no answer within 3 s'), None))
    code, line = tool.check_tag_node(ctx)
    assert code == tool.EXIT_STOP and line == ''
    assert 'no answer within 3 s' in capsys.readouterr().out


def test_the_tool_records_what_the_node_has_in_the_extra_and_returns_the_line(capsys):
    tool = _tool()
    cam = Cam('', GOOD, 'apriltag node (read from the node, same as tags.yaml): ...')
    ctx = _ctx(cam)
    assert tool.check_tag_node(ctx) == (None, 'apriltag node (read from the node, same as '
                                              'tags.yaml): ...')
    assert ctx.extra == {'camera_info': {}, 'apriltag_node': GOOD}
    assert cam.asked == [(TAGS, tool.TAG_NODE_TIMEOUT)] and capsys.readouterr().out == ''


def test_every_command_that_writes_checks_the_node_right_after_the_camera_extra():
    text = (ROOT / 'tools' / 'camera_auto_run.py').read_text(encoding='utf-8')
    assert text.count('ctx.extra, exposure_line = fetch_extra(ctx)') == 5
    assert text.count('    code, tags_line = check_tag_node(ctx)\n    if code is not None:\n'
                      '        return code\n') == 5
    # the events: coarse, rstill, auto and rlast with the exposure line, id1 on its own
    assert text.count('    ctx.event(exposure_line)\n    ctx.event(tags_line)\n') == 4
    assert text.count('    ctx.event(tags_line)\n') == 5
    # the stop comes before anything is measured, moved or approved after the extra
    for command in ('cmd_coarse', 'cmd_rstill', 'cmd_auto', 'cmd_rlast', 'cmd_id1'):
        body = text[text.index(f'def {command}('):]
        body = body[:body.index('\ndef ', 10)]
        assert body.index('check_tag_node(ctx)') < body.index('ctx.event(tags_line)')


def test_the_tool_has_no_number_for_the_ids_and_no_tag_frame_from_apriltag_yaml():
    for name in ('camera_auto_run.py', 'camera_record_run.py', 'camera_verify_run.py',
                 'camera_offsets_fit_run.py'):
        text = (ROOT / 'tools' / name).read_text(encoding='utf-8')
        assert 'ID1_TAG' not in text and 'TAG_ID' not in text and 'tag_frame_name' not in text


def _fov_ctx(k, width=640, height=480):
    return types.SimpleNamespace(extra={'camera_info': {'k': k, 'd': [], 'width': width,
                                                        'height': height}})


def test_check_fov_passes_the_d415_of_s5_without_a_line(capsys):
    tool = _tool()
    k = [612.6334838867188, 0.0, 308.64361572265625, 0.0, 612.3994140625, 243.0388946533203,
         0.0, 0.0, 1.0]
    assert tool.check_fov(_fov_ctx(k)) == (None, '') and capsys.readouterr().out == ''


def test_check_fov_stops_with_exit_2_and_prints_one_refusal(capsys):
    tool = _tool()
    k = [900.0, 0.0, 320.0, 0.0, 900.0, 240.0, 0.0, 0.0, 1.0]  # a narrow lens
    assert tool.check_fov(_fov_ctx(k)) == (tool.EXIT_STOP, '') and tool.EXIT_STOP == 2
    out = capsys.readouterr().out
    assert out.startswith('refused: a field-of-view limit is over the half angle') and (
        'Nothing was moved or written.' in out) and out.count('\n') == 1
    assert tool.check_fov(_fov_ctx([], 640, 480)) == (tool.EXIT_STOP, '')
    assert 'no usable K' in capsys.readouterr().out


def test_check_fov_warns_with_a_line_and_goes_on(capsys):
    tool = _tool()
    k = [420.0, 0.0, 320.0, 0.0, 612.4, 240.0, 0.0, 0.0, 1.0]  # a wide lens
    code, line = tool.check_fov(_fov_ctx(k))
    assert code is None and line.startswith('WARNING fov: a half angle is more than 4.0 deg')
    assert capsys.readouterr().out == ''  # only the caller writes the line to events.log


def test_every_command_checks_the_fov_between_the_extra_and_the_tag_node():
    text = (ROOT / 'tools' / 'camera_auto_run.py').read_text(encoding='utf-8')
    assert text.count('    code, fov_line = check_fov(ctx)\n    if code is not None:\n'
                      '        return code\n    code, tags_line = check_tag_node(ctx)\n') == 5
    assert text.count('    ctx.event(tags_line)\n    if fov_line:\n'
                      '        ctx.event(fov_line)\n') == 5
    for command in ('cmd_coarse', 'cmd_rstill', 'cmd_auto', 'cmd_rlast', 'cmd_id1'):
        body = text[text.index(f'def {command}('):]
        body = body[:body.index('\ndef ', 10)]
        # after the extra and before the tag node, the first event, the approval and any move
        order = [body.index(w) for w in ('fetch_extra(ctx)', 'check_fov(ctx)',
                                         'check_tag_node(ctx)', 'ctx.event(fov_line)')]
        assert order == sorted(order)
        for later in ('approve(', 'move_legs(', 'ctx.measure(ctx.mount.tag_id, au.FRAMES_R)',
                      'mkdir('):
            if later in body:
                assert body.index('check_fov(ctx)') < body.index(later), (command, later)
