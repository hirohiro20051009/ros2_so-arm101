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

"""Tests of id1_placement.py and the guidance of ID 1 (no ROS for the functions, no arm)."""

import io
import math
import types

import numpy as np
import pytest
from so_arm101_camera import auto_session as au
from so_arm101_camera import id1_placement as ip
from so_arm101_camera import pose_selection as ps
from test_auto_session import _tool, s4_legs  # noqa: F401  (the tool loader)
from test_joint_offsets import camera_at, CHAIN, ROOT  # noqa: F401

# The S4 session of 11-25 (home): the rough camera pose, camera_info and the nominal R
S4_ROTATION = np.array([[-0.6537377294867932, 0.6610255337949028, -0.36833710743911824],
                        [0.7562795162730057, 0.5541036997124874, -0.3478654671432641],
                        [-0.025851002133777383, -0.5059785900965543, -0.862158565492788]])
S4_TRANSLATION = np.array([0.4197230854933332, 0.30937769039745344, 0.6514741775826449])
S4_INFO = {'k': [612.6334838867188, 0.0, 308.64361572265625, 0.0, 612.3994140625,
                 243.0388946533203, 0.0, 0.0, 1.0], 'width': 640, 'height': 480}
S4_Q_R = [-22.9, -25.7, 19.4, 56.3, 0.0]
S4_TAG = [0.25133481223947773, 0.0877450916016058, 0.19016062081998658]
S4_TIP = [0.2568135395950142, 0.09206712946696358, 0.12309502952866858]
S4_SPOTS = [(0.164, 0.117), (0.315, 0.018)]  # the places that were used in S4


def shadow_for(camera):
    polyline = ps.arm_polyline(CHAIN, np.radians(S4_Q_R), S4_TAG)
    return lambda points: ps.in_shadow(points, camera.translation, polyline)


def s4_camera():
    return ip.camera_from(S4_ROTATION, S4_TRANSLATION, S4_INFO)


def edge_camera(azimuth_deg, distance=0.7):
    """Return a camera 45 deg above the work centre, `azimuth_deg` around it (0 = in front)."""
    height = distance / math.sqrt(2.0)
    a = math.radians(azimuth_deg)
    t, r = camera_at(0.22 + height * math.cos(a), height * math.sin(a), height)
    return ip.CameraModel(r, t, tuple(S4_INFO['k']), 640, 480)


def plan_of(camera, n=2, **kwargs):
    return ip.plan_spots(camera, S4_TIP, S4_TAG, shadow_for(camera), n, **kwargs)


# ------------------------------------------------------------------------------ the places

def test_the_s4_camera_gives_two_places_with_the_whole_circle():
    plan = plan_of(s4_camera())
    assert len(plan.points) == 2 and plan.reason == ''
    camera, shadow = s4_camera(), shadow_for(s4_camera())
    for centre in plan.points:
        assert ip.place_reasons(centre, camera, S4_TIP, S4_TAG, shadow) == []


def test_every_point_of_the_circle_passes_the_conditions_one_by_one():
    camera, shadow = s4_camera(), shadow_for(s4_camera())
    for centre in plan_of(camera).points:
        ring = ip.circle_xy(centre)
        assert len(ring) == ip.CIRCLE_POINTS + 1
        for xy in ring:
            assert ip.point_reasons(xy, camera, S4_TIP, S4_TAG, shadow) == [], xy
            assert math.hypot(xy[0] - centre[0], xy[1] - centre[1]) <= ip.CIRCLE_RADIUS_M + 1e-9


def test_the_places_are_ordered_by_the_rules_and_are_the_same_every_time():
    camera = s4_camera()
    first = plan_of(camera)
    assert plan_of(camera).points == first.points
    (x1, y1), (x2, y2) = first.points
    assert math.hypot(x2 - x1, y2 - y1) >= max(ps.SPOTS_MIN_DISTANCE_M, 2 * ip.CIRCLE_RADIUS_M)
    assert abs(x2 - x1) >= ps.DEPTH_DIFF_MIN_M  # the pair rules, checked at the centres
    mid = ip.work_center()
    assert mid == pytest.approx((0.245, 0.0))
    assert au._in_range((x1, y1)) and au._in_range((x2, y2))  # pylint: disable=protected-access


def test_the_s4_places_that_were_used_are_on_the_side_that_is_seen():
    camera, shadow = s4_camera(), shadow_for(s4_camera())
    for xy in S4_SPOTS:
        names = ip.point_reasons(xy, camera, S4_TIP, S4_TAG, shadow)
        assert 'OUT_OF_IMAGE' not in names and 'INCIDENCE' not in names, (xy, names)


def test_the_number_of_places_is_an_argument():
    camera = s4_camera()
    assert len(plan_of(camera, 1).points) == 1
    three = plan_of(camera, 3)
    assert len(three.points) in (0, 3)
    if three.points:
        assert plan_of(camera, 3).points == three.points
    else:
        assert three.reason.startswith('no 3 places')


@pytest.mark.parametrize('azimuth', [-40.0, 0.0])
def test_a_camera_at_the_edge_of_the_expected_range_gives_two_places(azimuth):
    plan = plan_of(edge_camera(azimuth))
    assert len(plan.points) == 2, plan.reason


def test_the_camera_at_plus_40_deg_has_places_but_not_two_that_fit_together():
    """A fact of the analysis: +40 deg is on the side of the arm at R (the shadow)."""
    camera = edge_camera(40.0)
    places, _ = ip.usable_places(camera, S4_TIP, S4_TAG, shadow_for(camera))
    plan = plan_of(camera)
    assert places and plan.points == []
    assert plan.reason.startswith('no 2 places') and '\n' not in plan.reason


def test_no_candidate_stops_with_one_line_and_does_not_shrink_the_radius():
    camera = ip.CameraModel(S4_ROTATION, np.array([0.4, 0.3, 4.0]), tuple(S4_INFO['k']), 640, 480)
    plan = plan_of(camera)
    assert plan.points == [] and '\n' not in plan.reason
    assert plan.reason.startswith('no place for ID 1: every one of the ')
    assert 'OUT_OF_IMAGE' in plan.reason
    assert plan.counts['OUT_OF_IMAGE'] == len(ip.grid())
    # the line says which radius would have places; the plan itself used 3 cm
    assert 'radius' in plan.reason


def test_the_incidence_and_the_margin_reject_a_sheet_that_the_camera_cannot_read():
    camera, shadow = s4_camera(), shadow_for(s4_camera())
    wide = ip.CameraModel(camera.rotation, camera.translation, camera.k, 640, 480)
    tight = ip.CameraModel(camera.rotation, camera.translation, camera.k, 100, 100)
    assert ip.point_reasons((0.3, -0.03), wide, S4_TIP, S4_TAG, shadow) == []
    assert 'OUT_OF_IMAGE' in ip.point_reasons((0.3, -0.03), tight, S4_TIP, S4_TAG, shadow)
    low = ip.CameraModel(camera.rotation, np.array([0.3, 0.0, 0.03]), camera.k, 640, 480)
    assert 'INCIDENCE' in ip.point_reasons((0.4, 0.0), low, S4_TIP, S4_TAG, lambda p: [False])


def test_the_corners_are_checked_at_both_yaws_and_the_worse_one_counts():
    outline0 = ip.outline_points((0.2, 0.0), 0.0)
    outline45 = ip.outline_points((0.2, 0.0), 45.0)
    assert np.max(np.abs(outline0[1:, :2] - [0.2, 0.0])) == pytest.approx(0.035)
    assert np.max(np.abs(outline45[1:, :2] - [0.2, 0.0])) == pytest.approx(0.035 * math.sqrt(2))
    assert ip.YAWS_DEG == (0.0, 45.0) and ip.SHEET_SIDE_M == 0.070 and ip.MARGIN_PX == 40


def test_the_constants_and_the_conditions_are_the_decided_ones():
    assert ip.CIRCLE_RADIUS_M == 0.03 and ip.CIRCLE_POINTS == 16
    assert ip.INCIDENCE_MAX_DEG == 50.0
    for name in ('camera_auto_run.py', 'camera_offsets_fit_run.py'):  # one definition only
        assert 'INCIDENCE_MAX_DEG =' not in (ROOT / 'tools' / name).read_text(encoding='utf-8')


# ------------------------------------------------------------------------------ the guidance

def test_the_direction_text_is_forward_plus_x_and_left_plus_y():
    assert ip.direction_text((0.2, 0.1), (0.168, 0.085)) == 'forward 3.2 cm, left 1.5 cm'
    assert ip.direction_text((0.2, 0.1), (0.25, 0.13)) == 'back 5.0 cm, right 3.0 cm'


def test_the_tolerance_is_a_circle_of_3_cm_and_not_seen_is_not_ok():
    assert ip.is_ok((0.2, 0.1), (0.2 + 0.0299, 0.1))
    assert ip.is_ok((0.2, 0.1), (0.2, 0.1 - 0.03))
    assert not ip.is_ok((0.2, 0.1), (0.2 + 0.0301, 0.1))
    assert not ip.is_ok((0.2, 0.1), (0.2 + 0.025, 0.1 + 0.025))  # 3.5 cm along the diagonal
    assert not ip.is_ok((0.2, 0.1), None)
    assert ip.live_text((0.2, 0.1), None) == 'not seen'
    assert 'OK' in ip.live_text((0.2, 0.1), (0.21, 0.1))
    assert 'OK' not in ip.live_text((0.2, 0.1), (0.3, 0.1))


class Feed:
    def __init__(self, positions, presses):
        self.positions, self.presses = list(positions), list(presses)

    def sample(self):
        return self.positions.pop(0) if self.positions else None

    def enter(self):
        return self.presses.pop(0) if self.presses else None


def run_guide(positions, presses, stream=None):
    feed, log = Feed(positions, presses), []
    status, now = ip.guide((0.2, 0.1), feed.sample, feed.enter, ip.LiveLine(stream), log.append)
    return status, now, log


def test_enter_at_a_good_position_records_the_value_of_that_moment():
    status, now, log = run_guide([None, (0.3, 0.1), (0.21, 0.1), (0.2, 0.1)],
                                 [False, False, True])
    assert status == 'ok' and now == (0.21, 0.1) and log == []


def test_enter_outside_the_circle_writes_one_line_and_waits_on():
    status, now, log = run_guide([(0.3, 0.1), (0.3, 0.1), (0.2, 0.1)], [True, False, True])
    assert status == 'ok' and now == (0.2, 0.1)
    assert len(log) == 1 and log[0].startswith('not recorded: the sheet is 10.0 cm from the place')
    assert log[0].endswith('back 10.0 cm, left 0.0 cm')  # target x 0.2, sheet at x 0.3


def test_enter_when_not_seen_stops_and_the_end_of_the_input_stops():
    assert run_guide([None, None], [False, True])[:2] == ('not_seen', None)
    assert run_guide([(0.2, 0.1)], [False])[0] == 'eof'  # the input ended (a pipe)


def test_the_live_line_goes_to_the_terminal_only_and_not_to_the_log():
    stream = io.StringIO()
    status, _, log = run_guide([None, (0.3, 0.1), (0.2, 0.1)], [False, False, True], stream)
    assert status == 'ok' and log == []  # nothing for the log: only Enter writes
    text = stream.getvalue()
    assert text.count('\r') >= 4 and 'not seen' in text
    assert 'back 10.0 cm' in text and 'OK (press Enter)' in text
    assert '\n' not in text  # one line that is overwritten
    quiet = io.StringIO()
    ip.LiveLine(None).show('x')  # not a terminal: nothing is written
    assert quiet.getvalue() == ''


def test_the_live_line_blanks_the_end_of_a_shorter_text():
    stream = io.StringIO()
    live = ip.LiveLine(stream)
    live.show('abcdef')
    live.show('xy')
    assert stream.getvalue() == '\rabcdef\rxy    '


# ------------------------------------------------------------------------------ the tool

class Ctx:
    def __init__(self, paths, spots=2):
        self.paths = paths
        self.events = []
        self.extra = None
        self.args = type('A', (), {'spots': spots})()

        class Cam:
            def fetch_camera_extra(inner, timeout):
                return {'camera_info': S4_INFO}

        self.cam = Cam()
        self.chain = CHAIN

    def event(self, text):
        self.events.append(text)


def _state_file(tmp_path, camera_translation=S4_TRANSLATION):
    paths = au.session_paths(tmp_path)
    state = au.new_state('2026-11-25T00:00:00Z')
    state.update(dir=str(tmp_path), rough={'rotation': S4_ROTATION.tolist(),
                                           'translation': list(map(float, camera_translation))},
                 r_candidates=[{'q_deg': S4_Q_R, 'tip': S4_TIP, 'tag': S4_TAG, 'margin_deg': 5.0,
                                'incidence_deg': 30.0}], r_index=0, stage='coarse', coarse=[],
                 spots=[], r_obs=[])
    au.save_state(paths, state)
    return paths


def test_plan_prints_the_places_without_the_arm(tmp_path):
    tool = _tool()
    ctx = Ctx(_state_file(tmp_path))
    assert tool.cmd_plan(ctx, None) == tool.EXIT_OK
    assert len(ctx.events) == 2
    assert ctx.events[0].startswith('place ID 1 at x ') and '(1/2)' in ctx.events[0]
    assert ctx.events[1].startswith('place ID 1 at x ') and '(2/2)' in ctx.events[1]
    assert 'anywhere within 3 cm' in ctx.events[0]


def test_plan_with_no_place_stops_with_the_exit_of_a_refusal_and_one_line(tmp_path):
    tool = _tool()
    ctx = Ctx(_state_file(tmp_path, [0.4, 0.3, 4.0]))
    assert tool.cmd_plan(ctx, None) == tool.EXIT_STOP == 2
    assert len(ctx.events) == 1 and ctx.events[0].startswith('no place for ID 1: every one of')


def test_plan_needs_a_session_with_the_coarse_result(tmp_path, capsys):
    tool = _tool()
    ctx = Ctx(au.session_paths(tmp_path))
    assert tool.cmd_plan(ctx, None) == tool.EXIT_STOP
    assert 'refused' in capsys.readouterr().out


def test_the_tool_never_sends_the_live_line_to_the_event_log():
    tool = _tool()
    import inspect
    text = inspect.getsource(tool.cmd_id1)
    assert 'ip.LiveLine(tty)' in text
    assert 'ip.guide(target, sample, EnterReader(), live, ctx.event)' in text
    assert text.index('ip.guide(') < text.index('ctx.measure(ctx.id1')  # measured after Enter
    assert "ctx.event(f'Enter at x" in text


def test_the_enter_reader_does_not_wait_and_sees_the_end_of_the_input(monkeypatch):
    tool = _tool()
    read, w = __import__('os').pipe()
    monkeypatch.setattr(tool.sys, 'stdin', open(read, 'r'))  # a file object with fileno()
    reader = tool.EnterReader()
    assert reader() is False  # nothing typed: it does not wait
    __import__('os').write(w, b'ab')
    assert reader() is False  # no newline yet
    __import__('os').write(w, b'\n')
    assert reader() is True
    __import__('os').close(w)
    assert reader() is None  # the end of the input


def test_plan_without_r_index_is_one_line_and_exit_2_not_a_traceback(tmp_path, capsys):
    tool = _tool()
    paths = _state_file(tmp_path)
    state = au.load_state(paths)
    del state['r_index']
    au.save_state(paths, state)
    assert tool.cmd_plan(Ctx(paths), None) == tool.EXIT_STOP
    out = capsys.readouterr().out
    assert out.startswith('refused: choose R first') and out.count('\n') == 1


# ------------------------------------------------------------------------------ cmd_id1 end to end

FAKE_TAG_LINE = 'apriltag node (read from the node, same as tags.yaml): a fake line'


class FakeCam:
    """A camera node: poll() gives the frames of ID 1 for the scripted positions (base_link)."""

    def __init__(self, tool, script):
        self.tool, self.script, self.polls, self.tag = tool, list(script), 0, None

    def fetch_camera_extra(self, timeout):
        return {'camera_info': S4_INFO}

    def fetch_exposure(self, timeout):
        return {'rgb_camera.exposure': 166}, ''

    def fetch_tag_node(self, tags, timeout):
        return '', {'tag.sizes': [0.059598]}, FAKE_TAG_LINE

    def select_tag(self, tag_id, frame):
        self.tag = tag_id

    def poll(self, seconds):
        self.polls += 1
        where = self.script.pop(0) if self.script else None
        if where is None:
            return {}, {}
        camera = S4_ROTATION.T @ (np.array([where[0], where[1], 0.0004]) - S4_TRANSLATION)
        return ({1000 + i: 50.0 for i in range(5)},
                {1000 + i: (tuple(camera), (0.0, 0.0, 0.0, 1.0)) for i in range(5)})


class Window:
    def __init__(self, camera):
        self.position, self.normal = np.asarray(camera, dtype=float), np.array([0.0, 0.0, 1.0])


class IdCtx(Ctx):
    """The context of cmd_id1 with a fake arm at R, a fake camera and a measure() that scripts."""

    def __init__(self, tool, paths, script, measured_at, spot=1, r_check_only=False):
        super().__init__(paths)
        self.args = type('A', (), {'spot': spot, 'r_check_only': r_check_only})()
        self.cam = FakeCam(tool, script)
        self.tags, self.id1 = None, 1
        self.frames = {0: 'tag36h11:0', 1: 'tag36h11:1'}
        self.mount = type('M', (), {'tag_id': 0, 'offset': None})()
        self.measured_at, self.written = measured_at, []

    def joints(self):
        return np.radians(S4_Q_R)

    def measure(self, tag_id, frames):
        return types.SimpleNamespace(tag=tag_id, q_mean=np.radians(S4_Q_R))

    def seen(self, found, tag_id=None):
        return True

    def camera_of(self, found):
        if found.tag == 1:
            return [float(v) for v in S4_ROTATION.T @ (
                np.array([self.measured_at[0], self.measured_at[1], 0.0004]) - S4_TRANSLATION)]
        return [0.0, 0.0, 0.7]

    def write(self, csv_key, tag_id, label, found, frames):
        self.written.append((csv_key, label))


def run_id1(tool, monkeypatch, tmp_path, script, presses, measured_at=(0.30, -0.03), **kwargs):
    ctx = IdCtx(tool, _state_file(tmp_path), script, measured_at, **kwargs)
    presses = list(presses)
    monkeypatch.setattr(tool, 'EnterReader', lambda: (lambda: presses.pop(0) if presses else None))
    monkeypatch.setattr(tool, 'open_tty', lambda: None)

    return ctx, tool.cmd_id1(ctx, None)


def test_id1_r_check_only_ends_before_any_guidance(monkeypatch, tmp_path):
    tool = _tool()
    ctx, code = run_id1(tool, monkeypatch, tmp_path, [(0.3, -0.03)], [True], r_check_only=True)
    assert code == tool.EXIT_OK and ctx.cam.polls == 0 and ctx.written == []
    assert not any('place ID 1' in e for e in ctx.events)


def test_id1_defines_rotation_and_translation_before_the_sample_function(monkeypatch, tmp_path):
    tool = _tool()
    # the sample() of cmd_id1 uses them: a value that is seen goes through (no NameError)
    ctx, code = run_id1(tool, monkeypatch, tmp_path, [(0.30, -0.03)], [True])
    assert code == tool.EXIT_OK, ctx.events
    assert ctx.cam.polls == 1 and ctx.cam.tag == 1


def test_id1_follows_the_sheet_and_records_after_an_enter_inside_the_circle(monkeypatch, tmp_path):
    tool = _tool()
    script = [None, (0.34, -0.03), (0.31, -0.03)]  # not seen, 4 cm off, then 1 cm off
    ctx, code = run_id1(tool, monkeypatch, tmp_path, script, [False, False, True],
                        measured_at=(0.312, -0.028))
    assert code == tool.EXIT_OK, ctx.events
    assert ctx.cam.polls == 3
    placed = [e for e in ctx.events if e.startswith('place ID 1 at')]
    assert placed[0].startswith('place ID 1 at x 0.300 y -0.030 (1/2)')
    assert any(e.startswith('ID 1 recorded value (the mean of the frames after Enter): ')
               and 'from the place' in e and 'the live line at Enter said x 0.310' in e
               for e in ctx.events)
    assert ctx.written == [('id1', 'S1'), ('id0', 'R1')]


def test_id1_records_even_if_the_measured_value_is_outside_the_circle(monkeypatch, tmp_path):
    tool = _tool()
    ctx, code = run_id1(tool, monkeypatch, tmp_path, [(0.30, -0.03)], [True],
                        measured_at=(0.345, -0.03))  # the mean is 4.5 cm off the place
    line = next(e for e in ctx.events if e.startswith('ID 1 recorded value'))
    assert '4.5 cm from the place' in line and 'Recorded in any case' in line
    assert ctx.written and all('STOP' not in e for e in ctx.events)
    assert code in (tool.EXIT_OK, tool.EXIT_STOP)  # a warning of the old kind may still stop it


def test_id1_enter_outside_the_circle_is_not_recorded_and_goes_on(monkeypatch, tmp_path):
    tool = _tool()
    ctx, code = run_id1(tool, monkeypatch, tmp_path, [(0.40, -0.03), (0.30, -0.03)],
                        [True, True])
    assert code == tool.EXIT_OK and ctx.cam.polls == 2
    assert sum(e.startswith('not recorded: the sheet is') for e in ctx.events) == 1


def test_id1_enter_when_not_seen_is_exit_3_and_writes_nothing(monkeypatch, tmp_path):
    tool = _tool()
    ctx, code = run_id1(tool, monkeypatch, tmp_path, [None], [True])
    assert code == tool.EXIT_NOT_SEEN and ctx.written == []
    assert ctx.events[-1] == 'ID 1 is not seen at Enter: nothing was written'


def test_id1_the_end_of_the_input_is_exit_2_and_writes_nothing(monkeypatch, tmp_path):
    tool = _tool()
    ctx, code = run_id1(tool, monkeypatch, tmp_path, [(0.30, -0.03)], [])  # None: input ended
    assert code == tool.EXIT_STOP and ctx.written == []
    assert ctx.events[-1].startswith('the input ended before Enter')


def test_id1_with_no_place_stops_before_the_guidance(monkeypatch, tmp_path):
    tool = _tool()
    ctx = IdCtx(tool, _state_file(tmp_path, [0.4, 0.3, 4.0]), [(0.3, 0.0)], (0.3, 0.0))
    monkeypatch.setattr(tool, 'open_tty', lambda: None)
    assert tool.cmd_id1(ctx, None) == tool.EXIT_STOP
    assert ctx.cam.polls == 0 and ctx.events[-1].startswith('no place for ID 1: every one of')


def test_the_words_after_enter_say_the_way_to_the_place_and_not_a_place():
    # S5 (2026-11-25): the place y -0.120, the sheet y -0.135: the sheet has to go left 1.5 cm
    assert ip.direction_text((0.170, -0.120), (0.175, -0.135)) == 'back 0.5 cm, left 1.5 cm'
    feed, log = Feed([(0.175, -0.135), (0.170, -0.120)], [True, True]), []
    status, _ = ip.guide((0.170, -0.120), feed.sample, feed.enter, ip.LiveLine(None), log.append,
                         radius=0.01)
    assert status == 'ok' and log == [
        'not recorded: the sheet is 1.6 cm from the place (over 1 cm); to reach the place: '
        'back 0.5 cm, left 1.5 cm']
    text = (ROOT / 'tools' / 'camera_auto_run.py').read_text(encoding='utf-8')
    assert 'from the place)' not in text
    assert text.count('to reach the place: ') == 2
