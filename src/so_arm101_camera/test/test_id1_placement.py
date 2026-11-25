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
    assert ip.INCIDENCE_MAX_DEG == _tool().ID1_INCIDENCE_MAX_DEG == 50.0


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
                                'incidence_deg': 30.0}], r_index=0, stage='coarse', coarse=[])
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
    assert text.index('ip.guide(') < text.index('ctx.measure(ID1_TAG')  # measured after Enter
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
