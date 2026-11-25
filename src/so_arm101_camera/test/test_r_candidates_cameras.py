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
The R candidates of the 16 cameras of the gate study, before and after the ik_move narrowing.

Counts the candidates of R (view margin 3 deg or more, TCP z 0.12 m or more, incidence 35 deg or
less) with and without the condition "one ik_move from T" (auto_session.r_options). The camera
pose is the true one and also one that is off by 3 cm and 3 deg (a rough fit). No ROS, no arm.
"""

import math
from pathlib import Path

import numpy as np
import yaml
from so_arm101_camera import auto_session as au
from so_arm101_camera import pose_selection as ps
from test_joint_offsets import camera_at, CHAIN, OFFSET

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'camera_extrinsics.yaml'
ROUGH_SHIFT_M = (0.03, -0.03, 0.02)
ROUGH_ANGLE_DEG = 3.0


def _quat_matrix(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def home_camera():
    data = yaml.safe_load(CONFIG.read_text())
    r_link = _quat_matrix(data['quaternion_xyzw'])
    r_optical_in_link = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
    return np.array(data['translation_m'], dtype=float), r_link @ r_optical_in_link


def cameras():
    out = []
    for x, z in ((0.50, 0.35), (0.65, 0.45), (0.80, 0.60)):
        for y in (-0.30, -0.15, 0.0, 0.15, 0.30):
            out.append((f'x{x:.2f} y{y:+.2f} z{z:.2f}',) + camera_at(x, y, z))
    out.append(('home (C3-b)',) + home_camera())
    return out


def rough(t, r):
    a = math.radians(ROUGH_ANGLE_DEG)
    rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    return t + np.array(ROUGH_SHIFT_M), rz @ r


_R_POOL = []


def r_pool():
    """Return the grid, built once and cut to the candidates that can be R by height."""
    if not _R_POOL:
        cands = ps.build_candidates(CHAIN, OFFSET)
        keep = np.where(cands.tip[:, 2] >= max(ps.TCP_Z_MIN, ps.R_TCP_Z_MIN))[0]
        _R_POOL.append(ps.Candidates(q=cands.q[keep], pitch_deg=cands.pitch_deg[keep],
                                     tip=cands.tip[keep], tag=cands.tag[keep],
                                     normal=cands.normal[keep]))
    return _R_POOL[0]


def counts(t, r, nominal=True):
    """Return (before, after): the rule of auto_session.r_options without and with the move."""
    cands = r_pool()
    margin, incidence = ps.view_margins(cands.tag, cands.normal, t, r)
    index = ps.r_candidates(cands, margin, incidence)
    start = np.radians(np.asarray(au.T_Q_DEG, dtype=float))
    after = 0
    for i in index:
        q = np.radians(np.round(np.degrees(cands.q[i]) / au.R_ROUND_DEG) * au.R_ROUND_DEG)
        after += bool(ps.leg_ok(start, q, nominal=nominal)
                      and ps.leg_ok(q, start, nominal=nominal))
    return len(index), after


def test_the_pool_count_equals_r_options_for_the_home_camera():
    t, r = home_camera()
    assert counts(t, r, nominal=False)[1] == len(au.r_options(CHAIN, OFFSET, t, r))


def test_r_candidate_counts_before_and_after_the_ik_move_narrowing(capsys):
    # the nominal start (the narrowing of S2); the box of the start shift is the test above
    rows = []
    for name, t, r in cameras():
        b1, a1 = counts(t, r)
        tr, rr = rough(t, r)
        b2, a2 = counts(tr, rr)
        dist = float(np.linalg.norm(t - np.array(ps.WORK_CENTER)))
        rows.append((name, dist, b1, a1, b2, a2))
    with capsys.disabled():
        print('\ncamera                 dist[m]  true:before after   rough:before after')
        for name, dist, b1, a1, b2, a2 in rows:
            print(f'{name:22s} {dist:6.2f}   {b1:11d} {a1:5d}   {b2:12d} {a2:5d}')
    assert len(rows) == 16
    assert all(a <= b for _, _, b, a, _, _ in rows)
    assert all(a <= b for _, _, _, _, b, a in rows)


def test_the_home_camera_meets_every_condition_of_the_procedure():
    """Decision J': distance 63-82 cm, height 45 cm or more, the work area in the view."""
    t, r = home_camera()
    assert ps.camera_warnings(t) == []
    distance = float(np.linalg.norm(t - np.array(ps.WORK_CENTER)))
    assert ps.CAMERA_MIN_DISTANCE_M <= distance <= ps.CAMERA_MAX_DISTANCE_M
    assert t[2] >= ps.CAMERA_MIN_HEIGHT_M
    for x, y in ((0.22, 0.0), (0.35, 0.0), (0.14, 0.15), (0.14, -0.15), (0.35, 0.15)):
        p = (np.array([x, y, 0.10]) - t) @ r
        assert p[2] > 0.3
        assert math.degrees(math.atan2(abs(p[0]), p[2])) <= ps.FOV_H_DEG
        assert math.degrees(math.atan2(abs(p[1]), p[2])) <= ps.FOV_V_DEG
