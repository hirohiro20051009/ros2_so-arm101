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
The apparent r_drift when the camera did not move and the two R observations differ in joints.

Decision L': two observations at R may differ by up to jo.R_Q_MAX_RAD (0.0075 rad; 0.06 rad was
tried and gave 7.2 mm, so decision L was cancelled) per joint. The forward kinematics
that r_drift subtracts is then wrong by the errors of the model: the zero-offset errors of the
three joints (+-3 deg), the rotation of the rough extrinsics (+-2 deg per axis) and the tag offset
(+-2 mm per axis). The worst apparent drift over all the corners of these errors and of the joint
differences (-limit, 0, +limit per joint) is computed for the R candidates of the home camera
(C3-b). No ROS, no arm.
"""

import itertools
import math

import numpy as np
from so_arm101_camera import auto_session as au
from so_arm101_camera import joint_offsets as jo
from test_joint_offsets import CHAIN, OFFSET
from test_r_candidates_cameras import home_camera

JOINT_DIFF_RAD = 0.0075  # decision L': jo.R_Q_MAX_RAD (about 5 encoder steps)
DELTA_DEG = 3.0  # shoulder_lift, elbow_flex, wrist_flex
ROTATION_DEG = 2.0  # per axis
OFFSET_ERROR_M = 0.002  # per axis
DELTA_JOINTS = (1, 2, 3)
CANDIDATES = 4  # the candidates the tool tries (auto_session.R_TRY_MAX)
LIMIT_M = 0.001  # decision L': half of R_DRIFT_MAX_M (2 mm)


def _rotation(vector):
    angle = float(np.linalg.norm(vector))
    if angle == 0.0:
        return np.eye(3)
    x, y, z = np.asarray(vector) / angle
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(angle) * k + (1.0 - math.cos(angle)) * (k @ k)


def worst_apparent_drift(q_r, rotation, limits=(JOINT_DIFF_RAD,) * 5):
    """
    Return (worst drift [m], description of the corner) for the pose q_r [rad].

    limits: the largest joint difference of every joint (the corners are -limit, 0, +limit).
    """
    signs3 = list(itertools.product((-1.0, 1.0), repeat=3))
    offsets = [np.asarray(OFFSET) + OFFSET_ERROR_M * np.array(s) for s in signs3]
    rot_true = [_rotation(np.radians(ROTATION_DEG) * np.array(s)) @ rotation for s in signs3]
    p1m, r1m = (np.asarray(v, dtype=float) for v in CHAIN.fk(q_r))
    tag1m = p1m + r1m @ np.asarray(OFFSET)
    worst, where = 0.0, ''
    for dq in itertools.product(*[(-lim, 0.0, lim) for lim in limits]):
        q2 = q_r + np.array(dq)
        p2m, r2m = (np.asarray(v, dtype=float) for v in CHAIN.fk(q2))
        explained = rotation.T @ (p2m + r2m @ np.asarray(OFFSET) - tag1m)
        for ds in signs3:
            delta = np.zeros(5)
            delta[list(DELTA_JOINTS)] = np.radians(DELTA_DEG) * np.array(ds)
            p1, r1 = (np.asarray(v, dtype=float) for v in CHAIN.fk(q_r + delta))
            p2, r2 = (np.asarray(v, dtype=float) for v in CHAIN.fk(q2 + delta))
            for oi, off in enumerate(offsets):
                moved = (p2 + r2 @ off) - (p1 + r1 @ off)
                for ri, rt in enumerate(rot_true):
                    drift = float(np.linalg.norm(rt.T @ moved - explained))
                    if drift > worst:
                        worst = drift
                        where = f'dq {np.round(dq, 2).tolist()} delta signs {ds} ' \
                                f'offset signs {signs3[oi]} rotation signs {signs3[ri]}'
    return worst, where


def test_the_apparent_r_drift_for_a_joint_difference_of_r_q_max_rad(capsys):
    t, r = home_camera()
    options = au.r_options(CHAIN, OFFSET, t, r)[:CANDIDATES]
    assert len(options) == CANDIDATES
    results = []
    for option in options:
        results.append(worst_apparent_drift(np.radians(option['q_deg']), r)
                       + (option['q_deg'],))
    with capsys.disabled():
        print()
        for worst, where, q_deg in results:
            print(f'R {q_deg}: worst apparent drift {worst * 1000:.3f} mm ({where})')
    # the largest differences of 28 real arrivals, scaled so that the largest one (elbow) is the
    # tolerance: the shape of the real differences, no assert (information for the report)
    real = np.array((0.009, 0.027, 0.047, 0.018, 0.009))
    seen = tuple(float(v) for v in real * (JOINT_DIFF_RAD / real.max()))
    with capsys.disabled():
        for option in options:
            w, where = worst_apparent_drift(np.radians(option['q_deg']), r, seen)
            print(f'R {option["q_deg"]}: with the differences seen on the arm {seen}: '
                  f'{w * 1000:.3f} mm ({where})')
    worst = max(w for w, _, _ in results)
    assert worst <= LIMIT_M, f'{worst * 1000:.3f} mm'
    assert jo.R_DRIFT_MAX_M == 0.002
    assert jo.R_Q_MAX_RAD == JOINT_DIFF_RAD, 'the tolerance of r_drift is not the one tested'
