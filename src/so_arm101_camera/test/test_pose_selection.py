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

"""Tests of pose_selection.py: candidates, view margins, rough extrinsics, ID 1 warnings."""

import math

import numpy as np
import pytest
from so_arm101_camera import joint_offsets as jo
from so_arm101_camera import pose_selection as ps
from so_arm101_camera import tag_mount as tm
from test_joint_offsets import (camera_at, camera_of, CHAIN, DELTA, OFFSET, small_candidates,
                                SPOTS, world)

VENUE = [(x, y, z) for (x, z) in ((0.5, 0.35), (0.65, 0.45), (0.8, 0.6))
         for y in (-0.3, -0.15, 0.0, 0.15, 0.3)]
LOOK_AHEAD = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])  # looks along +x


def tiny(tip, tag, normal=None, pitch=30.0, q=None):
    n = len(tip)
    return ps.Candidates(
        np.zeros((n, 5)) if q is None else np.asarray(q, dtype=float),
        np.full(n, pitch) if np.isscalar(pitch) else np.asarray(pitch, dtype=float),
        np.asarray(tip, dtype=float), np.asarray(tag, dtype=float),
        np.tile([-1.0, 0.0, 0.0], (n, 1)) if normal is None else np.asarray(normal, dtype=float))


# ----------------------------------------------------------------------------- the fixed set

def test_the_fixed_coarse_candidates_are_within_the_limits_and_the_ik_move_limits():
    q = ps.coarse_poses()
    lower, upper = CHAIN.joint_limits()
    assert q.shape == (8, 5)
    assert np.all(q >= lower - 1e-9) and np.all(q <= upper + 1e-9)
    t_pose = np.radians(ps.T_POSE_DEG)
    for row in q:
        assert ps.leg_ok(t_pose, row, nominal=True), np.degrees(row)
    cands = ps.candidates_from_q(CHAIN, OFFSET, q)
    assert np.all(cands.tip[:, 2] >= 0.115)  # 0.12 m in the study; angles rounded to 0.1 deg


@pytest.mark.parametrize('cam', VENUE)
def test_the_fixed_coarse_candidates_are_in_view_of_every_assumed_venue_camera(cam):
    t, r = camera_at(*cam)
    cands = ps.candidates_from_q(CHAIN, OFFSET, ps.coarse_poses())
    seen = ps.in_view(cands.tag, cands.normal, t, r, fov_h=ps.FOV_H_DEG + 1.0,
                      fov_v=ps.FOV_V_DEG + 1.0)
    assert seen.all()


def test_leg_ok_runs_the_checks_of_ik_move_and_the_nominal_one_is_looser():
    t_pose = np.radians(ps.T_POSE_DEG)
    # S5 (2026-11-25): T -> R of the first candidate: 147.8 mm planned, 152.1 mm measured
    r1 = np.radians([-28.6, -25.7, 19.4, 56.3, 0.0])
    assert ps.leg_ok(t_pose, r1, nominal=True)
    assert not ps.leg_ok(t_pose, r1)
    assert [code for code, _ in ps.leg_problems(t_pose, r1)] == ['MOVE_TIP_TOO_FAR']
    # the candidate of S4 (138.0 mm planned): passes at every corner
    assert ps.leg_ok(t_pose, np.radians([-22.9, -25.7, 19.4, 56.3, 0.0]))
    far = t_pose + [0.0, 0.0, 0.0, -1.02, 0.0]  # a joint move over 1.0 rad
    assert 'MOVE_JOINT_TOO_FAR' in [code for code, _ in ps.leg_problems(t_pose, far)]


def test_the_start_shift_is_a_box_with_zero_in_it_and_has_33_starts():
    low, high = np.array(ps.START_OFFSET_MIN_RAD), np.array(ps.START_OFFSET_MAX_RAD)
    assert np.all(low <= 0.0) and np.all(high >= 0.0) and np.all(low <= high)
    shifts = ps.start_offsets()
    assert len(shifts) == 33 and not shifts[0].any()
    assert np.allclose(np.min(shifts, axis=0), low) and np.allclose(np.max(shifts, axis=0), high)
    assert max(np.max(np.abs(low)), np.max(high)) < 0.06  # the tolerance of an arrival


def test_the_planning_calls_the_functions_of_ik_move(monkeypatch):
    seen = []
    for name in ('goal_checks', 'start_checks', 'check_path'):
        original = getattr(ps.ik_move, name)

        def spy(*args, _name=name, _original=original, **kwargs):
            seen.append(_name)
            return _original(*args, **kwargs)

        monkeypatch.setattr(ps.ik_move, name, spy)
    ps._problems.cache_clear()  # pylint: disable=protected-access
    t_pose = np.radians(ps.T_POSE_DEG)
    ps.leg_ok(t_pose, np.radians([-22.9, -25.7, 19.4, 56.3, 0.0]))
    assert {'goal_checks', 'start_checks', 'check_path'} <= set(seen)
    assert seen.count('goal_checks') >= 33  # once for every shifted start
    ps._problems.cache_clear()  # pylint: disable=protected-access


def test_the_limits_of_ik_move_are_not_copied_into_the_planning():
    assert not hasattr(ps, 'IK_MOVE_TIP_MAX_M') and not hasattr(ps, 'IK_MOVE_JOINT_MAX_RAD')
    assert not hasattr(ps, 'within_ik_move')


def test_a_via_is_the_first_fraction_of_the_way_that_passes():
    t_pose = np.radians(ps.T_POSE_DEG)
    r1 = np.radians([-28.6, -25.7, 19.4, 56.3, 0.0])
    via = ps.via_between(t_pose, r1)
    assert via is not None
    assert np.allclose(via, t_pose + (r1 - t_pose) * 0.5)  # the first fraction already passes
    assert ps.leg_ok(t_pose, via) and ps.leg_ok(via, r1)
    assert ps.connectable(t_pose, r1)


# ----------------------------------------------------------------------------- the candidates

def test_build_candidates_has_consistent_positions_and_pitch_classes():
    cands = small_candidates()
    assert len(cands) > 100
    assert set(cands.pitch_deg) <= {30.0, 40.0, 50.0, 60.0}
    assert np.all(cands.tip[:, 2] >= 0.05) and np.all(cands.tag[:, 2] >= 0.08)
    assert np.allclose(np.linalg.norm(cands.normal, axis=1), 1.0)
    for i in (0, len(cands) // 2, len(cands) - 1):
        q = cands.q[i]
        assert np.allclose(cands.tag[i], tm.fk_tag(CHAIN, q, OFFSET))
        assert (q[1] + q[2] + q[3]) * 180.0 / math.pi == pytest.approx(cands.pitch_deg[i])
        assert q[4] == 0.0


# ----------------------------------------------------------------------------- the view margin

def test_a_tag_straight_ahead_has_the_margin_of_the_perturbation_only():
    tag = np.array([[0.7, 0.0, 0.0]])
    normal = np.array([[-1.0, 0.0, 0.0]])
    t = np.zeros(3)
    margin, incidence = ps.view_margins(tag, normal, t, LOOK_AHEAD)
    # the vertical limit 18.9 deg less (5 deg of rotation + atan(0.05 / 0.7) = 4.1 deg of shift)
    assert 9.4 < margin[0] < 10.2
    assert incidence[0] == pytest.approx(0.0)
    plain, _ = ps.view_margins(tag, normal, t, LOOK_AHEAD, perts=[(np.zeros(3), np.eye(3))])
    assert plain[0] == pytest.approx(ps.FOV_V_DEG)


def test_the_view_tests():
    t, r = np.zeros(3), LOOK_AHEAD
    normal = np.tile([-1.0, 0.0, 0.0], (4, 1))
    tags = np.array([[0.7, 0.0, 0.0], [-0.7, 0.0, 0.0], [0.7, 0.0, 0.4], [0.2, 0.0, 0.0]])
    # the second is behind the camera, the third too high, the fourth too near
    assert list(ps.in_view(tags, normal, t, r)) == [True, False, False, False]
    side = np.tile([0.0, -1.0, 0.0], (1, 1))  # the tag faces sideways: incidence 90 deg
    assert not ps.in_view(tags[:1], side, t, r)[0]
    assert ps.incidence_deg(tags[0], normal[0], t)[0] == pytest.approx(0.0)


def test_a_tag_behind_the_camera_has_a_very_negative_margin():
    margin, _ = ps.view_margins(np.array([[-0.7, 0.0, 0.0]]), np.array([[1.0, 0.0, 0.0]]),
                                np.zeros(3), LOOK_AHEAD)
    assert margin[0] < -1e6


def test_there_are_189_perturbations():
    assert len(ps.perturbations()) == 189


# ----------------------------------------------------------------------------- valid, R, spots

def test_valid_mask_applies_the_floor_the_margin_and_the_spots():
    tip = [[0.2, 0.0, 0.057], [0.2, 0.0, 0.058], [0.2, 0.0, 0.07], [0.3, 0.0, 0.07]]
    tag = [[0.2, 0.5, 0.2]] * 4
    cands = tiny(tip, tag)
    margin = [10.0, 10.0, 2.99, 10.0]
    assert list(ps.valid_mask(cands, margin)) == [False, True, False, True]
    assert list(ps.valid_mask(cands, [10.0, 10.0, 3.0, 10.0])) == [False, True, True, True]
    # a spot 0.089 m from the fourth TCP removes it; 0.091 m does not
    assert list(ps.valid_mask(cands, [10.0] * 4, spots=[(0.3 + 0.089, 0.0)])) == [
        False, True, True, False]
    assert list(ps.valid_mask(cands, [10.0] * 4, spots=[(0.3 + 0.091, 0.0)])) == [
        False, True, True, True]


def test_horizontal_ok_uses_both_the_tcp_and_the_tag_centre():
    cands = tiny([[0.2, 0.0, 0.1]], [[0.2, 0.5, 0.2]])
    assert not ps.horizontal_ok(cands, [(0.2 + 0.0899, 0.0)])[0]
    assert ps.horizontal_ok(cands, [(0.2 + 0.0901, 0.0)])[0]
    assert not ps.horizontal_ok(cands, [(0.2, 0.5 - 0.0899)])[0]
    assert ps.horizontal_ok(cands, [(0.2, 0.5 - 0.0901)])[0]


def test_r_candidates_are_ordered_by_margin_and_filtered():
    tip = [[0.2, 0.0, 0.11], [0.2, 0.0, 0.12], [0.2, 0.0, 0.13], [0.2, 0.0, 0.14],
           [0.2, 0.0, 0.15], [0.2, 0.0, 0.16]]
    cands = tiny(tip, [[0.2, 0.5, 0.2]] * 6)
    margin = [9.0, 5.0, 7.5, 2.9, 8.0, 6.0]
    incidence = [10.0, 10.0, 10.0, 10.0, 35.1, 35.0]
    # index 0: too low, 3: margin under 3, 4: incidence over 35 -> 2 (7.5), 5 (6.0), 1 (5.0)
    assert ps.r_candidates(cands, margin, incidence) == [2, 5, 1]


# ----------------------------------------------------------------------------- rough extrinsics

def test_rough_extrinsics_recover_an_exact_camera_from_3_and_from_4_points():
    t, r = camera_at(0.8, 0.15, 0.6)
    q = ps.coarse_poses()
    cands = ps.candidates_from_q(CHAIN, OFFSET, q)
    for n in (3, 4):
        cam = [camera_of(q[k], t, r, delta={}) for k in range(n)]
        rot, trans = ps.rough_extrinsics(cam, cands.tag[:n])
        assert np.allclose(rot, r, atol=1e-9) and np.allclose(trans, t, atol=1e-9)


def test_rough_extrinsics_refuse_fewer_than_3_points_and_a_line():
    with pytest.raises(ValueError):
        ps.rough_extrinsics([[0.0, 0.0, 0.5], [0.1, 0.0, 0.5]], [[0.2, 0.0, 0.1], [0.3, 0.0, 0.1]])
    line = [[0.0, 0.0, 0.5 + 0.1 * k] for k in range(4)]
    with pytest.raises(ValueError):
        ps.rough_extrinsics(line, [[0.2, 0.0, 0.1 + 0.05 * k] for k in range(4)])


@pytest.mark.parametrize('cam', [(0.8, -0.3, 0.6), (0.8, 0.0, 0.6), (0.8, 0.3, 0.6),
                                 (0.65, -0.3, 0.45), (0.65, 0.3, 0.45)])
def test_the_rough_extrinsics_of_the_first_4_fixed_points_are_inside_the_design_window(cam):
    # 0.895 mm of noise per axis and the zero offsets wrong by +2, -2, +3 deg (lift, elbow, wrist).
    # This only guards against a gross error: the design window is 5 cm and 5 deg, and the
    # distribution of the error (95 % point) is measured by the offline study
    # (9609c35:docs/inventory.md).
    t, r = camera_at(*cam)
    q = ps.coarse_poses()[:4]
    tags = ps.candidates_from_q(CHAIN, OFFSET, q).tag
    for seed in range(8):
        rng = np.random.default_rng(seed)
        cam_points = [camera_of(row, t, r, DELTA, jo.SIGMA_POINT_M, rng) for row in q]
        rot, trans = ps.rough_extrinsics(cam_points, tags)
        angle = math.degrees(math.acos(np.clip((np.trace(rot @ r.T) - 1) / 2, -1, 1)))
        assert np.linalg.norm(trans - t) < 0.08, (cam, seed)
        assert angle < 8.0, (cam, seed)


# ----------------------------------------------------------------------------- the camera

def test_the_camera_distance_and_height_warnings_at_their_limits():
    centre = np.array(ps.WORK_CENTER)

    def at(distance, height):
        horizontal = math.sqrt(distance ** 2 - (height - centre[2]) ** 2)
        return centre + np.array([horizontal, 0.0, 0.0]) + np.array([0.0, 0.0, height - centre[2]])

    def names(t):
        return [n for n, _ in ps.camera_warnings(t)]

    assert (ps.CAMERA_MIN_DISTANCE_M, ps.CAMERA_MAX_DISTANCE_M) == (0.63, 0.82)  # decision J'
    assert names(at(0.631, 0.451)) == []
    assert names(at(0.629, 0.451)) == ['CAMERA_TOO_CLOSE']
    assert names(at(0.61, 0.451)) == ['CAMERA_TOO_CLOSE']  # was fine with the old limit 0.6 m
    assert names(at(0.819, 0.451)) == []
    assert names(at(0.821, 0.451)) == ['CAMERA_TOO_FAR']
    assert names(at(0.8, 0.449)) == ['CAMERA_TOO_LOW']
    assert names(at(0.55, 0.40)) == ['CAMERA_TOO_CLOSE', 'CAMERA_TOO_LOW']
    assert names(at(0.9, 0.40)) == ['CAMERA_TOO_FAR', 'CAMERA_TOO_LOW']
    assert names(np.array([0.8, 0.0, 0.6])) == []  # the example venue camera (0.77 m)


def test_the_too_far_warning_says_that_it_was_not_checked_and_does_not_stop():
    text = dict(ps.camera_warnings(np.array([1.0, 0.0, 0.6])))['CAMERA_TOO_FAR']
    assert 'farther than the range that was checked (up to 0.82 m)' in text
    assert 'have not been checked' in text


# ----------------------------------------------------------------------------- ID 1 warnings

R_TIP = (0.267, 0.096, 0.126)
R_TAG = (0.767, 0.096, 0.191)  # far on purpose: only the TCP matters in the boundary tests
FAR_TIP = (0.9, 0.9, 0.1)  # an R that is far from every spot
FAR_TAG = (0.9, 0.9, 0.2)


def names_of(spots, shadowed=None, tip=R_TIP, tag=R_TAG):
    return [n for n, _ in ps.id1_warnings(spots, tip, tag, shadowed)]


def test_two_good_spots_give_no_warning():
    assert names_of([(0.14, -0.1), (0.35, -0.1)]) == []


def test_near_r_at_the_boundary():
    assert 'NEAR_R' in names_of([(0.267, 0.096 + 0.0899), (0.35, -0.2)])
    assert 'NEAR_R' not in names_of([(0.267, 0.096 + 0.0901), (0.14, -0.2)])
    # the tag centre counts too
    assert 'NEAR_R' in names_of([(0.14, -0.1), (0.767, 0.096 + 0.0899)])


def test_a_shadowed_spot_is_reported_with_its_number():
    out = ps.id1_warnings([(0.14, -0.1), (0.35, -0.1)], R_TIP, R_TAG, [False, True])
    assert [n for n, _ in out] == ['IN_SHADOW'] and 'spot 2' in out[0][1]


def test_spots_close_at_the_boundary():
    # x differs by 0.1 (no depth warning); the distance is 0.149 or 0.151 m
    near = (0.24, -0.1 + math.sqrt(0.149 ** 2 - 0.1 ** 2))
    far = (0.24, -0.1 + math.sqrt(0.151 ** 2 - 0.1 ** 2))
    assert names_of([(0.14, -0.1), near], tip=FAR_TIP, tag=FAR_TAG) == ['SPOTS_CLOSE']
    assert names_of([(0.14, -0.1), far], tip=FAR_TIP, tag=FAR_TAG) == []


def test_depth_difference_at_the_boundary():
    assert names_of([(0.14, -0.2), (0.14 + 0.079, 0.0)]) == ['DEPTH_DIFF_SMALL']
    assert names_of([(0.14, -0.2), (0.14 + 0.081, 0.0)]) == []


def test_too_near_the_base_at_the_boundary():
    assert names_of([(0.1399, -0.1), (0.35, -0.1)]) == ['TOO_NEAR_BASE']
    assert names_of([(0.14, -0.1), (0.35, -0.1)]) == []
    assert names_of([(0.2, -0.1), (0.1399, -0.1)]).count('TOO_NEAR_BASE') == 1


def test_the_warning_names_are_the_five_of_the_plan():
    spots = [(0.1, 0.0), (0.12, 0.05)]  # base, close, depth
    out = ps.id1_warnings(spots, (0.1, 0.0, 0.1), (0.1, 0.0, 0.2), [True, False])
    assert {n for n, _ in out} == {'NEAR_R', 'IN_SHADOW', 'SPOTS_CLOSE', 'DEPTH_DIFF_SMALL',
                                   'TOO_NEAR_BASE'}


def test_the_shadow_of_a_vertical_link():
    polyline = np.array([[0.3, 0.0, 0.0], [0.3, 0.0, 0.5]])
    camera = np.array([1.0, 0.0, 0.3])
    behind = ps.in_shadow([[-0.1, 0.0, 0.3], [-0.1, 0.5, 0.3]], camera, polyline)
    assert list(behind) == [True, False]


# ----------------------------------------------------------------------------- the selection

def synthetic():
    q = np.zeros((6, 5))
    q[:, 1] = 0.3 * np.arange(6)
    q[4] = q[0]  # the same pose as index 0: only one of them can be taken
    cands = tiny(np.zeros((6, 3)), np.zeros((6, 3)), pitch=[30, 30, 40, 40, 30, 40], q=q)
    gain = np.array([5.0, 4.0, 9.0, 8.0, 7.0, 1.0])
    blocks = np.zeros((6, 9, 9))
    for i, g in enumerate(gain):
        blocks[i, 6:, 6:] = g * np.eye(3)
    return cands, blocks


def test_greedy_select_alternates_the_pitch_class_and_takes_the_best_of_each():
    cands, blocks = synthetic()
    out = ps.greedy_select(cands, blocks, np.eye(9), np.ones(6, bool), lambda i: True)
    # class 30: best gain 7 (index 4); class 40: 9; class 30: index 1 (index 0 is the same pose)
    assert out.chosen == [4, 2, 1, 3, 5]
    assert out.tried == out.chosen
    assert np.allclose(out.info, np.eye(9) + sum(blocks[i] for i in out.chosen))


def test_greedy_select_skips_a_pose_that_was_not_detected_and_does_not_retry_it():
    cands, blocks = synthetic()
    out = ps.greedy_select(cands, blocks, np.eye(9), np.ones(6, bool), lambda i: i != 2, n_max=3)
    assert out.chosen == [4, 1, 3]
    assert out.tried == [4, 2, 1, 3]


def test_greedy_select_stops_at_n_max_and_at_max_tries():
    cands, blocks = synthetic()
    all_ok = np.ones(6, bool)
    out = ps.greedy_select(cands, blocks, np.eye(9), all_ok, lambda i: True, n_max=2)
    assert len(out.chosen) == 2
    out = ps.greedy_select(cands, blocks, np.eye(9), all_ok, lambda i: False, max_tries=3)
    assert out.chosen == [] and len(out.tried) == 3


def test_greedy_select_keeps_away_from_the_poses_already_taken():
    cands, blocks = synthetic()
    taken = np.array([cands.q[2]])  # index 2 is the best of class 40 but is already taken
    out = ps.greedy_select(cands, blocks, np.eye(9), np.ones(6, bool), lambda i: True,
                           used_q=taken)
    assert 2 not in out.chosen and 3 in out.chosen


def test_greedy_select_uses_only_valid_candidates():
    cands, blocks = synthetic()
    valid = np.array([False, True, False, True, False, False])
    out = ps.greedy_select(cands, blocks, np.eye(9), valid, lambda i: True)
    assert sorted(out.chosen) == [1, 3]


def test_the_objective_and_the_standard_deviations():
    info = np.eye(9)
    assert np.allclose(ps.delta_sd_deg(info), math.degrees(1.0))
    assert ps.objective([0.25, 0.25, 0.75]) == pytest.approx(0.5)
    assert ps.objective([0.5, 0.25, 1.5]) == pytest.approx(1.0)


# ----------------------------------------------------------------------------- the information

def test_info_blocks_are_symmetric_and_positive_semidefinite():
    cands = small_candidates()
    blocks = ps.info_blocks(cands, CHAIN, OFFSET, np.array([0.8, 0.0, 0.6]), indices=range(0, 30))
    assert blocks.shape == (30, 9, 9)
    for b in blocks:
        assert np.allclose(b, b.T)
        assert np.linalg.eigvalsh(b).min() > -1e-6 * np.linalg.eigvalsh(b).max()


def test_the_information_of_the_selection_equals_that_of_the_fit():
    # With the true increments at 0 and no noise, the normal matrix of the fit (analytic jacobian)
    # is the sum of the blocks plus the height constraints.
    w = world(delta={})
    options = jo.FitOptions()
    jw, _ = jo._system(CHAIN, OFFSET, w['id0'], w['id1'], options, w['r'], w['t'], np.zeros(3))
    q = np.array([o.q for o in w['id0']])
    blocks = ps.info_blocks(ps.candidates_from_q(CHAIN, OFFSET, q), CHAIN, OFFSET, w['t'])
    total = blocks.sum(axis=0) + ps.height_info(SPOTS, w['t'])
    assert np.allclose(jw.T @ jw, total, rtol=1e-6, atol=1e-6 * np.abs(total).max())


def test_the_too_close_warning_says_that_r_is_not_found_and_to_move_the_camera_away():
    warnings = dict(ps.camera_warnings(np.array([0.65, 0.0, 0.45])))  # 0.55 m from the work area
    text = warnings['CAMERA_TOO_CLOSE']
    assert 'very likely not found' in text
    assert 'farther away' in text and 'putting it again' in text
    assert 'CAMERA_TOO_CLOSE' not in dict(ps.camera_warnings(np.array([0.8, 0.0, 0.6])))


# ------------------------------------------------------------------------------ fov_check

D415_K = [612.6334838867188, 0.0, 308.64361572265625, 0.0, 612.3994140625, 243.0388946533203,
          0.0, 0.0, 1.0]  # the camera_info of S5 (640 x 480)


def k_of(fx, fy=None, cx=320.0, cy=240.0):
    return [fx, 0.0, cx, 0.0, fx if fy is None else fy, cy, 0.0, 0.0, 1.0]


def test_fov_check_of_the_d415_of_s5_is_ok_with_the_principal_point_used():
    status, edges, margin_h, margin_v = ps.fov_check(D415_K, 640, 480)
    assert status == 'ok'
    assert edges['left'] == pytest.approx(26.74, abs=0.01)
    assert edges['right'] == pytest.approx(28.41, abs=0.01)
    assert edges['up'] == pytest.approx(21.65, abs=0.01)
    assert edges['down'] == pytest.approx(21.15, abs=0.01)
    assert margin_h == pytest.approx(1.64, abs=0.01)  # the smaller side, not the w / 2 form
    assert margin_v == pytest.approx(2.25, abs=0.01)


def test_fov_check_warns_over_four_degrees_on_one_axis_only():
    # a wide lens: 640 px at fx 420 is atan(320 / 420) = 37.3 deg, over the limit by more than 4
    status, _, margin_h, _ = ps.fov_check(k_of(420.0, 612.4), 640, 480)
    assert status == 'warn' and margin_h > ps.FOV_WARN_MARGIN_DEG
    status, _, _, margin_v = ps.fov_check(k_of(612.6, 420.0), 640, 480)
    assert status == 'warn' and margin_v > ps.FOV_WARN_MARGIN_DEG


def test_fov_check_boundary_of_the_warning_and_of_the_stop():
    def k_for(half_deg, size):
        return k_of((size / 2.0) / math.tan(math.radians(half_deg)))
    # the horizontal half angle exactly at the limit is not a stop; a little under is
    assert ps.fov_check(k_for(ps.FOV_H_DEG + 0.05, 640), 640, 480)[0] != 'stop'
    status, _, margin_h, _ = ps.fov_check(k_for(ps.FOV_H_DEG - 0.05, 640), 640, 480)
    assert status == 'stop' and margin_h < 0.0
    # 4.0 deg over is still ok, 4.1 deg over is a warning (the vertical one is kept ok)
    ok_v = k_for(ps.FOV_V_DEG + 2.0, 480)[4]
    status, _, margin_h, _ = ps.fov_check(k_of(
        (320.0) / math.tan(math.radians(ps.FOV_H_DEG + 3.9)), ok_v), 640, 480)
    assert status == 'ok' and margin_h == pytest.approx(3.9, abs=0.01)
    status, _, margin_h, _ = ps.fov_check(k_of(
        (320.0) / math.tan(math.radians(ps.FOV_H_DEG + 4.1)), ok_v), 640, 480)
    assert status == 'warn' and margin_h == pytest.approx(4.1, abs=0.01)


def test_fov_check_stops_for_a_narrow_lens_on_either_axis():
    assert ps.fov_check(k_of(900.0, 612.4), 640, 480)[0] == 'stop'  # horizontal under 25.1
    assert ps.fov_check(k_of(612.6, 900.0), 640, 480)[0] == 'stop'  # vertical under 18.9


def test_fov_check_uses_the_smaller_side_when_the_principal_point_is_off_centre():
    # centred: ok. With cx moved 120 px to the left, the left side is atan(200 / 612.6) = 18.1 deg
    assert ps.fov_check(k_of(612.6, 612.4), 640, 480)[0] == 'ok'
    status, edges, _, _ = ps.fov_check(k_of(612.6, 612.4, cx=200.0), 640, 480)
    assert status == 'stop' and edges['left'] == pytest.approx(18.1, abs=0.1)


@pytest.mark.parametrize('k, width, height', [
    ([], 640, 480), (None, 640, 480), ('abc', 640, 480), (k_of(0.0), 640, 480),
    (k_of(-612.0), 640, 480), (k_of(612.0), 0, 480), (k_of(612.0), 640, 0),
    (k_of(float('nan')), 640, 480), (k_of(612.0), float('inf'), 480), (k_of(612.0), None, 480)])
def test_fov_check_stops_if_k_or_the_size_cannot_be_used(k, width, height):
    status, edges, margin_h, margin_v = ps.fov_check(k, width, height)
    assert (status, edges, margin_h, margin_v) == ('stop', None, None, None)


def test_the_limits_are_not_changed_by_the_check():
    assert (ps.FOV_H_DEG, ps.FOV_V_DEG, ps.FOV_WARN_MARGIN_DEG) == (25.1, 18.9, 4.0)
