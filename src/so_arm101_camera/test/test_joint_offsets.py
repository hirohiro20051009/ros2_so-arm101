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

"""Tests of joint_offsets.py (the simultaneous fit) and of tools/camera_offsets_fit_run.py."""

import functools
import hashlib
import importlib.util
import inspect
import itertools
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
from so_arm101_camera import extrinsics as ex
from so_arm101_camera import joint_offsets as jo
from so_arm101_camera import pose_selection as ps
from so_arm101_camera import record as rec
from so_arm101_camera import tag_mount as tm
from test_extrinsics import meta_dict, row_of, write_csv, write_meta

URDF = Path(get_package_share_directory('so_arm101_description')) / 'urdf' / (
    'so101_new_calib.urdf')
CHAIN = rec.load_chain(URDF)
OFFSET = (-0.038, 0.0, -0.0557)
DELTA = {'shoulder_lift': 2.0, 'elbow_flex': -2.0, 'wrist_flex': 3.0}  # the true increments
SPOTS = ((0.14, 0.0), (0.35, 0.0))
NOMINAL_T = np.array([0.8, 0.0, 0.6])
RECORDED = {'shoulder_pan': 0.0, 'shoulder_lift': 0.0, 'elbow_flex': -6.3, 'wrist_flex': 0.0,
            'wrist_roll': 0.0}
PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[1]
TOOL = ROOT / 'tools' / 'camera_offsets_fit_run.py'


def camera_at(x, y, z):
    """Return (t, r) of an optical frame that looks at the work area from (x, y, z)."""
    t = np.array([x, y, z], dtype=float)
    zo = np.array(ps.WORK_CENTER) - t
    zo /= np.linalg.norm(zo)
    xo = np.cross(zo, [0.0, 0.0, 1.0])
    xo /= np.linalg.norm(xo)
    return t, np.stack([xo, np.cross(zo, xo), zo], axis=1)


def camera_of(q, t, r, delta=DELTA, noise=0.0, rng=None):
    """Return the tag centre in the optical frame; the arm is at q plus the true increments."""
    q = np.array(q, dtype=float)
    for name, value in delta.items():
        q[jo.Q_INDEX[name]] += math.radians(value)
    camera = r.T @ (tm.fk_tag(CHAIN, q, OFFSET) - t)
    if noise:
        camera = camera + rng.normal(0.0, noise, 3)
    return tuple(float(v) for v in camera)


@functools.lru_cache(maxsize=None)
def small_candidates():
    return ps.build_candidates(CHAIN, OFFSET, pitches=(30.0, 40.0, 50.0, 60.0),
                               pans=(-0.5, -0.25, 0.0, 0.25, 0.5), n_lift=10, n_elbow=10)


@functools.lru_cache(maxsize=None)
def small_blocks():
    return ps.info_blocks(small_candidates(), CHAIN, OFFSET, NOMINAL_T)


def world(cam=(0.8, 0.0, 0.6), noise=0.0, seed=7, n_picks=10, delta=DELTA, spots=SPOTS):
    """Return a dict: the true camera, the ID 0 observations and the ID 1 spots."""
    t, r = camera_at(*cam)
    rng = np.random.default_rng(seed)
    coarse = ps.coarse_poses()
    id0 = []
    for k in range(4):
        id0.append(jo.Id0Obs(f'C{k + 1}', tuple(coarse[k]),
                             camera_of(coarse[k], t, r, delta, noise, rng), 'coarse'))
    id0.append(jo.Id0Obs('R1', tuple(coarse[4]), camera_of(coarse[4], t, r, delta, noise, rng),
                         'R'))
    cands = small_candidates()
    valid = (ps.in_view(cands.tag, cands.normal, t, r) & (cands.tip[:, 2] >= ps.TCP_Z_MIN)
             & ps.horizontal_ok(cands, spots))
    used_q = coarse[:5]
    blocks = ps.info_blocks(ps.candidates_from_q(CHAIN, OFFSET, used_q), CHAIN, OFFSET, t)
    base = blocks.sum(axis=0)
    selection = ps.greedy_select(
        cands, small_blocks(), base, valid, lambda i: True, used_q=used_q, n_max=n_picks,
        height=ps.height_info(spots, t))
    for n, i in enumerate(selection.chosen):
        id0.append(jo.Id0Obs(f'P{n + 1:02d}', tuple(cands.q[i]),
                             camera_of(cands.q[i], t, r, delta, noise, rng), 'pick'))
    id1 = []
    for n, (x, y) in enumerate(spots):
        point = np.array([x, y, jo.Z_FACE_M])
        camera = r.T @ (point - t)
        if noise:
            camera = camera + rng.normal(0.0, noise, 3)
        id1.append(jo.HeightObs(f'S{n + 1}', tuple(float(v) for v in camera)))
    return dict(t=t, r=r, id0=id0, id1=id1, coarse=coarse)


@pytest.fixture(scope='module')
def clean():
    return world()


# ----------------------------------------------------------------------------- the fit

def rotation_angle(a, b):
    return math.degrees(math.acos(np.clip((np.trace(a @ b.T) - 1) / 2, -1, 1)))


def test_the_world_has_enough_points_to_fit(clean):
    picks = [o for o in clean['id0'] if o.kind == 'pick']
    assert len(picks) == 10 and len(clean['id0']) == 15


def test_fit_recovers_the_extrinsics_and_the_increments_without_noise(clean):
    result = jo.fit(CHAIN, OFFSET, clean['id0'], clean['id1'])
    assert result.converged
    for name, value in DELTA.items():
        assert result.delta_deg[name] == pytest.approx(value, abs=1e-3)
    assert rotation_angle(result.rotation, clean['r']) < 1e-4
    assert np.linalg.norm(result.translation - clean['t']) < 1e-6
    assert result.rms_m < 1e-6
    assert set(result.delta_deg) == set(jo.FIT_JOINTS)


def test_fit_with_noise_is_within_a_few_standard_deviations():
    w = world(noise=jo.SIGMA_POINT_M, seed=20261124)
    result = jo.fit(CHAIN, OFFSET, w['id0'], w['id1'])
    for name, value in DELTA.items():
        assert abs(result.delta_deg[name] - value) < 4.0 * result.delta_sd_deg[name]
    expected = jo.SIGMA_POINT_M * math.sqrt(3)
    assert 0.5 * expected < result.rms_m < 2.0 * expected
    assert np.linalg.norm(result.translation - w['t']) < 0.02


def test_the_analytic_jacobian_equals_the_central_difference(clean):
    options = jo.FitOptions()
    id0, id1 = clean['id0'], clean['id1']
    rot, trans = clean['r'] @ rotation_vector(0.01, -0.02, 0.015), clean['t'] + 0.003
    delta = np.radians([0.7, -0.4, 0.9])
    jw, _ = jo._system(CHAIN, OFFSET, id0, id1, options, rot, trans, delta)
    eps = 1e-6
    for column in range(9):
        steps = []
        for sign in (1.0, -1.0):
            rr, tt, dd = rot, trans.copy(), delta.copy()
            if column < 3:
                w = np.zeros(3)
                w[column] = sign * eps
                rr = jo.rotation_vector_matrix(w) @ rot
            elif column < 6:
                tt[column - 3] += sign * eps
            else:
                dd[column - 6] += sign * eps
            steps.append(jo._system(CHAIN, OFFSET, id0, id1, options, rr, tt, dd)[1])
        numeric = (steps[0] - steps[1]) / (2 * eps)
        assert np.allclose(jw[:, column], numeric, rtol=1e-3, atol=1e-2 * np.abs(numeric).max())


def rotation_vector(a, b, c):
    return jo.rotation_vector_matrix(np.array([a, b, c]))


def test_a_pan_offset_is_absorbed_by_the_camera_and_not_fitted():
    delta = dict(DELTA)
    delta['shoulder_pan'] = 3.0  # the pan axis is vertical: a rigid motion, absorbed by R and t
    w = world(delta=delta)
    result = jo.fit(CHAIN, OFFSET, w['id0'], w['id1'])
    assert 'shoulder_pan' not in result.delta_deg
    assert result.rms_m < 1e-4
    for name, value in DELTA.items():
        assert result.delta_deg[name] == pytest.approx(value, abs=0.05)


def test_the_height_of_id1_constrains_the_lift_offset(clean):
    with_heights = jo.fit(CHAIN, OFFSET, clean['id0'], clean['id1'])
    without = jo.fit(CHAIN, OFFSET, clean['id0'], [])
    assert (with_heights.delta_sd_deg['shoulder_lift']
            < 0.9 * without.delta_sd_deg['shoulder_lift'])


def test_the_fallback_is_the_rigid_fit_without_offsets(clean):
    result = jo.fit(CHAIN, OFFSET, clean['id0'], clean['id1'])
    cam = np.array([o.camera for o in clean['id0']])
    fk = np.array([tm.fk_tag(CHAIN, np.array(o.q), OFFSET) for o in clean['id0']])
    r, t, _ = ex.kabsch(cam, fk)
    assert np.allclose(result.fallback_rotation, r) and np.allclose(result.fallback_translation, t)
    assert result.fallback_rms_m == pytest.approx(ex.rms(ex.residuals(cam, fk, r, t)))
    assert result.fallback_rms_m > 1e-3  # the offsets were really there


def test_too_few_points_and_points_on_a_line_are_refused(clean):
    with pytest.raises(jo.FitError):
        jo.fit(CHAIN, OFFSET, clean['id0'][:3], [])
    q = np.array(clean['coarse'][0])
    line = [jo.Id0Obs(f'L{k}', tuple(q), (0.0, 0.0, 0.5 + 0.1 * k)) for k in range(5)]
    with pytest.raises(jo.FitError):
        jo.fit(CHAIN, OFFSET, line, [])


def test_the_recorded_offsets_are_not_added_again(clean):
    # The recorded angles are already corrected: the fit never sees the recorded offsets, and the
    # increment is the same whatever was recorded. The new value is recorded + increment.
    result = jo.fit(CHAIN, OFFSET, clean['id0'], clean['id1'])
    new = jo.new_zero_offsets(RECORDED, result, undetermined=['wrist_flex'])
    assert new['elbow_flex'] == pytest.approx(-6.3 + DELTA['elbow_flex'], abs=1e-3)
    assert new['shoulder_lift'] == pytest.approx(DELTA['shoulder_lift'], abs=1e-3)
    assert 'wrist_flex' not in new
    assert 'recorded' not in inspect.signature(jo.fit).parameters


# ----------------------------------------------------------------------------- the meta file

def test_recorded_offsets_are_read_and_a_meta_file_without_them_is_refused():
    assert jo.recorded_zero_offsets(meta_dict())['elbow_flex'] == 0.0
    with pytest.raises(ex.InputError):
        jo.recorded_zero_offsets(meta_dict(zero_offsets=False))


def test_two_meta_files_of_different_sessions_are_refused():
    a, b = meta_dict(), meta_dict()
    jo.check_same_session([a, b])
    b['identity']['zero_offset_deg']['elbow_flex'] = -6.3
    with pytest.raises(ex.InputError):
        jo.check_same_session([a, b])
    c = meta_dict()
    c['identity']['follower_calibration_sha256'] = 'e' * 64
    with pytest.raises(ex.InputError):
        jo.check_same_session([a, c])


def test_the_tag_offset_is_read_from_the_meta_file():
    meta = meta_dict()
    meta['tag_mount']['offset_gripper_frame_m'] = list(OFFSET)
    assert jo.tag_offset_of_meta(meta) == OFFSET
    for bad in (None, [1.0, 2.0], [1.0, 2.0, float('nan')], [1.0, 2.0, True]):
        meta['tag_mount']['offset_gripper_frame_m'] = bad
        with pytest.raises(ex.InputError):
            jo.tag_offset_of_meta(meta)


# ----------------------------------------------------------------------------- the judgement

def good_result():
    result = jo.FitResult(converged=True, n_id0=15, n_id1=2, rms_m=0.0015, loo_max_m=0.003,
                          sv_ratio=30.0, scale=1.0)
    result.delta_deg = {'shoulder_lift': 0.3, 'elbow_flex': -0.2, 'wrist_flex': 0.8}
    result.delta_sd_deg = {'shoulder_lift': 0.3, 'elbow_flex': 0.3, 'wrist_flex': 0.9}
    result.height_residual_m = np.array([0.0005, -0.0004])
    return result


def observations(kinds=('coarse',) * 4 + ('R',) + ('pick',) * 10, spread=40.0):
    return [jo.Id0Obs(f'X{k}', (0.0, -0.3 - k * spread / len(kinds) / 57.3, 0.0, 0.0, 0.0),
                      (0.0, 0.0, 0.5), kind) for k, kind in enumerate(kinds)]


def test_a_good_result_is_accepted():
    failures, undetermined, warnings = jo.judge_fit(good_result(), observations(), [1, 2])
    assert failures == [] and undetermined == [] and warnings == []


@pytest.mark.parametrize('field, value, text', [
    ('converged', False, 'converge'), ('rms_m', 0.0031, 'RMS'), ('loo_max_m', 0.0051, 'leave-out'),
    ('loo_max_m', math.nan, 'leave-out'), ('sv_ratio', 101.0, 'singular'),
    ('scale', 1.06, 'scale'), ('n_id1', 1, 'ID 1 spots')])
def test_each_gate_fails_on_its_own(field, value, text):
    result = good_result()
    setattr(result, field, value)
    failures, _, _ = jo.judge_fit(result)
    assert any(text in f for f in failures), failures


def test_the_gates_are_exact_at_their_limits():
    for field, value in (('rms_m', jo.RMS_MAX_M), ('loo_max_m', jo.LOO_MAX_M),
                         ('sv_ratio', jo.SV_RATIO_MAX)):
        result = good_result()
        setattr(result, field, value)
        assert jo.judge_fit(result)[0] == []


def test_the_height_residual_gate():
    result = good_result()
    result.height_residual_m = np.array([0.0031, 0.0])
    assert any('height residual' in f for f in jo.judge_fit(result)[0])
    result.height_residual_m = np.array([0.003, -0.003])
    assert jo.judge_fit(result)[0] == []


def test_the_point_count_rule():
    result = good_result()
    few = observations(kinds=('coarse',) * 4 + ('R',) + ('pick',) * 5)  # 10 points
    failures, _, _ = jo.judge_fit(result, few, [1, 2])
    assert any('10 ID 0 points' in f for f in failures)
    six = observations(kinds=('coarse',) * 5 + ('R',) + ('pick',) * 6)  # 12 points, 6 picks
    failures, _, _ = jo.judge_fit(result, six, [1, 2])
    assert any('6 points chosen' in f for f in failures)
    assert not any('ID 0 points' in f for f in failures)
    eleven = observations(kinds=('coarse',) * 3 + ('R',) + ('pick',) * 7)
    assert jo.judge_fit(result, eleven, [1, 2])[0] == []


def test_the_pitch_range_gate():
    narrow = observations(spread=10.0)
    failures, _, _ = jo.judge_fit(good_result(), narrow, [1, 2])
    assert any('pitch range' in f for f in failures)


def test_a_standard_deviation_over_the_target_is_not_determined_but_not_a_failure():
    result = good_result()
    result.delta_sd_deg['wrist_flex'] = 1.6
    result.delta_sd_deg['shoulder_lift'] = 0.51
    failures, undetermined, _ = jo.judge_fit(result)
    assert failures == [] and sorted(undetermined) == ['shoulder_lift', 'wrist_flex']
    result.delta_sd_deg['wrist_flex'] = 1.5
    result.delta_sd_deg['shoulder_lift'] = 0.5
    assert jo.judge_fit(result)[1] == []


def test_a_large_increment_is_a_warning():
    result = good_result()
    result.delta_deg['elbow_flex'] = -5.5
    failures, _, warnings = jo.judge_fit(result)
    assert failures == [] and any('elbow_flex' in w for w in warnings)


# ----------------------------------------------------------------------------- the session checks

def test_r_drift_is_zero_for_the_same_pose_and_flags_a_shift_of_the_camera():
    q = np.array(ps.coarse_poses()[4])
    t, r = camera_at(0.8, 0.0, 0.6)
    cam = np.array(camera_of(q, t, r))
    args = (CHAIN, OFFSET, cam, q)
    assert jo.r_drift(*args, cam, q, r).ok
    inside = jo.r_drift(*args, cam + [0.0019, 0.0, 0.0], q, r)
    over = jo.r_drift(*args, cam + [0.0021, 0.0, 0.0], q, r)
    assert inside.ok and inside.comparable and not over.ok and over.comparable
    assert over.drift_m == pytest.approx(0.0021)


def test_r_drift_subtracts_what_the_arm_motion_explains():
    q1 = np.array(ps.coarse_poses()[4])
    q2 = q1 + np.array([0.0, 0.007, -0.0075, 0.005, 0.0])  # within R_Q_MAX_RAD (decision L')
    t, r = camera_at(0.8, 0.0, 0.6)
    cam1 = np.array(camera_of(q1, t, r, delta={}))
    cam2 = np.array(camera_of(q2, t, r, delta={}))  # the camera did not move
    result = jo.r_drift(CHAIN, OFFSET, cam1, q1, cam2, q2, r)
    assert result.comparable and result.drift_m < 1e-9
    # without the correction the difference would be several millimetres
    assert np.linalg.norm(cam2 - cam1) > 1e-4
    moved = jo.r_drift(CHAIN, OFFSET, cam1, q1, cam2 + [0.0, 0.0, 0.003], q2, r)
    assert not moved.ok


def _drift_case(dq, shift=(0.0, 0.0, 0.0), rotation_error_deg=0.0):
    q1 = np.array(ps.coarse_poses()[4])
    t, r = camera_at(0.8, 0.0, 0.6)
    cam1 = np.array(camera_of(q1, t, r, delta={}))
    cam2 = np.array(camera_of(q1 + dq, t, r, delta={})) + np.asarray(shift)
    used = r
    if rotation_error_deg:
        a = math.radians(rotation_error_deg)
        used = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0],
                         [0, 0, 1]]) @ r
    return jo.r_drift(CHAIN, OFFSET, cam1, q1, cam2, q1 + dq, used)


def test_r_drift_is_what_is_left_after_the_arm_motion_whatever_the_joint_difference():
    # (b) the camera moved 1.5 mm in depth: that is what is left, for any joint difference
    for dq in ([0, 0, 0, 0, 0], [0, 0.006, 0.0015, 0, 0], [0.003, -0.007, 0.005, -0.004, 0]):
        result = _drift_case(np.array(dq, dtype=float), shift=(0.0, 0.0, 0.0015))
        assert result.drift_m == pytest.approx(0.0015, abs=1e-9)
        assert result.observed_m >= 0.0 and result.explained_m >= 0.0
    # nothing moved but the arm: the explained part is all of what was seen
    plain = _drift_case(np.array([0, 0.006, 0.0015, 0, 0], dtype=float))
    assert plain.drift_m < 1e-9 and plain.explained_m == pytest.approx(plain.observed_m)
    assert plain.explained_m > 1e-3  # a joint difference of 0.006 rad moves the tag over 1 mm


def test_a_rough_rotation_that_is_3_5_deg_off_changes_the_left_over_by_a_small_part_only():
    # (c) the explained vector is turned by the rotation error: at most |explained| * 3.5 deg
    dq = np.array([0, 0.006, 0.0015, 0, 0], dtype=float)
    true = _drift_case(dq)
    off = _drift_case(dq, rotation_error_deg=3.5)
    bound = true.explained_m * math.radians(3.5) * 1.001
    assert off.drift_m <= bound and abs(off.drift_m - true.drift_m) <= bound
    assert off.explained_m == pytest.approx(true.explained_m)  # the length does not change


def test_the_worst_corner_of_the_allowed_joint_difference_moves_the_tag_over_the_limit():
    # (d) 0.0075 rad on four joints at once moves the tag by more than the limit of 2 mm; the
    # subtraction brings the left-over to 0
    worst = None
    for signs in itertools.product((-1.0, 1.0), repeat=4):
        dq = np.array(list(np.array(signs) * jo.R_Q_MAX_RAD * 0.999) + [0.0])
        result = _drift_case(dq)
        assert result.comparable and result.drift_m < 1e-9
        worst = result if worst is None or result.observed_m > worst.observed_m else worst
    assert worst.observed_m > jo.R_DRIFT_MAX_M * 1.5  # without the subtraction it would be refused


def test_the_drift_text_says_observed_explained_and_unexplained():
    result = _drift_case(np.array([0, 0.006, 0.0015, 0, 0], dtype=float), shift=(0, 0, 0.0016))
    text = jo.drift_detail(result, 'rough rotation')
    assert text.startswith('observed ') and 'explained by the arm ' in text
    assert 'unexplained 1.60 mm (rough rotation)' in text
    assert jo.drift_detail(result, 'fitted rotation').endswith('(fitted rotation)')


def test_r_drift_does_not_compare_when_the_arm_is_not_at_r():
    q1 = np.array(ps.coarse_poses()[4])
    t, r = camera_at(0.8, 0.0, 0.6)
    cam = np.array(camera_of(q1, t, r))
    assert jo.R_Q_MAX_RAD == 0.0075  # decision L'
    near = jo.r_drift(CHAIN, OFFSET, cam, q1, cam, q1 + [0.0, 0.0074, 0.0, 0.0, 0.0], r)
    far = jo.r_drift(CHAIN, OFFSET, cam, q1, cam, q1 + [0.0, 0.0076, 0.0, 0.0, 0.0], r)
    assert near.comparable and not far.comparable and not far.ok and math.isnan(far.drift_m)


def test_height_drift_and_the_verdict():
    assert jo.height_drift(0.0004, 0.0023)[1] and not jo.height_drift(0.0004, 0.0025)[1]
    ok = jo.DriftResult(True, 0.0005, True)
    bad = jo.DriftResult(True, 0.003, False)
    skipped = jo.DriftResult(False, math.nan, False, 'not at R')
    assert jo.session_verdict([ok, ok], True) == []
    assert jo.session_verdict([ok, bad], True) == ['CAMERA_MOVED']
    assert jo.session_verdict([ok], False) == ['ID1_MOVED']
    assert jo.session_verdict([bad], False) == ['CAMERA_MOVED', 'ID1_MOVED']
    assert jo.session_verdict([skipped], True) == []  # not compared is not camera motion


# ----------------------------------------------------------------------------- the tool

def load_tool():
    spec = importlib.util.spec_from_file_location('camera_offsets_fit_run', TOOL)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


tool = load_tool()


def tool_meta(tag_id, recorded=None):
    meta = meta_dict()
    meta['identity']['tag_id'] = tag_id
    meta['identity']['urdf_sha256'] = tm.sha256_file(URDF)
    meta['identity']['zero_offset_deg'] = dict(recorded or RECORDED)
    meta['tag_mount']['offset_gripper_frame_m'] = list(OFFSET)
    return meta


def q_columns(q):
    return {'q_' + name: repr(float(v)) for name, v in zip(ex.ANGLE_JOINTS, q)}


def id0_row(label, q, camera):
    fk = tm.fk_tag(CHAIN, np.array(q), OFFSET)
    return row_of(label, camera, fk, **q_columns(q))


def write_session(tmp_path, w, r_shift=0.0, s2b_shift=0.0, recorded=None, reshot=True):
    rows = [id0_row(o.label, o.q, o.camera) for o in w['id0']]
    q_r = np.array(w['id0'][4].q)
    t, r = w['t'], w['r']
    rows.append(id0_row('R2', q_r + [0.0, 0.004, -0.003, 0.002, 0.0],
                        camera_of(q_r + [0.0, 0.004, -0.003, 0.002, 0.0], t, r)))
    shifted = np.array(camera_of(q_r, t, r)) + [0.0, 0.0, r_shift]
    rows.append(id0_row('R3', q_r, tuple(shifted)))
    rows1 = [row_of(s.label, s.camera, (0.0, 0.0, 0.0)) for s in w['id1']]
    if reshot:
        again = np.array(w['id1'][1].camera) + r.T @ np.array([0.0, 0.0, s2b_shift])
        rows1.append(row_of('S2b', tuple(again), (0.0, 0.0, 0.0)))
    csv0, csv1 = tmp_path / 'id0.csv', tmp_path / 'id1.csv'
    write_csv(csv0, rows)
    write_csv(csv1, rows1)
    write_meta(tmp_path / 'id0.csv.meta.yaml', tool_meta(0, recorded))
    write_meta(tmp_path / 'id1.csv.meta.yaml', tool_meta(1, recorded))
    return csv0, csv1


def run_tool(csv0, csv1, *extra):
    return tool.main(['--csv', str(csv0), '--id1-csv', str(csv1), '--urdf', str(URDF), *extra])


def listing(path):
    return sorted((p.name, p.stat().st_mtime_ns, p.stat().st_size) for p in path.iterdir())


def test_the_tool_accepts_a_good_session_and_prints_what_to_paste(tmp_path, capsys, clean):
    csv0, csv1 = write_session(tmp_path, clean)
    before = listing(tmp_path)
    code = run_tool(csv0, csv1)
    out = capsys.readouterr().out
    assert code == 0, out
    assert 'result: accepted' in out
    assert 'to paste after the approval' in out
    assert 'translation_m' in out and 'quaternion_xyzw' in out
    # recorded -6.3 plus the increment -2.0 (the tool shows the sum)
    assert 'elbow_flex: zero_offset_deg: -8.30' in out
    assert 'recorded -6.30, increment -2.00' in out
    assert listing(tmp_path) == before, 'the tool must not write anything'


def test_the_tool_refuses_a_session_in_which_the_camera_moved(tmp_path, capsys, clean):
    csv0, csv1 = write_session(tmp_path, clean, r_shift=0.0021)
    code = run_tool(csv0, csv1)
    out = capsys.readouterr().out
    assert code == 2 and 'session INVALID: CAMERA_MOVED' in out
    assert 'to paste' not in out


def test_the_tool_refuses_a_session_in_which_id1_moved(tmp_path, capsys, clean):
    csv0, csv1 = write_session(tmp_path, clean, s2b_shift=0.0025)
    code = run_tool(csv0, csv1)
    out = capsys.readouterr().out
    assert code == 2 and 'ID1_MOVED' in out and 'to paste' not in out


def test_the_tool_needs_the_second_looks(tmp_path, capsys, clean):
    csv0, csv1 = write_session(tmp_path, clean, reshot=False)
    assert run_tool(csv0, csv1) == 2
    assert 'no second look at an ID 1 spot' in capsys.readouterr().out


def test_the_tool_refuses_a_meta_file_without_the_recorded_offsets(tmp_path, capsys, clean):
    csv0, csv1 = write_session(tmp_path, clean)
    meta = tool_meta(0)
    del meta['identity']['zero_offset_deg']
    write_meta(tmp_path / 'id0.csv.meta.yaml', meta)
    assert run_tool(csv0, csv1) == 2
    assert 'refused' in capsys.readouterr().out


def test_the_tool_refuses_meta_files_of_different_sessions(tmp_path, capsys, clean):
    csv0, csv1 = write_session(tmp_path, clean)
    other = dict(RECORDED)
    other['elbow_flex'] = -6.0
    write_meta(tmp_path / 'id1.csv.meta.yaml', tool_meta(1, other))
    assert run_tool(csv0, csv1) == 2
    assert 'different zero offsets' in capsys.readouterr().out


def test_the_tool_refuses_a_urdf_that_is_not_the_one_of_the_meta_file(tmp_path, capsys, clean):
    csv0, csv1 = write_session(tmp_path, clean)
    meta = tool_meta(0)
    meta['identity']['urdf_sha256'] = '0' * 64
    write_meta(tmp_path / 'id0.csv.meta.yaml', meta)
    assert run_tool(csv0, csv1) == 2
    assert 'urdf_sha256' in capsys.readouterr().out


def test_the_tool_exit_code_for_a_missing_file_is_one(tmp_path):
    args = ['--csv', str(tmp_path / 'no.csv'), '--id1-csv', str(tmp_path / 'no1.csv')]
    assert tool.main(args) == 1


def test_the_tool_leaves_out_a_label_on_request(tmp_path, capsys, clean):
    csv0, csv1 = write_session(tmp_path, clean)
    code = run_tool(csv0, csv1, '--exclude', 'P10')
    out = capsys.readouterr().out
    assert 'ID 0 points 14' in out
    assert code in (0, 2)
    with pytest.raises(ex.InputError):
        ex.select_rows(ex.read_csv_rows(csv0), ('NO_SUCH',))


# ----------------------------------------------------------------------------- the S5 reference

def split_reference(out):
    """Return (main part, reference lines) of the output of the tool."""
    lines = out.splitlines()
    marks = [i for i, line in enumerate(lines)
             if line.startswith('reference (') or line.startswith('low points only')]
    return ('\n'.join(lines[:marks[0]]), lines[marks[0]:]) if marks else (out, [])


def test_the_reference_lines_come_after_the_result_and_give_the_low_fit(tmp_path, capsys, clean):
    csv0, csv1 = write_session(tmp_path, clean)
    code = run_tool(csv0, csv1)
    out = capsys.readouterr().out
    main, ref = split_reference(out)
    assert code == 0 and main.rstrip().endswith('result: accepted')
    assert ref[0].startswith('reference (not used for the result): ID 0 points with the tag at '
                             'most 0.19 m high, 8 of 15')
    assert ref[1].startswith('  low points only, increments [deg] (sd): shoulder_lift +2.00 (')
    assert 'elbow_flex -2.00' in ref[1] and 'wrist_flex +3.00' in ref[1]
    assert 'sigma factor' in ref[1]
    assert ref[2].startswith('  3D rms of the residual of the main fit (')
    assert 'ID 1 not included) [mm]: low ' in ref[2]
    assert '3D rms of its own residual' in ref[1] and 'ID 0 points only' in ref[1]
    assert '(8 points), high ' in ref[2] and '(7 points)' in ref[2] and len(ref) == 3


def test_with_too_few_low_points_the_reference_is_one_line_and_nothing_else_changes(
        tmp_path, capsys, clean, monkeypatch):
    csv0, csv1 = write_session(tmp_path, clean)
    code = run_tool(csv0, csv1)
    full = capsys.readouterr().out
    monkeypatch.setattr(tool, 'LOW_MIN_POINTS', 9)  # 8 low points: now too few
    code2 = run_tool(csv0, csv1)
    out2 = capsys.readouterr().out
    main, ref = split_reference(out2)
    assert ref == ['low points only: too few (8)']
    assert code2 == code == 0 and main == split_reference(full)[0]


def test_a_failing_reference_fit_does_not_change_the_result_or_the_exit_code(
        tmp_path, capsys, clean, monkeypatch):
    csv0, csv1 = write_session(tmp_path, clean)
    code = run_tool(csv0, csv1)
    full = capsys.readouterr().out
    real_fit, calls = tool.jo.fit, []

    def fit(*args, **kwargs):
        calls.append(1)
        if len(calls) > 1:  # the second fit is the reference
            raise jo.FitError('made to fail')
        return real_fit(*args, **kwargs)

    monkeypatch.setattr(tool.jo, 'fit', fit)
    code2 = run_tool(csv0, csv1)
    main, ref = split_reference(capsys.readouterr().out)
    assert code2 == code == 0 and main == split_reference(full)[0]
    assert any('low points only: not computed (made to fail)' in line for line in ref)


def test_the_reference_is_also_shown_below_a_failed_result_and_keeps_the_exit_code(
        tmp_path, capsys, clean):
    csv0, csv1 = write_session(tmp_path, clean, reshot=False)  # no second look: FAILED
    code = run_tool(csv0, csv1)
    main, ref = split_reference(capsys.readouterr().out)
    assert code == 2 and main.rstrip().endswith('result: FAILED (nothing to paste)')
    assert ref and ref[0].startswith('reference (')


def test_the_reference_does_not_write_and_the_threshold_is_a_constant(tmp_path, capsys, clean):
    assert tool.LOW_TAG_Z_M == 0.19 and tool.LOW_MIN_POINTS == 8
    csv0, csv1 = write_session(tmp_path, clean)
    before = listing(tmp_path)
    run_tool(csv0, csv1)
    assert listing(tmp_path) == before


# ----------------------------------------------------------------------------- the tag side

def with_tag(meta, sha, side, role='arm'):
    """Return the meta file with a tag block (side) and tags_yaml_sha256 (built in the test)."""
    meta['identity']['tags_yaml_sha256'] = sha
    meta['tag'] = {'role': role, 'id': 0 if role == 'arm' else 1, 'frame': 'tag36h11_0',
                   'nominal_size_m': 0.060, 'scale': round(side / 0.060, 9), 'size_m': side}
    return meta


def run_with_metas(tmp_path, clean, meta0, meta1):
    csv0, csv1 = write_session(tmp_path, clean)
    write_meta(tmp_path / 'id0.csv.meta.yaml', meta0)
    write_meta(tmp_path / 'id1.csv.meta.yaml', meta1)
    return run_tool(csv0, csv1)


def test_the_same_tags_yaml_in_both_meta_files_passes(tmp_path, capsys, clean):
    code = run_with_metas(tmp_path, clean, with_tag(tool_meta(0), 'a' * 64, 0.059598),
                          with_tag(tool_meta(1), 'a' * 64, 0.059598, 'ground'))
    out = capsys.readouterr().out
    assert code == 0, out
    assert 'tag side ID 0: 0.0596 m (tag block)' in out
    assert 'tag side ID 1: 0.0596 m (tag block)' in out


def test_different_tags_yaml_in_the_meta_files_is_refused_with_the_exit_code_of_the_session_check(
        tmp_path, capsys, clean):
    code = run_with_metas(tmp_path, clean, with_tag(tool_meta(0), 'a' * 64, 0.06),
                          with_tag(tool_meta(1), 'b' * 64, 0.059598, 'ground'))
    out = capsys.readouterr().out
    assert code == 2  # the same path and value as check_same_session (InputError -> EXIT_FAIL)
    assert code == tool.EXIT_FAIL
    assert 'refused: the ID 0 and ID 1 meta files were recorded with different tags.yaml' in out
    assert 'ID 0 aaaaaaaa, ID 1 bbbbbbbb' in out and '0.0600 m, ID 1 0.0596 m' in out
    # the session check (different zero offsets) gives the same code
    other = dict(RECORDED, elbow_flex=-6.0)
    assert run_with_metas(tmp_path, clean, tool_meta(0), tool_meta(1, other)) == code


def test_meta_files_without_tags_yaml_record_pass_as_60_mm(tmp_path, capsys, clean):
    code = run_with_metas(tmp_path, clean, tool_meta(0), tool_meta(1))  # the form of S4 and S5
    out = capsys.readouterr().out
    assert code == 0, out
    assert 'tag side ID 0: 0.0600 m (no tag block: assumed legacy 60 mm)' in out
    assert 'tag side ID 1: 0.0600 m (no tag block: assumed legacy 60 mm)' in out


def test_only_one_meta_file_with_the_record_is_checked_against_60_mm(tmp_path, capsys, clean):
    code = run_with_metas(tmp_path, clean, tool_meta(0),
                          with_tag(tool_meta(1), 'b' * 64, 0.059598, 'ground'))
    out = capsys.readouterr().out
    assert code == 2 and 'ID 0 none, ID 1 bbbbbbbb' in out
    assert 'ID 0 0.0600 m, ID 1 0.0596 m' in out
    code = run_with_metas(tmp_path, clean, with_tag(tool_meta(0), 'b' * 64, 0.06),
                          tool_meta(1))
    assert code == 0, capsys.readouterr().out
    # the same for a tag block of 60 mm within 1e-6 m, and not beyond it
    meta = with_tag(tool_meta(0), 'b' * 64, 0.0600005)
    jo.check_same_tags_yaml(meta, tool_meta(1))
    with pytest.raises(ex.InputError):
        jo.check_same_tags_yaml(with_tag(tool_meta(0), 'b' * 64, 0.060002), tool_meta(1))


def file_sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def test_the_inputs_of_the_fit_are_shown_in_one_block_before_the_lines_to_paste(
        tmp_path, capsys, clean):
    meta0, meta1 = tool_meta(0), tool_meta(1)
    code = run_with_metas(tmp_path, clean, meta0, meta1)
    out = capsys.readouterr().out
    assert code == 0, out
    assert out.index('--- inputs of this fit') < out.index('--- to paste after the approval')
    lines = out.splitlines()
    assert 'follower_calibration_sha256: ' + 'f' * 64 in lines
    assert ('zero_offset_deg: shoulder_pan 0.00, shoulder_lift 0.00, elbow_flex -6.30, '
            'wrist_flex 0.00, wrist_roll 0.00') in lines
    assert 'urdf_sha256: ' + tm.sha256_file(URDF) in lines
    assert 'tags_yaml_sha256: none' in lines
    for name, file in (('ID 0 csv', 'id0.csv'), ('ID 0 meta', 'id0.csv.meta.yaml'),
                       ('ID 1 csv', 'id1.csv'), ('ID 1 meta', 'id1.csv.meta.yaml')):
        assert f'{name}: {file} sha256 {file_sha(tmp_path / file)}' in lines


def test_the_block_says_none_for_a_value_the_meta_files_do_not_have(tmp_path, capsys, clean):
    meta0, meta1 = tool_meta(0), tool_meta(1)
    for meta in (meta0, meta1):
        del meta['identity']['follower_calibration_sha256']
    code = run_with_metas(tmp_path, clean, meta0, meta1)
    out = capsys.readouterr().out
    assert code == 0, out
    assert 'follower_calibration_sha256: none' in out.splitlines()
    with_tags = with_tag(tool_meta(0), 'a' * 64, 0.06)
    code = run_with_metas(tmp_path, clean, with_tags,
                          with_tag(tool_meta(1), 'a' * 64, 0.06, 'ground'))
    assert code == 0
    assert 'tags_yaml_sha256: ' + 'a' * 64 in capsys.readouterr().out.splitlines()


def test_the_block_shows_the_two_meta_files_apart_if_a_value_differs_and_changes_nothing(
        tmp_path, capsys, clean):
    meta1 = tool_meta(1)
    # the urdf_sha256 of the ID 1 meta file is not compared by the tool: it is only shown
    meta1['identity']['urdf_sha256'] = '0' * 64
    code = run_with_metas(tmp_path, clean, tool_meta(0), meta1)
    out = capsys.readouterr().out
    assert code == 0, out
    lines = out.splitlines()
    assert 'urdf_sha256 ID 0: ' + tm.sha256_file(URDF) in lines
    assert 'urdf_sha256 ID 1: ' + '0' * 64 in lines
    assert 'urdf_sha256: ' + tm.sha256_file(URDF) not in lines
    assert not [x for x in lines if x.startswith(('WARNING', 'FAILED', 'refused'))
                and 'urdf' in x]


def test_the_scale_condition_of_decision_p_is_one_line_and_changes_nothing(
        tmp_path, capsys, clean):
    for scale, deviation, sign, text in (
            (0.9967, '0.00330', '<=', 'met'), (0.9863, '0.01370', '>', 'NOT met'),
            (0.995, '0.00500', '<=', 'met'), (1.005, '0.00500', '<=', 'met'),
            (0.9949, '0.00510', '>', 'NOT met'), (1.0051, '0.00510', '>', 'NOT met'),
            (0.99496, '0.00504', '>', 'NOT met'), (1.00504, '0.00504', '>', 'NOT met'),
            (0.99504, '0.00496', '<=', 'met'), (1.00496, '0.00496', '<=', 'met')):
        line = ex.scale_condition_line(scale)
        assert line == (f'scale {scale:.4f}: |scale - 1| = {deviation} {sign} 0.005 (decision P, '
                        f'scale condition of this session only: {text})'), line
    assert ex.scale_condition_line(math.nan) is None
    csv0, csv1 = write_session(tmp_path, clean)
    code = run_tool(csv0, csv1)
    out = capsys.readouterr().out
    lines = [x for x in out.splitlines() if 'decision P' in x]
    assert code == 0 and len(lines) == 1 and lines[0].startswith('scale 1.0017: ')
    assert lines[0].endswith('this session only: met)')
