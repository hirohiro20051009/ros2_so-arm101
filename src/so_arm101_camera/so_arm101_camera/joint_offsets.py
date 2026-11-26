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
Simultaneous fit of the camera extrinsics and the zero-offset increments (C4).

The plan is docs/design/camera_c4_relative_plan.md. Pure functions (numpy only): nothing is
read from or
written to a file here and nothing is sent.

Model. The tag of ID 0 is seen by the camera at ``cam`` (optical frame) and computed by the forward
kinematics from the recorded joint angles ``q``. The recorded angles are the ones the driver
corrected already (F6a), so the unknown ``delta`` is an INCREMENT to the zero_offset_deg that
was in force while recording: the forward kinematics is evaluated at ``q + delta`` and the
recorded offsets are never added again.

    ID 0:  fk_tag(q + delta) = R cam + t       (3 numbers per point, sigma_point per axis)
    ID 1:  z_face = (R cam + t)_z              (1 number per spot, sigma_height; the face of the
                                               sheet is on the desk plane; only its height is used)

Unknowns: R (3), t (3) and delta of shoulder_lift, elbow_flex and wrist_flex (3). delta_pan is not
fitted (the yaw of the camera absorbs it). Gauss-Newton, the rotation increment is applied on the
left.
"""

import dataclasses
import math

import numpy as np

from . import extrinsics as ex
from . import tag_mount as tm

DEG = 180.0 / math.pi

# Noise: C3-b rms 1.55 mm of the vector length, per axis divided by sqrt(3) (inventory.md).
SIGMA_POINT_M = 1.55e-3 / math.sqrt(3.0)
SIGMA_HEIGHT_M = 1.0e-3
Z_FACE_M = 0.0004  # -0.0024 (mounting plane) + 0.0028 (backing board); the desk is at delta 0

FIT_JOINTS = ('shoulder_lift', 'elbow_flex', 'wrist_flex')
Q_INDEX = {'shoulder_pan': 0, 'shoulder_lift': 1, 'elbow_flex': 2, 'wrist_flex': 3,
           'wrist_roll': 4}

# Targets and gates (docs/design/camera_c4_relative_plan.md 6; numbers are guesses,
# S4 revises them).
SD_TARGET_DEG = {'shoulder_lift': 0.5, 'elbow_flex': 0.5, 'wrist_flex': 1.5}
MIN_ID0 = 11  # coarse points included
MIN_PICKS = 7  # points chosen in place
MIN_SPOTS = 2
PITCH_RANGE_MIN_DEG = 20.0
RMS_MAX_M = 0.003
LOO_MAX_M = 0.005
SV_RATIO_MAX = 100.0
HEIGHT_RESIDUAL_MAX_M = 0.003
DELTA_WARN_DEG = 5.0
R_DRIFT_MAX_M = 0.002
HEIGHT_DRIFT_MAX_M = 0.002
# "at R" only if every joint is this close to the first reading (decision L': about 5 encoder
# steps of 2 pi / 4096 rad). With this the apparent drift of a camera that did not move is
# 0.9 mm at most (test_r_drift_joint_tolerance.py), under half of R_DRIFT_MAX_M.
R_Q_MAX_RAD = 0.0075


class FitError(ValueError):
    """The data cannot be fitted (too few points, a line, a singular system)."""


@dataclasses.dataclass(frozen=True)
class Id0Obs:
    """One ID 0 point: the joint angles (5, as recorded) and the tag centre (optical frame)."""

    label: str
    q: tuple
    camera: tuple
    kind: str = 'pick'  # 'coarse', 'R' (counted once) or 'pick'


@dataclasses.dataclass(frozen=True)
class HeightObs:
    """One ID 1 spot: the centre of the tag in the optical frame (only its height is used)."""

    label: str
    camera: tuple


@dataclasses.dataclass(frozen=True)
class FitOptions:
    """Noise, the height of the ID 1 face, the fitted joints and the iteration limits."""

    sigma_point: float = SIGMA_POINT_M
    sigma_height: float = SIGMA_HEIGHT_M
    z_face: float = Z_FACE_M
    joints: tuple = FIT_JOINTS
    max_iterations: int = 40
    tolerance: float = 1e-8  # largest step [rad or m] at which the iteration stops


@dataclasses.dataclass
class FitResult:
    """Everything computed from the points; nan or None where it could not be computed."""

    converged: bool = False
    rotation: object = None  # optical -> base_link
    translation: object = None  # the optical origin in base_link
    delta_deg: dict = dataclasses.field(default_factory=dict)  # increments
    delta_sd_deg: dict = dataclasses.field(default_factory=dict)
    sigma_factor: float = 1.0  # at least 1: the covariance was widened by the residual
    sv_ratio: float = math.nan  # largest / smallest singular value, columns normalised
    rms_m: float = math.nan  # ID 0 residual (vector length), rms
    residual_m: object = None  # per ID 0 point
    loo_m: object = None  # per ID 0 point
    loo_max_m: float = math.nan
    height_residual_m: object = None  # per ID 1 spot
    fallback_rotation: object = None  # delta fixed at 0 (rigid Kabsch of the ID 0 points)
    fallback_translation: object = None
    fallback_rms_m: float = math.nan
    scale: float = math.nan
    warnings: tuple = ()
    n_id0: int = 0
    n_id1: int = 0


# ----------------------------------------------------------------------------- small helpers

def skew(v):
    """Return the matrix of the cross product with v."""
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def rotation_vector_matrix(w):
    """Return the rotation matrix of the rotation vector w (Rodrigues)."""
    angle = float(np.linalg.norm(w))
    if angle < 1e-14:
        return np.eye(3) + skew(w)
    k = skew(np.asarray(w) / angle)
    return np.eye(3) + math.sin(angle) * k + (1.0 - math.cos(angle)) * (k @ k)


def tag_offset_of_meta(meta):
    """Return tag_mount.offset_gripper_frame_m of a meta file (3 finite numbers) or raise."""
    mount = meta.get('tag_mount') if isinstance(meta, dict) else None
    value = mount.get('offset_gripper_frame_m') if isinstance(mount, dict) else None
    if (not isinstance(value, (list, tuple)) or len(value) != 3
            or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                   for v in value)):
        raise ex.InputError(
            'the meta file has no tag_mount.offset_gripper_frame_m of 3 finite numbers')
    return tuple(float(v) for v in value)


def recorded_zero_offsets(meta):
    """Return the zero_offset_deg recorded in a meta file; refuse a meta file that has none."""
    recorded = ex.recorded_offsets(meta)
    if recorded is None:
        raise ex.InputError(
            'the meta file has no record of zero_offset_deg: the increments cannot be related '
            'to the offsets that were in force')
    return recorded


def check_same_session(metas):
    """Raise InputError unless all meta files have the same zero offsets and calibration file."""
    first = None
    for meta in metas:
        recorded = recorded_zero_offsets(meta)
        identity = meta.get('identity') if isinstance(meta, dict) else {}
        key = (tuple(recorded[n] for n in ex.ANGLE_JOINTS),
               identity.get('follower_calibration_sha256'))
        if first is None:
            first = key
        elif key != first:
            raise ex.InputError(
                'the meta files recorded different zero offsets or calibration files (data from '
                'before and after an apply must not be mixed)')


LEGACY_TAG_SIDE_M = 0.060  # the side of a meta file without a tag block (before decision T)
TAG_SIDE_TOL_M = 1e-6  # two sides that differ by no more than this are the same side


def tag_side_of_meta(meta, role):
    """
    Return (side [m], how it is known) of the tag of a meta file.

    role: 'arm' (the ID 0 meta file) or 'ground' (the ID 1 meta file). The side is tag.size_m of
    the tag block (decision T, one tag: the one the CSV is about). Without a tag block the file is
    from before decision T: the arm uses tag_mount.tag_size_m, the ground uses
    LEGACY_TAG_SIDE_M. How it is known: 'tag block' or 'no tag block: assumed legacy 60 mm'.
    """
    block = meta.get('tag') if isinstance(meta, dict) else None
    size = block.get('size_m') if isinstance(block, dict) else None
    if isinstance(size, (int, float)) and not isinstance(size, bool) and math.isfinite(size):
        return float(size), 'tag block'
    legacy = LEGACY_TAG_SIDE_M
    mount = meta.get('tag_mount') if isinstance(meta, dict) else None
    mounted = mount.get('tag_size_m') if isinstance(mount, dict) else None
    if (role == 'arm' and isinstance(mounted, (int, float)) and not isinstance(mounted, bool)
            and math.isfinite(mounted)):
        legacy = float(mounted)
    return legacy, 'no tag block: assumed legacy 60 mm'


def _sha_of_meta(meta):
    identity = meta.get('identity') if isinstance(meta, dict) else None
    sha = identity.get('tags_yaml_sha256') if isinstance(identity, dict) else None
    return sha if isinstance(sha, str) and sha else None


def check_same_tags_yaml(meta0, meta1):
    """
    Raise InputError unless the ID 0 and the ID 1 meta files used the same tags.yaml.

    Both have identity.tags_yaml_sha256: they must be equal (the same rule as the points of one
    CSV, record.check_session). Neither has it (before decision T): accepted (both 60 mm). Only one
    has it: accepted only if tag.size_m of that one is LEGACY_TAG_SIDE_M within TAG_SIDE_TOL_M.
    """
    sha0, sha1 = _sha_of_meta(meta0), _sha_of_meta(meta1)
    if sha0 is None and sha1 is None:
        return
    side0, _ = tag_side_of_meta(meta0, 'arm')
    side1, _ = tag_side_of_meta(meta1, 'ground')
    if sha0 is not None and sha1 is not None:
        if sha0 == sha1:
            return
    else:
        recorded = side0 if sha0 is not None else side1
        if abs(recorded - LEGACY_TAG_SIDE_M) <= TAG_SIDE_TOL_M:
            return
    raise ex.InputError(
        'the ID 0 and ID 1 meta files were recorded with different tags.yaml (tags_yaml_sha256 '
        f'ID 0 {(sha0 or "none")[:8]}, ID 1 {(sha1 or "none")[:8]}; tag side ID 0 '
        f'{side0:.4f} m, ID 1 {side1:.4f} m): data from different tag sides must not be mixed')


def pitch_deg(q):
    """Return the pitch of the gripper (negative downward): -(lift + elbow + wrist_flex)."""
    return -(q[1] + q[2] + q[3]) * DEG


# ----------------------------------------------------------------------------- the fit

def _q_with(q, joints, delta):
    out = np.asarray(q, dtype=float).copy()
    for name, d in zip(joints, delta):
        out[Q_INDEX[name]] += d
    return out


def _delta_jacobian(chain, offset, q, joints, eps=1e-6):
    jac = np.zeros((3, len(joints)))
    for k, name in enumerate(joints):
        plus = np.asarray(q, dtype=float).copy()
        minus = plus.copy()
        plus[Q_INDEX[name]] += eps
        minus[Q_INDEX[name]] -= eps
        jac[:, k] = (tm.fk_tag(chain, plus, offset) - tm.fk_tag(chain, minus, offset)) / (2 * eps)
    return jac


def _system(chain, offset, id0, id1, options, rotation, translation, delta):
    """Return the weighted jacobian and residual at the given state."""
    n_par = 6 + len(options.joints)
    rows, res = [], []
    for o in id0:
        qd = _q_with(o.q, options.joints, delta)
        a = rotation @ np.asarray(o.camera, dtype=float)
        res.append((tm.fk_tag(chain, qd, offset) - (a + translation)) / options.sigma_point)
        j = np.zeros((3, n_par))
        j[:, 0:3] = skew(a)
        j[:, 3:6] = -np.eye(3)
        j[:, 6:] = _delta_jacobian(chain, offset, qd, options.joints)
        rows.append(j / options.sigma_point)
    for h in id1:
        a = rotation @ np.asarray(h.camera, dtype=float)
        res.append(np.array([(options.z_face - (a + translation)[2]) / options.sigma_height]))
        j = np.zeros((1, n_par))
        j[0, 0:3] = skew(a)[2]
        j[0, 5] = -1.0
        rows.append(j / options.sigma_height)
    return np.vstack(rows), np.concatenate(res)


def _gauss_newton(chain, offset, id0, id1, options, rotation, translation):
    """Return (rotation, translation, delta, jacobian, residual, converged)."""
    delta = np.zeros(len(options.joints))
    converged = False
    for _ in range(options.max_iterations):
        jw, rw = _system(chain, offset, id0, id1, options, rotation, translation, delta)
        step = -np.linalg.lstsq(jw, rw, rcond=1e-12)[0]
        rotation = rotation_vector_matrix(step[0:3]) @ rotation
        translation = translation + step[3:6]
        delta = delta + step[6:]
        if float(np.max(np.abs(step))) < options.tolerance:
            converged = True
            break
    jw, rw = _system(chain, offset, id0, id1, options, rotation, translation, delta)
    return rotation, translation, delta, jw, rw, converged


def fit(chain, tag_offset, id0, id1, options=None):
    """
    Fit the extrinsics and the zero-offset increments. Return a FitResult.

    Raises FitError for fewer than 4 ID 0 points or if they do not determine a pose. The ID 1
    heights are optional (without them there is no height constraint).
    """
    options = options or FitOptions()
    id0, id1 = list(id0), list(id1)
    if len(id0) < 4:
        raise FitError(f'{len(id0)} ID 0 points: at least 4 are needed')
    cam = np.array([o.camera for o in id0], dtype=float)
    fk0 = np.array([tm.fk_tag(chain, np.asarray(o.q, dtype=float), tag_offset) for o in id0])
    if not (np.all(np.isfinite(cam)) and np.all(np.isfinite(fk0))):
        raise FitError('an ID 0 point is not finite')
    try:
        r0, t0, flipped = ex.kabsch(cam, fk0)
    except ex.DegenerateError as exc:
        raise FitError(f'the ID 0 points do not determine a pose: {exc}') from exc
    result = FitResult(n_id0=len(id0), n_id1=len(id1))
    result.fallback_rotation, result.fallback_translation = r0, t0
    result.fallback_rms_m = ex.rms(ex.residuals(cam, fk0, r0, t0))
    result.scale = ex.similarity_scale(cam, fk0)
    warnings = []
    if flipped:
        warnings.append('the rigid fit needed the correction of a reflection')
    note = ex.scale_warning(result.scale)
    if note:
        warnings.append(note)
    rot, trans, delta, jw, rw, converged = _gauss_newton(
        chain, tag_offset, id0, id1, options, r0, t0)
    result.converged = converged
    result.rotation, result.translation = rot, trans
    result.delta_deg = {n: float(d * DEG) for n, d in zip(options.joints, delta)}
    n_eq, n_par = len(rw), jw.shape[1]
    factor = max(1.0, math.sqrt(float(rw @ rw) / (n_eq - n_par))) if n_eq > n_par else 1.0
    result.sigma_factor = factor
    cov = np.linalg.pinv(jw.T @ jw, rcond=1e-13) * factor ** 2
    sd = np.sqrt(np.diag(cov))
    result.delta_sd_deg = {n: float(sd[6 + k] * DEG) for k, n in enumerate(options.joints)}
    norms = np.linalg.norm(jw, axis=0)
    norms[norms == 0.0] = 1.0
    sv = np.linalg.svd(jw / norms, compute_uv=False)
    result.sv_ratio = float(sv[0] / sv[-1]) if sv[-1] > 0 else math.inf
    fk_fit = np.array([tm.fk_tag(chain, _q_with(o.q, options.joints, delta), tag_offset)
                       for o in id0])
    result.residual_m = np.linalg.norm(fk_fit - (cam @ rot.T + trans), axis=1)
    result.rms_m = ex.rms(result.residual_m)
    if id1:
        result.height_residual_m = np.array(
            [options.z_face - float((rot @ np.asarray(h.camera, dtype=float) + trans)[2])
             for h in id1])
    result.loo_m = _leave_out(chain, tag_offset, id0, id1, options, cam, fk_fit)
    result.loo_max_m = (float(np.max(result.loo_m)) if not np.any(np.isnan(result.loo_m))
                        else math.nan)
    result.warnings = tuple(warnings)
    return result


def _leave_out(chain, offset, id0, id1, options, cam, fk_fit):
    """Return the error [m] of each ID 0 point predicted by a fit that left out its group."""
    loo = np.full(len(id0), math.nan)
    for group in ex.groups_of(fk_fit):
        keep = [i for i in range(len(id0)) if i not in group]
        if len(keep) < 5:
            continue
        sub = [id0[i] for i in keep]
        try:
            sub_cam = np.array([o.camera for o in sub], dtype=float)
            sub_fk = np.array([tm.fk_tag(chain, np.asarray(o.q, dtype=float), offset)
                               for o in sub])
            r1, t1, _ = ex.kabsch(sub_cam, sub_fk)
            r2, t2, d2, _, _, _ = _gauss_newton(chain, offset, sub, id1, options, r1, t1)
        except (ex.DegenerateError, np.linalg.LinAlgError):
            continue
        for k in group:
            fk = tm.fk_tag(chain, _q_with(id0[k].q, options.joints, d2), offset)
            loo[k] = float(np.linalg.norm(fk - (r2 @ cam[k] + t2)))
    return loo


# ----------------------------------------------------------------------------- the judgement

def judge_fit(result, id0=(), id1=()):
    """
    Return (failures, undetermined, warnings).

    failures: one line per failed gate (an empty list means the data are accepted).
    undetermined: the joints whose standard deviation is over the target; they are "not
    determined" and are not candidates for an apply.
    warnings: lines that do not change the result.
    """
    failures, warnings = [], list(result.warnings)
    if not result.converged:
        failures.append('the fit did not converge')
    n_id0 = len(id0) or result.n_id0
    if n_id0 < MIN_ID0:
        failures.append(f'only {n_id0} ID 0 points, {MIN_ID0} or more are needed '
                        f'(coarse points included)')
    if id0:
        picks = sum(1 for o in id0 if o.kind == 'pick')
        if picks < MIN_PICKS:
            failures.append(f'only {picks} points chosen in place, {MIN_PICKS} or more are needed')
        pitches = [pitch_deg(o.q) for o in id0]
        if max(pitches) - min(pitches) < PITCH_RANGE_MIN_DEG:
            failures.append(f'the pitch range {max(pitches) - min(pitches):.1f} deg is under '
                            f'{PITCH_RANGE_MIN_DEG:.0f} deg')
    n_id1 = len(id1) or result.n_id1
    if n_id1 < MIN_SPOTS:
        failures.append(f'{n_id1} ID 1 spots, {MIN_SPOTS} are needed')
    if not math.isfinite(result.rms_m) or result.rms_m > RMS_MAX_M:
        failures.append(f'RMS {result.rms_m * 1000:.2f} mm is over {RMS_MAX_M * 1000:.1f} mm')
    if not math.isfinite(result.loo_max_m):
        failures.append('the leave-out could not be made')
    elif result.loo_max_m > LOO_MAX_M:
        failures.append(f'the largest leave-out error {result.loo_max_m * 1000:.2f} mm is over '
                        f'{LOO_MAX_M * 1000:.1f} mm')
    if not math.isfinite(result.sv_ratio) or result.sv_ratio > SV_RATIO_MAX:
        failures.append(f'the singular value ratio {result.sv_ratio:.0f} is over '
                        f'{SV_RATIO_MAX:.0f}')
    if result.height_residual_m is not None and len(result.height_residual_m):
        worst = float(np.max(np.abs(result.height_residual_m)))
        if worst > HEIGHT_RESIDUAL_MAX_M:
            failures.append(f'an ID 1 height residual {worst * 1000:.2f} mm is over '
                            f'{HEIGHT_RESIDUAL_MAX_M * 1000:.1f} mm')
    if not math.isfinite(result.scale) or abs(result.scale - 1.0) > ex.SCALE_FAIL:
        failures.append(f'the scale {result.scale:.4f} is not within 1 +- {ex.SCALE_FAIL}')
    undetermined = [n for n, sd in result.delta_sd_deg.items()
                    if not sd <= SD_TARGET_DEG.get(n, math.inf)]
    for n, d in result.delta_deg.items():
        if abs(d) > DELTA_WARN_DEG:
            warnings.append(f'the increment of {n} ({d:+.2f} deg) is over {DELTA_WARN_DEG:.0f} '
                            f'deg: check the data')
    return failures, undetermined, warnings


def new_zero_offsets(recorded, result, undetermined):
    """Return {joint: recorded + increment} for the joints that are determined."""
    return {n: recorded[n] + d for n, d in result.delta_deg.items() if n not in undetermined}


# ----------------------------------------------------------------------------- session checks

@dataclasses.dataclass(frozen=True)
class DriftResult:
    """The comparison of two observations of the tag at the fixed pose R."""

    comparable: bool  # False: the arm is not at the same pose
    drift_m: float  # the part that the arm's own motion does not explain
    ok: bool  # comparable and drift_m within the limit
    note: str = ''
    observed_m: float = math.nan  # | cam_later - cam_first |: what was seen
    explained_m: float = math.nan  # | R^T (FK(q_later) - FK(q_first)) |: the arm motion explains


def r_drift(chain, tag_offset, cam_first, q_first, cam_later, q_later, rotation,
            limit=R_DRIFT_MAX_M):
    """
    Compare two observations of the tag at the fixed pose R (camera coordinates [m]).

    The change that the forward kinematics explains (the arm did not come back to exactly the same
    angles) is subtracted: drift = | (cam_later - cam_first) - R^T (FK(q_later) - FK(q_first)) |.
    ``rotation`` is the (rough) optical -> base_link rotation. If a joint differs by more than
    R_Q_MAX_RAD the arm is not at R and nothing is compared.
    """
    q1, q2 = np.asarray(q_first, dtype=float), np.asarray(q_later, dtype=float)
    worst = float(np.max(np.abs(q2 - q1)))
    if not worst <= R_Q_MAX_RAD:
        return DriftResult(False, math.nan, False,
                           f'a joint differs by {worst:.4f} rad (over {R_Q_MAX_RAD})')
    moved = tm.fk_tag(chain, q2, tag_offset) - tm.fk_tag(chain, q1, tag_offset)
    explained = np.asarray(rotation, dtype=float).T @ moved
    observed = np.asarray(cam_later, dtype=float) - np.asarray(cam_first, dtype=float)
    drift = float(np.linalg.norm(observed - explained))
    return DriftResult(True, drift, drift <= limit, '', float(np.linalg.norm(observed)),
                       float(np.linalg.norm(explained)))


def drift_detail(result, rotation_name):
    """
    Return the text that says how a drift came about: observed, explained by the arm, unexplained.

    The drift of r_drift is the unexplained part: the vector of what was seen minus the vector that
    the arm motion explains (their lengths do not subtract). rotation_name says which optical to
    base_link rotation was used ('rough rotation' of auto, 'fitted rotation' of step 7).
    """
    return (f'observed {result.observed_m * 1000:.2f} mm, explained by the arm '
            f'{result.explained_m * 1000:.2f} mm, unexplained {result.drift_m * 1000:.2f} mm '
            f'({rotation_name})')


def height_drift(first_z, later_z, limit=HEIGHT_DRIFT_MAX_M):
    """Return (drift [m], ok) of the height of the same ID 1 spot seen twice."""
    drift = abs(float(later_z) - float(first_z))
    return drift, drift <= limit


def session_verdict(r_results, height_ok):
    """
    Return the reasons why the session is invalid (an empty list means valid).

    r_results: the DriftResult of every later R observation against the first one. A result that
    is not comparable is not counted as camera motion.
    """
    reasons = []
    if any(r.comparable and not r.ok for r in r_results):
        reasons.append('CAMERA_MOVED')
    if not height_ok:
        reasons.append('ID1_MOVED')
    return reasons
