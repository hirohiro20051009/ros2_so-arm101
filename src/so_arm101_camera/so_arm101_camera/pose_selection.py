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
Choice of the poses of ID 0 (C4, docs/design/camera_c4_relative_plan.md 3).

Pure functions (numpy only). Nothing here moves the arm, opens the camera or touches a file. The
tool of S3 will call these functions; the offline study (scratch scripts gate1.py, gate2b.py of
2026-11-24) is where the code comes from.

Frames: poses and tag positions are in base_link. The camera is described by the pose of its
OPTICAL frame in base_link: ``t`` (origin) and ``r`` (columns are the optical x, y, z axes).
"""

import dataclasses
import functools
import itertools
import math

import numpy as np

from so_arm101_ik import analytic_ik as ik
from so_arm101_ik import ik_move

from . import extrinsics as ex
from . import joint_offsets as jo
from . import tag_mount as tm

DEG = 180.0 / math.pi

# --- what the camera sees. The half angles are from the camera_info of the C2 meta file (K fx
# 612.63,
# fy 612.40, 640 x 480): atan(320 / fx) = 27.58 deg, atan(240 / fy) = 21.41 deg. The whole tag
# (0.06 m, about 2.45 deg at 0.7 m) must be inside, so the limits for the tag CENTRE are:
FOV_H_DEG = 25.1
FOV_V_DEG = 18.9
# The tool compares the limits with the camera_info it is given (fov_check). The limits are not
# changed by it. Only the four half angles from the principal point (K) are used; the distortion
# d is not used (it is 0 for the D415; not checked for another model).
FOV_WARN_MARGIN_DEG = 4.0  # a half angle this much over the limit is only a warning
INC_MAX_DEG = 50.0  # the detector fails at 60 deg; 50 is kept for margin
PERT_T_M = 0.05  # uncertainty of the rough camera position (per axis)
PERT_R_DEG = 5.0  # uncertainty of the rough camera orientation (per axis)
MARGIN_MIN_DEG = 3.0  # decision B' of 2026-11-24 (also for R)

# --- floor and the desk (docs 4). The floor checks of ik_move (0.048, 0.045) are not changed.
TCP_Z_MIN = 0.058  # candidate poses: TCP height (GOAL_FLOOR + 10 mm)
R_TCP_Z_MIN = 0.12
R_INC_MAX_DEG = 35.0
COARSE_TCP_Z_MIN = 0.12

# --- ID 1 (docs 3.2): the sheet is at most 70 mm square (half diagonal 0.0495 m)
EXCLUDE_RADIUS_M = 0.09
SPOTS_MIN_DISTANCE_M = 0.15
DEPTH_DIFF_MIN_M = 0.08  # a proposal: every failure of the study differed by 0.02 m or less
SPOT_X_MIN_M = 0.14  # centre of the sheet; decided with the user on 2026-11-24
LINK_RADIUS_M = 0.04  # a guess, for the line of sight test

# --- the camera (decision E)
WORK_CENTER = (0.22, 0.0, 0.10)
CAMERA_MIN_DISTANCE_M = 0.63  # decision J': the nearest row of the study with enough R candidates
CAMERA_MAX_DISTANCE_M = 0.82  # decision J': the farthest row of the study
CAMERA_MIN_HEIGHT_M = 0.45

# --- the checks of ik_move (decision Q). The planning does not repeat the limits of ik_move: it
# calls the functions of ik_move (goal_checks, start_checks, check_path), with a start that is
# shifted the way the arm really stops. The arm stops off its goal, and the next move of
# ik_move starts from the MEASURED pose, so a move that is 0.2 mm inside a limit on the nominal
# start can be refused on the measured one (S5, 2026-11-25: T -> R, 147.8 mm planned, 152.1 mm
# measured, the limit 150 mm).
# The shift of the start: for every joint the smallest and the largest value of q_meas - q_goal
# of the arrivals that were recorded (the joint_error column of moves.csv): S4 (25 arrivals,
# 2026-11-25) and S5 (6 arrivals, 2026-11-25), 31 arrivals of 2 sessions in all. 0 is included
# (the nominal start). No margin is added. UPDATE these two tuples when there is more data
# (the arrivals of the next sessions); the data is still thin, and the box mixes the poses.
START_OFFSET_MIN_RAD = (-0.00738, -0.00564, 0.0, -0.0094, 0.0)  # pan lift elbow wrist roll
START_OFFSET_MAX_RAD = (0.00854, 0.03989, 0.03827, 0.01726, 0.0069)
# The path (check_path) of the move is checked from the nominal start and from the shifted start
# that is the lowest (the floor of the path is what the shift of the start changes); every other
# shifted start is checked only as a point (check_path with the start alone: its range and floor).
# That is done only if the goal or the lowest start is lower than PATH_CHECK_Z_M; the line between
# two higher poses does not come near the floor of the path (0.045 m). The tests of the planning
# check every leg with the whole check_path at every corner.
PATH_CHECK_Z_M = 0.10
VIA_FRACTIONS = (0.5, 0.4, 0.6, 0.3, 0.7)  # where a via is tried on the way in joint space
T_POSE_DEG = (0.0, -22.0, 30.0, 83.0, 0.0)

# The tag normal in gripper_frame_link (the mean of the optical normals of the 13 points of C2,
# spread 2 deg; scratch c4_s1_20261124/s1b_result_run2.txt).
TAG_NORMAL_GRIPPER = (-0.9836, 0.138, 0.1164)

# The FIXED coarse candidates (pan, lift, elbow, wrist_flex in degrees; roll 0), in the order of
# the farthest point sampling among the poses that are visible from all of 16 assumed camera
# positions (15 in front of and above the arm, y -0.3..+0.3, and the C3-b camera), within the
# ik_move limits of T, TCP z >= 0.12 m. Source: scratch c4_s1_20261124/gate2b.py (sha256
# 3ee6d4eb73f894c18296490bfdbb7b1aa42af62d4eb75d3b0272f810f770885d), output
# gate2b_result_run3.txt (sha256
# 4a1b2ea49b1f924803d0fbf87b04afc4a664615e47cf5e948f20e3c413f2dda5).
# The angles are rounded to 0.1 deg from that output.
COARSE_Q_DEG = (
    (5.7, -48.6, 52.6, 26.0, 0.0),
    (11.5, -77.1, 36.0, 91.2, 0.0),
    (0.0, -48.6, 19.4, 79.2, 0.0),
    (11.5, -65.7, 47.0, 58.7, 0.0),
    (0.0, -60.0, 30.4, 89.6, 0.0),
    (0.0, -54.3, 36.0, 68.3, 0.0),
    (5.7, -60.0, 47.0, 43.0, 0.0),
    (5.7, -77.1, 41.5, 75.6, 0.0),
)

OBJECTIVE_TARGETS_DEG = (0.5, 0.5, 1.5)  # lift, elbow, wrist_flex


def coarse_poses():
    """Return the fixed coarse candidates as an array (n, 5) in radians."""
    return np.radians(np.array(COARSE_Q_DEG, dtype=float))


# ----------------------------------------------------------------------------- candidates

@dataclasses.dataclass
class Candidates:
    """A grid of poses with the positions of the TCP and of the tag centre and the tag normal."""

    q: np.ndarray  # (n, 5) radians
    pitch_deg: np.ndarray  # (n,) the pitch class of the grid (30, 40, ...: pitch = -value)
    tip: np.ndarray  # (n, 3)
    tag: np.ndarray  # (n, 3)
    normal: np.ndarray  # (n, 3) in base_link

    def __len__(self):
        return len(self.q)


def build_candidates(chain, tag_offset, pitches=(30.0, 40.0, 50.0, 60.0, 70.0), pans=None,
                     n_lift=36, n_elbow=36, tag_normal=TAG_NORMAL_GRIPPER, tip_z_min=0.05,
                     tag_z_min=0.08, tip_x_min=0.10):
    """
    Return the Candidates of a grid of pan, lift and elbow for each pitch (wrist_flex follows).

    pitch = -(lift + elbow + wrist_flex), roll 0, every joint within its limit. The loose filters
    (tip_z_min and so on) only drop poses that can never be used.
    """
    lower, upper = chain.joint_limits()
    pans = np.linspace(-0.9, 0.9, 19) if pans is None else np.asarray(pans, dtype=float)
    normal_g = np.asarray(tag_normal, dtype=float)
    normal_g = normal_g / np.linalg.norm(normal_g)
    qs, classes, tips, tags, normals = [], [], [], [], []
    for pitch in pitches:
        total = math.radians(pitch)
        for pan in pans:
            for lift in np.linspace(lower[1], upper[1], n_lift):
                for elbow in np.linspace(lower[2], upper[2], n_elbow):
                    wrist = total - lift - elbow
                    if not lower[3] <= wrist <= upper[3]:
                        continue
                    q = np.array([pan, lift, elbow, wrist, 0.0])
                    position, rotation = chain.fk(q)
                    position = np.asarray(position, dtype=float)
                    tag = tm.fk_tag(chain, q, tag_offset)
                    if position[2] < tip_z_min or tag[2] < tag_z_min or position[0] < tip_x_min:
                        continue
                    qs.append(q)
                    classes.append(pitch)
                    tips.append(position)
                    tags.append(tag)
                    normals.append(np.asarray(rotation, dtype=float) @ normal_g)
    return Candidates(
        np.array(qs).reshape(-1, 5), np.array(classes), np.array(tips).reshape(-1, 3),
        np.array(tags).reshape(-1, 3), np.array(normals).reshape(-1, 3))


def _rotation(axis, angle):
    k = np.zeros(3)
    k[axis] = 1.0
    s = jo.skew(k)
    return np.eye(3) + math.sin(angle) * s + (1.0 - math.cos(angle)) * (s @ s)


def perturbations(shift=PERT_T_M, angle_deg=PERT_R_DEG):
    """Return the 189 (shift vector, rotation) pairs: 27 shifts times 7 rotations."""
    angle = math.radians(angle_deg)
    rotations = [np.eye(3)] + [_rotation(a, s * angle) for a in range(3) for s in (-1, 1)]
    out = []
    for ix in (-1, 0, 1):
        for iy in (-1, 0, 1):
            for iz in (-1, 0, 1):
                for rot in rotations:
                    out.append((np.array([ix, iy, iz], dtype=float) * shift, rot))
    return out


def incidence_deg(tag, normal, t):
    """Return the angle [deg] between the tag normal and the direction to the camera."""
    v = np.asarray(t, dtype=float) - np.asarray(tag, dtype=float)
    v = np.atleast_2d(v)
    n = np.atleast_2d(np.asarray(normal, dtype=float))
    cosine = np.einsum('ij,ij->i', n, v) / np.linalg.norm(v, axis=1)
    return np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0)))


def in_view(tag, normal, t, r, inc_max=INC_MAX_DEG, fov_h=FOV_H_DEG, fov_v=FOV_V_DEG):
    """Return a boolean array: the tag is in front, within the incidence and the field of view."""
    tag = np.atleast_2d(np.asarray(tag, dtype=float))
    pc = (tag - np.asarray(t, dtype=float)) @ np.asarray(r, dtype=float)
    ah = np.degrees(np.arctan2(np.abs(pc[:, 0]), pc[:, 2]))
    av = np.degrees(np.arctan2(np.abs(pc[:, 1]), pc[:, 2]))
    inc = incidence_deg(tag, normal, t)
    return (pc[:, 2] > 0.3) & (inc <= inc_max) & (ah <= fov_h) & (av <= fov_v)


def fov_check(k, width, height):
    """
    Return (status, edges, margin_h, margin_v): the half angles of the image against the limits.

    edges are the four half angles [deg] from the principal point of K (left, right, up, down).
    margin_h and margin_v are the smaller side minus FOV_H_DEG and FOV_V_DEG. status is 'stop' if
    a limit is over the smaller half angle (or K and the size cannot be used: edges is then None),
    'warn' if a half angle is more than FOV_WARN_MARGIN_DEG over its limit, else 'ok'.
    """
    try:
        fx, cx, fy, cy = float(k[0]), float(k[2]), float(k[4]), float(k[5])
        w, h = float(width), float(height)
    except (TypeError, ValueError, IndexError):
        return 'stop', None, None, None
    if not all(math.isfinite(v) for v in (fx, cx, fy, cy, w, h)) or min(fx, fy, w, h) <= 0.0:
        return 'stop', None, None, None
    edges = {'left': math.degrees(math.atan(cx / fx)),
             'right': math.degrees(math.atan((w - cx) / fx)),
             'up': math.degrees(math.atan(cy / fy)),
             'down': math.degrees(math.atan((h - cy) / fy))}
    margin_h = min(edges['left'], edges['right']) - FOV_H_DEG
    margin_v = min(edges['up'], edges['down']) - FOV_V_DEG
    if margin_h < 0.0 or margin_v < 0.0:
        return 'stop', edges, margin_h, margin_v
    if margin_h > FOV_WARN_MARGIN_DEG or margin_v > FOV_WARN_MARGIN_DEG:
        return 'warn', edges, margin_h, margin_v
    return 'ok', edges, margin_h, margin_v


def view_margins(tag, normal, t, r, perts=None):
    """
    Return (margin, incidence): the worst slack [deg] over the perturbations, and the incidence.

    The slack of one camera pose is min(INC_MAX - incidence, FOV_H - angle_h, FOV_V - angle_v).
    A tag behind the camera (or nearer than 0.3 m in front) has a very negative slack. The
    incidence is the one at the camera itself.
    """
    perts = perturbations() if perts is None else perts
    tag = np.asarray(tag, dtype=float)
    normal = np.asarray(normal, dtype=float)
    t = np.asarray(t, dtype=float)
    r = np.asarray(r, dtype=float)
    worst = np.full(len(tag), 1e9)
    for shift, rot in perts:
        tc = t + shift
        pc = (tag - tc) @ (rot @ r)
        inc = incidence_deg(tag, normal, tc)
        ah = np.degrees(np.arctan2(np.abs(pc[:, 0]), pc[:, 2]))
        av = np.degrees(np.arctan2(np.abs(pc[:, 1]), pc[:, 2]))
        slack = np.minimum(INC_MAX_DEG - inc, np.minimum(FOV_H_DEG - ah, FOV_V_DEG - av))
        worst = np.minimum(worst, np.where(pc[:, 2] > 0.3, slack, -1e9))
    return worst, incidence_deg(tag, normal, t)


# ----------------------------------------------------------------------------- rough extrinsics

def rough_extrinsics(camera_points, fk_points):
    """
    Return (rotation, translation) of the optical frame in base_link from 3 or more points.

    The joint zero offsets are fixed (the forward kinematics of the recorded angles). Raises
    ValueError for fewer than 3 points or points on a line.
    """
    cam = np.asarray(camera_points, dtype=float).reshape(-1, 3)
    fk = np.asarray(fk_points, dtype=float).reshape(-1, 3)
    if len(cam) < 3 or len(cam) != len(fk):
        raise ValueError(f'{len(cam)} points: at least 3 are needed for the rough extrinsics')
    try:
        rotation, translation, _ = ex.kabsch(cam, fk)
    except ex.DegenerateError as exc:
        raise ValueError(f'the points do not determine a pose: {exc}') from exc
    return rotation, translation


def camera_warnings(t, center=WORK_CENTER):
    """
    Return [(name, detail)] for a camera that is too near to, too far from or too low for the work.

    The distance is from the optical origin to ``center``, the height is z of the optical origin
    (base_link: the mounting plane is z = -0.0024 m, which is about the desk).
    """
    t = np.asarray(t, dtype=float)
    out = []
    distance = float(np.linalg.norm(t - np.asarray(center, dtype=float)))
    if distance < CAMERA_MIN_DISTANCE_M:
        out.append(('CAMERA_TOO_CLOSE',
                    f'{distance:.2f} m from the work area (at least {CAMERA_MIN_DISTANCE_M} m). '
                    'A candidate of R is very likely not found. Moving the camera farther away '
                    'and putting it again is recommended'))
    if distance > CAMERA_MAX_DISTANCE_M:
        out.append(('CAMERA_TOO_FAR',
                    f'{distance:.2f} m from the work area: farther than the range that was '
                    f'checked (up to {CAMERA_MAX_DISTANCE_M} m). The candidates of R and the '
                    'accuracy have not been checked'))
    if t[2] < CAMERA_MIN_HEIGHT_M:
        out.append(('CAMERA_TOO_LOW',
                    f'{t[2]:.2f} m high (at least {CAMERA_MIN_HEIGHT_M} m)'))
    return out


# ----------------------------------------------------------------------------- validity and R

def horizontal_ok(cands, spots, radius=EXCLUDE_RADIUS_M):
    """Return a boolean array: the TCP and the tag centre are ``radius`` or more from each spot."""
    ok = np.ones(len(cands), dtype=bool)
    for x, y in spots:
        for position in (cands.tip, cands.tag):
            ok &= np.hypot(position[:, 0] - x, position[:, 1] - y) >= radius
    return ok


def valid_mask(cands, margin, spots=(), floor=TCP_Z_MIN, margin_min=MARGIN_MIN_DEG,
               radius=EXCLUDE_RADIUS_M):
    """Return the candidates that pass the floor, the view margin and the distance to the spots."""
    mask = (cands.tip[:, 2] >= floor) & (np.asarray(margin) >= margin_min)
    if len(spots):
        mask &= horizontal_ok(cands, spots, radius)
    return mask


def r_candidates(cands, margin, incidence, floor=TCP_Z_MIN, margin_min=MARGIN_MIN_DEG):
    """Return the indices of the candidates for R, the largest view margin first."""
    ok = ((cands.tip[:, 2] >= max(floor, R_TCP_Z_MIN)) & (np.asarray(margin) >= margin_min)
          & (np.asarray(incidence) <= R_INC_MAX_DEG))
    index = np.where(ok)[0]
    return [int(i) for i in index[np.argsort(-np.asarray(margin)[index], kind='stable')]]


@functools.lru_cache(maxsize=1)
def start_offsets():
    """Return the shifts of the start [rad] (5,): the corners of the box, and 0."""
    ranges = zip(START_OFFSET_MIN_RAD, START_OFFSET_MAX_RAD)
    corners = itertools.product(*[sorted({low, high}) for low, high in ranges])
    return (np.zeros(5),) + tuple(np.array(c, dtype=float) for c in corners)


def _key(q):
    return tuple(round(float(v), 9) for v in q)


@functools.lru_cache(maxsize=400000)
def _problems(q_from, q_to, nominal):
    """Return ((code, detail), ...) of the checks of ik_move for the move; () if it passes."""
    goal = np.array(q_to)
    found = {}
    shifts = (np.zeros(5),) if nominal else start_offsets()
    starts = [np.array(q_from) + shift for shift in shifts]
    lowest = min(range(len(starts)), key=lambda n: float(ik.fk(starts[n])[0][2]))
    low_z = float(ik.fk(starts[lowest])[0][2])
    deep = min(float(ik.fk(goal)[0][2]), low_z) < PATH_CHECK_Z_M
    for n, start in enumerate(starts):
        for code, detail in ik_move.goal_checks(goal, start) + ik_move.start_checks(start):
            found.setdefault(code, detail)
        if n == 0 or n == lowest:
            check = ik_move.check_path([start, goal]) if (n == 0 or deep) else None
        else:
            check = ik_move.check_path([start]) if deep else None
        if check is not None:
            for code in check.reasons:
                found.setdefault(code, 'the path from the start to the goal (lowest z %.4f m)' %
                                 check.min_z)
        if found and n == 0:
            break  # the nominal start already fails: the shifted starts cannot make it pass
    return tuple(found.items())


def leg_problems(q_from, q_to, nominal=False):
    """
    Return [(code, detail)] that ik_move would refuse for the move q_from -> q_to [rad].

    The checks are the ones of ik_move itself (goal_checks, start_checks, check_path), run at the
    nominal start and at the start shifted by the corners of START_OFFSET_*. nominal=True runs
    the nominal start only.
    """
    return list(_problems(_key(q_from), _key(q_to), bool(nominal)))


def leg_ok(q_from, q_to, nominal=False):
    """Return True if ik_move does not refuse the move q_from -> q_to at any shifted start."""
    return not _problems(_key(q_from), _key(q_to), bool(nominal))


def via_between(q_from, q_to):
    """
    Return a via [rad] on the way from q_from to q_to, or None.

    The points of VIA_FRACTIONS of the way in joint space are tried in that order. A via must
    pass the checks of ik_move (both halves, the goal checks included) and have the TCP z of the
    candidates (TCP_Z_MIN).
    """
    start, goal = np.asarray(q_from, dtype=float), np.asarray(q_to, dtype=float)
    for fraction in VIA_FRACTIONS:
        via = start + (goal - start) * fraction
        if (float(ik.fk(via)[0][2]) >= TCP_Z_MIN and leg_ok(start, via) and leg_ok(via, goal)):
            return via
    return None


def connectable(q_from, q_to):
    """Return True if the move q_from -> q_to passes directly or through one via."""
    return leg_ok(q_from, q_to) or via_between(q_from, q_to) is not None


# ----------------------------------------------------------------------------- ID 1 placement

def arm_polyline(chain, q, tag):
    """Return the points of the arm (base, every joint frame, the tag centre) as an array."""
    points = [np.zeros(3)]
    for _, (position, _rotation) in chain.frames(np.asarray(q, dtype=float)).items():
        points.append(np.asarray(position, dtype=float))
    points.append(np.asarray(tag, dtype=float))
    return np.array(points)


def in_shadow(points, camera_t, polyline, radius=LINK_RADIUS_M, samples=40):
    """Return a boolean array: the line of sight from the camera to a point passes the arm."""
    points = np.atleast_2d(np.asarray(points, dtype=float))
    camera_t = np.asarray(camera_t, dtype=float)
    a, b = polyline[:-1], polyline[1:]
    ab = b - a
    ab2 = (ab * ab).sum(axis=1) + 1e-12
    fractions = np.linspace(0.05, 0.95, samples)[:, None]
    result = np.zeros(len(points), dtype=bool)
    for n, point in enumerate(points):
        line = camera_t + (point - camera_t) * fractions
        u = np.clip(((line[:, None, :] - a[None]) * ab[None]).sum(axis=2) / ab2[None], 0.0, 1.0)
        closest = a[None] + u[..., None] * ab[None]
        distance = np.linalg.norm(line[:, None, :] - closest, axis=2)
        result[n] = bool(distance.min() < radius)
    return result


def id1_warnings(spots, r_tip, r_tag, shadowed=None):
    """
    Return [(name, detail)]: the reasons why the two ID 1 spots must be placed again.

    spots: [(x, y), (x, y)] in base_link (the centres of the sheets); r_tip, r_tag: the TCP and the
    tag centre at R; shadowed: one boolean per spot (the spot is in the shadow of the arm at R).
    NEAR_R, IN_SHADOW, SPOTS_CLOSE, DEPTH_DIFF_SMALL, TOO_NEAR_BASE.
    """
    out = []
    for i, (x, y) in enumerate(spots):
        near = min(math.hypot(x - r_tip[0], y - r_tip[1]), math.hypot(x - r_tag[0], y - r_tag[1]))
        if near < EXCLUDE_RADIUS_M:
            out.append(('NEAR_R',
                        f'spot {i + 1} is {near:.3f} m from R (under {EXCLUDE_RADIUS_M})'))
        if shadowed is not None and shadowed[i]:
            out.append(('IN_SHADOW', f'spot {i + 1} is in the shadow of the arm at R'))
        if x < SPOT_X_MIN_M:
            out.append(('TOO_NEAR_BASE',
                        f'spot {i + 1} has x = {x:.3f} m (under {SPOT_X_MIN_M})'))
    if len(spots) == 2:
        (x1, y1), (x2, y2) = spots
        distance = math.hypot(x2 - x1, y2 - y1)
        if distance < SPOTS_MIN_DISTANCE_M:
            out.append(('SPOTS_CLOSE',
                        f'the spots are {distance:.3f} m apart (under {SPOTS_MIN_DISTANCE_M})'))
        if abs(x2 - x1) < DEPTH_DIFF_MIN_M:
            out.append(('DEPTH_DIFF_SMALL',
                        f'the spots differ by {abs(x2 - x1):.3f} m in x '
                        f'(under {DEPTH_DIFF_MIN_M})'))
    return out


# ----------------------------------------------------------------------------- information

def info_blocks(cands, chain, tag_offset, t_est, sigma=jo.SIGMA_POINT_M, indices=None):
    """
    Return the normal matrices (n, 9, 9) of the ID 0 points of the candidates.

    The columns are the rotation (3), the translation (3) and the increments of lift, elbow and
    wrist_flex. ``t_est`` is the (rough) optical origin: a point uses R cam = tag - t_est.
    """
    index = np.arange(len(cands)) if indices is None else np.asarray(indices, dtype=int)
    blocks = np.zeros((len(index), 9, 9))
    for k, i in enumerate(index):
        a = cands.tag[i] - np.asarray(t_est, dtype=float)
        j = np.zeros((3, 9))
        j[:, 0:3] = jo.skew(a)
        j[:, 3:6] = -np.eye(3)
        j[:, 6:] = jo._delta_jacobian(chain, tag_offset, cands.q[i], jo.FIT_JOINTS)
        j /= sigma
        blocks[k] = j.T @ j
    return blocks


def height_info(spots, t_est, sigma_height=jo.SIGMA_HEIGHT_M, z_face=jo.Z_FACE_M):
    """Return the (9, 9) normal matrix of the ID 1 height constraints of the spots."""
    info = np.zeros((9, 9))
    for x, y in spots:
        a = np.array([x, y, z_face]) - np.asarray(t_est, dtype=float)
        j = np.zeros((1, 9))
        j[0, 0:3] = jo.skew(a)[2]
        j[0, 5] = -1.0
        j /= sigma_height
        info += j.T @ j
    return info


def delta_sd_deg(info):
    """Return the standard deviations [deg] of the three increments for a normal matrix."""
    cov = np.linalg.pinv(info, rcond=1e-13)
    return np.sqrt(np.array([cov[6, 6], cov[7, 7], cov[8, 8]])) * DEG


def objective(sd_deg, targets=OBJECTIVE_TARGETS_DEG):
    """Return the largest ratio of the standard deviations to their targets (smaller is better)."""
    return float(np.max(np.asarray(sd_deg) / np.asarray(targets)))


@dataclasses.dataclass
class Selection:
    """The result of greedy_select."""

    chosen: list  # indices that were detected, in the order taken
    tried: list  # every index that was attempted (detected or not)
    info: np.ndarray  # the normal matrix after the chosen points


def greedy_select(cands, blocks, base_info, valid, detect, used_q=(), n_max=14, max_tries=20,
                  min_q_distance=0.15, height=None):
    """
    Choose the poses in place, one at a time.

    At each step the pitch class changes in turn (-30, -40, ... among those that have valid
    candidates). Among the valid candidates of the class that are at least ``min_q_distance`` rad
    (joints 1 to 4) from every pose taken so far, the one that gives the smallest objective (the
    largest ratio of a standard deviation to its target) is attempted. ``detect(index) -> bool``
    says whether the tag was found there (the tool tries the pose; a study simulates it); a pose
    that is not detected is skipped. Stops after n_max detections or max_tries attempts.

    blocks: the normal matrices of every candidate (info_blocks). base_info: the normal matrix of
    the points already taken (coarse, R). height: the normal matrix of the ID 1 heights (or None).
    used_q: the joint angles (m, 5) of the points already taken, which are not candidates.
    """
    info = np.array(base_info, dtype=float)
    extra = np.zeros((9, 9)) if height is None else np.asarray(height, dtype=float)
    taken_q = [np.asarray(q, dtype=float)[:4] for q in used_q]
    tried = set()
    chosen, attempts = [], []
    candidates = np.where(np.asarray(valid))[0]
    classes = sorted({float(cands.pitch_deg[i]) for i in candidates})
    turn = 0
    while len(chosen) < n_max and len(attempts) < max_tries and classes:
        wanted = classes[turn % len(classes)]
        turn += 1
        index = np.array([i for i in candidates
                          if cands.pitch_deg[i] == wanted and int(i) not in tried], dtype=int)
        if len(index) and taken_q:
            gap = np.linalg.norm(
                cands.q[index][:, None, :4] - np.array(taken_q)[None], axis=2).min(axis=1)
            index = index[gap >= min_q_distance]
        if not len(index):
            if turn > 4 * len(classes):
                break
            continue
        stack = info[None] + extra[None] + blocks[index]
        cov = np.linalg.pinv(stack, rcond=1e-13)
        sd = np.sqrt(np.stack([cov[:, 6, 6], cov[:, 7, 7], cov[:, 8, 8]], axis=1)) * DEG
        ratio = np.max(sd / np.array(OBJECTIVE_TARGETS_DEG), axis=1)
        best = int(index[int(np.argmin(ratio))])
        tried.add(best)
        attempts.append(best)
        if not detect(best):
            continue
        chosen.append(best)
        taken_q.append(cands.q[best][:4])
        info = info + blocks[best]
    return Selection(chosen, attempts, info)


def candidates_from_q(chain, tag_offset, q, tag_normal=TAG_NORMAL_GRIPPER):
    """Return the Candidates of given joint angles (n, 5); the pitch class is -pitch in deg."""
    q = np.atleast_2d(np.asarray(q, dtype=float))
    normal_g = np.asarray(tag_normal, dtype=float)
    normal_g = normal_g / np.linalg.norm(normal_g)
    tips, tags, normals = [], [], []
    for row in q:
        position, rotation = chain.fk(row)
        tips.append(np.asarray(position, dtype=float))
        tags.append(tm.fk_tag(chain, row, tag_offset))
        normals.append(np.asarray(rotation, dtype=float) @ normal_g)
    return Candidates(q.copy(), (q[:, 1] + q[:, 2] + q[:, 3]) * DEG, np.array(tips),
                      np.array(tags), np.array(normals))
