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
Where to put the ID 1 sheet (no ROS, no arm): the places, the guidance and its checks.

The places are chosen from the rough camera pose (the coarse points), the camera_info and the
arm at R. A place is a circle (radius CIRCLE_RADIUS_M): the sheet may be put anywhere in it, so the
conditions are checked at the centre and at CIRCLE_POINTS points of the circle, not only at the
centre. The conditions of one place: the range, TOO_NEAR_BASE, NEAR_R, IN_SHADOW (the same
functions as the warnings of auto_session), the incidence (INCIDENCE_MAX_DEG) and the margin
of the image: the outline of the sheet (SHEET_SIDE_M, a square, with several yaw angles; the
worst one counts) must be MARGIN_PX inside the image. The pairs (SPOTS_CLOSE, DEPTH_DIFF_SMALL)
are checked at the centres. Approximations: the lens distortion is ignored (the D415 colour
camera has none in camera_info), the arm is the polyline of its joint frames, and IN_SHADOW looks
at the line of sight to the centre of the sheet only, not to the four corners
(pose_selection.in_shadow); the sheet lies flat on the desk at the height of its face (Z_FACE_M).
"""

import dataclasses
import math

import numpy as np

from . import auto_session as au
from . import joint_offsets as jo
from . import pose_selection as ps

CIRCLE_RADIUS_M = 0.03  # the sheet may be put anywhere within this of the place (user, 11-25)
CIRCLE_POINTS = 16  # points on the circle (and the centre) at which the conditions are checked
MARGIN_PX = 40  # the outline of the sheet must be this far inside the image
SHEET_SIDE_M = 0.070  # the outline of the sheet (the tag is 0.060 m; the white margin counts)
YAWS_DEG = (0.0, 45.0)  # a hand puts the sheet at any yaw: the worse of these counts
INCIDENCE_MAX_DEG = 50.0  # the only definition: the tools read it from here (ID 1 incidence)
GRID_STEP_M = 0.01
MIN_DEPTH_M = 0.1  # nearer than this to the camera plane: behind the camera / not usable
POLL_HZ = 5.0  # the update rate of the live line


@dataclasses.dataclass(frozen=True)
class CameraModel:
    """The rough pose of the optical frame in base_link and its pinhole (camera_info)."""

    rotation: np.ndarray  # optical -> base_link (3, 3)
    translation: np.ndarray  # the optical origin in base_link (3,)
    k: tuple  # camera_info.k (9)
    width: int
    height: int


@dataclasses.dataclass
class Plan:
    """The places (centres, base_link x, y), or no place and the reason in one line."""

    points: list
    reason: str = ''
    counts: dict = dataclasses.field(default_factory=dict)


def camera_from(rotation, translation, camera_info):
    """Return the CameraModel; camera_info is the dict of record.camera_extra()['camera_info']."""
    return CameraModel(np.asarray(rotation, dtype=float), np.asarray(translation, dtype=float),
                       tuple(float(v) for v in camera_info['k']), int(camera_info['width']),
                       int(camera_info['height']))


def project(camera, points):
    """Return (u, v, depth) of the base_link points (n, 3) in the image (no distortion)."""
    pc = (np.atleast_2d(np.asarray(points, dtype=float)) - camera.translation) @ camera.rotation
    fx, cx, fy, cy = camera.k[0], camera.k[2], camera.k[4], camera.k[5]
    depth = pc[:, 2]
    safe = np.where(depth > 1e-9, depth, 1e-9)
    return fx * pc[:, 0] / safe + cx, fy * pc[:, 1] / safe + cy, depth


def outline_points(xy, yaw_deg, side=SHEET_SIDE_M, z=jo.Z_FACE_M):
    """Return the centre and the 4 corners (5, 3) of a flat square at xy with the yaw."""
    h = side / 2.0
    a = math.radians(yaw_deg)
    c, s = math.cos(a), math.sin(a)
    corners = [(sx * h, sy * h) for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
    pts = [(0.0, 0.0)] + corners
    return np.array([[xy[0] + c * px - s * py, xy[1] + s * px + c * py, z] for px, py in pts])


def circle_xy(center, radius=CIRCLE_RADIUS_M, n=CIRCLE_POINTS):
    """Return the centre and n points of the circle (n + 1, 2)."""
    out = [(float(center[0]), float(center[1]))]
    for i in range(n):
        a = 2.0 * math.pi * i / n
        out.append((float(center[0]) + radius * math.cos(a),
                    float(center[1]) + radius * math.sin(a)))
    return out


def point_reasons(xy, camera, r_tip, r_tag, shadow_fn, margin_px=MARGIN_PX, yaws=YAWS_DEG):
    """
    Return the names of the conditions that fail when the sheet centre is exactly at xy.

    OUT_OF_RANGE, TOO_NEAR_BASE, NEAR_R, IN_SHADOW (auto_session / pose_selection), INCIDENCE
    (over INCIDENCE_MAX_DEG), OUT_OF_IMAGE (a corner of the outline, at any of the yaws, is not
    MARGIN_PX inside the image, or is behind the camera).
    """
    x, y = float(xy[0]), float(xy[1])
    names = []
    if not au._in_range((x, y)):  # pylint: disable=protected-access
        names.append('OUT_OF_RANGE')
    if x < ps.SPOT_X_MIN_M:
        names.append('TOO_NEAR_BASE')
    near = min(math.hypot(x - r_tip[0], y - r_tip[1]), math.hypot(x - r_tag[0], y - r_tag[1]))
    if near < ps.EXCLUDE_RADIUS_M:
        names.append('NEAR_R')
    centre = np.array([[x, y, jo.Z_FACE_M]])
    if bool(shadow_fn(centre)[0]):
        names.append('IN_SHADOW')
    if float(ps.incidence_deg(centre[0], [0.0, 0.0, 1.0], camera.translation)[0]) \
            > INCIDENCE_MAX_DEG:
        names.append('INCIDENCE')
    for yaw in yaws:
        u, v, depth = project(camera, outline_points((x, y), yaw))
        inside = (depth > MIN_DEPTH_M) & (u >= margin_px) & (u <= camera.width - margin_px) \
            & (v >= margin_px) & (v <= camera.height - margin_px)
        if not bool(np.all(inside)):
            names.append('OUT_OF_IMAGE')
            break
    return names


def place_reasons(center, camera, r_tip, r_tag, shadow_fn, radius=CIRCLE_RADIUS_M, **kwargs):
    """Return the sorted names that fail at the centre or on the circle (the checked points)."""
    names = set()
    for xy in circle_xy(center, radius):
        names.update(point_reasons(xy, camera, r_tip, r_tag, shadow_fn, **kwargs))
    return sorted(names)


def grid(step=GRID_STEP_M):
    """Return the candidate centres in a fixed order (x, then y)."""
    xs = np.arange(au.SPOT_X_RANGE_M[0], au.SPOT_X_RANGE_M[1] + 1e-9, step)
    ys = np.arange(au.SPOT_Y_RANGE_M[0], au.SPOT_Y_RANGE_M[1] + 1e-9, step)
    return [(round(float(x), 6), round(float(y), 6)) for x in xs for y in ys]


def usable_places(camera, r_tip, r_tag, shadow_fn, radius=CIRCLE_RADIUS_M, **kwargs):
    """Return (places, counts): the centres whose circle passes, and how many fail each name."""
    places, counts = [], {}
    for centre in grid():
        names = place_reasons(centre, camera, r_tip, r_tag, shadow_fn, radius, **kwargs)
        if not names:
            places.append(centre)
        for name in names:
            counts[name] = counts.get(name, 0) + 1
    return places, counts


def work_center():
    """Return (x, y) of the middle of the range (the first place is the nearest to it)."""
    return (sum(au.SPOT_X_RANGE_M) / 2.0, sum(au.SPOT_Y_RANGE_M) / 2.0)


def _round_key(value):
    return round(float(value), 9)


def _complete(first, places, n, gap):
    """Return the n places that start with `first` (each next one the farthest), or None."""
    chosen = [first]
    while len(chosen) < n:
        best, best_score = None, None
        for p in places:
            dists = [math.hypot(p[0] - c[0], p[1] - c[1]) for c in chosen]
            if min(dists) < gap:
                continue
            if len(chosen) == 1 and abs(p[0] - chosen[0][0]) < ps.DEPTH_DIFF_MIN_M:
                continue
            score = _round_key(min(dists))
            if best is None or score > best_score:
                best, best_score = p, score
        if best is None:
            return None
        chosen.append(best)
    return chosen


def choose(places, n=2, radius=CIRCLE_RADIUS_M):
    """
    Return (points, reason), the n places or none and why.

    The first place is the nearest to the middle of the range; each next
    one is the farthest from those chosen (the largest smallest distance). A place must be
    SPOTS_MIN_DISTANCE_M away (and the circles must not overlap) from every chosen one; the second
    must also differ in x by DEPTH_DIFF_MIN_M (the pair rules of id1_warnings, at the centres).
    If the nearest place leaves no room for the others, the next nearest is tried as the first
    (so that a pair that exists is found). The same input gives the same places (ties: the
    smaller x, then the smaller y).
    """
    if not places:
        return [], 'no place passes the conditions'
    mid = work_center()
    gap = max(ps.SPOTS_MIN_DISTANCE_M, 2.0 * radius)
    order = sorted(places, key=lambda p: (_round_key(math.hypot(p[0] - mid[0], p[1] - mid[1])),
                                          p[0], p[1]))
    for first in order:
        chosen = _complete(first, places, n, gap)
        if chosen is not None:
            return chosen, ''
    return [], (f'no {n} places can be chosen (each must be {gap:.2f} m from the others, and the '
                f'second {ps.DEPTH_DIFF_MIN_M} m apart in x)')


def radius_with_places(camera, r_tip, r_tag, shadow_fn, start=CIRCLE_RADIUS_M, step=0.005, **kw):
    """Return the largest radius (a multiple of step below start) that has places, or None."""
    radius = start - step
    while radius >= -1e-9:
        places, _ = usable_places(camera, r_tip, r_tag, shadow_fn, max(radius, 0.0), **kw)
        if places:
            return round(max(radius, 0.0), 4)
        radius -= step
    return None


def plan_spots(camera, r_tip, r_tag, shadow_fn, n=2, radius=CIRCLE_RADIUS_M, **kwargs):
    """
    Return the Plan of n places.

    With no place, the reason is one line and the radius is NOT made smaller (the line only tells
    which radius would give places).
    """
    places, counts = usable_places(camera, r_tip, r_tag, shadow_fn, radius, **kwargs)
    if not places:
        listed = ', '.join(f'{k} {v}' for k, v in sorted(counts.items()))
        found = radius_with_places(camera, r_tip, r_tag, shadow_fn, radius, **kwargs)
        hint = (f'a radius of {found * 100:.1f} cm would have places' if found is not None
                else 'no place even with a radius of 0')
        return Plan([], f'no place for ID 1: every one of the {len(grid())} grid points fails '
                        f'({listed}); {hint}', counts)
    points, reason = choose(places, n, radius)
    return Plan(points if not reason else [], reason, counts)


# ------------------------------------------------------------------------------ guidance

def direction_text(target, current):
    """Return the move of the sheet to the target, e.g. 'forward 3.2 cm, left 1.5 cm'."""
    dx, dy = target[0] - current[0], target[1] - current[1]
    parts = [f'{"forward" if dx >= 0 else "back"} {abs(dx) * 100:.1f} cm',
             f'{"left" if dy >= 0 else "right"} {abs(dy) * 100:.1f} cm']
    return ', '.join(parts)


def distance_m(target, current):
    return math.hypot(target[0] - current[0], target[1] - current[1])


def is_ok(target, current, radius=CIRCLE_RADIUS_M):
    """Return True if the sheet is within the circle of the place."""
    return current is not None and distance_m(target, current) <= radius + 1e-12


def live_text(target, current, radius=CIRCLE_RADIUS_M):
    """Return the text of the live line."""
    if current is None:
        return 'not seen'
    text = (f'now x {current[0]:.3f} y {current[1]:.3f}  '
            f'{direction_text(target, current)}')
    return text + ('  OK (press Enter)' if is_ok(target, current, radius) else '')


class LiveLine:
    """
    Show the line that is overwritten (carriage return, the end is blanked).

    It goes to `stream` only, never to the log or the record. stream None: nothing is written
    (there is no terminal).
    """

    def __init__(self, stream):
        self.stream = stream
        self.width = 0

    def show(self, text):
        if self.stream is None:
            return
        self.width = max(self.width, len(text))
        self.stream.write('\r' + text.ljust(self.width))
        self.stream.flush()

    def end(self):
        if self.stream is not None and self.width:
            self.stream.write('\r' + ' ' * self.width + '\r')
            self.stream.flush()
        self.width = 0


def guide(target, sample, enter, live, say, radius=CIRCLE_RADIUS_M):
    """
    Guide the sheet to the place until Enter at a good position. Return (status, position).

    sample() -> (x, y) of the sheet in base_link, or None (not seen); it takes 1 / POLL_HZ s.
    enter() -> True (Enter), False (nothing), or None (the input has ended).
    status: 'ok' (Enter within the circle: position is the value then), 'not_seen' (Enter, but
    the sheet is not seen), 'eof' (the input ended). An Enter outside the circle writes one line
    with say() and goes on. Only say() is for the log; live shows the changing line.
    """
    while True:
        current = sample()
        live.show(live_text(target, current, radius))
        pressed = enter()
        if pressed is None:
            live.end()
            return 'eof', current
        if not pressed:
            continue
        live.end()
        if current is None:
            return 'not_seen', None
        if is_ok(target, current, radius):
            return 'ok', current
        say(f'not recorded: the sheet is {distance_m(target, current) * 100:.1f} cm from the '
            f'place (over {radius * 100:.0f} cm); to reach the place: '
            f'{direction_text(target, current)}')
