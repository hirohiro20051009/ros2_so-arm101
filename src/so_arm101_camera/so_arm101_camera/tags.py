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
The tags of the camera: id, TF frame and side of each role (no ROS, no clock).

config/tags.yaml is the only place where these are written. A role (arm, ground) has an id, a
frame, the nominal side (what was printed) and a scale (measured / nominal). The side that is
used is nominal x scale. camera.launch.py passes the ids, frames and sides to apriltag_node
(launch_parameters), and the tools read the id and the frame of a role from here.
"""

from dataclasses import dataclass
import datetime
import hashlib
import math
from pathlib import Path

from .camera_config import load_yaml_mapping

ROLES = ('arm', 'ground')  # the order of the lists that go to apriltag_node
ROLE_KEYS = ('id', 'frame', 'nominal_size_m', 'scale', 'measured')
MEASURED_KEYS = ('height_mm', 'width_mm', 'date', 'note')

NOMINAL_MIN_M = 0.005  # a nominal side outside this is a wrong unit (mm instead of m)
NOMINAL_MAX_M = 0.5
SCALE_MIN = 0.9  # a scale outside this is a typing mistake (a print is never 10 % off)
SCALE_MAX = 1.1
MEASURED_DISAGREE = 0.005  # |mean / nominal / scale - 1| over this is a warning, not an error


class TagsError(ValueError):
    """tags.yaml is not usable."""


@dataclass(frozen=True)
class Tag:
    """One role of tags.yaml (checked)."""

    role: str
    tag_id: int
    frame: str
    nominal_size_m: float
    scale: float
    measured: dict

    @property
    def size_m(self):
        """Return the side that is used [m]: nominal x scale (rounded to 1e-9 m)."""
        return round(self.nominal_size_m * self.scale, 9)

    def as_dict(self):
        """Return what the meta file records of the tag: the role, id, frame and the side used."""
        return {'role': self.role, 'id': self.tag_id, 'frame': self.frame,
                'nominal_size_m': self.nominal_size_m, 'scale': self.scale,
                'size_m': self.size_m}


@dataclass(frozen=True)
class Tags:
    """The checked content of tags.yaml and the sha256 of the file."""

    tags: dict
    sha256: str

    def role(self, role):
        """Return the Tag of the named role: arm or ground."""
        try:
            return self.tags[role]
        except KeyError:
            raise TagsError(f'no role {role!r} (roles: {list(self.tags)})') from None

    def by_id(self, tag_id):
        """Return the Tag with this id."""
        for tag in self.tags.values():
            if tag.tag_id == tag_id:
                return tag
        raise TagsError(f'tag_id {tag_id} is not in tags.yaml '
                        f'(ids: {[t.tag_id for t in self.tags.values()]})')

    def frame_of(self, tag_id):
        """Return the TF frame of an id."""
        return self.by_id(tag_id).frame

    def size_of(self, tag_id):
        """Return the side [m] that is used for an id."""
        return self.by_id(tag_id).size_m


def _number(name, value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise TagsError(f'{name} must be a finite number')
    return float(value)


def _measured(role, value):
    name = f'{role}.measured'
    if not isinstance(value, dict) or set(value) != set(MEASURED_KEYS):
        raise TagsError(f'{name}: the keys must be exactly {sorted(MEASURED_KEYS)}')
    out = {}
    for key in ('height_mm', 'width_mm'):
        out[key] = None if value[key] is None else _number(f'{name}.{key}', value[key])
        if out[key] is not None and out[key] <= 0.0:
            raise TagsError(f'{name}.{key} must be positive')
    date = value['date']
    if isinstance(date, datetime.date):
        date = date.isoformat()
    if not isinstance(date, str) or not date:
        raise TagsError(f'{name}.date must be a text such as 2026-11-26')
    if not isinstance(value['note'], str):
        raise TagsError(f'{name}.note must be a string')
    out['date'], out['note'] = date, value['note']
    return out


def _tag(role, entry):
    if not isinstance(entry, dict) or set(entry) != set(ROLE_KEYS):
        raise TagsError(f'{role}: the keys must be exactly {sorted(ROLE_KEYS)}')
    tag_id = entry['id']
    if isinstance(tag_id, bool) or not isinstance(tag_id, int) or tag_id < 0:
        raise TagsError(f'{role}.id must be an integer of 0 or more')
    frame = entry['frame']
    if not isinstance(frame, str) or not frame.strip():
        raise TagsError(f'{role}.frame must be a name')
    nominal = _number(f'{role}.nominal_size_m', entry['nominal_size_m'])
    if not NOMINAL_MIN_M <= nominal <= NOMINAL_MAX_M:
        raise TagsError(f'{role}.nominal_size_m {nominal} is outside {NOMINAL_MIN_M} to '
                        f'{NOMINAL_MAX_M} (is the unit metres?)')
    scale = _number(f'{role}.scale', entry['scale'])
    if not SCALE_MIN <= scale <= SCALE_MAX:
        raise TagsError(f'{role}.scale {scale} is outside {SCALE_MIN} to {SCALE_MAX}')
    return Tag(role, tag_id, frame, nominal, scale, _measured(role, entry['measured']))


def load_tags(path):
    """Read and check tags.yaml. The roles must be exactly ROLES; ids and frames are distinct."""
    try:
        data = load_yaml_mapping(path)
    except ValueError as exc:
        raise TagsError(str(exc)) from exc
    if set(data) != set(ROLES):
        raise TagsError(f'{path}: the roles must be exactly {sorted(ROLES)}, '
                        f'got {sorted(map(str, data))}')
    tags = {role: _tag(role, data[role]) for role in ROLES}
    ids = [t.tag_id for t in tags.values()]
    frames = [t.frame for t in tags.values()]
    if len(set(ids)) != len(ids):
        raise TagsError(f'{path}: the ids are not distinct: {ids}')
    if len(set(frames)) != len(frames):
        raise TagsError(f'{path}: the frames are not distinct: {frames}')
    return Tags(tags, hashlib.sha256(Path(path).read_bytes()).hexdigest())


def warnings(tags):
    """Return the lines about a `measured` whose mean and the scale disagree (never an error)."""
    lines = []
    for tag in tags.tags.values():
        values = [tag.measured[k] for k in ('height_mm', 'width_mm')]
        if any(v is None for v in values):
            continue
        ratio = (sum(values) / 2.0) / (tag.nominal_size_m * 1000.0) / tag.scale
        if abs(ratio - 1.0) > MEASURED_DISAGREE:
            lines.append(f'{tag.role}: the mean of measured ({sum(values) / 2.0:.2f} mm) is '
                         f'{(ratio - 1.0) * 100:+.2f} % from nominal x scale '
                         f'({tag.size_m * 1000:.3f} mm)')
    return lines


def launch_parameters(tags):
    """
    Return the parameters that camera.launch.py gives apriltag_node (they replace the yaml).

    tag.ids, tag.frames and tag.sizes are parallel lists in the order of ROLES. `size` is the
    side for an id that is not in the list: it is the side of the arm tag (the tools never use
    such an id).
    """
    ordered = [tags.role(role) for role in ROLES]
    return {
        'size': ordered[0].size_m,
        'tag.ids': [t.tag_id for t in ordered],
        'tag.frames': [t.frame for t in ordered],
        'tag.sizes': [t.size_m for t in ordered],
    }


def summary_lines(tags):
    """Return one line for each role: what is used (the line of the launch and of the logs)."""
    return [f'{t.role}: id {t.tag_id} frame {t.frame} nominal {t.nominal_size_m:.4f} m x scale '
            f'{t.scale:.4f} = {t.size_m:.6f} m' for t in tags.tags.values()]
