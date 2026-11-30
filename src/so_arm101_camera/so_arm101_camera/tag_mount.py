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
Tag mount: where the AprilTag sits on the gripper, and the forward kinematics of its centre.

Pure helpers (no ROS). All offsets are in the axes of gripper_frame_link of the URDF. The file
config/tag_mount.yaml holds a reference point (computed from the URDF and the mesh) and the vector
from that point to the tag centre (measured by hand); the offset used for the forward kinematics
is their sum, computed here, so that no sum is ever written by hand.
"""

from dataclasses import dataclass
import hashlib
import math
from pathlib import Path

import numpy as np

from .camera_config import load_yaml_mapping
from .tags import TagsError

KEYS = ('tag_role', 'reference_point_gripper_frame_m', 'reference_point_source',
        'ref_to_tag_gripper_frame_m', 'measured_note')

# Largest allowed length of each vector [m]. A guess: it only stops a value typed in the wrong unit
# (mm instead of m); the real offset is about 0.07 m.
VECTOR_NORM_MAX = 0.2

# Axes of gripper_frame_link seen with the tip pointing straight down (the T pose of the manuals):
# +x is back, +y is left, +z is down (computed from the URDF at all joints 0, see
# 9609c35:docs/inventory.md).
T_POSE_FRONT = -1.0  # front = -x
T_POSE_UP = -1.0  # up = -z
T_POSE_LEFT = 1.0  # left = +y


class TagMountError(ValueError):
    """tag_mount.yaml (or the tag it refers to in tags.yaml) is not usable."""


@dataclass(frozen=True)
class TagMount:
    """The checked content of tag_mount.yaml."""

    tag_id: int
    tag_size_m: float
    reference_point: tuple
    reference_source: str
    ref_to_tag: tuple
    note: str
    sha256: str

    @property
    def offset(self):
        """Return (x, y, z) [m] of the tag centre in gripper_frame_link: reference + measured."""
        return tuple(a + b for a, b in zip(self.reference_point, self.ref_to_tag))


def sha256_file(path):
    """Return the sha256 (hex) of the bytes of a file."""
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _vector(name, value):
    if (not isinstance(value, (list, tuple)) or len(value) != 3
            or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in value)):
        raise TagMountError(f'{name} must be a list of 3 numbers')
    values = tuple(float(v) for v in value)
    if not all(math.isfinite(v) for v in values):
        raise TagMountError(f'{name} must be finite')
    if math.sqrt(sum(v * v for v in values)) > VECTOR_NORM_MAX:
        raise TagMountError(f'{name} is longer than {VECTOR_NORM_MAX} m (is the unit metres?)')
    return values


def _text(name, value):
    if not isinstance(value, str):
        raise TagMountError(f'{name} must be a string')
    return value


def load_tag_mount(path, tags):
    """
    Read and check tag_mount.yaml; tags is the tags.Tags of tags.yaml (the id and the side).

    tag_role names the role (arm) whose id and side (nominal x scale) are used. The keys must be
    exactly KEYS. ref_to_tag_gripper_frame_m null means "not measured yet" and is refused. Raises
    TagMountError if anything is not valid.
    """
    try:
        data = load_yaml_mapping(path)
    except ValueError as exc:
        raise TagMountError(str(exc)) from exc
    if set(data) != set(KEYS):
        raise TagMountError(
            f'{path}: the keys must be exactly {sorted(KEYS)}, got {sorted(map(str, data))}')
    role = data['tag_role']
    if not isinstance(role, str):
        raise TagMountError('tag_role must be a role name of tags.yaml (arm)')
    try:
        tag = tags.role(role)
    except TagsError as exc:
        raise TagMountError(f'tag_role: {exc}') from exc
    reference = _vector('reference_point_gripper_frame_m', data['reference_point_gripper_frame_m'])
    if data['ref_to_tag_gripper_frame_m'] is None:
        raise TagMountError(
            f'{path}: ref_to_tag_gripper_frame_m is null: the tag has not been measured yet')
    measured = _vector('ref_to_tag_gripper_frame_m', data['ref_to_tag_gripper_frame_m'])
    source = _text('reference_point_source', data['reference_point_source'])
    note = _text('measured_note', data['measured_note'])
    return TagMount(tag.tag_id, tag.size_m, reference, source, measured, note, sha256_file(path))


def t_pose_offset_mm(offset):
    """
    Return (front, up, left) in mm of an offset in gripper_frame_link, for the tip pointing down.

    Only the signs of the axes change (+x back, +y left, +z down), so a wrong sign in the yaml
    shows up when this is compared with what the tag looks like on the gripper.
    """
    x, y, z = offset
    return (1000.0 * T_POSE_FRONT * x, 1000.0 * T_POSE_UP * z, 1000.0 * T_POSE_LEFT * y)


def t_pose_lines(mount):
    """Return the two lines printed after tag_mount.yaml is read."""
    front, up, left = t_pose_offset_mm(mount.offset)
    m_front, m_up, m_left = t_pose_offset_mm(mount.ref_to_tag)
    return [
        'tag centre seen from the origin of gripper_frame_link (tip pointing down): '
        f'front {front:.1f} mm, up {up:.1f} mm, left {left:.1f} mm',
        '  of which reference point to tag centre (measured): '
        f'front {m_front:.1f} mm, up {m_up:.1f} mm, left {m_left:.1f} mm',
    ]


def fk_tcp(chain, q):
    """Return the position (base_link) of gripper_frame_link for the five arm joints."""
    return np.asarray(chain.fk(q)[0], dtype=float)


def fk_tag(chain, q, offset):
    """Return the position (base_link) of the tag centre: FK of the tip plus R times the offset."""
    position, rotation = chain.fk(q)
    return np.asarray(position, dtype=float) + np.asarray(rotation, dtype=float) @ np.asarray(
        offset, dtype=float)


def offset_in_base_at_zero(chain, offset):
    """Return the offset in the axes of base_link when all joints are 0 (for the meta file)."""
    rotation = np.asarray(chain.fk(np.zeros(5))[1], dtype=float)
    return rotation @ np.asarray(offset, dtype=float)
