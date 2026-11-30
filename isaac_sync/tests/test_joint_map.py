import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "isaac"))
from joint_map import clamp_to_limits, map_joints  # noqa: E402

SIM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
IDENT = {n: (1.0, 0.0) for n in SIM}


def test_reorder_by_name():
    names = ["gripper", "shoulder_pan", "wrist_roll", "elbow_flex", "shoulder_lift", "wrist_flex"]
    pos = [6.0, 1.0, 5.0, 3.0, 2.0, 4.0]
    assert map_joints(SIM, names, pos, [0.0] * 6, IDENT) == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]


def test_unknown_name_ignored():
    out = map_joints(SIM, ["foo", "elbow_flex"], [9.0, 0.5], [0.0] * 6, IDENT)
    assert out == [0.0, 0.0, 0.5, 0.0, 0.0, 0.0]


def test_missing_joint_keeps_previous():
    prev = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
    out = map_joints(SIM, ["shoulder_pan", "gripper"], [1.0, 2.0], prev, IDENT)
    assert out == [1.0, 0.2, 0.3, 0.4, 0.5, 2.0]


def test_sign_and_offset():
    calib = dict(IDENT)
    calib["elbow_flex"] = (-1.0, 0.25)
    out = map_joints(SIM, ["elbow_flex", "shoulder_pan"], [1.0, 1.0], [0.0] * 6, calib)
    assert out[2] == -0.75 and out[0] == 1.0


def test_clamp_to_limits():
    out = clamp_to_limits([-0.5, 0.0, 3.0], [-0.1745, -1.0, -1.0], [1.745, 1.0, 1.0])
    assert out == [-0.1745, 0.0, 1.0]
