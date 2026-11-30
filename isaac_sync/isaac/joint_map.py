"""受けた名前つきの関節値を、シミュレーターの関節の並びのベクトルにする（標準ライブラリのみ）。

sim = sign * real + offset   （単位は rad。グリッパーも rad）
- 知らない名前は無視する
- パケットに無い関節は前の値のままにする
関節ごとの符号・オフセットは JOINT_CALIB に書く。理由は docs/joint_map.md。
"""
from typing import Dict, Sequence, Tuple

# 関節名 -> (符号, オフセット [rad])。USD と URDF の比較（docs/joint_map.md）で、gripper 以外は差が無かったので (+1, 0)。
# elbow_flex の zero_offset はドライバが /joint_states に反映済みなので、ここでは足さない。
# gripper: NVIDIA の USD は元の URDF の 0 点のまま（爪が閉じきるのは約 -0.21 rad）。実機の /joint_states は閉じきりで
# 約 0.0118 rad。ros2_so-arm101 の URDF は 0 点を -0.21 rad ずらして合わせたので（src/so_arm101_description/cmake/gripper_zero_shift.cmake）、
# ここでも同じ -0.21 を足す。根拠の数値は docs/joint_map.md の 2.1。
GRIPPER_ZERO_SHIFT_RAD = 0.21  # [rad]
JOINT_CALIB: Dict[str, Tuple[float, float]] = {
    "shoulder_pan": (1.0, 0.0),
    "shoulder_lift": (1.0, 0.0),
    "elbow_flex": (1.0, 0.0),
    "wrist_flex": (1.0, 0.0),
    "wrist_roll": (1.0, 0.0),
    "gripper": (1.0, -GRIPPER_ZERO_SHIFT_RAD),
}


def map_joints(
    sim_joint_names: Sequence[str],
    names: Sequence[str],
    positions: Sequence[float],
    previous: Sequence[float],
    calib: Dict[str, Tuple[float, float]] = JOINT_CALIB,
) -> list:
    """sim_joint_names の並びのベクトル（list[float]）を返す。previous は同じ並びの前の値。"""
    out = list(previous)
    by_name = dict(zip(names, positions))
    for i, jn in enumerate(sim_joint_names):
        if jn in by_name:
            sign, offset = calib.get(jn, (1.0, 0.0))
            out[i] = sign * float(by_name[jn]) + offset
    return out


def clamp_to_limits(values: Sequence[float], lower: Sequence[float], upper: Sequence[float]) -> list:
    """関節の範囲（Isaac Lab が読んだ下限・上限）に切り詰める。"""
    return [min(max(v, lo), hi) for v, lo, hi in zip(values, lower, upper)]
