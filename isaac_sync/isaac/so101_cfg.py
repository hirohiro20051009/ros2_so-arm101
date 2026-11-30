"""SO-101 の ArticulationCfg。NVIDIA の Isaac Sim 6.0 アセット（so101_new_calib.usd）を使う。

ベースは USD の root_joint（固定ジョイント）で世界に固定されている。見た目の連動だけなので重力は切ってある。
アクチュエータは USD のドライブをそのまま使い、毎周期、目標位置を書き込んだ関節角と同じ値にして引き戻しを防ぐ（mirror_scene.py）。
"""

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR

SO101_USD_URL = f"{ISAAC_NUCLEUS_DIR}/Robots/RobotStudio/so101_new_calib/so101_new_calib.usd"


def make_so101_cfg(usd_path: str = SO101_USD_URL, prim_path: str = "/World/SO101") -> ArticulationCfg:
    return ArticulationCfg(
        prim_path=prim_path,
        spawn=sim_utils.UsdFileCfg(
            usd_path=usd_path,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=True),
        ),
        init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, 0.0)),
        actuators={
            "all": ImplicitActuatorCfg(joint_names_expr=[".*"], stiffness=None, damping=None),
        },
    )
