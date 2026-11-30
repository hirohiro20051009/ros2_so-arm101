"""実機の関節角（UDP）を Isaac Lab の SO-101 に写す。

毎周期、受けた関節角と速度 0 を直接書き込み、関節の目標位置も同じ値にして（ドライブが引き戻さない）、
sim.step(render=True) を 1 回回す。重力は切ってある。Fabric（描画が読むもの）への形状の送りはステップで起きるため、
sim.forward() → sim.render() だけでは画面に届かない（README の「確認したこと」）。

起動（~/ros2_so-arm101/isaac_sync で）: ~/work/IsaacLab/isaaclab.sh -p isaac/mirror_scene.py --viz kit   （画面なしは --viz を付けない）
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from isaaclab.app import AppLauncher  # noqa: E402

parser = argparse.ArgumentParser(description="Mirror real SO-ARM101 joint angles into Isaac Lab.")
parser.add_argument("--host", default="127.0.0.1", help="UDP の受信アドレス")
parser.add_argument("--port", type=int, default=47101, help="UDP の受信ポート")
parser.add_argument("--usd-path", default=None, help="SO-101 の USD（既定: Isaac Sim 6.0 のアセット置き場）")
parser.add_argument("--timeout", type=float, default=0.5, help="受信の途絶とみなす秒数")
parser.add_argument("--duration", type=float, default=0.0, help="この秒数で終了（0 = 止められるまで）")
parser.add_argument("--probe-fabric", action="store_true", help="確認用: 先端リンクの世界位置を Fabric から読んでログに出す")
parser.add_argument("--log-every", type=float, default=1.0, help="状態ログの間隔 [s]")
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
simulation_app = AppLauncher(args_cli).app

import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import Articulation  # noqa: E402
from isaaclab.sim import SimulationContext  # noqa: E402

from joint_map import clamp_to_limits, map_joints  # noqa: E402
from so101_cfg import SO101_USD_URL, make_so101_cfg  # noqa: E402
from udp_receiver import UdpReceiver  # noqa: E402


def wp_to_torch(x):
    """ProxyArray / warp / torch のどれでも torch にする。"""
    import warp as wp

    x = getattr(x, "torch", x)
    return x if isinstance(x, torch.Tensor) else wp.to_torch(x)


def read_back(robot) -> torch.Tensor:
    """シミュレーターの内部（PhysX のビュー）から関節角を読み戻す。書き込みの結果の確認用。"""
    import warp as wp

    q = robot.root_view.get_dof_positions()
    return (wp.to_torch(q) if not isinstance(q, torch.Tensor) else q).reshape(-1).detach().cpu()


READBACK_TOL = 1e-3  # rad


def _raw(pkt, name):
    """確認用: 受けた値（変換前）の 1 関節分。"""
    try:
        return round(pkt["position"][pkt["name"].index(name)], 4)
    except ValueError:
        return None
TIP_PRIM = "/World/SO101/moving_jaw_so101_v1"  # グリッパーの先のリンク
# 可動ジョーの先のあたりの点（リンクのローカル座標 [m]。リンクの原点は回転軸の上にあり、グリッパーを回しても動かないため、先の側に寄せた点を見る）
TIP_LOCAL = (0.0, -0.06, 0.02)


def make_fabric_probe():
    """Fabric（usdrt）から先端リンクの世界位置を読む関数を返す（PhysX のビューとは別の経路）。"""
    import omni.usd
    import usdrt

    fstage = usdrt.Usd.Stage.Attach(omni.usd.get_context().get_stage_id())

    def probe():
        m = fstage.GetPrimAtPath(TIP_PRIM).GetAttribute("omni:fabric:worldMatrix").Get()
        # 行ベクトルの規約: p' = p * M
        return tuple(
            round(float(sum(TIP_LOCAL[i] * m[i][j] for i in range(3)) + m[3][j]), 4) for j in range(3)
        )

    return probe


def main() -> None:
    sim = SimulationContext(sim_utils.SimulationCfg(dt=1.0 / 60.0, device=args_cli.device))
    sim.set_camera_view([0.6, 0.6, 0.5], [0.0, 0.0, 0.15])
    sim_utils.GroundPlaneCfg().func("/World/ground", sim_utils.GroundPlaneCfg())
    sim_utils.DomeLightCfg(intensity=3000.0, color=(0.75, 0.75, 0.75)).func(
        "/World/Light", sim_utils.DomeLightCfg(intensity=3000.0, color=(0.75, 0.75, 0.75))
    )
    robot = Articulation(cfg=make_so101_cfg(args_cli.usd_path or SO101_USD_URL))
    sim.reset()
    names = list(robot.joint_names)
    limits = wp_to_torch(robot.data.joint_pos_limits).reshape(len(names), 2).cpu()
    lower, upper = limits[:, 0].tolist(), limits[:, 1].tolist()
    print(f"[mirror] joint limits lower={[round(v, 4) for v in lower]} upper={[round(v, 4) for v in upper]}", flush=True)
    print(f"[mirror] sim joints: {names}", flush=True)

    rx = UdpReceiver(args_cli.host, args_cli.port).start()
    print(f"[mirror] listening udp://{args_cli.host}:{args_cli.port}", flush=True)

    probe = make_fabric_probe() if args_cli.probe_fabric else None
    dt = sim.get_physics_dt()
    err_warned = False
    current = [float(v) for v in read_back(robot)]  # 起動時の姿勢。受信前・足りない関節の値
    t0 = time.monotonic()
    next_log = t0 + args_cli.log_every
    stale = False
    waiting_noted = False
    max_err = 0.0
    try:
        while simulation_app.is_running():
            now = time.monotonic()
            if args_cli.duration > 0 and now - t0 >= args_cli.duration:
                break
            pkt = rx.latest()
            age = rx.age()
            if pkt is None:
                if not waiting_noted and now - t0 > 2.0:
                    print("[mirror] WARN: まだ 1 つも受信していません（中継は動いていますか）", flush=True)
                    waiting_noted = True
            else:
                current = map_joints(names, pkt["name"], pkt["position"], current)
                if age > args_cli.timeout and not stale:
                    stale = True
                    print(f"[mirror] WARN: 受信が {age:.2f} s 途絶えています。姿勢を保持します", flush=True)
                elif age <= args_cli.timeout and stale:
                    stale = False
                    print("[mirror] 受信が戻りました", flush=True)
            current = clamp_to_limits(current, lower, upper)  # 範囲に切り詰めた値を書き込む（gripper は USD の下限で止まる）
            target = torch.tensor([current], dtype=torch.float32, device=sim.device)
            robot.write_joint_position_to_sim_index(position=target)  # 関節角を直接書き込む
            robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(target))  # 速度 0
            robot.set_joint_position_target_index(target=target)  # 目標位置も同じ値（ドライブが引き戻さない）
            robot.write_data_to_sim()
            sim.step(render=True)  # Fabric への送りはここで起きる
            robot.update(dt)
            err = float((read_back(robot) - target.cpu().reshape(-1)).abs().max())  # ステップの後で読み戻す
            max_err = max(max_err, err)
            if err > READBACK_TOL and not err_warned:
                err_warned = True
                print(f"[mirror] WARN: 読み戻しの差 {err:.2e} rad が {READBACK_TOL} を超えました", flush=True)
            if now >= next_log:
                next_log = now + args_cli.log_every
                print(
                    f"[mirror] rx={rx.count} bad={rx.bad} seq={None if pkt is None else pkt['seq']} "
                    f"age={'-' if age is None else f'{age:.3f}'} "
                    f"q={[round(v, 3) for v in current]} raw_gripper={None if pkt is None else _raw(pkt, 'gripper')} readback_max_err={max_err:.2e}"
                    + ("" if probe is None else f" tip_fabric={probe()}"),
                    flush=True,
                )
                max_err = 0.0
            time.sleep(1.0 / 100.0)
    except KeyboardInterrupt:
        pass
    finally:
        rx.stop()
        print(f"[mirror] done rx={rx.count} bad={rx.bad}", flush=True)


if __name__ == "__main__":
    main()
    simulation_app.close()
