# isaac_sync（Isaac Lab との連動 A）

ros2_so-arm101 の直下にある。ROS のパッケージではなく、colcon の対象外（`COLCON_IGNORE`）。relay はホストの python3、mirror は Isaac Lab の `.venv`（Python 3.12）で直接起動する。

SO-ARM101 の実機の関節角を、Isaac Lab のシミュレーターの SO-101 に写す（A: 実機 → シミュレーター）。
見た目の連動だけ。物理のステップは回すが、毎周期、受けた関節角を直接書き込んで上書きする（重力なし。実機への指令は出さない）。

```
実機 → ros2_so-arm101 の bringup → /joint_states (50 Hz)
  → ros_relay/joint_state_udp_relay.py（ホスト: Python 3.10、ROS 2 Humble）
  → UDP 127.0.0.1:47101（JSON 1 パケット = 1 メッセージ）
  → isaac/mirror_scene.py（Isaac Lab: Python 3.12。ROS は import しない）
```

## 前提

- ros2_so-arm101 の bringup が動いていて、`/joint_states` が出ていること（読み取り専用の `read_only:=true` で足りる）。
- ホスト側は ROS 2 Humble、`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`、`ROS_DOMAIN_ID` は bringup と同じ。
- Isaac Lab は `~/work/IsaacLab`（3.0.0、`.venv` は Python 3.12、isaacsim 6.0.1.0）。
- SO-101 の USD はネットから取る（Isaac Sim 6.0 のアセット置き場。初回は約 23 MB のダウンロードが走る）。
- パッケージは何も入れない（標準ライブラリと、既にある rclpy・Isaac Lab だけ）。

## 起動の順番

1. 実機の bringup（ros2_so-arm101 の側。腕を動かさないなら `read_only` は既定の `true` のまま）
2. 中継（端末 2）
3. mirror_scene（端末 3）

```bash
# 1. bringup
source ~/ros2_so-arm101/scripts/so_arm101_env.sh
ros2 launch so_arm101_bringup bringup.launch.py mock:=false

# 2. 中継
source ~/ros2_so-arm101/scripts/so_arm101_env.sh
python3 ~/ros2_so-arm101/isaac_sync/ros_relay/joint_state_udp_relay.py

# 3. シミュレーター（画面を出す。画面なしは --viz を付けない）
source ~/work/IsaacLab/.venv/bin/activate
cd ~/ros2_so-arm101/isaac_sync && ~/work/IsaacLab/isaaclab.sh -p isaac/mirror_scene.py --viz kit
```

`isaaclab.sh` は、`.venv` を有効にしていないと システムの python3 を使って `tomllib` が無いと失敗する。必ず `source .../.venv/bin/activate` の後に起動する。

主な引数（`mirror_scene.py`）: `--host` `--port`（受信、既定 127.0.0.1:47101）、`--usd-path`（USD の差し替え）、
`--timeout`（途絶とみなす秒数、既定 0.5）、`--duration`（この秒数で終了。確認用）。中継は `--host` `--port` `--topic`。

受信が 0.5 秒以上途絶えると、姿勢を保ったまま 1 回だけ WARN を出す。戻ると 1 回知らせる。

## 実機なしで試す手順（bag の再生）

bringup の代わりに bag を流す（ドメインは実機と分けるために 87 にした例）。

```bash
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=87
python3 ~/ros2_so-arm101/isaac_sync/ros_relay/joint_state_udp_relay.py &     # 別端末なら & は不要
ros2 bag play ~/ros2_so-arm101_data/gripper_20261130/gripper_run1 --topics /joint_states
```
mirror_scene は上の 3 のとおり。止めるのは、自分で起動したプロセスに Ctrl-C（または `kill -INT`）。

## 試験

Isaac Lab の `.venv` の Python（3.12）で、`isaac_sync/` から回す。joint_map の計算だけを確かめる（標準ライブラリのみ。colcon の試験とは別）。

```bash
cd ~/ros2_so-arm101/isaac_sync
~/work/IsaacLab/.venv/bin/python -m pytest -q tests
```

## 確認したこと（2026-11-30、Isaac Lab 3.0.0 / isaacsim 6.0.1.0 のソースと実行）

### API（ソースで確認）
- 関節状態の直接書き込み: `Articulation.write_joint_position_to_sim_index(position=..., joint_ids=None, env_ids=None)`
  （`isaaclab_physx`）。`position` は `torch.Tensor | wp.array`、形は (num_instances, num_joints)。`joint_ids` は index の列（None で全関節）。
  `write_joint_state_to_sim(position, velocity, ...)` は 3.0 では **非推奨**（内部で上の `_index` を呼ぶだけ）。`_mask` 版は wp.array の mask 指定。
  この README のコードは `write_joint_position_to_sim_index` を使う。関節の並びは `robot.joint_names`（名前で並べ替えは joint_map が行う）。
- 描画に届ける方法（**`sim.forward()` → `sim.render()` だけでは画面に届かない**）: 毎周期、次の順に呼ぶ。
  1. `write_joint_position_to_sim_index(position)` と `write_joint_velocity_to_sim_index(0)`（関節角を直接書き込む。速度 0）
  2. `set_joint_position_target_index(target=同じ値)` → `write_data_to_sim()`（関節の目標位置も同じ値にする。ドライブが関節を引き戻さない）
  3. `sim.step(render=True)` → `robot.update(dt)`（重力は切ってある。dt は 1/60）
  理由: PhysX から Fabric（描画が読むもの）への形状の送りはステップで起きる。`sim.forward()` は PhysX の運動学と
  Fabric の更新を呼ぶが、Fabric の変換は変わらなかった（下の確認）。ステップを回すと、書いた値が Fabric に届いた。
  USD（`pxr` で読む prim の変換）は、Fabric 有効のときはどちらの方式でも更新されない（描画は Fabric を読む）。
- 画面: `--headless` は非推奨。**`--viz kit`**（`--visualizer`）で画面表示、**付けなければ画面なし**。`--viz none` は明示的に無効。
- URDF 読み込みは `UrdfFileCfg`（`isaaclab.sim.spawners.from_files`）。今回は使わなかった。

### USD か URDF か: **USD**
- 上の USD は取得でき（HTTP 200）、pxr で開けた（本体＋`configuration/` の 4 ファイル）。
- 関節名 6 つ・軸・範囲・0 点・回る向きが URDF と一致した（gripper の軸の 2.8° の差だけ例外）。詳細は `docs/joint_map.md`。
  したがって URDF の直接読み込みには切り替えず、符号・オフセットは全部 (+1, 0)。
- ダウンロードした USD はリポジトリに入れていない（Kit がキャッシュする）。

### 照合の結果（実機は使っていない。Isaac Sim の画面は出していない）
実機の画面で動かなかった不具合（PhysX の読み戻しは合うのに、描画に届かない）を直した後の結果。
- `pytest tests`: 5 件 通過（joint_map は今回変えていない）。
- Fabric を読んで比べた実験（画面なし。描画の経路を動かすため `--enable_cameras` を付けた。付けないと画面なしでは Fabric 自体が更新されない）:
  関節を 3 つの姿勢に書き込み、グリッパー先のリンク（`moving_jaw_so101_v1`）の Fabric の `omni:fabric:worldMatrix` を読んだ。
  - `forward()` → `render()` の方式: 3 姿勢とも Fabric の値が変わらない（PhysX のビューだけが変わる）。
  - ステップ方式: Fabric の値が PhysX の値と一致して追従した。
- `mirror_scene`（bag 再生、UDP 47102、`--enable_cameras --probe-fabric`、約 45 秒）:
  - 読み戻しの差（ステップの後に読み戻す）: **0.00e+00**（基準 1e-3 rad）。
  - 先端の Fabric の世界位置（可動ジョーの先寄りの点）: gripper が 0.012 → 0.991 rad に動くと (0.0207, -0.1853, 0.1009) → (0.0208, -0.2358, 0.1256)、戻ると (0.0207, -0.1849, 0.1009)。PhysX のビュー以外から読んだ値が、bag の再生に合わせて変わった。
  - 中継を止めて再起動した試験: 受信の途絶の WARN が 1 回、再開で「受信が戻りました」が 1 回出た（途絶は約 5 秒）。

### 実機での確認（2026-11-30）
ros2_so-arm101 の bringup（`read_only`、トルクなし）で腕を手で動かし、画面（`--viz kit`）の SO-101 が追従することを目視で確かめた。
グリッパーの開き具合は、実機とシミュレーターで差があった。原因は 0 点: 実機のドライバの gripper の値は閉じきりで約 0.0118 rad、
NVIDIA の USD（元の URDF と同じ 0 点）で爪が閉じきるのは約 −0.21 rad だった（`docs/joint_map.md` の 2.1）。
直し方: ドライバ・校正は変えず、モデルの側をずらした。ros2_so-arm101 の URDF は gripper 関節の origin を回して 0 点を合わせ、
このリポジトリでは `isaac/joint_map.py` の gripper に −0.21 rad のオフセットを入れた。書き込む値は関節の範囲に切り詰める。
gripper は USD の下限 −0.1745 rad で止まるので、**閉じきりでも 2〜3 mm のすき間が残る**（USD は変えない）。
実機での見た目の確認は、直した後はまだしていない。
