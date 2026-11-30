# Isaac Lab との接続（実機 → シミュレーター）

実機の関節角を、Isaac Lab のシミュレーターの SO-101 に写す。**見た目の連動だけ**で、向きは実機 → シミュレーターの一方向。
シミュレーターから実機を動かすこと（逆向き）は、まだない。

## 構造

```
実機 → so_arm101_bringup → /joint_states（50 Hz、関節 6 つ、gripper は rad）
  → 中継（ホストの ROS 2 Humble、Python 3.10）
  → UDP 127.0.0.1:47101（JSON。1 パケット = 1 メッセージ。変換はしない）
  → Isaac Lab 側（Python 3.12。ROS は import しない）
  → NVIDIA の SO-101 の USD（関節角を毎周期、直接書き込む）
```

ROS 2 を直接つながず UDP で中継するのは、Python の版（ホストの Humble は 3.10、Isaac Lab は 3.12）、RMW（ホストは
`rmw_cyclonedds_cpp`）、環境変数の衝突（`PYTHONPATH`・`LD_LIBRARY_PATH`）を避けるため。ホストの `rclpy` は 3.12 から読めない
（確かめた: C 拡張が cpython-310 用）。UDP にすると、どちらの側も相手の環境を気にしなくてよい。

## ros2_so-arm101 の側で必要なこと

- **bringup だけ**（`ros2 launch so_arm101_bringup bringup.launch.py mock:=false`。`read_only` は既定の `true` のままでよい。腕は動かない）。
- ros2_so-arm101 の launch・設定は変えない。受け側は `/joint_states` を購読するだけ。
- 関節名は `shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper`。elbow の `zero_offset_deg` はドライバが
  `/joint_states` に反映済みなので、シミュレーター側では足さない。

## Isaac Lab 側（このリポジトリの isaac_sync/）

中継・UDP の受信・関節の対応・シーンは、このリポジトリの直下の **`isaac_sync/`** にある（ROS のパッケージではない。`COLCON_IGNORE` で colcon の対象外）。
relay はホストの python3、mirror は Isaac Lab の `.venv`（Python 3.12）で直接起動する。
起動のコマンド・引数・試験の回し方は [isaac_sync/README.md](../../isaac_sync/README.md) を見ること（ここには書き写さない）。
関節名・`/joint_states`・グリッパーの 0 点のずらし（生成 URDF と `isaac_sync/isaac/joint_map.py` の −0.21 rad）は、同じリポジトリでそろえて保つ。

## 確かめた版

Isaac Lab 3.0.0、isaacsim 6.0.1.0、ROS 2 Humble。実機での確認は 2026-11-30（bringup の `read_only` で腕を手で動かし、画面の SO-101 が追従した）。
SO-101 の USD は NVIDIA の Isaac Sim 6.0 のアセットで、初回の起動でネットから取る。

## 注意

- **グリッパーの 0 点**: 実機の gripper の 0 rad は爪が閉じきった姿勢。原本の URDF と NVIDIA の USD は、これと 0.21 rad ずれている。
  このリポジトリの生成 URDF は直してある（`src/so_arm101_description/third_party/SO-ARM100/SOURCE.md`、`gripper_monitor.md`）。
  シミュレーター側では、書き込む値から 0.21 rad を引いて合わせている（`isaac_sync/docs/joint_map.md`）。
- **閉じきりのすき間**: USD の gripper の下限が −0.1745 rad のため、実機が閉じきっても、シミュレーターでは **2〜3 mm のすき間が見える**。
  USD は変えていないので、この差は残る。
- 受信が 0.5 秒以上途絶えると、シミュレーターは姿勢を保ったまま警告を 1 回出す。
