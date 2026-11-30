# 関節の対応（USD と URDF の比較）

比べたもの:
- USD: `https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.0/Isaac/Robots/RobotStudio/so101_new_calib/so101_new_calib.usd`
  （`isaaclab.utils.assets.ISAAC_NUCLEUS_DIR` + `/Robots/RobotStudio/so101_new_calib/so101_new_calib.usd`。HTTP 200 で取得。
  本体は `configuration/so101_new_calib_{base,physics,robot,sensor}.usd` の 4 つに分かれ、合計 約 23 MB。リポジトリには入れていない）
- URDF: `~/ros2_so-arm101/src/so_arm101_description/third_party/SO-ARM100/so101_new_calib.urdf`

## 1. 関節の一覧（pxr で読んだ。USD の範囲は度なので rad に直して比べた）

| 関節 | USD の種類 | USD の軸 | USD の範囲 [deg] | USD の範囲 [rad] | URDF の範囲 [rad] | 範囲の差 |
|---|---|---|---|---|---|---|
| shoulder_pan | Revolute | Z | ±110.0 | ±1.91986 | ±1.91986 | なし |
| shoulder_lift | Revolute | Z | ±100.0 | ±1.74533 | ±1.74533 | なし |
| elbow_flex | Revolute | Z | ±96.830 | ±1.69000 | ±1.69 | なし |
| wrist_flex | Revolute | Z | ±95.0 | ±1.65806 | ±1.65806 | なし |
| wrist_roll | Revolute | Z | -157.211 〜 162.789 | -2.74385 〜 2.84121 | -2.74385 〜 2.84121 | なし |
| gripper | Revolute | Z | -10.0 〜 100.0 | -0.17453 〜 1.74533 | -0.174533 〜 1.74533 | なし |

そのほか: `root_joint`（Fixed、body0 なし = ベースは世界に固定）。URDF の `gripper_frame_joint`（fixed）は USD の関節ではない。
関節名は 6 つとも URDF と一致し、Isaac Lab が読んだ並び（`robot.joint_names`）も `shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper`
（`/joint_states` と同じ）。Isaac Lab のログの Position Limits も上の rad の値と一致した。
グリッパーの単位は rad（URDF も USD も revolute）。m ではない。

## 2. 0 点・回る向きの比較

全関節 0 のときの、各関節の世界での位置と軸を、URDF（順運動学）と USD（`body0` の姿勢と `localPos0`／`localRot0`）で計算して比べた
（shoulder_pan の位置を原点にそろえた）。結果（一時スクリプトで計算した。スクリプトはリポジトリに入れていない）:

- USD のモデルは URDF に対して、全体が Z 軸まわりに 90° 回っている（URDF の (x, y) が USD では (y, -x)）。
  ベースの向きの違いだけで、関節の角度には関係しない。この回転を URDF 側に入れると、次のとおり。
- shoulder_lift・elbow_flex・wrist_flex・wrist_roll: 位置の差 ≤ 1.2e-6 m、軸の差 ≤ 1e-5（**符号まで一致 = 回る向きが同じ**）。
- shoulder_pan: 軸は +Z で一致（原点にそろえたので位置の差は 0）。
- gripper: 位置の差 1.3 mm、軸の傾き 0.0487 rad（2.8°）の差。URDF の `wrist_roll` の origin の rpy に入っている 0.0486795 rad の傾きが、
  USD の gripper 関節の軸には反映されていないように見える（推測。原因は未確認）。**関節の 0 点の位置や回る向きの違いではなく、
  見た目への影響は小さい**。実機の値を写すだけなので、補正は入れない。

結論: 関節名・軸・範囲・0 点・回る向きは URDF と同じ。符号は全関節 +1、オフセットは **gripper だけ −0.21 rad**、ほかは 0
（`isaac/joint_map.py` の `JOINT_CALIB`。gripper の理由は次の 2.1）。
elbow_flex の zero_offset（-5.1°）はドライバが `/joint_states` に反映済みなので、足さない。

### 2.1 gripper のオフセット（2026-11-30）

実機のドライバの gripper の値は、0〜100 % の開き具合を 0〜1.745 rad にしたもので、**閉じきりで約 0.0118 rad**。
元の URDF（NVIDIA の USD も同じ 0 点）では、爪が閉じきるのは q ≈ −0.21 rad で、q = 0 は閉じきりから約 0.21 rad 開いた姿勢。
そのため、そのまま写すと、シミュレーターのグリッパーは実機より開いて見える（数値は次の 2.1 のとおり）。
ros2_so-arm101 の URDF は 0 点を −0.21 rad ずらして実機に合わせた（`cmake/gripper_zero_shift.cmake`）。
USD は NVIDIA のアセットで変えないので、ここでは **書き込む値 = 受けた値 − 0.21** にする（`JOINT_CALIB` の gripper は (+1, −0.21)）。

シミュレーターの関節の範囲（Isaac Lab が読んだ下限・上限）に切り詰めてから書き込む（`isaac/mirror_scene.py`、`clamp_to_limits`）。
gripper の USD の下限は **−0.1745 rad** なので、実機の閉じきり（0.0118 − 0.21 = −0.198 rad）は **−0.1745 rad で止まる**。
モデルでは、q = −0.1745 のときの爪の部分の最小距離は約 2〜3 mm（調査の表: q = −0.15 で 4.0 mm、−0.20 で 0.7 mm。
−0.17 付近で約 2.6 mm）。**閉じきりでも 2〜3 mm のすき間が残る**（USD の下限による。USD は変えない）。

## 3. 限界

- 0 点の一致は「全関節 0 の姿勢の幾何」で見た。実機の角度を入れた見た目の一致（たとえば同じ姿勢の写真との比較）は、実機で確かめていない。
- gripper の 2.8° の傾きの差は、上のとおり原因を確かめていない。
