# ros2_so-arm101

SO-ARM101 を ROS 2 Humble + MoveIt 2 で動かす。LeRobot には依存しない。

- 自前の Feetech（STS3215）ドライバ（ros2_control の SystemInterface。`mock:=true` でモックに切り替え）
- 解析 IK と差分モード（`tools/ik_move_run.py`・`tools/diff_mode_run.py`）、VR 追従ノード（`vr_follow`）
- センターキャリブ（サーボの EEPROM。`so_arm101_calib`）と、カメラ（RealSense D415）・AprilTag による外部パラメータと関節の 0 点の補正
- グリッパーのモニタと把持力の上限（`gripper_monitor`）

## 必要な環境

Ubuntu 22.04 と ROS 2 Humble を、ホストに直接インストールする（Docker・conda は使わない）。
動かした版の表は [docs/reference/versions.md](docs/reference/versions.md)、準備の手順は
[docs/manual/session_pc_setup.md](docs/manual/session_pc_setup.md)。

リポジトリは ~/ros2_so-arm101 に clone する（手順書のコマンドとコードの既定値は、この場所が前提）。

ビルド（`--symlink-install` を付ける。設定ファイルが `src` へのリンクになる）:

```
colcon build --symlink-install
```

data/ は記録の置き場所で、git では追跡しない。消えても、まっさらから始めれば困らない。

## パッケージ

| パッケージ | 内容 |
|---|---|
| `so_arm101_description` | 原本の URDF、生成 URDF の仕組み（グリッパーの 0 点のずらしを含む）、メッシュ |
| `so_arm101_moveit_config` | MoveIt の設定（URDF の xacro・SRDF・関節リミット・コントローラ） |
| `so_arm101_hardware` | ros2_control のハードウェアインターフェース（Feetech ドライバ） |
| `so_arm101_bringup` | モックと実機を `mock:=true/false` で切り替える launch、コントローラの設定 |
| `so_arm101_calibration` | センターキャリブ（EEPROM の退避・復元・測定・適用）。ros2_control を止めて使う |
| `so_arm101_camera` | RealSense と AprilTag の launch、外部パラメータ・関節の 0 点の補正 |
| `so_arm101_ik` | 解析 IK・差分モード・大きな移動、VR 追従、グリッパーのモニタ |

`isaac_sync/`: Isaac Lab との連動（ROS のパッケージではない。colcon の対象外）。[docs/manual/isaac_lab.md](docs/manual/isaac_lab.md) を見る。

## 最初に読む手順書

1. [docs/manual/session_pc_setup.md](docs/manual/session_pc_setup.md): PC の準備（ROS 2・rosdep・dialout・udev・build・preflight）
2. [docs/manual/calibration_new_arm_remote.md](docs/manual/calibration_new_arm_remote.md): 新しい腕を使い始めるときのセンターキャリブ
3. [docs/manual/venue_quickstart.md](docs/manual/venue_quickstart.md): 会場で使う通しの手順（電源投入 → センターキャリブレーション → 3 セッション → データをまとめる）
4. [docs/manual/stop_procedures.md](docs/manual/stop_procedures.md): 止め方（実機を動かす前に読む）

ほかの手順書と、定義・出典の文書は、索引の [docs/README.md](docs/README.md) にある。
実機（サーボ）を動かす操作は、止め方を読んでから行う。

## ライセンス

[LICENSE](LICENSE)（MIT）。第三者のソフトウェアの利用と出典は
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) と [docs/reference/third_party.md](docs/reference/third_party.md)。
