# 外から使うときの案内（launch・トピック・設定ファイル・道具）

読み手: 自分のソフトから、この腕の launch・道具・ファイルを使う人（このリポジトリの開発者ではない人）。
**この文書は内容を写さず、入口と参照先を並べる。** 終了コードは `docs/reference/exit_codes.md`、警告は `docs/reference/warnings.md`、止め方は `docs/manual/stop_procedures.md`、手順は `docs/manual/` の各手順書が正本。
**行番号は置かない**（出典は、ファイル・節・定数・関数の名前）。名前の照合は `docs/reference/check_integration.py`（8 章）。
**実機を動かすのは、読み手の責任。** 腕を支え、止め方を先に読む（`stop_procedures.md` の 0 章）。

## 1. 構成の概要

| パッケージ | 役割（1 行） |
|---|---|
| `so_arm101_description` | URDF・メッシュ（腕の形） |
| `so_arm101_moveit_config` | MoveIt の設定と launch（`move_group` など。bringup が起動する） |
| `so_arm101_hardware` | ros2_control の SystemInterface（Feetech のサーボ。`mock` で切り替え） |
| `so_arm101_bringup` | `bringup.launch.py`（mock と実機の入口）と `controllers.yaml` |
| `so_arm101_calibration` | サーボの校正の道具（`so_arm101_calib`。ros2_control を止めて使う） |
| `so_arm101_camera` | RealSense・AprilTag の launch、`base_link` → `camera_link` の TF、カメラの校正の部品 |
| `so_arm101_ik` | 解析 IK・差分 IK、大きな移動の道具の部品、VR 追従ノード（暫定）、グリッパーのモニタ（`gripper_monitor`） |

## 2. この文書の外の口と内部の線引き

| 種類 | 外（読み手が使ってよい） | 内（使わない。変わる） | 根拠 |
|---|---|---|---|
| launch | `so_arm101_bringup bringup.launch.py`、`so_arm101_camera camera.launch.py`、`so_arm101_ik vr_follow.launch.py`（暫定）、`so_arm101_ik gripper_monitor.launch.py` | `move_group`・`spawn_controllers`・`moveit_rviz`・`warehouse_db`（moveit_config の launch。bringup が起動する）、`static_virtual_joint_tfs`・`setup_assistant`（moveit_config の launch。bringup は起動しない。使わない） | `bringup.launch.py` の `include(...)` |
| トピック・アクション | 4 章の表（腕の 5 つと `/gripper/*`） | `/vr_follow/*`（暫定）、`/robot_state_publisher/get_parameters` などの内部の問い合わせ | `vr_follow_node.py` の定数 |
| 設定ファイル | 5 章の表の「外」 | `state.json`（セッションの内部）、`moveit_config/config/ros2_controllers.yaml`（生成物。実行時に使われない） | `controllers.yaml` のヘッダ、`auto_session.py` |
| 道具 | 6 章の表（人が手順書に従って打つもの。外と内に分けない） | | |

## 3. 起動（launch）

### 3.1 `bringup.launch.py`（`ros2 launch so_arm101_bringup bringup.launch.py …`）

出てくるもの: `robot_state_publisher`、`ros2_control_node`、コントローラ（`spawn_controllers`）、`move_group`、RViz（`use_rviz`）、DB（`db`）。

**利用者向けの引数**（`DeclareLaunchArgument`。manual で使っているものを、ここに置いた）:

| 引数 | 既定 | 意味 | 使っている manual |
|---|---|---|---|
| `mock` | `true` | `true` = mock、`false` = 実機（STS3215 を直接制御） | 5 本（`large_move_real_check.md`・`venue_quickstart.md` など） |
| `serial_port` | `/dev/ttyACM0` | 実機のシリアルポート | `calibration_new_arm_remote.md`・`vr_follow_quickstart.md` |
| `calibration_file` | パッケージの `follower_calibration.yaml` | その腕の校正 yaml。**絶対パスか `$HOME`**（`:=` の後ろの `~` は展開されない） | 同上 |
| `read_only` | `true` | `true` = 読み取り専用（腕が動かない）。**`false` を明示したときだけ書き込み（トルク ON。腕が動く）** | 5 本 |
| `torque_limit` | `1000` | 書き込みモードの `Torque_Limit`（`shoulder_pan` と `wrist_roll` だけに効く）。初回は 500 | 5 本 |
| `use_rviz` | `true` | RViz を起動するか | 3 本 |

**開発・診断用の引数**（manual で使っていない、または診断の手順だけで使うもの。通常は触らない）:

| 引数 | 既定 | 意味 | 根拠 |
|---|---|---|---|
| `acceleration` | `50` | 書き込みモードの Acceleration | `feetech_write_check.md` だけが使う |
| `apply_servo_config` | `false` | `true` のときだけ、基準と違う EEPROM を起動時に書く | manual も records も使っていない |
| `probe_lock_sram` | `false` | 起動直後に Lock=1 のまま SRAM へ書けるかを確かめる（W0 用） | `feetech_write_check.md` だけが使う |
| `db` | `false` | warehouse DB の launch | manual も records も使っていない |

### 3.2 `camera.launch.py`

`use_apriltag`（既定 `false`。`true` で `apriltag_node` も起動）、`extrinsics_file`（既定は `so_arm101_camera` の `config/camera_extrinsics.yaml`。**ファイルがあるときだけ TF を出す**）。`publish_extrinsics_tf`（既定 `true`。`false` にすると、`base_link` → `camera_link` の TF を出さず、`extrinsics_file` も読まない。別の腕・別の場所で、家のカメラの位置を出さないために使う。起動のログに `publish_extrinsics_tf:=false: the TF base_link to camera_link is not published (extrinsics_file is not read)` の 1 行が出る）。使い方は `docs/manual/venue_quickstart.md` の 4 章。

### 3.3 `vr_follow.launch.py`（暫定）

`params_file` と、パラメータを上書きする引数（空なら `vr_follow.yaml` の値）。**暫定。** 使い方は `docs/manual/vr_follow_quickstart.md`。

### 3.4 `gripper_monitor.launch.py`

`params_file`（既定は `so_arm101_ik` の `config/gripper_monitor.yaml`）。`bringup.launch.py` の後に起動する。`gripper_torque_controller` の spawner と `gripper_monitor` ノードだけを起動する。使い方は `docs/manual/gripper_monitor.md`。

### 3.5 止め方

`docs/manual/stop_procedures.md`。launch の止め方は Ctrl-C の 1 回（トルクが切れて、腕が落ちる。腕を支える）。**`pkill`・`killall` は使わない。**

## 4. 腕へ送る・腕から読む（トピック・アクション）

| 名前 | 型（向き） | 根拠 |
|---|---|---|
| `/joint_states` | `JointState`（読む） | `vr_follow_node.py` の `JOINT_STATES`、`tools/ik_move_run.py` の `JOINT_STATES` |
| `/arm_controller/controller_state` | `JointTrajectoryControllerState`（読む） | 同 `CONTROLLER_STATE` |
| `/arm_controller/joint_trajectory` | `JointTrajectory`（送る） | `vr_follow_node.py` の `TRAJECTORY_TOPIC` |
| `/arm_controller/follow_joint_trajectory` | `FollowJointTrajectory`（アクション） | `tools/ik_move_run.py` の `JTC_ACTION` |
| `/gripper_controller/gripper_cmd` | `GripperCommand`（アクション） | `vr_follow_node.py` の `GRIPPER_ACTION` |

- コントローラは `arm_controller`（5 関節: `shoulder_pan`・`shoulder_lift`・`elbow_flex`・`wrist_flex`・`wrist_roll`、position の指令）と、`gripper_controller`、`joint_state_broadcaster`（`controllers.yaml`）。`gripper_torque_controller`（`ForwardCommandController`、gripper の `torque_limit` の指令）も `controllers.yaml` にあるが、`bringup.launch.py` は起動せず、`gripper_monitor.launch.py` が起動する。
- gripper の interface（`gripper` 関節だけ）: state は `position`・`velocity` に加えて `load_raw`・`current_raw`（Present_Load・Present_Current のレジスタの 2 バイトを符号なしのまま。**換算していない**）・`voltage`（V）・`temperature`（℃）。command は `position` に加えて `torque_limit`（0〜1。サーボの SRAM の Torque_Limit に反映。EEPROM には書かない）。**グリッパーの値の読み取りは、サーボの通信を 1 周期に 1 往復増やす。**

`gripper_monitor` のトピック（`so_arm101_ik/gripper_monitor_node.py`。使い方・単位は `docs/manual/gripper_monitor.md`）:

| 名前 | 型（向き） | 根拠 |
|---|---|---|
| `/gripper/command` | `Float64`（送る。0＝全開〜1＝全閉） | `gripper_monitor_node.py` |
| `/gripper/torque_limit` | `Float64`（送る。0〜1） | 同 |
| `/gripper/load`（符号つき、0.1 %、閉じる向きが ＋）・`/gripper/load_raw`・`/gripper/current_raw`・`/gripper/voltage`・`/gripper/temperature`・`/gripper/position` | `Float64`（読む） | 同 |
| `/gripper/state` | `String`（読む。holding・empty・moving・idle） | 同 |
- **`/arm_controller/joint_trajectory` と `follow_joint_trajectory` へ外から直接送ると、7 章の検査を通らない。**

## 5. 設定ファイル

| ファイル | 外か | 書く道具・手順 | 注意 |
|---|---|---|---|
| `so_arm101_hardware/config/follower_calibration.yaml` | 外（腕ごとの校正） | `so_arm101_calib`（`docs/manual/calibration_new_arm_remote.md`） | **変えると、記録の identity（meta の `follower_calibration_sha256`）が変わる。** `zero_offset_deg`（`elbow_flex` = −5.1°）は、2026-11-28 の全関節 `apply` が書いた既定値で、家の腕の当てはめ（増分 +0.11°、sd 0.33）を見て、この開発用の腕では確定とした（別の個体では未確認。515f4be）。記録の古い値（−6.3°。2026-11-16〜17、`wrist_roll` のねじの修理前）は `docs/records/zero_offset_apply_real_check.md` に残る |
| `so_arm101_camera/config/camera_extrinsics.yaml`（と `.meta.yaml`） | 外 | `tools/camera_extrinsics_run.py` | **手で編集しない**（ファイルの先頭に書いてある）。**家のカメラの位置。別の腕・別の場所では `publish_extrinsics_tf:=false` で TF を切る**。**どのセッションの値かは、meta で確かめる**: `sha256sum camera_extrinsics.yaml` の値が meta の `extrinsics_sha256` と一致するか。一致すれば、meta の `created`・`tool`・`input`（CSV の sha256）・`joint_offsets.applied_deg`・`result` が、その値の記録。C2 の記録は `docs/records/camera_c2_real_check.md`。C4（S4・S5）の fit は反映していない（`docs/records/camera_c4_s5_results.md`） |
| `so_arm101_camera/config/tags.yaml` | 外 | 手（印刷した一辺） | **一辺は `tags.yaml` だけに書く**（`apriltag.yaml` には一辺も ID も無い） |
| `so_arm101_camera/config/tag_mount.yaml` | 外 | 手（測定値） | `docs/manual/venue_quickstart.md` |
| `so_arm101_bringup/config/controllers.yaml` | 外（コントローラの設定。上流の値との差は `open_loop_control: true` の 1 項目） | 手 | `THIRD_PARTY_NOTICES.md` |
| `so_arm101_ik/config/gripper_monitor.yaml` | **暫定**（`open_rad`・`closed_rad` 以外は仮の値） | 手 | 起動し直すと反映 |
| `so_arm101_ik/config/gripper_plotjuggler.xml` | 外（PlotJuggler のレイアウト。2026-11-30 に実機の PlotJuggler で保存し直した） | 手 | `docs/manual/gripper_monitor.md` |
| `so_arm101_ik/config/vr_follow.yaml` | **暫定**（値はすべて暫定。ヘッダに書いてある） | 手 | 実行中に変えられるのは `scale` だけ |
| `moveit_config/config/`（`kinematics.yaml`・`joint_limits.yaml` など） | 外から変えない | | 7 章 |

## 6. 手順で使う道具（`tools/`）

人が手順書に従って打つもの。**手順書が無いものは「開発の確認用」。** 道具の終了コードは `exit_codes.md`。

| 道具 | 役割（1 行） | 手順書 |
|---|---|---|
| `ik_move_run.py` | 解析 IK で目標を出し、MoveIt に計画だけさせ、検査した軌道を実行する（大きな移動）。**守ること（7 章）はここに実装されている** | `docs/manual/large_move_real_check.md` |
| `send_joint_delta.py` | 1 関節だけを、今の位置から delta [rad] だけ動かす | `docs/manual/feetech_write_check.md` |
| `pose_margin.py` | 姿勢が関節リミットまでどれだけ余裕があるかを表示する（腕は動かさない） | `docs/manual/feetech_write_check.md` |
| `camera_auto_run.py` | C4 の自動撮影（`coarse`・`id1`・`rstill`・`rechoose`・`rlast`・`auto`。腕が動く）。`auto` だけに `--skip-refused`（pick・extra の点が `ik_move` に拒否されたとき、腕を動かさずにその点を飛ばす。既定は付けない = どの拒否でも止まる） | `docs/manual/venue_quickstart.md` |
| `camera_offsets_fit_run.py` | ID 0 と ID 1 の記録から、外部パラメータと `zero_offset_deg` の増分を出す（表示だけ） | `docs/manual/venue_quickstart.md` |
| `camera_record_run.py` | C2 の 1 点を記録する（読み取り専用） | 開発の確認用（当時の手順は `docs/records/camera_c2_real_check.md`） |
| `camera_extrinsics_run.py` | C2 の CSV から `camera_extrinsics.yaml` を作る | 開発の確認用 |
| `camera_verify_run.py` | C4 の独立した確認 | 開発の確認用 |
| `diff_mode_run.py` | 解析 IK の差分モードを 1 ステップずつ回す | 開発の確認用（当時の手順は `docs/records/diff_mode_real_check.md`） |
| `ik_model_check.py` | 解析 IK・FK の模型と MoveIt の FK の差を表にする（腕は動かさない） | 開発の確認用 |
| `zero_offset_record_run.py` | 先端を机に当てた姿勢の関節角を CSV に追記する | 開発の確認用 |
| `zero_offset_fit_run.py` | その CSV から `zero_offset_deg` を出す | 開発の確認用 |

## 7. 守ること

**中身は写さない。決定の番号と節で指す。**

- **大きな移動は `ik_move_run.py` で。** 床と移動量の検査は、ここにある（`ik_move.py` の `goal_checks`・`start_checks`・`check_plan`（中で `check_path`）・`recheck_before_send`。定数は `MAX_TIP_MOVE`・`MAX_JOINT_MOVE`・`GOAL_FLOOR`・`PATH_FLOOR`）。決定は `docs/design/large_move_plan.md` の決定 6（拒否）と決定 17（移動量の上限）、3 章。
- **`/arm_controller/joint_trajectory` や `follow_joint_trajectory` へ外から直接送ると、この検査を通らない。** 検査は、道具の `MoveLoop` の中で、送る前に行うだけで、コントローラとドライバにはない。ドライバにあるのは、1 周期の関節の動きの上限（`max_joint_speed`・`limit_window_s`。`sts3215_system.cpp`）だけで、床の検査は無い。`vr_follow`（`floor_z`）と `diff_mode_run` は、それぞれ自前の床の検査を持つ。**直接送るなら、読み手が同じ検査をする。**
- **MoveIt の設定（URDF・関節リミット・`planning_frame`・IK solver）は、外から変えない**（`CLAUDE.md` の「ルール」）。
- **キャリブの道具は、ros2_control を止めてから使う**（シリアルポートを占有する。`so_arm101_calibration` の説明）。
- **`follower_calibration.yaml` の `zero_offset_deg`（`elbow_flex` = −5.1°）は、この開発用の腕では確定（別の個体では未確認）。** 全関節の `apply` が既定値 −5.1 を書く（a886c84）。2026-11-28 の家の腕の当てはめで、−5.1 に対する増分は +0.11°（sd 0.33）だった。確かめ方は `docs/manual/venue_quickstart.md` の 5.7 の fit。床当て（`docs/design/zero_offset_calib_plan.md`）は使わない。−6.3° の決め方の経緯は `docs/design/joint_offset_plan.md` の 5.4 と `docs/design/f6_plan.md`（履歴）。
- **到着の基準**: `REACHED` = 先端の誤差 10 mm 以内（`docs/manual/large_move_real_check.md`）。`SHORT` でも、各関節が目標から 0.06 rad 以内なら着いたとして扱う（決定 M。`docs/design/camera_c4_relative_plan.md` の 8.1 節）。これは基準で、実測の性能ではない。
- **カメラ**: 置き方・R の条件・`scale` の基準は `docs/design/camera_c4_relative_plan.md` の 8 章（決定 P の反映の実装は無い。9 章）。
- **VR 追従のレート**: `docs/design/p6_plan.md` の 7 章（`vr_follow.yaml` の `rate_hz`）。

## 8. 照合

`python3 docs/reference/check_integration.py`。launch の引数・トピックの定数・道具の名前・設定ファイルの名前・参照している docs のパスが、今のソースにあるかを確かめる。

## 9. 未確認（読み手に関係するもの）

1. **VR 追従は、実際の VR 機器の入力では確かめていない。** 偽入力（Joy と PoseStamped を作るスクリプト）で、モックと実機（2026-11-17）を確かめただけ（`docs/manual/vr_follow_quickstart.md`、`docs/records/p6_real_check.md` の 3 章）。値は暫定。`vr_follow` を Ctrl-C で止めると、終了コードは 0（`exit_codes.md`）。
2. **腕の到達精度の、実測の結果の記録は無い。** 7 章の基準（10 mm・0.06 rad）は基準で、性能の値ではない。
3. **決定 P（`scale` が 1 ± 0.005 を反映の条件にする）を実装した定数は、まだ無い**（`inventory.md`）。
4. **`camera_extrinsics.yaml` に反映したのは、1 回のセッションの値だけ**（5 章。meta の `created`）。今の値は、2026-11-28 の家の通しのデータ（`venue_20261128_s1/id0.csv`。20 点、RMS 1.89 mm）で求め、`zero_offset_deg` の `elbow_flex` = −5.1（今の校正と同じ世代。meta の `identity`）。補正はドライバが済ませているので、`--joint-offset` は付けていない（`joint_offsets.source` = none）。以前の値（2026-11-17、`elbow_flex` = −6.3、`wrist_roll` のねじの修理前）は、git の履歴に残る。カメラが動いたときの求め直しは `docs/manual/venue_quickstart.md` の 8 章。
5. S5 の警告の未確認は、`docs/reference/warnings.md`（※の行）を見る。会場の手順を実機で通していない点は、`docs/manual/venue_quickstart.md` の冒頭の「状態」と `docs/inventory.md` の「未確認のまま」を見る。
