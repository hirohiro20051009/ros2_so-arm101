# 警告の意味（venue_quickstart.md の手順で、端末とログに出る WARNING・ERROR）

`docs/manual/venue_quickstart.md`（準備は `session_pc_setup.md`）の手順で、第三者が端末やログで目にする WARNING・ERROR の文言の一覧。旧手順書 `docs/manual/camera_c4_s5_real_check.md`（以下「S5 手順書」。**削除済み。コミット c674765 から取り出せる**）での実機の確認（S5）も、記録として残す。
**行番号は置かない**（出典は定数の名前・関数の名前。凍結した実機のログ `~/so_arm101_check/c4_s5_20261125/` だけは、行で引く）。
終了コードは `exit_codes.md` を見る（内容は写さない）。止め方は `docs/manual/stop_procedures.md` の「2. launch を止める」と「1. 道具の Ctrl-C と、確認の画面」。

## 1. 確かめ方の印

- **(a)** `venue_quickstart.md` に出てくる文言。**(a) が無い行は、venue に文言が無い**（出うる節は「道具」の列に書いた）。**(b)** S5 のログに出た文言（ログ名を並べる）。**(c)** 出すソース（関数名・定数名）を、`src/`・`tools/` で確かめた。
- **※** その文言を出すコードが、S5（旧手順書での実機確認。2026-11-25 の夜。最後のログは 22:28、最後の S5 のコミットは 8f52353 の 22:12 JST）より後のコミットで入った。noise 2 行は 30eb055（11-26 10:26 JST）、tags は 618c5d3（11-26 10:57 JST）。S5 のログには無く、実機では出ていない。
- **未確認**: ソースで出典が見つからない。または読んでいない（`/opt/ros` などの外部のソースは読んでいない）。
- 「S5 ログ」の欄が「無」の文言は、S5 で一度も出ていない（意味はソースと `venue_quickstart.md`・S5 手順書から書いた）。※ の無い「無」（`CAMERA_TOO_*`・`CAMERA_WARNING_LINE`・ID 1 の 5 つ）は、コードは S5 の前からあり（00d7046、7e3656c。11-24）、S5 の条件では出なかっただけ。

## 2. 自作の道具の警告

| 文言（の頭） | 道具 | 確認 | 意味 | 読み手がすること |
|---|---|---|---|---|
| `WARNING: the scale 0.9863 is outside 1 +- 0.01 (warning only; …)` | `camera_offsets_fit_run`（5.7。実体は `extrinsics.scale_warning`） | (b) `s7_fit.log`・`s7_fit_2.log`（2 本とも 0.9863）、(c) | 5.7 の `scale` が 1 ± `SCALE_WARN`（0.01）の外で、`SCALE_FAIL`（0.05）の内。**結果は受け入れられる（警告だけ）**。0.05 の外は FAILED になる（`joint_offsets` も `ex.SCALE_FAIL` で同じ判定）。**決定 P の条件（1 ± `SCALE_APPLY_MAX` = 0.005）は警告ではなく、別の情報の行**（`scale 0.9967: |scale - 1| = 0.00330 <= 0.005 (decision P, scale condition of this session only: met)`（NOT met のときは不等号が `>`。例: `scale 1.0050: |scale - 1| = 0.00504 > 0.005 (…: NOT met)`）。`extrinsics.scale_condition_line`。この 1 セッションの `scale` だけで、3 セッションを数えるのは人） | タグの一辺・内部パラメータ・関節のゼロ点を疑って報告する。止まらない |
| `WARNING camera noise: the median cam_std_z of the coarse points is …` ※ | `camera_auto_run`（5.2 の粗い 4 点の後。`auto_session` の `cam_std_z` の警告の関数） | (c)、S5 ログ 無（venue に文言は無い） | 奥行きのばらつきの中央値が、基準（粗い点 0.14 mm。`CAM_STD_Z_REF_M`）の `CAM_STD_Z_WARN_FACTOR`（1.5）倍を超えた。基準は S4（昼、1 セッション）の暫定値 | 止まらない。照明・露出を報告に書く。無ければ正常 |
| `WARNING camera noise: … of the rstill points is …` ※ | 同上（`rstill` の後。venue では使わない） | (c)、S5 ログ 無（venue に文言は無い） | 同上（基準は 0.08 mm） | 同上 |
| `WARNING fov: a half angle is more than 4.0 deg over the limit (horizontal …, vertical … deg); a different camera model? half angles from K (deg): left … right … up … down …; limits (pose_selection) horizontal 25.1 vertical 18.9` | `camera_auto_run`（`coarse`・`id1`（`--r-check-only` なし）・`rstill`・`auto`・`rlast` の最初。`check_fov`。`events.log` に 1 行） | (c)、S5 ログ 無（venue に文言は無い。5.2・5.5・5.6 で出うる。画角の限界を超えたときの `refused:` は 6 章の表） | camera_info の K から出した、画像の端の半画角（主点を使う。左右と上下のそれぞれ小さい方）が、`pose_selection` の限界（`FOV_H_DEG` 25.1・`FOV_V_DEG` 18.9）より `FOV_WARN_MARGIN_DEG`（4°）を超えて大きい。**別の型番のカメラ（広角）の疑い**。限界は半画角より 2.5° 小さい（D415 640×480 で水平 1.64°・垂直 2.25° の余裕）ので、D415 では出ない | 止まらない。カメラの型番と解像度（B のログ）を報告に書く。限界を超える（狭い）ときは WARNING でなく `refused:` で終了コード 2（腕は動かさず、何も書かない） |
| `WARNING calibration: no a_arm_launch*.log in …` / `no "calibration=" line in …` / `cannot read …` / `the log … has N different calibration paths …` | `camera_auto_run`（`coarse`・`id1`・`rstill`・`auto`・`rlast` の起動の最初。`main` の `check_launch_calibration`。`events.log` に 1 行） | (a)(c)、S5 ログ 無 | `$D` の A の launch のログ（`a_arm_launch*.log` の最新）が無い、`initialized: … calibration=` の行が無い、ファイルが読めない、または 1 つのログに違うパスが混ざっている。2・3 回目のセッションでは、`$D` に A の launch のログが無いので出ることがある。**これは正常で、止める理由ではない**（道具は続ける。`venue_quickstart.md` の 5 章「2・3 回目の始まり」と 6 章）。**launch と道具が同じ校正 yaml を読んでいるかは確かめられていない** | 止まらない。`tee` で `$D` に残したか確かめ（`venue_quickstart.md` の 4 章。A の launch を `tee` で `$D` に残す）、`sha256sum` で両方の yaml を比べる。sha256 が違うときは WARNING でなく `refused:` で終了コード 2 |
| `WARNING CAMERA_TOO_CLOSE: …` | `camera_auto_run`（5.2 の `coarse` の最後。`pose_selection.camera_warnings`） | (a)(c)、S5 ログ 無 | 作業域の中心から光学中心まで `CAMERA_MIN_DISTANCE_M`（0.63 m）未満。R の候補が見つからない見込みが高い | **そこまでのデータをまとめて終える**（カメラの置き方は、ユーザーが決める。`venue_quickstart.md` の 5.2 と 6 章）。道具は止まらない（警告だけ）。カメラを引いて置き直すことを勧める文が出る |
| `WARNING CAMERA_TOO_FAR: …` | 同上 | (a)(c)、S5 ログ 無 | `CAMERA_MAX_DISTANCE_M`（0.82 m）超。確かめた範囲より遠い（R の候補と精度は未確認） | 同上 |
| `WARNING CAMERA_TOO_LOW: …` | 同上 | (a)(c)、S5 ログ 無 | 光学中心の高さが `CAMERA_MIN_HEIGHT_M`（0.45 m）未満 | 同上 |
| `The camera warnings above do not stop this tool. …`（`CAMERA_WARNING_LINE`） | 同上 | (c)、S5 ログ 無（venue に文言は無い。5.2 で出うる） | 上の `CAMERA_TOO_*` が 1 つでもあるときに、端末に出る念押しの 1 文 | 上の 3 行と同じ。出なければ警告は無い |
| `NAME: 日本語の理由…`（`NEAR_R`・`IN_SHADOW`・`SPOTS_CLOSE`・`DEPTH_DIFF_SMALL`・`TOO_NEAR_BASE`。`auto_session.REASONS` の文）。続けて `Nothing was written. Put the sheet again and run the same command.` | `camera_auto_run`（5.5。`placement_advice` ← `pose_selection.id1_warnings`） | (a)(c)、S5 ログ 無（`s5_spot1.log` に警告なし） | ID 1 の置き方が条件に合わない。5 つの値は `EXCLUDE_RADIUS_M`（0.09 m。NEAR_R）、腕の影（IN_SHADOW）、`SPOTS_MIN_DISTANCE_M`（0.15 m。SPOTS_CLOSE）、`DEPTH_DIFF_MIN_M`（0.08 m。DEPTH_DIFF_SMALL）、`SPOT_X_MIN_M`（0.14 m。TOO_NEAR_BASE）。**何も書かれない**（終了コードは `exit_codes.md`。この 1 文は ID 1 の警告に続けて出るので、この行に残した） | 示された向きと量で置き直し、同じコマンドをもう一度。回数と警告を記録 |
| `the mean of measured (…) is …% from nominal x scale (…)` の行（`WARNING` の文字は付かない）※ | `camera.launch.py`（`LogInfo` の `apriltag sides from config/tags.yaml: …` の行の後ろに ` \| ` でつなぐ。`tags.warnings`） | (a)(c)、S5 ログ 無 | `tags.yaml` の `measured`（ノギスの平均）が、`nominal` × `scale` と `MEASURED_DISAGREE`（0.005 = 0.5 %）を超えてずれた。**エラーではない（一辺の計算には使わない記録）** | `scale` と `measured` が合っていない（3 章をやり直して、B の launch を起動し直す）（`venue_quickstart.md` の 4 章 B） |
| `WARNING: the rigid fit needed the correction of a reflection` | `camera_offsets_fit_run`（5.7。出すのは `joint_offsets.fit`。`WARNING: ` は `report_lines` が付ける） | (c)、S5 ログ 無（文言が無い） | ID 0 の点の剛体フィット（`extrinsics.kabsch`）で、最良の直交行列が鏡映になり、最後の軸を直して回転にした（`flipped`）。**結果は受け入れられる（警告だけ）** | 止まらない（結果は変わらない）。ログにそのまま残す |
| `WARNING: the increment of <関節名> (±x.xx deg) is over 5 deg: check the data` | 同上（`joint_offsets.judge_fit`） | (c)、S5 ログ 無（文言が無い） | 推定した関節の増分の絶対値が `DELTA_WARN_DEG`（5.0°）を超えた。**結果は受け入れられる（警告だけ）** | データを確かめる（文面のとおり）。止まらない |

注意: tags の行は、`tags.warnings` が返す文に `WARNING` の接頭辞が無く、`LogInfo`（INFO）の 1 行の後ろに付くだけ。`venue_quickstart.md` の 4 章 B は、この形（`apriltag sides …` の行の最後に ` | the mean of measured …` が付く）で書いてある。削除した S5 手順書の 1.3 節は「`WARNING` のような行」と書いていて、この形と合わなかった（c674765 から取り出せる）。

## 3. 数字の同じ・違う（決定 P との比較）

- `SCALE_WARN`（0.01）と `SCALE_FAIL`（0.05）は、`extrinsics.py` の定数（`SCALE_FAIL` は「ユーザーの決定 2026-11-17」と書いてある）。
- `MEASURED_DISAGREE`（0.005）は、`tags.py` の定数で、**ノギスの平均と `nominal × scale` の比**の判定。
- 決定 P（`docs/design/camera_c4_relative_plan.md`）の「どのセッションも `scale` が 1 ± 0.005 以内」は、**5.7 の `scale`** の条件。数字は同じ 0.005 だが、**測るものが別**（ノギスの比と、推定した `scale`）。**1 セッションごとの判定は実装されている**: 定数 `SCALE_APPLY_MAX`（0.005）と関数 `scale_condition_line` は `extrinsics.py`、呼び出し元は `camera_offsets_fit_run.py` の `report_lines`（出力の行は 2 節の表）。**実装は 1 セッションの `scale` だけの判定で、止めず、終了コードも変えない。「3 セッション以上、どのセッションも」の判定はコードに無く、人が各セッションの `s7_fit.log` を並べて行う。** `0.005` を持つほかの定数（`LOO_MAX_M`・`RMS_MAX_M`・`OUTLIER_FLOOR_M`・`NOMINAL_MIN_M`）は、どれも別の意味。

## 4. launch と停止の文言

| 文言 | 出す所 | 確認 | 意味 | 読み手がすること |
|---|---|---|---|---|
| `[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)` | ros2 launch（ros-humble-launch 1.0.16 の `launch/launch_service.py`、`LaunchService._prepare_run_loop` の中の `_on_sigint`。`logger.warning` で出す） | (b) `a_arm_launch.log`・`b_camera_launch.log`（`venue_quickstart.md` の 0 章・7 章は Ctrl-C を指示するが、この文言は書いていない。`stop_procedures.md` が出典） | launch が Ctrl-C（SIGINT）を受けて、終了の手順に入った。**異常ではない** | 止め方と基準は `stop_procedures.md` の「2. launch を止める」・「3. 2 回目の Ctrl-C を打たない理由」を見る |
| `[WARN] … Sts3215System: WRITE mode: this driver will turn torque ON and move the arm. … Support the arm and stop with Ctrl-C only from the folded pose.` | `so_arm101_hardware`（`sts3215_system.cpp`。起動時の警告） | (b) `a_arm_launch.log`、(c) | 実機を動かすモードで起動した。**トルクが入り、腕が動く** | 起動してよいかの確認は、`stop_procedures.md` と各手順書に従う |
| `[ERROR] [rviz2-5]: process has died … exit code -11` と `[ERROR] [move_group-4]: … exit code -11` | ros2 launch（停止時） | (b) `a_arm_launch.log`（Ctrl-C の後。`move_group` は `Segmentation fault` の行も出た）。出典は未確認 | **原因は未確認。S5 でも出た**。S5 のログでは、同じ停止で `ros2_control_node` は `process has finished cleanly` | 12 V を切るかの基準は、`stop_procedures.md` の「2. launch を止める」を見る（この表では言い直さない） |

## 5. 起動ノイズ（4 章の A・B の launch のログ。S5 でも出た。1 件 1 行）

意味は、**S5 でも出た。S5 は最後まで進んだ**、までしか書かない。出典はすべて**未確認**（`/opt/ros` と第三者ソフトは読んでいない）。表の確認はすべて (b)（ログ: A = `a_arm_launch.log`、B = `b_camera_launch.log`）。

| 文言の頭 | ログ |
|---|---|
| `[WARN] [kdl_parser]: The root link base_link has an inertia specified in the URDF, but KDL …` | A（`robot_state_publisher`・`move_group`・`rviz2`。複数回） |
| `[WARN] [controller_manager]: [Deprecated] Passing the robot description parameter directly …` | A |
| `[WARN] [arm_controller]: [Deprecated]: "allow_nonzero_velocity_at_trajectory_end" is set to true. …` | A |
| `[WARN] … occupancy_map_monitor …: Resolution not specified for Octomap. …` | A |
| `[ERROR] … occupancy_map_monitor …: No 3D sensor plugin(s) defined for octomap updates` | A |
| `[ERROR] … motion_planning_frame]: Action server: /recognize_objects not available` | A |
| `[WARN] … planning_scene_monitor]: Maybe failed to update robot state, time diff: 0.061s` | A（1 回） |
| `[WARN] … interactive_marker_display_…: Server not available while running, resetting` | A（停止時） |
| `Warning: class_loader.impl: SEVERE WARNING!!! A namespace collision …`（rviz2） | A（起動時） |
| `Warning: class_loader.ClassLoader: SEVERE WARNING!!! Attempting to unload library …`（move_group） | A（停止時） |
| `[WARN] … [camera.camera]: re-enable the stream for the change to take effect.` | B（2 回） |

## 6. 範囲の外にしたもの

- `camera_verify_run` の警告（`WARNING: the spread …`・`WARNING: the tag is tilted`）: venue では使わない道具。
- `joint_offsets` の 2 つは、5.7 の `camera_offsets_fit_run` が `WARNING:` で出すので、2 節の表に載せた。`extrinsics` の `warnings` は `scale_warning` の 1 つだけ（`extrinsics.py` で確かめた）で、2 節の表の最初の行と同じ。8 章の `camera_extrinsics_run` も、同じ `extrinsics.report_lines` で出す。
- 終了コードの 2・3・4 のメッセージ（`Nothing was written` を除く。`NO_R_MESSAGE`（`no candidate for R …`、終了コード 3）を含む）: `exit_codes.md` が受け持つ。
- ERROR のうち `could NOT confirm Lock=1`・`could NOT confirm Torque_Enable=0`（`sts3215_system.cpp`）: S5 のログには出ていない。`venue_quickstart.md` の 7 章の確認で関わる。意味と基準は `stop_procedures.md` の「2. launch を止める」が受け持つ。

## 7. 照合

`python3 -B docs/reference/check_warnings.py` が、2 章・4 章の自作の道具の定数名と文言が `src/`・`tools/` に残っているかを確かめる（外部由来の文言は対象外）。
