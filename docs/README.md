# docs の索引

docs を「今も正しいように保守する文書」と「書いた時点のまま凍結する履歴」に分けている。
この索引は、どれを読めばよいかの入口である。各文書の中身は、この整理では書き換えていない（パスの参照だけ直した）。

| 置き場所 | 性格 | 読むとき |
|---|---|---|
| [manual/](manual/) | 使い方。コードに合わせて直す | 実際に動かすとき |
| [reference/](reference/) | 形式・出典などの定義 | 値や形式を確かめるとき |
| [design/](design/) | 計画書と決定。書いた時点のまま | なぜそうなっているかを知りたいとき |
| [records/](records/) | セッションごとの記録（実行した版の手順書と結果）。凍結 | 当時の手順と結果を知りたいとき |
| [inventory.md](inventory.md) | 作業記録（追記する）。調査・各段階の結果・削除の記録（戻すためのコミットの控え） | 削除したものの戻し方、段階ごとの経緯 |

## 今の状態（正直な注記）

- manual の文書は、場所を分けただけで、内容はまだコードに合わせて直していない。直す予定の箇所は、文書ごとに下の備考に書く。
- reference には、出典の文書（third_party.md）と終了コード一覧（exit_codes.md）がある。
- records の文書は、冒頭の注記（今の手順への 1 行）がまだ無いものがある。
- design・records の本文のうち、`docs/<名前>.md` の形のパスは、新しい場所に直してある。名前だけで書いた参照（例: `servo_real_check.md`）はそのままなので、この索引か `ls` で探す。

## manual（今の手順）

| ファイル | 題 | 備考 |
|---|---|---|
| [session_pc_setup.md](manual/session_pc_setup.md) | セッション用 PC の準備（Ubuntu 22.04 にホストへ直接入れる。ROS 2・rosdep・dialout・udev・build・preflight） | 第三者の PC 向け。電源投入からの手順は別の手順書。 |
| [venue_quickstart.md](manual/venue_quickstart.md) | クイックマニュアル: 電源投入 → センターキャリブレーション → 3 セッション → データをまとめて終える | 第三者向けの通し 1 本。`session_pc_setup.md` と preflight を済ませてから。実機で最初から最後まで通したことは、まだ無い。 |
| [calibration_new_arm_remote.md](manual/calibration_new_arm_remote.md) | 別の PC・別の腕の校正（遠隔作業者用のコマンド一覧） | センターキャリブ（EEPROM への書き込みを含む）の手順。 |
| [feetech_write_check.md](manual/feetech_write_check.md) | 実機確認手順: 書き込みモード（トルク ON、Goal_Position）（段階2b-3c） | 書き込みモード（トルク ON）の起動。 |
| [large_move_real_check.md](manual/large_move_real_check.md) | 実機確認手順: 大きな移動の道具（`tools/ik_move_run.py`） | 大きな移動の道具（ik_move_run.py）。「止め方（先に読む）」を他の手順書が参照している。 |
| [stop_procedures.md](manual/stop_procedures.md) | 止め方の手順（実機。腕のある launch と、動かす道具） | 散らばっていた止め方を 1 か所に集めた要約（出典つき）。緊急時の表、launch を止める、12 V を切る、止めた後の確認、サーボの保護が入ったときの見え方と戻し方（5.5 章）。node list にだけ残るときの扱いは確認中。 |
| [vr_follow_quickstart.md](manual/vr_follow_quickstart.md) | VR 追従（vr_follow）簡易説明書 P6d | VR 追従。実際の VR での確認は未了の部分がある（本文の「状態」を見る）。 |
| [gripper_monitor.md](manual/gripper_monitor.md) | グリッパーのモニタと把持力の上限（`gripper_monitor`。トピック・単位・PlotJuggler・記録） | 実機で確認済み（2026-11-30）: 握りの記録（load・保持中の load・EEPROM の保護）と PlotJuggler の位置の波形。未了: RViz のオーバーレイの実機での表示、PlotJuggler の load・current_raw の波形。しきい値は仮の値。 |
| [isaac_lab.md](manual/isaac_lab.md) | Isaac Lab との接続（実機の関節角をシミュレーターの SO-101 に写す。見た目の連動だけ） | 構造と注意点の説明。仕組み本体は別リポジトリ so101_isaac_sync。実機での確認は 2026-11-30。 |

## reference（定義・出典）

| ファイル | 題 |
|---|---|
| [integration.md](reference/integration.md) | 外から使うときの案内（launch・トピック・設定ファイル・道具・守ること・性能の出典・未確認。照合は `check_integration.py`） |
| [exit_codes.md](reference/exit_codes.md) | 道具の終了コード（定数・意味・出典。会場の手順書（`venue_quickstart.md`）で `exit=` を記録する道具が先） |
| [warnings.md](reference/warnings.md) | 会場の手順書（venue_quickstart.md）で見える警告の意味（道具・意味・読み手がすること。照合は `check_warnings.py`） |
| [versions.md](reference/versions.md) | 版の表（この版で動かした実績。Ubuntu・ROS 2・MoveIt・librealsense など。読んだコマンドつき） |
| [third_party.md](reference/third_party.md) | 第三者ソフトウェアの利用と出典 |
| [test_counts.md](reference/test_counts.md) | 試験の件数の数え方（xunit の基準と、`colcon test-result` が多い理由） |
| [tag_mount/](reference/tag_mount/README.md) | グリッパーのタグの取り付けの画像と、`tag_mount.yaml` の値・軸の対応 |

## design（計画書と決定）

| ファイル | 題 |
|---|---|
| [accuracy_measurement_plan.md](design/accuracy_measurement_plan.md) | 実機の精度の測定の計画（D-2 ＋ 接近方向の統一の前段） |
| [analytic_diff_plan.md](design/analytic_diff_plan.md) | (d) 解析 IK の差分モード: 読み取りの報告と設計・置き場所の計画 |
| [bringup_lint_fix_plan.md](design/bringup_lint_fix_plan.md) | bringup.launch.py の既存の lint 違反 10 件を直す計画 |
| [bus_layer_fix_plan.md](design/bus_layer_fix_plan.md) | バス層の「古い応答の取り違え」の修正計画（計画のみ。実装は承認の後） |
| [camera_c4_relative_plan.md](design/camera_c4_relative_plan.md) | C4 の新しい計画（ID 0 と ID 1 の観測だけで、外部パラメータと δ を求める） |
| [camera_pose_study.md](design/camera_pose_study.md) | C2 の姿勢と範囲の検討（D2・D3。オフラインの計算） |
| [camera_stage_plan.md](design/camera_stage_plan.md) | カメラの段の計画（C1〜C4） |
| [controllers_yaml_move_plan.md](design/controllers_yaml_move_plan.md) | E: `controllers.yaml` を `so_arm101_bringup` へ移し、`so_arm101_controller` を無くす計画 |
| [dependency_audit_plan.md](design/dependency_audit_plan.md) | 依存の監査の計画（読み取りのみ） |
| [diffik_accumulate_plan.md](design/diffik_accumulate_plan.md) | Diff-IK の積算方式の検討（`so101_diffik.py` の読み取りと、このリポジトリへの載せ方の案） |
| [diffik_tool_plan.md](design/diffik_tool_plan.md) | 積算方式 Diff-IK の道具（案 (c)）の計画 |
| [f6_plan.md](design/f6_plan.md) | F6 の計画: yaml に elbow_flex の zero_offset_deg = −6.3 を入れる（床当ては保留の前提） |
| [hardware_arg_removal_plan.md](design/hardware_arg_removal_plan.md) | launch の `hardware` 引数の削除の計画（2026-11-12。**計画のみ。コード・xacro・launch・手順書は変更していない**。実機・ポートには触れていない） |
| [joint_offset_plan.md](design/joint_offset_plan.md) | 関節の 0 のずれ（elbow）の直し方の計画: 角度の補正値を yaml に持ち、ドライバの換算で使う |
| [large_move_plan.md](design/large_move_plan.md) | 大きな移動の道具の計画: 解析 IK で関節の目標を出し、MoveIt に関節の目標だけを渡す |
| [lerobot_removal_plan.md](design/lerobot_removal_plan.md) | LeRobot 経路の削除の計画（2026-11-12。第 2 版。L1 は 2026-11-12 に実施済み（下の「進捗」）。L2 以降は未実施） |
| [license_plan.md](design/license_plan.md) | ライセンスの計画（2026-11-12。調査と計画のみ。LICENSE・package.xml・ソースのヘッダは変更していない） |
| [original_urdf_plan.md](design/original_urdf_plan.md) | オリジナルの URDF への置き換えの調査（2026-11-12。調査のみ。コード・設定・実機は変えていない） |
| [p6_plan.md](design/p6_plan.md) | P6: 解析 IK の ROS ノード化（VR からの追従。MoveIt を使わず JTC へ直送） |
| [servo_integration_plan.md](design/servo_integration_plan.md) | MoveIt Servo（Diff-IK）を bringup に統合する計画 |
| [servo_removal_plan.md](design/servo_removal_plan.md) | Servo 一式の削除の計画 |
| [servo_w3_investigation_plan.md](design/servo_w3_investigation_plan.md) | Servo 実機 W 段階の結果と、W3（腕が動かない）の調査計画 |
| [stage2c_plan.md](design/stage2c_plan.md) | 段階2c 計画（サーボキャリブ。2026-11-11 承認版） |
| [zero_offset_calib_plan.md](design/zero_offset_calib_plan.md) | オフセットキャリブ（zero-offset calibration。机当て floor touch）の計画: lift・elbow・wrist_flex の 0 のずれ zero_offset_deg を、先端を机に当てた姿勢の関節角から決める |

## records（凍結した記録）

| ファイル | 題 |
|---|---|
| [camera_c2_real_check.md](records/camera_c2_real_check.md) | 実機確認手順: カメラの段 C2（腕を動かして 13 点を記録する） |
| [camera_c4_real_check.md](records/camera_c4_real_check.md) | C4 の実機の手順（机の ID 1 と定規による独立した確認） |
| [camera_c4_relative_real_check.md](records/camera_c4_relative_real_check.md) | C4 の新しい計画の実機の確認（会場・家。S4 の手順書） |
| [camera_c4_s5_results.md](records/camera_c4_s5_results.md) | C4 の S5（2026-11-25、家）の結果の記録（fit は FAILED。時刻・版・ファイル・校正値） |
| [camera_real_check.md](records/camera_real_check.md) | 実機確認手順: カメラの段 C1（`camera.launch.py`。腕は使わない） |
| [diff_mode_real_check.md](records/diff_mode_real_check.md) | 実機確認手順: 解析 IK の差分モード（P5。`tools/diff_mode_run.py`） |
| [feetech_readonly_check.md](records/feetech_readonly_check.md) | 実機確認手順: 自前ドライバ（feetech。読み取り専用）と LeRobot 経路の比較（段階2b-2） |
| [feetech_servo_config_check.md](records/feetech_servo_config_check.md) | 実機確認手順: サーボ設定（EEPROM／SRAM）の読み取り（段階2b-3a） |
| [gripper_stage1_real_check.md](records/gripper_stage1_real_check.md) | グリッパーの段 1 の実機の確認の手順書（gripper_stage1_real_check） |
| [p6_mock_check.md](records/p6_mock_check.md) | P6 b3: モックでの VR 追従の確認（2026-11-17） |
| [p6_real_check.md](records/p6_real_check.md) | 実機確認手順: VR 追従ノード（vr_follow）P6c |
| [servo_real_check.md](records/servo_real_check.md) | 実機確認手順: MoveIt Servo（Diff-IK。use_servo） |
| [so_arm101_calibration_check.md](records/so_arm101_calibration_check.md) | 実機確認手順: サーボキャリブ（段階2c）— C0〜C3 |
| [zero_offset_apply_real_check.md](records/zero_offset_apply_real_check.md) | 実機確認手順: F6 の補正後の確認（elbow_flex の zero_offset_deg = −6.3 を入れたあと） |
| [zero_offset_calib_real_check.md](records/zero_offset_calib_real_check.md) | 実機確認手順: オフセットキャリブ（zero-offset calibration）— 先端を机に当てた 4 姿勢を記録して fit する |
