# docs の索引

docs を「今も正しいように保守する文書」と「書いた時点のまま凍結する文書」に分けている。
この索引は、どれを読めばよいかの入口である。

**設計文書と確認記録は 9609c35 の後に削除した。`git show 9609c35:docs/…` で読める**（例: `git show 9609c35:docs/design/analytic_diff_plan.md`）。

| 置き場所 | 性格 | 読むとき |
|---|---|---|
| [manual/](manual/) | 使い方。コードに合わせて直す | 実際に動かすとき |
| [reference/](reference/) | 形式・出典などの定義 | 値や形式を確かめるとき |
| [design/](design/) | 残した 4 本の計画書と決定。書いた時点のまま凍結 | なぜそうなっているかを知りたいとき |
| [inventory.md](inventory.md) | 削除したものと、戻し方（コミット・タグ）の控え | 削除したものの戻し方 |

## 今の状態（正直な注記）

- manual の文書は、場所を分けただけで、内容はまだコードに合わせて直していない。直す予定の箇所は、文書ごとに下の備考に書く。
- reference には、出典の文書（third_party.md）と終了コード一覧（exit_codes.md）がある。

## manual（今の手順）

| ファイル | 題 | 備考 |
|---|---|---|
| [session_pc_setup.md](manual/session_pc_setup.md) | セッション用 PC の準備（Ubuntu 22.04 にホストへ直接入れる。ROS 2・rosdep・dialout・udev・build・preflight） | 第三者の PC 向け。電源投入からの手順は別の手順書。 |
| [venue_quickstart.md](manual/venue_quickstart.md) | クイックマニュアル: 電源投入 → センターキャリブレーション → 3 セッション → データをまとめて終える | 第三者向けの通し 1 本。`session_pc_setup.md` と preflight を済ませてから。実機で最初から最後まで通したことは、まだ無い。 |
| [calibration_new_arm_remote.md](manual/calibration_new_arm_remote.md) | 別の PC・別の腕の校正（遠隔作業者用のコマンド一覧） | センターキャリブ（EEPROM への書き込みを含む）の手順。 |
| [feetech_write_check.md](manual/feetech_write_check.md) | 実機確認手順: 書き込みモード（トルク ON、Goal_Position）（段階2b-3c） | 書き込みモード（トルク ON）の起動。 |
| [large_move_real_check.md](manual/large_move_real_check.md) | 実機確認手順: 大きな移動の道具（`tools/ik_move_run.py`） | 大きな移動の道具（ik_move_run.py）。「止め方（先に読む）」を他の手順書が参照している。 |
| [stop_procedures.md](manual/stop_procedures.md) | 止め方の手順（実機。腕のある launch と、動かす道具） | 散らばっていた止め方を 1 か所に集めた要約。緊急時の表、launch を止める、12 V を切る、止めた後の確認、サーボの保護が入ったときの見え方と戻し方（5.5 章）。node list にだけ残るときの扱いは確認中。 |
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
| [camera_c4_relative_plan.md](design/camera_c4_relative_plan.md) | C4 の新しい計画（ID 0 と ID 1 の観測だけで、外部パラメータと δ を求める） |
| [f6_plan.md](design/f6_plan.md) | F6 の計画: yaml に elbow_flex の zero_offset_deg = −6.3 を入れる（床当ては保留の前提） |
| [large_move_plan.md](design/large_move_plan.md) | 大きな移動の道具の計画: 解析 IK で関節の目標を出し、MoveIt に関節の目標だけを渡す |
| [p6_plan.md](design/p6_plan.md) | P6: 解析 IK の ROS ノード化（VR からの追従。MoveIt を使わず JTC へ直送） |
