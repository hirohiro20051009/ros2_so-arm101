# 削除の控え（inventory）

このファイルの役割: `CLAUDE.md` の規則に従い、**削除したものと、その戻し方**を残す。
削除のたびに、戻すためのコミット（またはタグ）を書き足す。調査・各段階の結果・作業の経緯は書かない。

9609c35 より前の記録（調査・各段階の結果・実機確認の記録・過去の削除の控え）は、次で読める:

```
git show 9609c35:docs/inventory.md
```

## 2026-11-30 リリース向けの絞り込み

- **戻すためのコミット**: 9609c35（ローカルのタグ `pre-release-prune`。push していない）。
  削除したファイルは、`git show 9609c35:<パス>` で読め、`git checkout 9609c35 -- <パス>` で取り出せる。
- 直前に、MoveIt の FK の fixture（`src/so_arm101_ik/test/data/moveit_fk.csv`）を撮り直した（8e84850。9609c35 の次）。
  戻すファイルの `urdf_sha256` は、9609c35 の時点では古い値。
- 棚卸しの表: `~/ros2_so101/data/release_inventory.md`（git 管理外）。
- 2026-12-01: リポジトリ名とディレクトリ名を `ros2_so-arm101` から `ros2_so101` に変えた（GitHub 側も同じ）。この行と上の行のほかの `ros2_so-arm101` は、当時の名前の記録なので書き換えていない（docs/design の凍結した文書も同じ）。
- 2026-12-01: データ置き場を `~/ros2_so-arm101_data` から `~/ros2_so-arm101/data` に移した（mv。中身は追跡しない）。上の表の「写し」の `~/ros2_so-arm101_data/…` は、移す前の場所の記録（今は `~/ros2_so-arm101/data/…`）。

### 削除したもの（git rm）

| 場所 | 件数 | 内容 |
|---|---:|---|
| `docs/design/` | 20 | 凍結した計画書（残したのは `large_move_plan`・`p6_plan`・`f6_plan`・`camera_c4_relative_plan` の 4 本） |
| `docs/records/` | 16 | 実機確認の当時の手順と結果 |
| `calibration_records/2026-11-11/` | 4 | この腕の EEPROM の退避と測定値。**写し**: `~/ros2_so-arm101_data/calibration_records_20261111/`（git 管理外。cp -a） |
| `tools/` | 5 | `camera_verify_run.py`（定規法）、`zero_offset_record_run.py`・`zero_offset_fit_run.py`（床当て）、`pose_margin.py`、`camera_record_run.py` |
| `src/so_arm101_calibration/so_arm101_calibration/` | 3 | 床当ての Python（`__init__.py`・`zero_offset.py`・`zero_offset_record.py`） |
| `src/so_arm101_calibration/test/` | 5 | `test_zero_offset*.py` |
| `src/so_arm101_camera/test/` | 5 | `test_camera_record_static`・`test_camera_exposure`・`test_last_look`・`test_r_candidates_cameras`・`test_r_drift_joint_tolerance` |
| `src/so_arm101_ik/examples/` | 1 | `jtc_probe.py` |

- 試験 `BusFixCycleImpact.FailureWaitDoesNotBreakTheCycleBudgetBeyondTheExistingTimeouts`（`so_arm101_hardware/test/test_sts3215_system.cpp`）を削除した。実行時間で測る試験は、負荷の揺れ（単独でも中央値が 7.0〜8.4 ms で、2 つの山に分かれる）と、故障で増える 2 ms を見分けられないため。戻すときは `git show 9609c35:src/so_arm101_hardware/test/test_sts3215_system.cpp`。

### ファイルは残して、中身を削ったもの

- `so_arm101_camera/record.py`: 定規法（C4 の verify）の関数と定数（`VERIFY_COLUMNS`・`hover_target`・`estimate_delta`・`write_verify_row` など）。
- `so_arm101_camera/test/test_record.py`: 上の関数の試験（定規法の部分）。
- `so_arm101_camera/test/test_route_checks.py`: `home_camera` を、削除した `test_r_candidates_cameras.py` から取り込んだ（import を内部の定義に変えた）。
- `so_arm101_calibration` の `CMakeLists.txt`・`package.xml`: Python の部分（`ament_python_install_package`・pytest の登録 5 本・flake8・pep257・Python の依存）。
- 削除した文書・道具への参照は、`9609c35:<パス>` の形に書き換えた（manual の「出典」の行は削除）。

### 触らなかったもの

- 追跡外の `setup_so101.sh`（`.gitignore` の対象）。
- `src/so_arm101_hardware/config/follower_calibration.yaml` のコメント（削除した文書を指す）。コメントを変えると sha256 が変わり、記録の identity（`follower_calibration_sha256`）が合わなくなるため。

## 2026-12-01 isaac_sync の統合

- `~/work/so101_isaac_sync`（remote なし・未公開）は統合後に削除。履歴は残していない。元の HEAD は cb3c5d2（追跡ファイルは `isaac_sync/` に写した）。
