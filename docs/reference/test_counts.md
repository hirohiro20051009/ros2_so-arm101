# 試験の件数の数え方

件数の基準と、`colcon test-result` の表示がなぜ多いかの説明。**件数は試験を足すと変わる。** 下の数値はすべて「今は」の値（読んだ日: 2026-12-01、リリース向けの絞り込み（9609c35 からの削除。calibration −154・camera −119・hardware −1・ik −2）の後の作業ツリーから。その前の値（2026-11-30、xunit 2063・`colcon test-result` 2141）は、読んだ日: 2026-11-30、HEAD 6d78606 の作業ツリーから。gripper のモニタの試験などで ik が 649 から 667 になった。その前の値（読んだ日: 2026-11-29、HEAD 48e0775 に、`camera_auto_run.py` のサブコマンド `plan` と、それだけを試す 5 件（`test_auto_session_static.py` の `test_plan_does_not_move_the_arm_and_writes_nothing` と、`test_id1_placement.py` の `test_plan_*` 4 件）を削除した作業ツリーから。この変更で camera −5 件。その前の値（2026-11-28、HEAD 83128d4 に、本番の校正 yaml の値に縛られた試験 2 件（`ProductionYaml.MatchesTheEepromReadAfterC3`・`ProductionYaml.OffsetsAreZeroExceptAnElbowInTheDecidedBand`）を削除した作業ツリーから。この変更で calibration −1・hardware −1 の計 −2 件。直前の 83128d4 の値は xunit 2051、`colcon test-result` 2128））。

## 基準（xunit）

- 件数は **xunit**、つまり `build/*/test_results/` の下の xml の `<testcase` の数で数える。**今は 1787。** 内訳: bringup 117・calibration 76・camera 781・hardware 148・ik 665。
- 基準は全体の `colcon test` のあとに取る（`--packages-select` の結果は基準にしない）。

## scripts/ のリンター

- `scripts/` の Python（今は `so_arm101_preflight.py`）には、bringup の `CMakeLists.txt` が `flake8_scripts` と `pep257_scripts` を足している（copyright は対象外）。xunit では bringup に +2 件（`flake8_scripts.xunit.xml` に 1 件、`pep257_scripts.xunit.xml` にファイルごとに 1 件）。ctest のまとめも +2 件。
- `scripts/` が見つからないときは、configure で警告が出て、この 2 件は足されない。

## `colcon test-result` の表示は多い

- `colcon test-result`（`--all` の有無、`--verbose` の有無によらず）の合計は、**今は 1853**（失敗 0）。xunit より **66 多い**。
- 差 66 の内訳:
  - **64 = ctest のまとめの二重計上。** `build/<パッケージ>/Testing/<最新の日時>/Test.xml` は、同じ試験を ctest の側からもう一度数える。xunit のあるパッケージ（bringup・calibration・camera・hardware・ik）の分。
  - **2 = description の ctest だけの試験。** 二重計上ではない（下）。
- `colcon test-result` が読む `Test.xml` は、各パッケージの `Testing/TAG` の 1 行目の日時のものだけ。古い日時のディレクトリは数えない。

## description の 2 件

- `so_arm101_description` の `urdf_original_checksums` と `urdf_generated_matches_original`（`CMakeLists.txt` の `add_test`）。
- **xunit には出ない本物の試験。** 1787 には入らない。
- 合否は、`colcon test-result` の失敗の数、または description の `Testing/<最新の日時>/Test.xml`（`Status="passed"`）で確かめる。

## 確かめ方

「xunit の失敗 0」と「`colcon test-result` の失敗 0」の**両方**を見る（description の 2 件は後者でしか見えない）。
