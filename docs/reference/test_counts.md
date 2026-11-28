# 試験の件数の数え方

件数の基準と、`colcon test-result` の表示がなぜ多いかの説明。**件数は試験を足すと変わる。** 下の数値はすべて「今は」の値（読んだ日: 2026-11-28、HEAD 515f4be に、auto の最後の ID 1 の確認（S2b）をやめる変更を足した作業ツリーから。その変更で camera は −5 件。これまでの文書の ik 652 は古く、実際は 649）。ctest のまとめも −1 件）。

## 基準（xunit）

- 件数は **xunit**、つまり `build/*/test_results/` の下の xml の `<testcase` の数で数える。**今は 2051。** 内訳: bringup 117・calibration 231・camera 905・hardware 149・ik 649。
- 基準は全体の `colcon test` のあとに取る（`--packages-select` の結果は基準にしない）。

## scripts/ のリンター

- `scripts/` の Python（今は `so_arm101_preflight.py`）には、bringup の `CMakeLists.txt` が `flake8_scripts` と `pep257_scripts` を足している（copyright は対象外）。xunit では bringup に +2 件（`flake8_scripts.xunit.xml` に 1 件、`pep257_scripts.xunit.xml` にファイルごとに 1 件）。ctest のまとめも +2 件。
- `scripts/` が見つからないときは、configure で警告が出て、この 2 件は足されない。

## `colcon test-result` の表示は多い

- `colcon test-result`（`--all` の有無、`--verbose` の有無によらず）の合計は、**今は 2128**。xunit より **77 多い**。
- 差 77 の内訳:
  - **75 = ctest のまとめの二重計上。** `build/<パッケージ>/Testing/<最新の日時>/Test.xml` は、同じ試験を ctest の側からもう一度数える。xunit のあるパッケージ（bringup・calibration・camera・hardware・ik）の分。
  - **2 = description の ctest だけの試験。** 二重計上ではない（下）。
- `colcon test-result` が読む `Test.xml` は、各パッケージの `Testing/TAG` の 1 行目の日時のものだけ。古い日時のディレクトリは数えない。

## description の 2 件

- `so_arm101_description` の `urdf_original_checksums` と `urdf_generated_matches_original`（`CMakeLists.txt` の `add_test`）。
- **xunit には出ない本物の試験。** 2051 には入らない。
- 合否は、`colcon test-result` の失敗の数、または description の `Testing/<最新の日時>/Test.xml`（`Status="passed"`）で確かめる。

## 確かめ方

「xunit の失敗 0」と「`colcon test-result` の失敗 0」の**両方**を見る（description の 2 件は後者でしか見えない）。
