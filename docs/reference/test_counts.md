# 試験の件数の数え方

件数の基準と、`colcon test-result` の表示がなぜ多いかの説明。**件数は試験を足すと変わる。** 下の数値はすべて「今は」の値（読んだ日: 2026-11-27、HEAD 5cb0ee3）。

## 基準（xunit）

- 件数は **xunit**、つまり `build/*/test_results/` の下の xml の `<testcase` の数で数える。**今は 2114。**
- 基準は全体の `colcon test` のあとに取る（`--packages-select` の結果は基準にしない）。

## `colcon test-result` の表示は多い

- `colcon test-result`（`--all` の有無、`--verbose` の有無によらず）の合計は、**今は 2190**。xunit より **76 多い**。
- 差 76 の内訳:
  - **74 = ctest のまとめの二重計上。** `build/<パッケージ>/Testing/<最新の日時>/Test.xml` は、同じ試験を ctest の側からもう一度数える。xunit のあるパッケージ（bringup・calibration・camera・hardware・ik）の分。
  - **2 = description の ctest だけの試験。** 二重計上ではない（下）。
- `colcon test-result` が読む `Test.xml` は、各パッケージの `Testing/TAG` の 1 行目の日時のものだけ。古い日時のディレクトリは数えない。

## description の 2 件

- `so_arm101_description` の `urdf_original_checksums` と `urdf_generated_matches_original`（`CMakeLists.txt` の `add_test`）。
- **xunit には出ない本物の試験。** 2114 には入らない。
- 合否は、`colcon test-result` の失敗の数、または description の `Testing/<最新の日時>/Test.xml`（`Status="passed"`）で確かめる。

## 確かめ方

「xunit の失敗 0」と「`colcon test-result` の失敗 0」の**両方**を見る（description の 2 件は後者でしか見えない）。
