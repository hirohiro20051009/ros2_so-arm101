# 道具の終了コード

`tools/` の道具と、その実体のモジュール（`src/`）が返す終了コードの一覧。
**行番号は置かない**（出典は定数の名前とファイルの名前。定数の無い箇所は関数の名前）。行番号が要るときは、コミットを添えて `docs/inventory.md` にある。
値は、`tools/` と `src/` のコードから読んだもの。`examples/` は開発用の例で、ここに含めない。

## 1. 使い方（S5 の手順書では）

- S5 の手順書（`docs/manual/camera_c4_s5_real_check.md`）は、`rc=${PIPESTATUS[0]}; echo "exit=$rc"` で終了コードを記録する。記録する道具は 3 つ（4 章）。
- **同じ値でも、道具によって意味が違う**（5 章）。値だけで判断せず、道具の名前とあわせて読む。
- Ctrl-C は、どの道具でも 130（6 章）。

## 2. 定数の定義（モジュールごと）

| ファイル | 定数 | 値 | 意味（コードのコメント・docstring から） |
|---|---|---|---|
| `so_arm101_ik/step_runner.py` | `EXIT_OK` | 0 | 成功（`DRY_RUN` も 0） |
| 〃 | `EXIT_STOPPED` | 2 | 停止（`_Stop` の既定。`ALREADY_AT_GOAL` もここ） |
| 〃 | `EXIT_START_REFUSED` | 3 | 開始の拒否（出発の姿勢・計画の検査） |
| 〃 | `EXIT_INTERRUPTED` | 130 | Ctrl-C |
| `so_arm101_ik/ik_move.py` | `EXIT_SHORT` | 4 | `SHORT`（先端の誤差が 10 mm を超えた） |
| `so_arm101_camera/auto_session.py` | `EXIT_SHORT` | 4 | `SHORT`（4）を見分けるための値。`ik_move.EXIT_SHORT` と同じ（試験が一致を保つ） |
| `so_arm101_camera/record.py` | `EXIT_OK` | 0 | 成功 |
| 〃 | `EXIT_REFUSED` | 2 | ファイル・セッションの検査が拒否した（何も書いていない） |
| 〃 | `EXIT_NOT_CONFIRMED` | 2 | 答えが yes でなかった。**`EXIT_REFUSED` と同じ値 2**（`ik_move` の `EXIT_STOPPED` に合わせた） |
| 〃 | `EXIT_NOT_SEEN` | 3 | タグが見えない（止まって聞く） |
| 〃 | `EXIT_NO_INPUT` | 5 | 新しい `/joint_states` が無い |
| `so_arm101_camera/extrinsics.py` | `EXIT_OK` | 0 | 成功 |
| 〃 | `EXIT_FAIL` | 2 | 検査の不合格・拒否（何も書かない） |
| `so_arm101_calibration/zero_offset.py` | `EXIT_OK` | 0 | 成功 |
| 〃 | `EXIT_ERROR` | 1 | 引数・ファイルが読めない |
| 〃 | `EXIT_REJECTED` | 2 | 検査の不合格・入力の拒否（何も貼らない） |
| `tools/camera_auto_run.py` | `EXIT_OK` | 0 | 成功 |
| 〃 | `EXIT_STOP` | 2 | 拒否・停止・警告（置き直し）・無効なセッション |
| 〃 | `EXIT_NOT_SEEN` | 3 | 検出できない・点が足りない |
| 〃 | `EXIT_NO_INPUT` | 5 | 入力なし |
| 〃 | `EXIT_INTERRUPTED` | 130 | Ctrl-C |
| `tools/camera_offsets_fit_run.py` | `EXIT_OK` | 0 | 合格（貼る行を表示） |
| 〃 | `EXIT_ERROR` | 1 | 引数・読み込みの誤り |
| 〃 | `EXIT_FAIL` | 2 | 不合格・無効なセッション・拒否（貼る行は出さない） |
| `tools/zero_offset_record_run.py` | `EXIT_INTERRUPTED` | 130 | Ctrl-C（自分で定義。`EXIT_REFUSED` は `zero_offset.EXIT_REJECTED` の別名で 2） |

## 3. 道具ごとの終了コード

先の 3 つは S5 の手順書が `exit=` を記録する道具（4 章）。

| 道具 | 返す値 | 使うモジュール |
|---|---|---|
| `camera_auto_run.py` | 0・2・3・5・130 | 自分の定数（4 は返さない。`auto_session` が `ik_move` の `SHORT` を見分けるのに使う） |
| `ik_move_run.py` | 0・2・3・4・130 | `step_runner`・`ik_move` |
| `camera_offsets_fit_run.py` | 0・1・2 | 自分の定数 |
| `camera_record_run.py` | 0・2・3・5・130 | `record`、`step_runner`（130） |
| `camera_verify_run.py` | 0・2・3・5・130 | `record`、`step_runner`（130） |
| `camera_extrinsics_run.py` | 0・2 | `extrinsics` |
| `diff_mode_run.py` | 0・2・130（`step_runner` の結果の値をそのまま返すので、3 もありうる。**推測**） | `step_runner` |
| `zero_offset_record_run.py` | 0・2・130 | `zero_offset`、自分の 130 |
| `zero_offset_fit_run.py` | 0・1・2 | `zero_offset` |
| `send_joint_delta.py` | 0、文字列の `sys.exit` は 1 | 定数なし。`main` が文字列で終わる |
| `pose_margin.py` | 0、`xacro` の失敗・`--pose` の誤りは文字列の `sys.exit` で 1 | 定数なし。`urdf_limits`・`main` |
| `ik_model_check.py` | 0、`RuntimeError` は 1、いずれかの行が許容を超えたら 2 | 定数なし。`main` の `code`（意味は 7 章の推測） |
| `vr_follow`（ノード） | 0、`RuntimeError`・`ValueError` は 2 | 定数なし。`vr_follow_node.main` の `exit_code` |

## 4. S5 の手順書で使う節（先に並べた 3 つ）

出典は `docs/manual/camera_c4_s5_real_check.md`（コミット 2a5aec3）の見出し。手順書の行は、手順書の中の記録で、ここには置かない。

| 道具 | 使う節 | `exit=` の意味が手順書に出るもの |
|---|---|---|
| `camera_auto_run.py` | 段 1（`coarse`、`n` を流し込む回）・段 2・段 3（`id1 --r-check-only`）・段 4（`rstill`）・段 5（`plan`、`id1 --spot 1・2`）・段 6（`auto`）・段 6b（`rlast`） | `exit=2`（段 1 の `n`）、`exit=3`（段 3 の R の候補）、`exit=0` |
| `ik_move_run.py` | 段 3（`--dry-run` と本番の移動） | `exit=0`（`REACHED`・`DRY_RUN`）、`exit=4`（`ARRIVAL SHORT`。手順書は、5 つの誤差が基準以内なら続けてよいとする） |
| `camera_offsets_fit_run.py` | 段 7（推定と表示） | `exit=2`（`result: FAILED (nothing to paste)`） |

残りの 10 の道具は、S5 の手順書に出ない（`camera_record_run`・`camera_verify_run`・`camera_extrinsics_run`・`diff_mode_run`・`zero_offset_record_run`・`zero_offset_fit_run`・`send_joint_delta`・`pose_margin`・`ik_model_check`、ノードの `vr_follow`。`grep` で 0 件を確かめた）。

## 5. 値の衝突

- **1**: `zero_offset_fit_run`・`camera_offsets_fit_run` は「引数・読み込みの誤り」。**ほかの道具の引数の誤りは 1 ではなく 2**（下の 2）。`send_joint_delta`・`pose_margin` の文字列の `sys.exit` と、`ik_model_check` の `RuntimeError` も 1。
- **2**: 「止めた・拒否した」が大半だが、意味の幅が違う。`step_runner` は停止、`record` は拒否または確認なし、`extrinsics`・`camera_offsets_fit_run`・`zero_offset` は検査の不合格、`ik_model_check` は許容の超過。**引数の誤り（argparse の既定）も 2**: `--nosuchflag` を渡すと、`camera_offsets_fit_run`・`zero_offset_fit_run` の 2 つ（`Parser.error` が 1 にしている）以外の 10 の道具は 2 で終わる（確認済み。3 章の全道具で、実行して確かめた）。
- **3**: `step_runner` は `EXIT_START_REFUSED`（開始の拒否）、`record`・`camera_auto_run` は `EXIT_NOT_SEEN`（タグが見えない）。**意味が違う**。`camera_verify_run` の docstring は、3 を「腕が動いている・タグが古い」と書く。コードで 3 を返す定数は `record.EXIT_NOT_SEEN` で、定数名とドキュメントの文言がずれている（どの検査がどの文言に当たるかは未照合）。
- **4**: `ik_move_run` の `SHORT` と、`auto_session` の `EXIT_SHORT`（同じ値を保つ）だけ。
- **5**: `record` と `camera_auto_run` の `EXIT_NO_INPUT`。

## 6. 道具の外から来る値

| 値 | いつ | 状態 |
|---|---|---|
| 130 | Ctrl-C。道具が `EXIT_INTERRUPTED`（130）を返す。`KeyboardInterrupt` を捕まえない道具は、Python が SIGINT で自分を終わらせ、シェルは 130 と見る | 確認済み: `python3 -c 'raise KeyboardInterrupt'; echo $?` が 130（Python 3.10.12。サブプロセスで見ると returncode は -2 = SIGINT で終了） |
| 137 | 道具が SIGKILL で終わったとき（シェルが 128 + 9 で報告する） | 確認済み: `bash -c 'kill -9 $$'; echo $?` が 137（bash。Python 3.10.12 の環境） |
| 1 | 文字列の `sys.exit("x")` | 確認済み: `python3 -c 'import sys; sys.exit("x")'; echo $?` が 1（stderr に `x`。Python 3.10.12） |

**注意（実行の仕方）**: 非対話の bash で、子が SIGINT で死ぬと、bash は「ユーザーが Ctrl-C を打った」と見て、**スクリプトの残りを実行しない**ことがある（Bash ツールでは、`echo $?` まで届かず、全体が 130 で終わった）。確かめるときは、`bash -c '…; echo $?'` の中で実行する（そのときは 130 が出る）。launch 自身の終了コードは、この一覧に入れない。

## 7. 読み切れていない部分（推測・未確認）

- `ik_model_check` の 2: 「いずれかの行が許容を超えた」（`model_check.is_over` が真の行がある）と、コードから読んだ。意味づけ（モデルと MoveIt の FK の差が許容を超えた）は**推測**。1 は `RuntimeError`（`/compute_fk` の呼び出し・`/joint_states` の取得の失敗）と読んだが、どの呼び出しかは**未照合**。
- `camera_verify_run` の 3 の文言（5 章）。
- 道具ごとの 3 章の「返す値」は、定数を `return` している箇所の読み取り。経路ごとの実行は、していない。

**定数を変えたら、これを流す**: `python3 -B docs/reference/check_exit_codes.py`（表の定数 25 件を、コードの定義と照合する。食い違いがあれば終了コード 1）。
