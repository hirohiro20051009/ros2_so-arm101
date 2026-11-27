# 道具の終了コード

`tools/` の道具と、その実体のモジュール（`src/`）が返す終了コードの一覧。
**行番号は置かない**（出典は定数の名前とファイルの名前。定数の無い箇所は関数の名前）。行番号が要るときは、コミットを添えて `docs/inventory.md` にある。
値は、`tools/` と `src/` のコードから読んだもの。`examples/` は開発用の例で、ここに含めない。

## 1. 使い方（S5 の手順書では）

- S5 の手順書（`docs/manual/camera_c4_s5_real_check.md`）は、`rc=${PIPESTATUS[0]}; echo "exit=$rc"` で終了コードを記録する。記録する道具は 3 つ（4 章）。
- **同じ値でも、道具によって意味が違う**（5 章）。値だけで判断せず、道具の名前とあわせて読む。
- Ctrl-C のとき、130 を返す道具と、Python が SIGINT で終わる道具と、0 で終わるノードがある（3 章の Ctrl-C の列）。**SIGINT で終わる道具は、手順書の形の 1 行で `exit=` がログに残らない**（6 章）。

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
| `tools/arm_to_t_run.py` | `EXIT_OK` | 0 | T に着いた（すでに T、`--dry-run` の成功も） |
| 〃 | `EXIT_STOP` | 2 | 拒否・不承認・T に着かなかった・使えない校正 yaml・アクションサーバが 5 秒で見つからない（待ち続けない）・ほかの目標が実行中・`ARM_MOVED` |
| 〃 | `EXIT_START_REFUSED` | 3 | 計画の検査が通らない（範囲・床。`step_runner.EXIT_START_REFUSED` と同じ値） |
| 〃 | `EXIT_NO_INPUT` | 5 | 新しい `/joint_states` が無い |
| 〃 | `EXIT_INTERRUPTED` | 130 | Ctrl-C（送信後は目標を cancel して、そのときの関節角を表示） |

## 3. 道具ごとの終了コード

先の 3 つは S5 の手順書が `exit=` を記録する道具（4 章）。

| 道具 | 返す値 | 使うモジュール | Ctrl-C |
|---|---|---|---|
| `camera_auto_run.py` | 0・2・3・4・5・130 | 自分の定数、と `ik_move` の結果の値（`move_legs` が返した `RunResult` の `exit_code` を、`cmd_auto`・`cmd_coarse` がそのまま返す。`auto_session` の `EXIT_SHORT` は `SHORT` を見分けるための値）。**4 は `auto`・`coarse` が、0.06 rad を超える関節がある `SHORT` で止まったとき**（5 章） | (a) |
| `ik_move_run.py` | 0・2・3・4・130 | `step_runner`・`ik_move` | (a) |
| `camera_offsets_fit_run.py` | 0・1・2 | 自分の定数 | (b) |
| `camera_record_run.py` | 0・2・3・5・130 | `record`、`step_runner`（130） | (a) |
| `camera_verify_run.py` | 0・2・3・5・130 | `record`、`step_runner`（130） | (a) |
| `camera_extrinsics_run.py` | 0・2 | `extrinsics` | (b) |
| `diff_mode_run.py` | 0・2・130（`step_runner` の結果の値をそのまま返すので、3 もありうる。**推測**） | `step_runner` | (a) |
| `zero_offset_record_run.py` | 0・2・130 | `zero_offset`、自分の 130 | (a) |
| `zero_offset_fit_run.py` | 0・1・2 | `zero_offset` | (b) |
| `arm_to_t_run.py` | 0・2・3・5・130 | 自分の定数（値は `step_runner` と同じ） | (a)。送信後は `cancel_goal_async` で目標を取り消す（`ik_move_run` は取り消さない） |
| `send_joint_delta.py` | 0、文字列の `sys.exit` は 1 | 定数なし。`main` が文字列で終わる | (b)・未確認（rclpy あり） |
| `pose_margin.py` | 0、`xacro` の失敗・`--pose` の誤りは文字列の `sys.exit` で 1 | 定数なし。`urdf_limits`・`main` | (b) |
| `ik_model_check.py` | 0、`RuntimeError` は 1、いずれかの行が許容を超えたら 2 | 定数なし。`main` の `code`（意味は 7 章の推測） | (b)・未確認（rclpy あり） |
| `vr_follow`（ノード） | 0、`RuntimeError`・`ValueError` は 2 | 定数なし。`vr_follow_node.main` の `exit_code` | 捕まえて 0 で終わる |

**Ctrl-C の列**: (a) = `except KeyboardInterrupt` で捕まえて、自分で 130 を返す。(b) = 捕まえない（`tools/` のコードに `KeyboardInterrupt` が無いことを grep で確かめた）ので、Python が SIGINT で自分を終わらせる（シェルには 130 に見える）。`vr_follow` は `except KeyboardInterrupt: pass` で、`exit_code` が 0 のまま終わる。**(a) の道具で、rclpy が先に SIGINT を処理して `KeyboardInterrupt` が出ないことが無いかは、未確認**（rclpy のある道具は実行していない。`~/so_arm101_check/` のログに `exit=130` は 0 件）。

## 4. S5 の手順書で使う節（先に並べた 3 つ）

出典は `docs/manual/camera_c4_s5_real_check.md`（コミット 2a5aec3）の見出し。手順書の行番号は置かず、節の名前で引く。

| 道具 | 使う節 | `exit=` の意味が手順書に出るもの |
|---|---|---|
| `camera_auto_run.py`（Ctrl-C は (a)） | 段 1（`coarse`、`n` を流し込む回）・段 2・段 3（`id1 --r-check-only`）・段 4（`rstill`）・段 5（`plan`、`id1 --spot 1・2`）・段 6（`auto`）・段 6b（`rlast`） | `exit=2`（段 1 の `n`）、`exit=3`（段 3 の R の候補）、`exit=4`（段 6 の `auto` の、0.06 rad を超える `SHORT` で止まったとき）、`exit=0` |
| `ik_move_run.py`（Ctrl-C は (a)） | 段 3（`--dry-run` と本番の移動） | `exit=0`（`REACHED`・`DRY_RUN`）、`exit=4`（`ARRIVAL SHORT`。手順書は、5 つの誤差が基準以内なら続けてよいとする） |
| `camera_offsets_fit_run.py`（Ctrl-C は (b)） | 段 7（推定と表示） | `exit=2`（`result: FAILED (nothing to paste)`） |
| `arm_to_t_run.py`（Ctrl-C は (a)） | 段 2（腕を T へ） | `exit=0`（T に着いた・すでに T・`--dry-run`）、`exit=3`（計画の検査が通らない。RViz へ）、`exit=2`（不承認・T に着かなかった）、`exit=130` |

3 章の残りの 10（`tools/` の 9 本とノードの `vr_follow`）は、S5 の手順書に出ない（`camera_record_run`・`camera_verify_run`・`camera_extrinsics_run`・`diff_mode_run`・`zero_offset_record_run`・`zero_offset_fit_run`・`send_joint_delta`・`pose_margin`・`ik_model_check`、ノードの `vr_follow`。`grep` で 0 件を確かめた）。

## 5. 値の衝突

- **1**: `zero_offset_fit_run`・`camera_offsets_fit_run` は「引数・読み込みの誤り」。**ほかの道具の引数の誤りは 1 ではなく 2**（下の 2）。`send_joint_delta`・`pose_margin` の文字列の `sys.exit` と、`ik_model_check` の `RuntimeError` も 1。
- **2**: 「止めた・拒否した」が大半だが、`camera_auto_run` の校正 yaml の突き合わせ（`main`。launch のログの `calibration=` のファイルと、道具が読む yaml の sha256 が違う。`coarse`・`id1`・`rstill`・`auto`・`rlast`。ROS の起動の前で、何も書かない）も 2。`camera_auto_run` の画角の検査（`check_fov`。camera_info の K から出した半画角より、`pose_selection` の限界 `FOV_H_DEG`・`FOV_V_DEG` が大きい。K や画像の大きさが使えないときも同じ）も 2（`refused:` の 1 行。腕は動かさず、何も書かない。camera_info が来ない 5 とは別）。意味の幅が違う。`step_runner` は停止、`record` は拒否または確認なし、`extrinsics`・`camera_offsets_fit_run`・`zero_offset` は検査の不合格、`ik_model_check` は許容の超過。`camera_offsets_fit_run` の「ID 0 と ID 1 の meta の tags.yaml（タグの一辺）が違う」の拒否も 2（`check_same_session` の拒否と同じ `InputError` → `EXIT_FAIL`）。**引数の誤り（argparse の既定）も 2**: `--nosuchflag` を渡すと、`camera_offsets_fit_run`・`zero_offset_fit_run` の 2 つ（`Parser.error` が 1 にしている）を除く 10 本（`tools/` の 12 本のうち）は 2 で終わる（確認済み。`tools/` の 12 本で実行して確かめた。ノードの `vr_follow` は実行していない）。
- **2 の中の `ALREADY_AT_GOAL`**: `ik_move_run`（`step_runner` の `EXIT_STOPPED`）は、すでに目標にいて、計画が 1 点だけのとき、何も送らずに `ALREADY_AT_GOAL` で終わり、終了コードは 2。**失敗ではない**。S5 の手順書の段 3 は、この場合を「失敗ではない。報告に書いて 3b へ進む」と扱う（`STOP ALREADY_AT_GOAL:` の行で、同じ `exit=2` の `NOT_CONFIRMED` と見分ける）。
- **3**: `step_runner` は `EXIT_START_REFUSED`（開始の拒否）、`record`・`camera_auto_run` は `EXIT_NOT_SEEN`（タグが見えない）。**意味が違う**。`camera_verify_run` の docstring は、3 を「腕が動いている・タグが古い」と書く。コードで 3 を返す定数は `record.EXIT_NOT_SEEN` で、定数名とドキュメントの文言がずれている（どの検査がどの文言に当たるかは未照合）。**`camera_auto_run auto` の 3 には 2 つの意味がある**: `ik_move` の開始の拒否（`START_REFUSED`。`move_legs` が返した `RunResult` の `exit_code` を、`cmd_auto` がそのまま返す）と、`camera_auto_run` 自身の `EXIT_NOT_SEEN`（点が足りない `not enough points`、最後の確認で見えない、など）。**点の移動が終わった後に出るまとめの行の `stop` の欄で見分ける**（`START_REFUSED at …` か `none` か）。`only N poses can be chosen`（3）は移動の前なので、まとめの行は出ない。`--skip-refused` で拒否を飛ばして最後まで行けば、点が足りていれば 0（足りなければ `not enough points` で 3）。`RunResult.reasons` は拒否のコードの tuple（`START_REFUSED`・`PLAN_REFUSED` のときだけ。ほかは `()`）で、終了コードではない。
- **4**: `ik_move` の `SHORT`（先端の誤差が 10 mm を超えた）。`ik_move_run` は `SHORT` の到着で 4 を返す。`auto_session` の `EXIT_SHORT` は同じ値を保つ（試験が一致を保つ）。**`camera_auto_run` の `auto`・`coarse` も、`SHORT` で止まったときは 4 を返す**（`move_legs` は、5 関節がすべて 0.06 rad 以内の `SHORT` だけを到着として受け入れ（決定 M）、超えたときは `STOP at` を出して `ik_move` の結果を返す。`cmd_auto`・`cmd_coarse` が `stopped.exit_code` をそのまま返す。**読みと試験で確かめた。実機では未確認**）。意味は `ik_move_run` と同じ（先端の誤差が 10 mm 超）。見分け方: `auto` は、点の移動が終わった後のまとめの行の `stop SHORT at <ラベル>` で見分ける。`coarse` はまとめの行が無いので、`STOP at <ラベル>: SHORT …` の行（events.log にも書かれる）で見分ける。
- **5**: `record` と `camera_auto_run` の `EXIT_NO_INPUT`。

## 6. 道具の外から来る値

| 値 | いつ | 状態 |
|---|---|---|
| 130 | Ctrl-C。(a) の道具が `EXIT_INTERRUPTED`（130）を返す。(b) の道具は、Python が SIGINT で自分を終わらせ、シェルは 130 と見る（`vr_follow` は 0） | 確認済み: `python3 -c 'raise KeyboardInterrupt'; echo $?` が 130（Python 3.10.12。サブプロセスで見ると returncode は -2 = SIGINT で終了） |
| 137 | 道具が SIGKILL で終わったとき（シェルが 128 + 9 で報告する） | 確認済み: `bash -c 'kill -9 $$'; echo $?` が 137（bash。Python 3.10.12 の環境） |
| 1 | 文字列の `sys.exit("x")` | 確認済み: `python3 -c 'import sys; sys.exit("x")'; echo $?` が 1（stderr に `x`。Python 3.10.12） |

**Ctrl-C のときに `exit=` がログに残るか（手順書の 1 行の形。実験）**: 対話の bash（`bash --norc --noprofile -i`）を pty の中で動かし、`python3 -u <道具> 2>&1 | tee -i LOG; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia LOG` を打ち、端末の Ctrl-C と同じに、pty へ `\x03` を書いた（tty のドライバが、前景のプロセスグループ全体へ SIGINT を送る）。bash 5.1.16、Python 3.10.12、3 回とも同じ結果。(a) のダミー（`except KeyboardInterrupt` で `sys.exit(130)`）は、**ログに `exit=130` が残る**。(b) のダミー（捕まえない）は、**`exit=` の行が残らない**（トレースバックだけ。そのあとの次のコマンドは動く。つまり、行の後半だけが捨てられる）。**実際の道具では実行していない**（実機・rclpy を使うため）。(b) の道具では、Ctrl-C のとき `exit=` が残らない、と読む。

**注意（実行の仕方）**: 非対話の bash で、子が SIGINT で死ぬと、bash は「ユーザーが Ctrl-C を打った」と見て、**スクリプトの残りを実行しない**ことがある（Bash ツールでは、`echo $?` まで届かず、全体が 130 で終わった）。確かめるときは、`bash -c '…; echo $?'` の中で実行する（そのときは 130 が出る）。launch 自身の終了コードは、この一覧に入れない。

## 7. 読み切れていない部分（推測・未確認）

- `ik_model_check` の 2: 「いずれかの行が許容を超えた」（`model_check.is_over` が真の行がある）と、コードから読んだ。意味づけ（モデルと MoveIt の FK の差が許容を超えた）は**推測**。1 は `RuntimeError`（`/compute_fk` の呼び出し・`/joint_states` の取得の失敗）と読んだが、どの呼び出しかは**未照合**。
- `camera_verify_run` の 3 の文言（5 章）。
- 道具ごとの 3 章の「返す値」は、定数を `return` している箇所の読み取り。経路ごとの実行は、していない。

**定数を変えたら、これを流す**: `python3 -B docs/reference/check_exit_codes.py`（表の定数 25 件を、コードの定義と照合する。食い違いがあれば終了コード 1）。
