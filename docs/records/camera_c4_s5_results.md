# C4 の S5 の結果の記録（2026-11-25、家。凍結）

S5（C4 の 2 回目）で、データから読んだ値の記録。手順は `docs/manual/camera_c4_s5_real_check.md`（今の手順。S5 を実施した版は 7 章の表）。計画と決定は `docs/design/camera_c4_relative_plan.md` の 8.1 節。
データは `~/so_arm101_check/c4_s5_20261125/`（`$D`。git 管理外。この記録は読んだだけで、何も書いていない）。

**書き方**: 値は、ログの表記のまま写した（丸め直していない）。各値に出典（`ファイル:行`）を付けた。出典が無いものは「未確認」。行番号は 2026-11-26 に取った（`$D` の中は動かない）。
**結論**: 段 7 の fit は **FAILED（貼る値は無い）**。したがって**反映しない**（計画どおり）。

## 1. 時刻の基準

- **`events.log` と、その行の時刻は UTC**（末尾 `Z`）。`tools/camera_auto_run.py:168-169`（`datetime.now(datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')`）が書く。
- **ファイルの時刻（`ls`・mtime）は JST**（この PC のタイムゾーン。`date +%Z` が `JST`）。UTC+9。
- `s2_coarse.log` などの tee のログには、時刻の行が無い。mtime（= そのコマンドの終わり）だけが手掛かり。
- コミットの時刻（`git log` の `%ad`）は JST（+0900）。
- **この記録の時刻は、UTC と JST を併記する**（JST = UTC + 9 時間）。

## 2. 段ごとの時刻と、そのときの版

道具の版は、コミットの時刻と、ログの形から決めた（データに版の記録は無い。`state.json`・`*.meta.yaml` の identity は yaml・URDF・校正値の sha256 だけで、コミットは入らない）。**`install/` は、後で作り直されている**（コピーで、symlink ではない）ので、当時の build の時刻は未確認。「版」は、ソースのコミットの時刻による推定。

| 段 | UTC | JST | 出典 | 手順書の版 | 道具（コード）の版 |
|---|---|---|---|---|---|
| 準備（A の launch） | 09:56:00 | 18:56:00 | `a_arm_launch.log:1`（ログのディレクトリ名 `2026-11-25-18-56-00`）。`stage_times_out.txt:3` は 09:56:01 | 3369325（17:18） | 9f3e1ca（17:18） |
| 1 | 10:02:55 | 19:02:55 | `events.log:1`（`approval: no`） | 同上 | 同上 |
| 2 coarse | 10:05:04 – 10:05:57 | 19:05:04 – 19:05:57 | `events.log:2`・`:16`。`s2_coarse.log` の mtime 19:06:13 JST | 同上 | 同上 |
| 3a（1 回目の dry） | — | 19:08:34（mtime） | `s3_r_dry.log` の mtime | 同上 | 同上 |
| **待ち 1（コードの直し）** | 10:06:13 – 11:54:08 | 19:06:13 – 20:54:08 | `stage_times_out.txt:7`（107 min 54 s）。秒の端数のため、上の秒の差とは 1 秒ずれる | 093dd8d（20:41）が直した | ef557b8（20:41）が直した（決定 Q） |
| 2b rechoose | 11:54:08 | 20:54:08 | `events.log:17`、`s2b_rechoose.log` の mtime | 093dd8d（20:41） | ef557b8 |
| 3 | 12:05:43 | 21:05:43 | `events.log:18` | 同上 | 同上 |
| 4 rstill | 12:06:08 – 12:07:45 | 21:06:08 – 21:07:45 | `events.log:19`・`:28` | 同上 | 同上 |
| 5-0 plan | 12:08:43 | 21:08:43 | `events.log:35-36` | 同上 | 同上 |
| 5a | 12:09:59 – 12:10:39 | 21:09:59 – 21:10:39 | `events.log:38`・`:40` | 同上 | 同上 |
| 5b | 12:11:18 – 12:14:51 | 21:11:18 – 21:14:51 | `events.log:42`・`:46` | 同上 | 同上 |
| 6 auto | 12:16:22 – 12:22:22 | 21:16:22 – 21:22:22 | `events.log:49`・`:114` | 同上 | ef557b8（下の 2.1） |
| **待ち 2（R の待ち。コードの直し）** | 12:22:22 – 13:23:52 | 21:22:22 – 22:23:52 | `stage_times_out.txt:27`（61 min 30 s） | 12d7c58（21:47）、8f52353（22:12）が直した | df25311（21:47）、81b438f（22:12）が直した |
| 7 fit（1 回目） | 12:36:14（mtime） | 21:36:14 | `s7_fit.log` の mtime（開始は未記録） | 093dd8d（12d7c58 の前） | 81b438f の前（未確認の点は 2.2） |
| 6b rlast | 〜13:23:52 | 〜22:23:52 | `events.log:115-118`（4 行とも同じ秒）。測定は約 10 秒 | 8f52353（22:12） | 81b438f（22:12） |
| 7 fit（2 回目） | 13:27:34（mtime） | 22:27:34 | `s7_fit_2.log` の mtime（開始は未記録） | 8f52353 | 81b438f の後（未確認の点は 2.2） |
| 8 停止 | 13:28:26 – 13:28:54 | 22:28:26 – 22:28:54 | `stage_times_out.txt:31`。`SHA256SUMS_all.txt` の mtime 22:28 JST | 同上 | 同上 |

手順書の版は、各コミットの JST の時刻より後の段に当てはめた（コミットした時刻を、読んだ時刻として扱った。実際に読んだ時刻は未確認）。

### 2.1 「auto は ef557b8」の根拠
- `events.log:17` の文（`R candidates chosen again (decision Q: …)`）と `:47-48` の文（`left out of the list`）は、ef557b8（11-25 20:41 JST）で初めて入った（`git log -G`）。rechoose は 20:54 JST で、その後。
- `events.log:114` の後に、「何が見えなかったか」の行が無い。この行（`last_look_failed_lines`）は df25311（21:47 JST）で入った。auto は 21:22 JST に終わった。
- ef557b8 と df25311 の間に、`tools/`・`src/` を変えたコミットは無い（`git log`）。したがって auto は ef557b8 と読める。
- ほかの照合: SHA256SUMS.txt が全ファイルの行を持つ（bb17aab の前）、`r_drift` の行に observed/explained が無い（7639ea5 の前）、`camera exposure` の行が 0 件（30eb055 の前。`grep -c` で 0）。

### 2.2 rlast と fit の版
- rlast は 81b438f（22:12 JST）の後。`events.log:118` の `R3 usable by the fit: yes` は、81b438f で入った（`git log -S`）。
- fit（1 回目）は 21:36 JST で、81b438f の前。fit（2 回目）は 22:27 JST で後。`record.py` は 81b438f が 3 行変えている（fit の道具が import する）。fit の本体のファイル（`camera_offsets_fit_run.py`・`extrinsics.py`）は、この間は変わっていない。**fit の出力の本体は 2 回で同じ**（3 章）なので、差は無いと読めるが、`install/` の build の時刻が未確認なので「未確認」。
- coarse から rstill までの段（19:02〜21:08 JST）の版は、コミットの時刻だけによる推定。ef557b8 は 20:41 JST で、その前の段（coarse）は 9f3e1ca までの版。

## 3. fit の結果

出典は `s7_fit.log`（`s7_fit_2.log` は R の確認の 1 行が `:6` に入るので、以降 +1 行）。

| 内容 | `s7_fit.log` | `s7_fit_2.log` |
|---|---|---|
| 使わなかった点 | `:1-5`: `C1: stable is 0`、`R2: stable is 0`、`P1: stable is 0; cam_n 9 is under 10; cam_std_z 0.002144 m is over 0.001`、`P2: stable is 0; cam_std_z 0.001381 m is over 0.001`、`P13: stable is 0; cam_std_z 0.002438 m is over 0.001` | `:1-5`（同じ） |
| R の確認 | （無い） | `:6`: `R check R3 against R1: drift 1.73 mm (ok)` |
| 本体 | `:6`: `ID 0 points 14, ID 1 spots 2, converged True, sigma factor 1.21` | `:7`（同じ） |
| 当てはまり | `:7`: `rms 1.69 mm (rigid fit without the offsets: 2.10 mm), leave-out max 3.57 mm, singular value ratio 40.9, scale 0.9863` | `:8`（同じ） |
| 増分 [deg]（sd; 目標） | `:9`: `shoulder_lift: +1.528 (sd 0.420; target 0.5)  recorded +0.00  ok`。`:10`: `elbow_flex: +0.386 (sd 0.301; target 0.5)  recorded -6.30  ok`。`:11`: `wrist_flex: -2.209 (sd 0.604; target 1.5)  recorded +0.00  ok` | `:10-12`（同じ） |
| 警告 | `:29`: `WARNING: the scale 0.9863 is outside 1 +- 0.01 (warning only; it is a failure outside 1 +- 0.05): …` | `:30`（同じ） |
| 失敗 | `:30`: `FAILED: no second observation of R: the camera cannot be checked`。`:31`: `FAILED: no second look at an ID 1 spot: the sheet cannot be checked`。`:32`: `result: FAILED (nothing to paste)` | `:31`: ID 1 の再観測のみ。`:32`: `result: FAILED (nothing to paste)` |
| 参考（結果には使わない） | `:33-35`: 低い点（タグの高さ 0.19 m 以下）9 点 / 14 点だけで、lift +2.42 (0.43)、elbow_flex -0.24 (0.30)、wrist_flex -2.09 (0.60)、3D rms 1.10 mm、sigma factor 1.00。主の fit の 3D rms: low 1.43 (9 points)、high 2.07 (5 points) | `:33-35`（同じ。R の確認の行が入っても、警告・失敗・結果の行が 1 行減るので、参考の行は動かない） |

点ごとの残差 [mm]（leave-out）は `s7_fit.log:13-26`（`s7_fit_2.log:14-27`）、ID 1 の高さの残差は `:27-28`（`:28-29`）: S1 `+0.04 mm`、S2 `+1.15 mm`。残差の最大は P6 の `2.84 (  3.57)`（`:17`）。
`rlast`: `s6b_rlast.log:2` `r_drift R2 / R1: 0.49 mm (ok)`、`:3` `r_drift R3 / R1: 1.66 mm (ok)`、`:4` ID 1 の高さは未検査（最後の確認の前に台紙を外した）。`:5` `R3 usable by the fit: yes; written: yes`。
R3/R1 は、`rlast` の 1.66 mm と fit の 1.73 mm で違う（`rlast` は粗い回転、fit は fit した回転の値。`s6b_rlast.log:5` と `s7_fit_2.log:6`。`7639ea5` の前の版）。

### 3.1 scale
- **決定 P の基準**: 反映の条件に「どのセッションも scale が 1 ± 0.005 以内」（`docs/design/camera_c4_relative_plan.md:341`。2026-11-26 のユーザーの決定）。
- **警告の閾値 ±0.01、失敗の閾値 ±0.05**: `src/so_arm101_camera/so_arm101_camera/extrinsics.py:58`（`SCALE_WARN = 0.01`）、`:59`（`SCALE_FAIL = 0.05`）。
- S5 の scale は 0.9863（`s7_fit.log:7`）。|scale − 1| = 0.0137 で、警告（> 0.01）と決定 P（> 0.005）の両方の外。**S5 は反映の条件を満たさない**。
- fit が FAILED（再観測が無い）ので、どのみち反映しない。

## 4. `events.log`（UTC）

| 内容 | 出典 | 値 |
|---|---|---|
| 外れた点（承認の前） | `:47-48` | `P15: left out of the list (the way back to the home pose does not pass (MOVE_JOINT_TOO_FAR))`、`P17`（同じ文） |
| 承認 | `:49` | `approval: yes`（auto の承認は 1 回。coarse の承認は別で `:1`・`:2`） |
| 一覧の脚の数 | `s6_auto.log:4-35`（表の行を数えた） | 32 |
| 一覧の点（`pick`・`extra`）の数 | `s6_auto.log:4-35` | **18**（`pick` 14: P1〜P14、`extra` 4: P16・P18・P19・P20） |
| 照合 | 20 点（その場で選ぶ 14 点 + 予備 6 点）− `:47-48` の 2 点 | 18（一致） |
| `move to` | `events.log:49-114` | 32（全体は 38。`:3`〜`:16` の coarse の分が 6） |
| 記録した点 | `events.log:49-114` の `P…: recorded` | 13: P1・P2・P6・P7・P8・P9・P10・P11・P12・P13・P14・P18・P20（最後は `:108` の `P20: recorded (13 seen)`） |
| 飛ばした点 | `the tag is not seen (skipped)` | 5: `:57` P3、`:59` P4、`:61` P5、`:97` P16、`:105` P19。13 + 5 = 18 |
| rstill | `:29-34` | `standard deviation [mm]: x 0.011  y 0.007  z 0.095`、`largest deviation from the mean [mm]: x 0.019  y 0.011  z 0.166`、`largest 3D deviation [mm]: 0.166` |
| ID 1 | `:40`・`:44` | 1 か所目 `x 0.301 y -0.023 z 0.0062`、2 か所目 `x 0.175 y -0.135 z -0.0040`。`r_drift R2 / R1: 0.49 mm (ok)` は `:46` |
| 最後の確認の失敗 | `:114` | `the last look at ID 1 / R failed: stop` |
| `rlast` | `:115-118` | `r_drift R3 / R1: 1.66 mm (ok)`、`last look round 1 (rlast): … R3 usable by the fit: yes; written: yes` |

### 4.1 「STOP 等 0 回」の範囲
- 検索の式: `STOP|refus|INVALID|resum|PLAN_REFUSED|ARM_MOVED|NOT_CONFIRMED`（`analysis/stage_times.py:122`。大文字小文字を区別する）。範囲は `events.log:49-114`。結果は **0 件**（`stage_times_out.txt:22`）。
- これは、移動が拒否されて出す行 `STOP at <label>: …`（`tools/camera_auto_run.py:333`）が無い、という意味。
- **`:114` は、小文字の `stop` を含む別の行**で、この式には掛からない。最後の確認で ID 1 または R が見えず、auto が止まった行。

### 4.2 `:114` の終了コード
- **実際の値は未確認**。`$D` のどのログにも `exit=` の行は無い。
- **コードからは 3**: `ef557b8:tools/camera_auto_run.py:729-730`（イベントの行 `:729` の直後の `:730` が `return EXIT_NOT_SEEN`）と、`:70`（`EXIT_NOT_SEEN = 3`）。現行のファイルでは `:754` と `:760`、`:75`（81b438f で直った）。**注**: 依頼の「`:733-735`、`:71`」は、df25311（81b438f の 1 つ前）の行番号で、ef557b8 では上の行番号。
- 移動の拒否（`EXIT_STOP` = 2。現行 `:463` が `stopped.exit_code` を返す）とは別の経路なので、「STOP 0 回」とは矛盾しない。
- **何が見えなかったか**: `state.json` の reason は `ID 1 or R was not seen at the end`（`auto_session.py:78`）で、どちらかは書かれていない。`s6b_rlast.log:4` が「最後の確認の前に台紙を外した」と書くので ID 1 側の可能性は高いが、**推測**。

### 4.3 `SHORT … accepted`（14 行、`events.log:49-114`）
- 意味: 移動の到着が、目標から 10 mm より外（SHORT）でも、**どの関節も目標から 0.06 rad 以内**なら、到着として受け入れた行（決定 M。`src/so_arm101_camera/so_arm101_camera/auto_session.py:298-`、許容は `:52` の `AT_POSE_TOL_RAD = 0.06`。行は `tools/camera_auto_run.py:331-337`）。
- 例: `events.log:51`（P1、`SHORT 12.4 mm accepted (every joint within 0.06 rad of the goal, largest 0.0406 rad)`）。`mid`・`via`・`home` の脚も数える（点だけの数ではない）。

## 5. `rechoose` の R の候補

- 出典: `events.log:17`（`s2b_rechoose.log:1` と同じ文）、`state.json` の `r_candidates`・`r_index`。
- 旧（4 つ、index 0）: (-28.6 -25.7 19.4 56.3) 5.90 deg、(-22.9 -25.7 19.4 56.3) 5.79 deg、(-34.4 -31.4 24.9 56.5) 5.74 deg、(-22.9 -31.4 30.4 41.0) 5.66 deg。
- 新（4 つ、index 0）: (-22.9 -25.7 19.4 56.3) 5.79 deg、(-28.6 -31.4 24.9 56.5) 5.53 deg、(-22.9 -31.4 24.9 56.5) 5.12 deg、(-22.9 -37.1 36.0 41.2) 5.10 deg。
- 採用は 1 番目: `s2b_rechoose.log:2` の `R candidate 1/4: [-22.900000000000002, -25.700000000000003, 19.400000000000002, 56.300000000000004, 0.0] deg, margin 5.8 deg, incidence 29.8 deg`。
- 手順書から外した「T → R の先端移動が箱で 149.8 mm（余裕 0.2 mm。名目 138.0 mm）、実測の T からは 142.7 mm」は、データのログに無い。`docs/design/camera_c4_relative_plan.md:358` にある（この記録には数字を写さない）。
- 書き換え前: `SHA256SUMS_before_rechoose.txt`（9 行）と、`docs/inventory.md` の「C4 の S5: 計画側の検査を実行時と同じ関数にした」の節。

## 6. ファイル

`ls -A $D` は **32 件**（ファイル 31、ディレクトリ 1: `analysis/`）。

- **`SHA256SUMS_all.txt`（30 行）**: ファイル 31 件のうち、自分自身を除く 30 件の行。`sha256sum -c` は 2026-11-26 に **30 件とも OK**。
- **`SHA256SUMS.txt`（27 行）**: `rlast` が 22:23 JST に作った。`s6b_rlast.log`・`s7_fit_2.log`・`SHA256SUMS_all.txt`・自分自身は入っていない。`sha256sum -c` は **`a_arm_launch.log` と `b_camera_launch.log` の 2 件が不一致**: この 2 つのログは、`SHA256SUMS.txt` を作った後（22:28 JST まで）も書かれたため（当時の道具が全ファイルの行を作った。bb17aab で道具が書くファイルだけに直した）。
- `SHA256SUMS_before_rechoose.txt`（9 行）、`SHA256SUMS_before_rlast.txt`（25 行）: 書き換え前の控え。
- `analysis/`（ディレクトリ。`SHA256SUMS_all.txt` には入っていない。git 管理外）: `b8.py`・`b8_out.txt`（元からの 2 行）と、`stage_times.py`・`stage_times_out.txt`・`stage_times_err.txt`（空）。同じディレクトリの `SHA256SUMS`（5 行）に、`stage_times` の 3 行を 2026-11-26 に足した。**書き換える前の 2 行**は `docs/inventory.md` の「S5 手順書の整理（段 4。2026-11-26）」に控えてある。

## 7. 手順書の変更履歴（S5 を実施した版。JST）

`docs/manual/camera_c4_s5_real_check.md`（当時の名前は `docs/camera_c4_s5_real_check.md`）。

| コミット | 時刻 | 変更の要点 |
|---|---|---|
| 0690d72 | 11-25 17:07 | 新設。データを `c4_s5_<日付>` に置く、段 5 の前に plan、Enter の前に OK、段 7 は結果と参考を記録（反映しない）、止まった表を段ごとの「次にすること」に、決定 P（ID 1 は 2 か所・3 cm のまま） |
| 3369325 | 17:18 | S4 の手順書を S4 のままの形に戻し、S5 の手順書と決定 P の定義を直した |
| 093dd8d | 20:41 | 決定 Q（計画の検査を ik_move の関数で）。段 1 の最初の行が mid_C1、`rechoose`（段 2b） |
| 12d7c58 | 21:47 | 決定 S（auto の最後の確認と `rlast`）。段 6 で台紙に触らない、段 6b |
| 8f52353 | 22:12 | 決定 S の 4・5（書く前の確認、R2 の stable 0 は使わない）。段 6b に、10 秒は腕と机に触らない、3 回、2 mm の止め |

S5 の**後**の道具・手順書の直し（上の表の外。S5 は実行していない版）:
- bb17aab（11-26 10:04）: `SHA256SUMS.txt` を、道具が書くファイルだけの行にした。dry-run が計画を作らない説明。ID 1 の案内を「置く場所へ行くには」に。
- 7639ea5（10:14）: `r_drift` の行が、観測・腕で説明できる分・説明できない分を言う（方法は同じ）。
- 30eb055（10:26）: カメラの露出・ゲインを読んで `events.log` に 1 行（`camera exposure …`）。ノイズが S4 の基準の 1.5 倍を超えたら警告の行。
- 03582aa（11:22）: 決定 T（タグの一辺は `tags.yaml` だけ）の文書。S5 の手順書に 1.3 節。

## 8. 校正値

- `follower_calibration_sha256: 4b1322142b86a9fdf193d5b3ef403304e61b11e3b35f1c600e220d754c26bf6e`: S5 の `id0.csv.meta.yaml:9`・`id1.csv.meta.yaml:9`・`rstill.csv.meta.yaml:9`、S4 の（`~/so_arm101_check/c4_s4_20261125/`）同じ 3 つの meta の `:9`。**S4 と S5 は同じ校正値**（elbow_flex の `zero_offset_deg` −6.3、ほかは 0。`id0.csv.meta.yaml:10-15`）。
- 道具は、セッションの中の変更を拒否するが、**セッションをまたぐ一致は比べない**（`docs/inventory.md` の「docs の整理」の節）。S5 の開始のときに手順書の表と比べた記録は、`events.log` にも `$D` にも無い。比べたのは、この記録を書いたときが最初（上の meta の値の一致）。
- **校正値を変えて撮るセッションの理由は、その記録の `docs/records/` に書く**（`$D` と `events.log` には書かない。`auto_session.py:794-804`）。手順書の段 2-c の表は、段 4b で済み（2-c は今の値を 1 行だけ持ち、この節を参照する）。
  - 注（HEAD bf8be2b で `grep -n` して確かめた。行番号は 0dfe0d9 の値で、`src/` は両者で同じ）: 151 行の文の趣旨（理由は `$D`・`events.log` に書かない）は正しい。**誤りは、根拠に引いている `auto_session.py:794-804` の読み方**（events.log に手で足すと道具が止まる、という読み方）。道具が手での変更を検出するのは、`state.json` の `files` の sha256（`auto_session.py:803-805`）、`state.json` 自身（`:797-802`・`:806-810`）、`*.meta.yaml` の identity（`record.py:365-369`）。`events.log` は読まない（`:814-817` は追記だけ）。正しい説明は、手順書の段 2-c と `docs/inventory.md` にある。

## 9. 未確認の一覧

- `:114` の終了コードの実際の値（コードからは 3）。何が見えなかったか（ID 1 の側の可能性が高いが推測）。
- 当時の `install/` の build の時刻（道具の版は、ソースのコミットの時刻による推定）。coarse の段（19:02〜19:06 JST）の道具の版（9f3e1ca までのどれか）。
- 手順書を実際に読んだ時刻。
- S5 の開始のとき、校正値の sha256 を手順書の表と比べたか。
- 2 回の fit の道具が、`record.py` の変更（81b438f）をどちらが含んだか。
