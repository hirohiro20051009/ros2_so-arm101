# C4 の手順書（会場・家。カメラの外部パラメータと δ の推定。S5 で実施した手順）

状態: **今の手順**（S5 を 2026-11-25 に家で実施した後、道具に合わせて 2026-11-26 までに直した版）。計画は `docs/design/camera_c4_relative_plan.md`（決定 O・P・Q・S・T は 8.1 節）。S4 の手順書（記録）は `docs/records/camera_c4_relative_real_check.md`。**実行するのはユーザーだけ。** 腕・カメラ・launch は Claude Code では一つも実行しない。

S5 を実施した版（0690d72〜8f52353 の間。途中で 3 回書き換わった）は、`git log -p -- docs/manual/camera_c4_s5_real_check.md` で復元できる（S5 のデータ: `~/so_arm101_check/c4_s5_20261125/`）。**S5 の後に直した部分（1.3 節、露出と警告の行、段 2-c など）は、実機ではまだ実施していない。**

**R の静止のばらつき**（段 4。`rstill`）は、閾値 2 mm の根拠を実測で固めるための測定（計画 3.1 節・決定 K）。**閾値は、この手順では変えない**（結果を控えて、報告する）。**R から離れて戻る往復のばらつきは測らない。auto の R1 と R3 の比較（`r_drift`）が、往復 1 回分のデータになる。**

## 0. 冒頭の約束（先に読む）

| 約束 | 内容 |
|---|---|
| 実行 | dry-run と実行は**別のコマンド**。腕を支える。**動いている間は、片手を 12 V の電源の近くに置く**。硬いものを掴んだまま長く置かない |
| 向きの言葉 | 道具の警告の向きは、**台座から腕の前を向いて**: 前 = +x（腕の先端の向き）、後ろ = −x（台座寄り）、**左 = +y、右 = −y**。画像の左右（カメラから見て）ではない |
| 止め方 | **止め方は `docs/manual/stop_procedures.md`（0 章の表）と同じ。** 確認の画面では `n` と Enter（何も送らずに終わる）。**道具の Ctrl-C は、次の移動を送らないだけで、送った後のゴールは止めない**（最後まで進む）。終了コードの意味は `docs/reference/exit_codes.md`。**動いている最中に止める**: **「launch を止める」**（`stop_procedures.md` の 2 章）= 端末 A（launch）で Ctrl-C を 1 回（トルク OFF で腕が落ちるので、**腕を支える**）、**「12 V を切る」**（同 0 章・6 章）= 最後の手段（切った後は USB をつなぎ直して、起動し直す）。**2 回目の Ctrl-C は打たない**（同 3 章）。**止めるだけが目的のときは、腕を支えることだけをする。出発点へ戻す段は入れない** |
| COMMUNICATION LOST・FAULT | **腕を支えて**12 V を切り、USB をつなぎ直して、起動し直す（`stop_procedures.md` の 0 章。`COMMUNICATION LOST` は常に 12 V） |
| ID 1 の置き直しの間 | **腕に触れない・押さない**（R の関節角が変わり、「カメラが動いていない」の確認が崩れる） |
| 名前・パターンで止めない | `pkill`・`killall`・`kill -9` は使わない。止めるのは Ctrl-C だけ |
| 止めた後 | `ps` と `ros2 node list --no-daemon` の**両方**で残りが無いことを確認する。`ros2 daemon` には触らない（stop・start をしない） |
| 新しい端末 | conda を activate していない端末。**`source ~/ros2_so-arm101/install/setup.bash`**（下の「端末の準備」）。**`ROS_DOMAIN_ID` は設定しない**（87 はモック専用） |
| `--no-daemon` | `ros2 topic`・`ros2 node`・`ros2 param` には付ける。`ros2 control list_controllers` と `ros2 topic hz` は受け付けないので付けない |
| 同名のファイル | **書く前に `ls` で同名が無いことを確かめる**（`No such file or directory` が出るのが正常）。`tee -i` は上書きする（前のログの `exit=` の行も消える。同名で撮り直す段は別名にする: `s2_coarse_2.log` のように）。**ログの最後の行は `exit=N`**（コマンドの終了コード。意味は `docs/reference/exit_codes.md`。`rc=` に控えて、`tee -ia` で同じログへ追記している） |
| コードと設定 | **この手順では何も変えない。** 気になることは報告だけ。**反映（`zero_offset_deg` と外部パラメータの書き込み）はこの手順の外**（計画 7 章・7.1 節。別の承認） |

**止め方の根拠**: `docs/manual/stop_procedures.md`（出典は各節の末尾。元は `docs/manual/large_move_real_check.md` の「止め方（先に読む）」、`docs/records/zero_offset_apply_real_check.md`、`docs/records/camera_c4_real_check.md`）。

## 1. 準備

### 1.1 カメラの置き方（決定 J'。計画 8.1 節。**家も会場も同じ条件。例外は無い**）

次の**3 つ**を、**置いた後にメジャーで測って**確かめる。

| 条件 | 言い方（測れる値） | 根拠 |
|---|---|---|
| 画角 | **腕の動作範囲が画角に収まっている**（RViz やカメラの画像で、腕を T にしたとき、先端が画面の中ほどに見える） | 計画 1 章。**道具も、最初に camera_info の K から半画角を出して限界（水平 25.1°・垂直 18.9°）と比べる**（`coarse`・`id1`・`rstill`・`auto`・`rlast`。限界のほうが大きければ `refused:` で終了コード 2。腕は動かさない。限界より 4° を超えて大きいときだけ `WARNING fov:` が `events.log` に残る。D415 の 640×480 では、どちらも出ない） |
| 距離 | **63 cm 以上 82 cm 以下**。測り方: **作業領域の中心**（台座の中心から前へ 22 cm の机の上）に、**高さ 10 cm の箱**などを置く。**その上の面の中心から、カメラのレンズまで**をメジャーで測る | 63 cm: 計画 5.0 節の表で R の候補が足りた最も近い行（0.63 m、y ±0.30 で 22〜23 通り）。82 cm: 表で確かめた最も遠い行。家のカメラ（0.66 m、81 通り）はこの範囲に入る |
| 高さ | **机の面からカメラのレンズまで 45 cm 以上**（道具の警告の値） | 計画 1 章。家のカメラは 64 cm |

- **箱を省いて机の面から測ってはいけない。** 長く出て、条件を満たすように見える（会場の例の 0.77 m が、机の面から測ると約 0.83 m で、約 6〜7 cm 長い）。
- **会場の置き方の例**: 台座の中心から前へ 80 cm、机の面から高さ 60 cm（作業領域の中心から約 0.77 m。計画 5.0 節の表で、y −0.30〜+0.30 のどこでも R の候補が 350 通り以上）。これは**例**で、条件は上の表。
- **家のカメラ（C3-b。+y 側。x 0.45、y 0.31、z 0.64）**: 距離 0.66 m、高さ 0.64 m、作業領域の 5 点が画角に入る。**すべての条件を満たす**（試験 `test_the_home_camera_meets_every_condition_of_the_procedure`）。
- **道具の警告（`coarse` の最後。手順書の条件と同じ値）**: 距離 0.63 m 未満（`CAMERA_TOO_CLOSE`）、**0.82 m 超（`CAMERA_TOO_FAR`）**、高さ 0.45 m 未満（`CAMERA_TOO_LOW`）。`CAMERA_TOO_CLOSE` のときは、**カメラを引いて（遠ざけて）置き直すことを勧める**、と出る。**どれも止まらない**（続けるかどうかは、ユーザーが決める）。警告の意味は `docs/reference/warnings.md` の 2 章。
- カメラを動かしたら、**新しい `--session` で最初から**（粗い外部パラメータが変わる）。

### 1.2 そのほか

1. **記録の置き場所**: `$HOME/so_arm101_check/c4_s5_<日付>/`（以下 `$D`。`<日付>` は実行する日。例 `20261126`。全部のコマンドで同じに置き換える）。**作る前に `ls`**（`No such file or directory` が正常）。
2. **腕を T へ**（T = shoulder_pan 0、shoulder_lift −22、elbow_flex +30、wrist_flex +83、wrist_roll 0 度。gripper は触らない）。**折りたたみ姿勢からは、`ik_move` が `START_FLOOR_MEASURED` で拒否する**ので、**`tools/arm_to_t_run.py` で T へ**移す: `python3 -u tools/arm_to_t_run.py --dry-run` で計画（二段・範囲と床の検査）を見てから、別に `--dry-run` を外して実行（y/N。0.1 rad/s 以下の固定の速さ。すでに T なら何も送らず `exit=0`。拒否（`exit=3`）・不到着（`exit=2`）なら RViz へ。Ctrl-C は目標を取り消してその場で止め、`exit=130`。MoveIt の自己衝突の検査は無い。**動いている間は 12 V の近くに片手、もう片手で腕を支える**）。**代替（RViz で T へ）**: `docs/records/zero_offset_apply_real_check.md` の段 c（「T へ（RViz）」）と同じ。T の角度は shoulder_pan 0・shoulder_lift −22・elbow_flex +30・wrist_flex +83・wrist_roll 0（度。gripper は触らない）。要点: **その前に腕が止まっていることを確かめる**（端末 D で `ros2 topic echo --once --no-daemon --field position /joint_states` を 10 秒あけて 2 回読み、差が 0.005 rad 以内）。MotionPlanning で Planner は OMPL、Velocity Scaling・Acceleration Scaling は 0.1 のまま。Start State・Goal State を `<current>` に選び直し、Joints タブで整数の度に設定（**gripper は触らない**。**elbow は +91° 以下**）。Plan してアニメーションを見てから Execute。**動いている間は 12 V の近くに片手、もう片手で腕を支える。**
3. **ID 1 の台紙**（最大 70 mm の正方形、厚み 2.8 mm）。**置く位置を測らない。印に合わせない。**

### 1.3 タグの一辺（決定 T。計画 8.1 節）

- **一辺は `config/tags.yaml` だけに書く**（役割 `arm`＝ID 0、`ground`＝ID 1。一辺 = `nominal_size_m` × `scale`）。**`apriltag.yaml` には一辺も ID も無い。** 端末 B の launch が tags.yaml から計算して apriltag ノードに渡す。B のログの最初に `apriltag sides from config/tags.yaml: arm: id 0 frame tag36h11_0 nominal 0.0600 m x scale 0.9933 = 0.059598 m | ground: …` の行が出る。**行の最後に ` | the mean of measured (…) is …% from nominal x scale (…)` が付いたら報告**（`measured` の平均と倍率が 0.5 % 以上ずれている。**`WARNING` の文字は付かない**ので、`WARNING` では探せない。意味は `docs/reference/warnings.md` の 2 章）。
- **`coarse`・`id1`・`rstill`・`auto`・`rlast` は、最初に起動中の apriltag ノードの値を読んで比べる。** 違う、または読めないと、`refused: the apriltag node has … but tags.yaml says …; start camera.launch.py with use_apriltag:=true again …` の 1 行を出して**止まる（終了コード 2。腕は動かさず、何も書かない）**。**次にすること: 端末 B の launch を止め（Ctrl-C）、`use_apriltag:=true` で起動し直し、同じコマンドをもう一度。** 一致したときは、`events.log` に `apriltag node (read from the node, same as tags.yaml): …` の 1 行が残り、meta の `extra.apriltag_node` と `tag` に使った一辺が入る。
- **tags.yaml を書き換えたら、新しい `--session` で撮り直す**（identity に tags.yaml の sha256 が入っていて、同じセッションへは追記できない。S4・S5 のセッションも、そのまま触らない）。

#### 会場でタグを印刷し直したとき（第三者向け。書き換えるのは 1 か所 1 行）

1. 黒い正方形の外縁の一辺を、縦・横とも測る（ノギス）。平均 ÷ 公称（`nominal_size_m`。0.060 m = 60 mm）が新しい倍率（例: 平均 59.6 mm → 0.9933）。
2. **`~/ros2_so-arm101/src/so_arm101_camera/config/tags.yaml` の、印刷し直した役割（`arm` または `ground`）の `scale:` の 1 行を書き換える。** 続けて、同じ役割の `measured:` の 4 行（縦・横・日付・メモ）も書き換える（記録用。計算には使わない）。ほかのファイルは変えない。
3. **`colcon build --symlink-install` で build してあれば、build は要らない**（install 側の `tags.yaml` は src へのリンク。確かめ方: `ls -l ~/ros2_so-arm101/install/so_arm101_camera/share/so_arm101_camera/config/tags.yaml` の行に `->` が出る）。次の 4 で B の launch を起動し直すだけ。`--symlink-install` なしで build した環境では、`cd ~/ros2_so-arm101 && colcon build --symlink-install --packages-select so_arm101_camera` で入れ直す（`source install/setup.bash`）。
4. 端末 B の launch を止めて（Ctrl-C）、`use_apriltag:=true` で起動し直す。**ログの `apriltag sides from config/tags.yaml:` の行の `= 0.0xxxxx m` が、書いた一辺（公称 × 倍率）と一致していて、行の最後に ` | the mean of measured …` が付いていないこと**を確かめる（付いたら報告。`WARNING` の文字は付かない）。
5. 新しい `--session` で始める。最初の道具の出力に `refused: the apriltag node …` が出ないこと、`events.log` に `apriltag node (read from the node, same as tags.yaml): …` の行が残ることを確かめる。**道具が止まったら、4 をやり直す。**

### 端末の準備（端末 A・B は launch のコマンドの前に、C・D はそのまま。毎回）

```bash
source ~/ros2_so-arm101/scripts/so_arm101_env.sh
cd ~/ros2_so-arm101
```

`so_arm101_env.sh` は、ROS 2 の source・install の source・`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` をまとめる。校正 yaml は、`src/so_arm101_hardware/config/follower_calibration.yaml`（`--symlink-install` で、install 側がこのファイルへのリンク）を使う。このスクリプトは校正 yaml を自動では選ばない。**全部の端末（A〜D）で、これを source する。** 環境変数 `SO_ARM101_CALIBRATION_FILE` を自分で設定してあると、最後の行にそのパスが出る（出ないのが普通。出たら、意図したものか確かめる）。**別の腕では、先に `calibration_new_arm_remote.md` で `src/` の yaml を書き換えてあること**（`git diff` で差分がある）。launch の `calibration_file:=`・道具の `--calibration-yaml` は付けない（付けた引数は環境変数より優先され、端末ごとに食い違う元になる）。

### 端末の割り当て

| 端末 | 用途 |
|---|---|
| A | 腕の launch（`ros2 launch so_arm101_bringup bringup.launch.py mock:=false read_only:=false torque_limit:=500`）。ログを流すだけ。**操作しない**。止めるのは S5 だけ |
| B | カメラの launch（`ros2 launch so_arm101_camera camera.launch.py use_apriltag:=true`）。ログを流すだけ。操作しない。**最後まで止めない** |
| C | `tools/camera_auto_run.py` と `tools/ik_move_run.py`（**同時に 2 つ起動しない**。両方が確認の入力を受ける） |
| D | 確認のコマンド（`ls`・`ps`・`ros2 topic echo`・`sha256sum`・`tools/camera_offsets_fit_run.py`） |

別の場所・別の腕では、端末 B の launch に `publish_extrinsics_tf:=false` を付ける（家のカメラの位置の TF `base_link` → `camera_link` を出さない。既定は `true`）。

A と B の起動（`tee` でログを残す。`docs/records/camera_c2_real_check.md` と同じ）:

```bash
ls $D/a_arm_launch.log   # 無いことを確かめる
ros2 launch so_arm101_bringup bringup.launch.py mock:=false read_only:=false torque_limit:=500 2>&1 \
  | tee -i $D/a_arm_launch.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/a_arm_launch.log
```

```bash
ls $D/b_camera_launch.log
ros2 launch so_arm101_camera camera.launch.py use_apriltag:=true 2>&1 \
  | tee -i $D/b_camera_launch.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/b_camera_launch.log
```

（`$D` は端末ごとに `D=~/so_arm101_check/c4_s5_<日付>` と設定する。`mkdir -p $D` は、最初に 1 回。）

**A の launch のログは、必ず `tee` で `--session` と同じ `$D` に残す**（`camera_auto_run.py` の `coarse`・`id1`・`rstill`・`auto`・`rlast` は、起動の最初（ROS を起動する前）に、`$D` の `a_arm_launch*.log` のうち**更新時刻が最も新しいもの**（同じ時刻なら名前の順で最後）を読み、`initialized: port=… calibration=<パス> […]` の行のファイルと、道具が読む校正 yaml（引数、環境変数 `SO_ARM101_CALIBRATION_FILE`、install の順）の sha256 を比べる）。**launch を立て直すときも、必ず `tee` で `$D` に残す**（名前は `a_arm_launch_2.log` などでよい。`tee` を付け忘れると、古いログと比べる）。ログが無い・行が無い・ファイルが読めないときは、`WARNING calibration: …` を出して続ける（`events.log` にも 1 行残る）。**sha256 が違うと、`refused: the calibration yaml of the launch differs from the one this tool reads. …`（両方のパスと sha256）を出して終了コード 2 で止まる**（腕は動かさず、何も書かない。`$D` が無ければ作らない）。次にすること: A の launch と道具が、同じ腕の校正 yaml を読んでいるか確かめ（`sha256sum` で両方のファイルを比べる）、A を立て直すか `SO_ARM101_CALIBRATION_FILE` を直して、同じコマンドをもう一度。一致したときは、`events.log` に `calibration yaml of the launch (log …) is the same as the tool reads: sha256 …` の 1 行が残る。

**止める条件（A のログ）**: `COMMUNICATION LOST`、`FAULT:`、`read failed`、`clamp: '`。出たら、腕を支えて 12 V を切る（`stop_procedures.md` の「12 V を切る」）。

## 2. 段ごとの手順

どの段も、**終わったことを確かめてから次へ進む**。確かめられなければ、次へ進まず、出力を貼って報告する。各段の所要時間は、5 章（S5 の実測）を見る。

### 段 1. 腕を動かさない確認

目的: 道具が起動できること（2 つのノードが 1 つのプロセスで動くこと）、`/joint_states` とカメラが読めることを、**腕を動かさずに**確かめる。腕は T にいる（1.2 の 2）。

端末 C:

```bash
python3 -u tools/camera_auto_run.py --help
```

| 終わったことの確かめ方 | 止める条件 |
|---|---|
| 使い方が出て、`coarse`・`id1`・`rstill`・`plan`・`rechoose`・`rlast`・`auto` の **7 つ**のサブコマンドが見える | `Traceback`・`ImportError` |

```bash
ls $D/s1_coarse_n.log
printf 'n\n' | python3 -u tools/camera_auto_run.py coarse --session $D 2>&1 | tee -i $D/s1_coarse_n.log; rc=${PIPESTATUS[1]}; echo "exit=$rc" | tee -ia $D/s1_coarse_n.log
```

**この回は `printf 'n\n'` で `n` を流し込む**（Enter の押し間違いで腕が動くのを防ぐため。**S4 で実際に起きた**）。承認の画面（`Approve this whole list? ... [Enter = yes, n = no]`）に `n` が入り、`approval: no` と出て終わる。入力が先に尽きても（EOF）「承認なし」として止まる。終了コードは、パイプの 2 番目（道具）の `PIPESTATUS[1]` で読む（このコマンドだけ `rc=${PIPESTATUS[1]}`。ほかは `[0]`）。

| 終わったことの確かめ方（出力のどこを見るか） | 意味 | 止める条件 |
|---|---|---|
| 一覧の表（`No.  label  kind  pan  lift  elbow  wflex  roll  TCP z [mm]`）が出る。**最初の行は `mid_C1`（C1 の手前の via。決定 Q）で、最後の行（`home`）が T。出発点の T は、一覧に行として出ない。`TCP z` がすべて 58 以上**（T は 58.8 で、最後の行） | T にいること（関節角が T から **0.06 rad 以内**。腕は動いた後、0.03〜0.05 rad ずれて止まる。決定 L'）と、全点の床の検査（0.058 m）を通った | `REFUSED: the arm is not at T`（T にいない。**RViz で T へ**）、`no fresh joint angles`（`/joint_states` が読めない。A を見る）、`refused: below the floor limit` |
| `Approve this whole list?` の質問が出る | 道具の 2 つのノード（カメラと `ik_move_run.RunNode`）が**同じプロセスで起動できた**（質問は後者が出す）。ここまで来たなら、**カメラの `camera_info` と `camera_link` の TF も読めた**（読めなければ質問の前に止まる） | `no camera_info or no camera_link TF: nothing was done`（終了コード 5。B を見る） |
| `n` の後、`approval: no` の行と `exit=2` | **何も動いていない** | 腕が動いた |

- **ID 0 の検出は、この段では確かめられない**（T は pitch −91° で ID 0 が見えない）。検出が読めるかは、段 3 の `--r-check-only` で最初に確かめる。
- 確かめ: `ls $D` に `state.json` が**無い**こと（`n` では書かない。同じ `$D` で続けられる）。`events.log`・`moves.csv` はある。

### 段 2. coarse（粗い点）

端末 C。**腕を支え、12 V の近くに片手。** T から固定の候補を回る。通常 4 点（検出が 3 点未満のときだけ予備 4 点）。最後に T へ戻る。

```bash
ls $D/s2_coarse.log
python3 -u tools/camera_auto_run.py coarse --session $D 2>&1 | tee -i $D/s2_coarse.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s2_coarse.log
```

承認の画面で、**一覧を見てから** Enter（1 回。以後は一覧にある移動だけが自動で yes になる）。

| 終わったことの確かめ方 | 止める条件 |
|---|---|
| `move to C1 (coarse)` … `C1: recorded (1 seen)` の行が点ごとに出る。**`recorded (3 seen)` 以上**（予備を使ったら `skip … (not needed)` の行が減る） | `STOP at …`（検査の拒否。**その場で止まる。次へ飛ばさない**）、`only N coarse points were seen`（3 点未満。終了コード 3） |
| 最後に `move to home`（T へ戻る）。`rough camera position (base_link): [x, y, z]` の行 | 位置が、実際のカメラの置き場所と 20 cm 以上違う |
| **`C1: SHORT 11.2 mm accepted (every joint within 0.06 rad of the goal, largest 0.0322 rad)`** のような行（点ごと。**正常**） | 決定 M: 到着の先端の誤差が 10 mm を超えて `SHORT` でも、**到着した各関節が目標から 0.06 rad 以内**なら「着いた」として撮影に進む（腕の制御の誤差は取り除けない。推定は測った関節角を使うので、到着の位置の誤差は入らない）。**0.06 rad を超えたときだけ** `STOP at …: SHORT`（その場で止まる）。`ARM_MOVED`・`NOT_CONFIRMED`・`PLAN_REFUSED` などは、これまでどおり止まる |
| **`camera exposure (read from the camera node): color: auto exposure …, exposure …, gain …; depth: …`**（開始の直後。`meta.yaml` の `extra.camera_exposure` にも入る）。読めないときは `camera exposure: not readable (理由); the session goes on`（**止まらない。続ける**） | 読めない場合も続ける。S5 では露出が記録に残らず、カメラのばらつきが S4 の 2〜3 倍だった原因を追えなかったので、残す |
| **`WARNING camera noise: the median cam_std_z of the coarse points is … mm, … times the reference … mm (S4, daytime, one session, provisional). …`**（粗い 4 点の後。**無ければ正常**）。奥行きのばらつき（`cam_std_z` の中央値）が S4 の基準（0.14 mm）の 1.5 倍を超えると出る | **警告だけで、止まらない**（段 7 は `cam_std_z` が 1 mm を超える点を使わない）。基準は S4（昼、1 セッション）の暫定値。出たら、照明（夜か）・露出の行を報告に書く |
| **警告の行**（`WARNING CAMERA_TOO_CLOSE`（0.63 m 未満）/ `CAMERA_TOO_FAR`（0.82 m 超）/ `CAMERA_TOO_LOW`）が**無い**。あれば `The camera warnings above do not stop this tool…`（カメラを引いて置き直すことを勧める）。**続けるか置き直すかを、ユーザーが決めて記録する** | `no candidate for R … The camera is probably too near: move the camera farther away, put it again…`（終了コード 3）。**カメラを引いて、新しい `--session` で最初から** |
| `R candidate 1/N: [..] deg, margin …` と、その下の `dry-run:` `run:` `then:` の 3 行（N は 1〜4）。`ls $D` に `state.json`・`id0.csv`・`id0.csv.meta.yaml` | |

**R のコマンド行（`dry-run:`・`run:`）をこの端末の出力から控える**（段 3 で使う）。

### 段 2-c. 校正値の確認（coarse の後。記録の始め。腕は動かさない）

目的: 前のセッションと**同じ校正値**（`follower_calibration.yaml`）で撮ったことを確かめる。道具は、セッションの**中**で校正値が変わると追記を拒否するが、セッションを**またいだ**一致は確かめない（`docs/inventory.md` の「docs の整理」の節）。`id0.csv.meta.yaml` は、coarse の最初の点を記録した時にできる。

端末 D（読むだけ。何も書かない）:

```bash
sha256sum "${SO_ARM101_CALIBRATION_FILE:-$HOME/ros2_so-arm101/install/so_arm101_hardware/share/so_arm101_hardware/config/follower_calibration.yaml}"
grep follower_calibration_sha256 $D/id0.csv.meta.yaml
```

**2-c の値**（今の値。1 行だけ）: `follower_calibration_sha256` = `4b1322142b86a9fdf193d5b3ef403304e61b11e3b35f1c600e220d754c26bf6e`（elbow_flex の `zero_offset_deg` = −6.3、ほかは 0。S4・S5 で使った値）。S4・S5 の値の出典と履歴は `docs/records/camera_c4_s5_results.md` の 8 節。

**校正値を変えて撮ったら**: この行の値を新しい値に直し、そのセッションの記録（`docs/records/`）に理由を書く（セッションの途中では、その記録はまだ無いので、値はこの文書に置く）。

| 見るもの | 意味 | 違うとき |
|---|---|---|
| `sha256sum` の値 と `meta.yaml` の値 | 同じはず（道具が保証する） | yaml が、coarse の途中で変わった。**終える**（3 章）。 |
| `meta.yaml` の値 と 2-c の値 | 同じなら、S4・S5 と同じ校正値で撮った | 校正値を変えた（決定 P の反映、再校正など）。**続けてよい**が、別の校正値のセッションとして扱う。**理由を報告に書き、そのセッションの記録（`docs/records/`）にも書く。** |

**理由は `$D` に書かない**（`$D` には、道具が書くファイル、`tee` のログ、段 8 の `SHA256SUMS_all.txt` を置く。理由の文章は置かず、`docs/records/` に書く）。

**手で変えると道具が止まるもの**（`auto_session.py` の `load_state`、`record.py` の meta の照合）: ① `id0.csv`・`id1.csv`・`rstill.csv`・`moves.csv`（`state.json` の `files` の sha256 と比べる。違うと `changed after state.json was written`）、② `state.json` 自身（読めない・schema が違う。`invalid` がある・段が違う）、③ `*.csv.meta.yaml` の `identity`（今のファイルと違うと追記しない。`the meta file differs from the present files`）。**`events.log` は道具が読まない**（追記だけ。`log_event`）ので、手で足しても止まらない。ただし道具の記録なので、手では足さない。

### 段 2b. R の候補の選び直し（`rechoose`。決定 Q の前に coarse を終えたセッションのためのもの）

決定 Q の前に coarse を終えたセッションのためのもの。**新しいセッションでは使わない**（`coarse` が最初から新しい規則で R を選ぶ。計画 8.1 節の決定 Q）。腕は動かさない。条件（`state.json` の stage が `coarse`、ID 1・R・R の静止が未記録）を満たさないと、`refused:` で何も書かない。

### 段 3. R へ移し、R で ID 0 が見えることを確かめる

**3a. T から R へ**（端末 C。`dry-run` を見てから、**別に**実行）。表示された行に、ログを付ける:

```bash
ls $D/s3_r_dry.log
python3 -u tools/ik_move_run.py --joints-deg <表示された 5 つの値> --dry-run 2>&1 | tee -i $D/s3_r_dry.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s3_r_dry.log
```

| 終わったことの確かめ方（dry-run） | 止める条件 |
|---|---|
| `DRY_RUN`、`exit=0`（`DRY-RUN: the goal passes every check. Nothing was planned or sent.`）。**dry-run は計画を作らないので、先端の最低の z は出ない**（床の検査は、目標と T の実測の姿勢に対して通っている） | `START_REFUSED`（`START_FLOOR_MEASURED`・`MOVE_TIP_TOO_FAR` など。T にいない、または移動が大きすぎる） |

**先端の最低の z（0.045 m 以上）は、本番の 1 回目の確認（`Start from this state? Plan the move …`）に Enter を押した後、計画ができたときの `PLAN OK …` の次の行 `lowest z of the path=… m (… points checked)` で見る。**（0.045 m 未満なら、`PLAN_REFUSED` で何も送られない。）

```bash
ls $D/s3_r_move.log $D/s3_r_move.csv
python3 -u tools/ik_move_run.py --joints-deg <同じ 5 つの値> --csv $D/s3_r_move.csv 2>&1 | tee -i $D/s3_r_move.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s3_r_move.log
```

**腕を支え、12 V の近くに片手。** 送信の確認で、内容を見てから Enter。**`ik_move_run` の確認は 2 回ある**（`Start from this state? Plan the move …` と `Send this trajectory? …`）。**どちらにもタイムアウトがある**（30 秒。`step_runner.CONFIRM_TIMEOUT`。答えが無ければ `NOT_CONFIRMED` で、何も送らずに止まる。1 回目は `Start from this state?`、2 回目は `Send this trajectory?`）。1 回目は計画を作るだけで、腕は動かない。2 回目の Enter で腕が動く。

| 終わったことの確かめ方 | 止める条件 |
|---|---|
| `REACHED`、`exit=0`。**`ARRIVAL SHORT`（`exit=4`）でも、表示の `q_meas - q_goal [rad]` の 5 つの値がすべて ±0.06 以内なら正常**（11-25 の例: 0.005 0.029 0.037 0.013 0.007 で、先端の誤差 16.6 mm。elbow・lift が負荷で 0.03〜0.04 rad 手前で止まる）。この場合は 3b へ進んでよい（3b が R から 0.06 rad 以内かを確かめる）。値を報告に貼る。**`STOP ALREADY_AT_GOAL:`（`exit=2`）も失敗ではない**: すでに目標にいて、何も送っていない。報告に書いて 3b へ進んでよい。**同じ `exit=2` の `NOT_CONFIRMED`（確認に答えなかった）とは、`STOP ALREADY_AT_GOAL:` の行で見分ける** | `ARM_MOVED`・`NOT_CONFIRMED`・`PLAN_REFUSED`・`OTHER_GOAL`、または **`SHORT` で 0.06 rad を超える関節がある**。**再試行しない。理由を報告する** |

**3b. R で ID 0 が見えるか**（ID 1 を**置く前**。腕に触れない）:

```bash
ls $D/s3_rcheck.log
python3 -u tools/camera_auto_run.py id1 --spot 1 --r-check-only --session $D 2>&1 | tee -i $D/s3_rcheck.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s3_rcheck.log
```

| 終わったことの確かめ方 | 止める条件・次の動き |
|---|---|
| `R: the ID 0 is seen` と `R is fine. Put ID 1 and run the same command without --r-check-only.`、`exit=0`。**これが ID 0 の検出（`/detections`）が読めた最初の確認** | `REFUSED: the arm is not at R`（関節角が R から 0.06 rad を超えて違う。3a をやり直す。**0.03〜0.05 rad のずれは、正常（elbow が行きで +0.03〜0.047）で、拒否されない**） |
| `R candidate N does not show the ID 0` と、次の候補の `dry-run:`・`run:` の 3 行、`exit=3` | **いったん T へ戻してから、次の候補へ**（R1 も必ず T から近づく。近づく向きで、止まるずれ方が決まるため）。T へ戻す: `python3 -u tools/ik_move_run.py --joints-deg 0 -22 30 83 0 --dry-run`、dry-run を見てから、別に `--dry-run` を外して実行（`--csv $D/s3_back_t.csv`、ログは `s3_back_t*.log`。書く前に `ls`）。T に着いたら（`REACHED`）、3a を新しい値でやり直す。**`START_FLOOR_MEASURED` などで拒否されたら報告** |
| `no candidate of R shows the ID 0: stop, report and wait`（終了コード 3） | **報告して指示を待つ**（カメラを置き直して、新しい `--session` で段 2 から） |

### 段 4. R の静止のばらつきの測定 `rstill`（腕は動かさない）

目的: 閾値 2 mm（計画 3.1 節）の根拠を実測で固める。**ID 1 はまだ置かない。腕に触れない。**（**腕は動かさない**。このサブコマンドは `MoveLoop`・`ik_move` を呼ばず、MoveIt に話すノードも作らない。）段 3b を終えて、腕が R にいること。

```bash
ls $D/s4_rstill.log
python3 -u tools/camera_auto_run.py rstill --session $D 2>&1 | tee -i $D/s4_rstill.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s4_rstill.log
```

既定は **10 回、5 秒間隔**（1 回 = R の ID 0 を 40 フレーム）。変えるときは `--count N --interval 秒`。

| 終わったことの確かめ方 | 止める条件 |
|---|---|
| `take n/10: recorded Sn (joint difference from R 0.00xx rad)` の行が 10 回（括弧の中は**名目の R との差**で、参考。0.03〜0.05 rad は正常。**0.06 rad 以下**） | `REFUSED: the arm is not at R`（0.06 rad を超えて違う。終了コード 2。段 3 をやり直す）、`the ID 0 is not seen (skipped)` が多い（`only N takes were seen`、終了コード 3。報告） |
| **`WARNING camera noise: the median cam_std_z of the rstill points is … mm, … times the reference … mm (…)`**（`rstill` の統計の後。基準は 0.08 mm。**無ければ正常**） | **警告だけ。止まらない**。出たら、粗い点の警告と同じく報告に書く |
| 最後に表示 `rstill: N takes at R`、`standard deviation [mm]: x … y … z …`、`largest deviation from the mean [mm]: …`、`largest 3D deviation [mm]: …  (the threshold of r_drift now: 2.0 mm; it is not changed)`、`joint spread between the takes (largest max - min of a joint): …`、`for reference, largest joint difference from the nominal R: …`、`exit=0`。**関節角は「撮った回どうしの差」が主**: **0.0031 rad 以内**（2 段。1 段 = 2π/4096 = 0.00153 rad）が目安。名目の R との差は参考 | 3 次元の最大のずれが 2 mm に近い（0.5 mm を超える）、または撮った回どうしの差が 0.0031 rad を超える（静止していない。**報告**。道具は止まらない。閾値は変えない） |
| `ls $D` に `rstill.csv`・`rstill.csv.meta.yaml`。**`id0.csv` の行数は変わらない**（`rstill.csv` は推定に使われない） | |

- **閾値は変えない。** 表示の値を、下の記録欄に書き写して報告する（閾値を `max(2 mm、ばらつきの 4 倍)` に直すかは、報告の後の別の判断）。
- **往復のばらつき（R から離れて戻る）は測らない。** auto の R1 と R3 の比較（`r_drift`、段 6）が、往復 1 回分のデータになる。値は段 6 の表示から控える。
- **同じ `--session` で 2 回目は拒否される**（`rstill.csv` がある）。

**記録欄（段 4。手で書く）**:

| 標準偏差 x [mm] | y | z | 3 次元の最大のずれ [mm] | 撮った回どうしの関節角の差 [rad]（主） | 名目の R との差の最大 [rad]（参考） | 見えた回数 / 撮った回数 |
|---|---|---|---|---|---|---|
| | | | | | | / |

### 段 5. ID 1 の 1 か所目と 2 か所目（人手の作業は、案内に従って置くだけ）

**道具が、置く点を台座から見た x・y で出す。案内の行に従って置く。** 点は、粗いカメラ位置・カメラの内部パラメータ・R の腕から、道具が選ぶ（決定 O）。**点の周り半径 3 cm の円のどこに台紙の中心があっても**、範囲（x 0.14〜0.35、y ±0.15）・`TOO_NEAR_BASE`・`NEAR_R`・`IN_SHADOW`・視線の角度（50° 以下）・画像の余白（台紙の外形 70 mm の 4 隅が、画像の端から 40 px の内側）を通る点だけが選ばれる。**測らない。印に合わせない。** 向き（yaw）はどれでもよい。

**5-0. 段 5 の前に、必ず `plan` を回して、置く点を確かめる**（S5 で必須。腕は動かさない。段 3 の後。カメラの launch が動いていること）:

```bash
ls $D/s5_plan.log
python3 -u tools/camera_auto_run.py plan --session $D 2>&1 | tee -i $D/s5_plan.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s5_plan.log
```

| 終わったことの確かめ方 | 止める条件 |
|---|---|
| `place ID 1 at x 0.300 y -0.030 (1/2), anywhere within 3 cm …` と `(2/2)` の 2 行、`exit=0` | `no place for ID 1: every one of the N grid points fails (OUT_OF_IMAGE …, NEAR_R …); a radius of … cm would have places`（1 行。`exit=2`）。**半径は縮めずに止まる。カメラを置き直して、新しい `--session` で段 2 から。報告**。`refused: choose R first …`（`r_index` が無い。`exit=2`。coarse をやり直す）。`no 2 places can be chosen …`（点はあるが、2 か所が組めない。`exit=2`。同じ） |

- 1 か所目は範囲の中心に一番近い点、2 か所目は 1 か所目から一番遠い点。**1 か所目の近くに 2 か所目を置く余地が無いときは、次に近い点を 1 か所目にする**（組が存在するなら見つかる）。

**5a. 1 か所目**: 台紙を、案内された点の近くに置く（腕には触れない）。

```bash
ls $D/s5_spot1.log
python3 -u tools/camera_auto_run.py id1 --spot 1 --session $D 2>&1 | tee -i $D/s5_spot1.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s5_spot1.log
```

最初に `place ID 1 at x … y … (1/2), anywhere within 3 cm; the line below follows the sheet, press Enter when it says OK` が出る。**その下の 1 行が、5 Hz で書き換わる**（**端末にだけ出る。`tee` のログには残らない**）: `now x … y …  forward 3.2 cm, left 1.5 cm`（**台紙を動かす向きと量**。前 = +x、後ろ = −x、**左 = +y、右 = −y**。台座から腕の前を向いて）。見えない間は `not seen`（止まらない。待つ）。**3 cm 以内に入ると `OK (press Enter)`**。**`OK` が出てから Enter を押す**（出る前の Enter は、記録されずに 1 行の理由が出て、案内が続く）。**OK でない Enter は記録せず**、1 行（`not recorded: the sheet is … cm from the place …`）が出て、案内が続く。**Enter の時に見えていなければ、`ID 1 is not seen at Enter` で止まる**（終了コード 3。何も書かれない）。入力が尽きたとき（パイプなど）は `the input ended before Enter`（終了コード 2）。

Enter の後は、これまでどおり（台紙を測り、警告を調べて、書く）。**ログと記録に残るのは、Enter を押した時の値だけ**（`Enter at x … y …`）。測った値（Enter の後のフレームの平均。記録に入る値）は、`ID 1 recorded value … N cm from the place (…); the live line at Enter said x … y …, M cm from the recorded value. Recorded in any case` の 1 行で、置く点からの距離と、Enter の時の案内の値とのずれを出す（**円の外でも記録は止まらない**。今の警告と同じく、記録するだけ。5 Hz の値と平均の値が違うことがあるので、あとで見分けられる）。

| 終わったことの確かめ方 | 止める条件・次の動き |
|---|---|
| `ID 1 spot 1: x … y … z …`（base_link、粗い値）の行。**警告の行が無い**。`recorded S1 and R1. Move the sheet to the second place (do not touch the arm), then run id1 --spot 2.`、`exit=0` | 警告が出た（下の表）: `Nothing was written. Put the sheet again and run the same command.`、終了コード 2。**何も書かれない。警告の向きと量のとおりに置き直し、同じコマンドをもう一度**（ログは `s5_spot1_2.log` のように別名で）。**置き直しの回数と警告を、下の記録欄に書く** |
| | `ID 1 is not seen (or the incidence is over 50 deg)`・`R: the ID 0 is not seen`（終了コード 3）: 台紙を、カメラから見えやすい向き・場所に置き直す。続けて 3 回出たら報告 |

**道具の警告（5 つ。理由の名前。Enter の後、実際の位置で調べる。意味は `docs/reference/warnings.md` の 2 章）**: `NEAR_R`（R に近すぎる）、`IN_SHADOW`（腕の影）、`SPOTS_CLOSE`（2 か所が 15 cm 未満）、`DEPTH_DIFF_SMALL`（2 か所の前後の差が 8 cm 未満）、`TOO_NEAR_BASE`（台座に近すぎる）。文は、台座から見た前後左右と量（cm）で出る。

**5b. 2 か所目**: **腕に触れない。** 台紙を、2 か所目の案内の点へ置き直す（案内の行は 5a と同じ。`(2/2)`）。

```bash
ls $D/s5_spot2.log
python3 -u tools/camera_auto_run.py id1 --spot 2 --session $D 2>&1 | tee -i $D/s5_spot2.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s5_spot2.log
```

| 終わったことの確かめ方 | 止める条件・次の動き |
|---|---|
| `r_drift R2 / R1: … mm (ok)`（2 mm 以下）の行。**`未検査` ではない**。`recorded S2 and R2. Next: auto…`、`exit=0` | `r_drift … (OVER)` と `session INVALID: CAMERA_MOVED`（カメラが動いた。**新しい `--session` で段 2 から**）。`未検査(R に着いていない…)`（R1 と R2 の関節角が **0.0075 rad（約 5 段）を超えて違う**。腕が R から動いた。報告して、段 5a から撮り直すか指示を待つ。**R1 と R2 の間は腕が動かないので、ふつうは検査される**） |
| | 警告（上の 5 つ）: 5a と同じ（何も書かれない。置き直して、同じコマンドをもう一度） |

**記録欄（置き直しの回数と出た警告。手で書く）**:

| 場所 | 置き直した回数（警告で） | 出た警告の名前（すべて） | 最後に採用された位置（`x … y … z …`） | `r_drift`（2 か所目のみ） |
|---|---|---|---|---|
| 1 か所目 | | | | — |
| 2 か所目 | | | | |

### 段 6. auto（自動撮影）

端末 C。**腕を支え、12 V の近くに片手。**

**ID 1 の台紙（2 か所目）は、最後の確認が終わるまで動かさない。R → T → R と動いている間も、`ID 1 height drift:` の行が出るまで、台紙に触れない。最後の確認は、2 か所目の台紙を、最初に見たときと比べる。外すと、確認が通らず、止まる。**（S5 では、R → T → R の前に台紙を外して、止まった。道具は、承認の直後と、点の撮影が終わって R → T → R に入る前に、同じ注意を 1 行出す: `Do not touch the ID 1 sheet until the last look (S2b) is done. …`）

R から始まり R で終わる。

```bash
ls $D/s6_auto.log
python3 -u tools/camera_auto_run.py auto --session $D 2>&1 | tee -i $D/s6_auto.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s6_auto.log
```

**`--skip-refused`（任意。既定は付けない = 今までどおり、どの拒否でも止まる）**: pick・extra の点が `ik_move` に拒否された（何も送られていない）とき、**拒否を記録して（`refused`。測定はしない）**、腕を動かさずにその点を飛ばし、次の点へ進む。付けるなら、コマンドの `auto` の後ろに `--skip-refused` を足す。**付けるかどうかは再開のたびに決める**（state には保存されない）。via・mid・home の拒否と、飛ばせる理由以外の拒否は、付けても止まる。`coarse` には効かない。**承認の画面の `--skip-refused: on` / `--skip-refused: off` の行を見て、意図どおりか確かめてから yes を押す。**

承認の画面で、**一覧**（その場で選ぶ点 14 点 + 足りないときだけ使う 6 点（`auto_session.py` の `PICK_MAIN_N` = 14、`PICK_TOTAL_N` = 20）。**最後は R → T → R**（R3 も R1 と同じく T から近づき、近づく向きをそろえる。一覧の最後の 3 行が R、T、R）。TCP z がすべて 58 mm 以上（`pose_selection.py` の `TCP_Z_MIN` = 0.058 m）。脚の数は、選んだ点で変わる（例（S5）: 32 脚））を見てから Enter（1 回）。

| 終わったことの確かめ方 | 止める条件 |
|---|---|
| `move to P1 (pick)` … `P1: recorded` の行が点ごとに出る。検出できなかった点は `the tag is not seen (skipped)` で飛ばす（予備の点が使われる）。**`P1: SHORT 11.2 mm accepted (every joint within 0.06 rad of the goal, …)` の行は正常**（決定 M。`SHORT` でも各関節が目標から 0.06 rad 以内なら撮影に進む。何回出てもよい。数を控える）。**`--skip-refused` を付けたときだけ、`P7: REFUSED (skipped): START_REFUSED MOVE_TIP_TOO_FAR; detail …; nothing was sent` の行が出てよい**（止まりではない。何も送られていない。`moves.csv` には拒否の 1 行が残る。数と理由を控える）。点の移動が終わると（止まったときも）、まとめの行が 1 行出る（下の表） | `STOP at …`（**その場で止まる。次へ飛ばさない**。`ik_move` の検査が拒否した。**`SHORT` は、0.06 rad を超える関節があるときだけ（終了コード 4）**。`--skip-refused` で飛ばせるのは、pick・extra の `START_REFUSED`（`BRANCH_SWITCH`・`MOVE_TIP_TOO_FAR`・`MOVE_JOINT_TOO_FAR`）と `PLAN_REFUSED`（`PATH_RANGE`・`PATH_FLOOR`・`DURATION`）だけ。ほかは付けても止まる）、`ARM_MOVED`、`NOT_IN_LIST` |
| 最後に R → T → R と動き、`r_drift R3 / R1: … mm (ok)`（**R1 と R3 の関節角が 0.0075 rad を超えて違うと `未検査`**。そのときは無効とは数えない。報告）、`ID 1 height drift: … mm (ok)`。**`未検査` ではない** | `session INVALID: CAMERA_MOVED`（R がずれた）または `ID1_MOVED`（2 か所目の ID 1 の高さが 2 mm 超変わった）。**どちらかが出たら推定しない。報告して、新しい `--session` で段 2 から** |
| `done: N points picked. Next: tools/camera_offsets_fit_run.py --csv … --id1-csv …`、`exit=0`。**N が 7 以上、粗い点を含めて ID 0 が 11 点以上** | `only N poses can be chosen`・`not enough points`（終了コード 3。点が足りない。推定しない。報告） |

- **まとめの行**（`--skip-refused` の有無によらず、点の移動が終わった直後に毎回出る。止まったときも出る。events.log にも書かれる）: `summary: 12 recorded (5 this run), 2 not seen (P3 P4), 1 refused (P7: MOVE_TIP_TOO_FAR), 3 not tried, stop START_REFUSED at P9`（形の例。止まらなければ末尾が `stop none`）。各欄の読み方:

  | 欄 | 読み方 |
  |---|---|
  | `recorded (N this run)` | セッションに記録した点の総数（再開なら前の分も含む）。`this run` は今回の分 |
  | `not seen` | 今回、検出できず飛ばした点のラベル（`the tag is not seen (skipped)` と同じ） |
  | `refused` | 今回、`--skip-refused` で拒否を記録して飛ばした点とコード（複数は `; ` 区切り、コードは `,` 区切り）。**フラグなしでは常に 0** |
  | `not tried` | 止まった脚より後の pick・extra の数（止まらなければ 0。不要になった予備は数えない） |
  | `stop` | `none`、または `<理由> at <ラベル>` |

- **`summary: unavailable (<例外の型>: <メッセージ>)` の行**: まとめの行の組み立てだけが失敗した印。**止まりではない**（run は続き、点は `state.json` に残る）。報告に書く。
- **終了コード 3 の見分け方**: `stop START_REFUSED at …` なら、`ik_move` の開始の拒否が止めた（3）。`stop none` で `not enough points …` なら、飛ばした点や見えなかった点が多くて点が足りない（3。`--skip-refused` で飛ばして最後まで行けば、点が足りていれば 0）。`stop none` で最後の確認が見えなかったときも 3（段 6b）。**同じ 3 でも意味が違うので、`stop` の欄と、その後の行で見分ける**。`only N poses can be chosen`（3）は移動の前なので、まとめの行は出ない。
- **終了コード 4**: `stop SHORT at …` で、0.06 rad を超える関節がある `SHORT` が止めた（`STOP at …: SHORT …` の行と同じ。`ik_move_run` の段 3 の `exit=4` と同じ意味）。止まりの扱いは `STOP at …` と同じ（下の表）。段 2 の `coarse` はまとめの行が無いので、`STOP at …: SHORT …` の行で見分ける。
- **`the arm is not at R (over 0.06 rad from the nominal R)` の行が出たら**、腕が名目の R から 0.06 rad を超えてずれている。**報告**（表示だけ。道具は止まらない。未検査かどうかは、R1 との比較 0.0075 rad だけで決まる）。
- **`STOP at …` の後に、同じ `--session` で auto をやり直す**（決定 M・N。条件: `session INVALID` が出ていない。ID 1 の 2 か所と R1・R2 が記録済み）:
  0. **腕が R にいるとき**（例: 全部記録済みで、`via_end` の前に止まった、など）は、**T を経由して戻す段（1・2）は要らない**。auto の入口は、腕が R から 0.06 rad 以内かを確かめるだけ（`REFUSED: the arm is not at R` が出なければ、3 へ進む）。
  1. **腕が R から離れているとき**: **腕を支える。** 腕は止まった点にいる。**R から離れているので、T へ戻す**: `python3 -u tools/ik_move_run.py --joints-deg 0 -22 30 83 0 --dry-run`（`--dry-run` を見てから、別に外して実行。`--csv $D/s6_back_t.csv`。拒否されたら RViz で T へ。書く前に `ls`）。
  2. **T から R へ**（段 3a と同じ。R のコマンドは `state.json` の選んだ R、または段 2 の出力から）。`REACHED` か、各関節 0.06 rad 以内の `SHORT`。
  3. **台紙に触れない。** 同じコマンドをもう一度（ログは `s6_auto_2.log` のように別名。書く前に `ls`）: `python3 -u tools/camera_auto_run.py auto --session $D 2>&1 | tee -i $D/s6_auto_2.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s6_auto_2.log`。最初に `auto goes on after a stop (…); already recorded: [...]` の行が出る。
  4. **承認の一覧には、記録済みの点（とそのための via）は出ない。腕は記録済みの点へ動かない**（決定 N）。残りの点だけを R から回る。**14 点がすべて記録済みなら、一覧は `via_end`（T）、`home_end`（R）の 2 脚だけ**（腕はすでに R にいるので、`home` の脚は無い）。記録済みの点の関節角が、選び直した点と 0.06 rad を超えて違うと `refused: P… was recorded at other joint angles …`（何も動かない。報告）。
  5. 検出できず飛ばした点は、一覧に残り、もう一度撮る。`id0.csv` には記録済みのラベルを書き足さない（同じラベルを 2 回書かない）。R1 は最初のものを使い、R3 と比べる。
  5b. **`--skip-refused` で拒否を記録して飛ばした点（`refused`）は、記録済みではない**ので、再開の一覧に残り、**もう一度試される**（見えなかった点と同じ）。付けるかどうかは、再開のたびに決める。`state.json` の `refused` は、実行ごとに置き換わる。
  6. 時間は短くなる（記録済みの点の分は動かない）。
- **動いている最中に止めたいとき**: 道具の Ctrl-C は**止めない**（実行中のゴールは最後まで進む）。「launch を止める」（端末 A で Ctrl-C を 1 回。**腕を支える**）か「12 V を切る」（`stop_procedures.md`）。止めた後に出発点へ戻す段は入れない。

### 段 6b. 最後の確認が失敗したとき: R3 を ID 0 だけで見る（`rlast`。決定 S）

**腕は動かさない。MoveIt のノードも作らない。** 条件: `state.json` の stage が `aborted` で、reason が `ID 1 or R was not seen at the end`、R1・R2 が記録済みで R3 が無い、session が無効でない、腕が R から 0.06 rad 以内。**それ以外は `refused:` で何も書かない。**

最後の確認が失敗すると、道具は次の行を出す: `last look round N (auto): r_drift R3 / R1: … ; R3 usable by the fit: …; written: no`、`last look: ID 1 (S2b): seen / not seen (matched N of 40 frames; 8 are needed)`、`last look: ID 0 at R (R3): seen / not seen / seen, but NOT usable by the fit (理由)`、`written: nothing (…)`、`next: the arm stays at R. Do not move it; report this and wait.`。**何が見えなかったか・使えなかったかは、この行で分かる。**

```bash
D=$HOME/so_arm101_check/c4_s5_<日付>     # 端末のいつもの準備のあと
ls $D/SHA256SUMS_before_rlast.txt $D/s6b_rlast.log   # どちらも「無い」こと（2 回目以降の実行は、前の回のログがあるので、s6b_rlast_2.log のように別名にする）
python3 -u tools/camera_auto_run.py rlast --session $D 2>&1 | tee -i $D/s6b_rlast.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s6b_rlast.log
diff $D/SHA256SUMS_before_rlast.txt $D/SHA256SUMS.txt
```

ログは `$D` へ直接書いてよい（`tee -i $D/s6b_rlast.log`）: 道具の `SHA256SUMS.txt` は、道具が書くファイルだけを数える（`auto_session.py` の `SUMS_FILES`）。S5 の実施では、まだ全ファイルを数える版だったので、`/tmp` に書いてから `cp -n` した。

**実行中（約 10 秒。`Measuring R3 (about 10 seconds): do not touch the arm or the desk.` が出ている間）は、腕と机に触れない**（手を近づけない。台紙も、R の近くの物も動かさない）。

| 終わったことの確かめ方 | 止める条件 |
|---|---|
| `r_drift R2 / R1: … mm (ok)`、`r_drift R3 / R1: … mm (ok)`、**`ID 1 の高さ: 未検査（最後の確認の前に台紙を外した）`**、`last look round 1 (rlast): …; R3 usable by the fit: yes; written: yes`、`done: R3 recorded, 13 points picked. Next: …`（13 は例（S5））、`exit=0` | `R3 is not seen (ID 0 only: …). Nothing was written. rlast may be run N more times.`（`exit=3`）、`R3 is not usable by the fit (stable is 0; …): nothing was written`（`exit=3`）、`r_drift R3 / R1: … (OVER)` と `session INVALID: CAMERA_MOVED`（`exit=2`。**推定しない。報告**）、`refused: …`（`exit=2`。何も書かない。報告） |

- **R3 を書く前に、書く行を段 7 と同じ関数（`extrinsics.select_rows`）に通す。** 通らない（`stable` が 0、`cam_n` が 10 未満、`cam_std` が 1 mm 超、入射角が 60° 超、など）ときは、**何も書かず**、終了コード 3 で止まる。腕は R のままなので、**もう一度 `rlast` を実行できる**（ログは `s6b_rlast_2.log` のように別名）。
- **撮り直しの歯止め**:
  - **毎回の記録**: 書いた回も書かなかった回も、`events.log` と `state.json`（`last_looks`）に 1 行残る（回の番号、`r_drift R3 / R1` の生の値、使えるか（理由）、書いたか）。
  - **上限**: `rlast` は **3 回まで**（`state.json` の `rlast_runs`）。4 回目は `refused: rlast was run 3 times … Report and wait`（`exit=2`）。**報告して待つ。**
  - **2 mm を超えた回**: ある回の `r_drift R3 / R1` が 2 mm を超えたら、**使えるかどうかに関係なく、それ以上の撮り直しを拒否する**（`state.json` の `last_look_blocked`）。使える回なら、これまでどおり `CAMERA_MOVED` で無効。**使えない回なら、何も書かないが記録と拒否は残る**（無効にするかは人が判断する。`report and wait`）。
- **書くのは** `id0.csv` に `R3` の 1 行（使える回だけ）、`state.json`、`events.log`、`SHA256SUMS.txt`。**`id1.csv` には書かない**（S2b は無い）。書き換え前の `SHA256SUMS.txt` は `SHA256SUMS_before_rlast.txt` に残る（最初の 1 回だけ）。`SHA256SUMS.txt` は道具が書くファイルの行だけを作り直す（ログは入らない。`diff` で変わるのは `state.json`・`events.log`・`id0.csv` の行と、新しい `*.csv` の行）。
- **ID 1 の高さの比較は「未検査」で、無効とは数えない**（`r_drift` の未検査と同じ扱い）。カメラが動いていないことは、R3 と R1 の `r_drift`（ID 0 だけ）で確かめる。
- **台紙を戻して確認を通す手順は無い**（戻しても、比較の意味が無くなる）。
- 次の段 7 は、S2b が無いので `result: FAILED (nothing to paste)`（`exit=2`）のままになる。**参考の行（低い点だけの増分）は FAILED でも出る。S5 は反映しない（決定 P）ので、比較はその行で行う。**

### 段 7. 推定と表示（反映はしない）

端末 D（何も書かない。ROS は使わない）:

```bash
ls $D/s7_fit.log
python3 -u tools/camera_offsets_fit_run.py --csv $D/id0.csv --id1-csv $D/id1.csv 2>&1 | tee -i $D/s7_fit.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s7_fit.log
```

| 終わったことの確かめ方 | 止める条件 |
|---|---|
| **本体の結果**: `result: accepted` と `exit=0`。**貼る行は表示されるだけ。ファイルには何も書かれない**（`ls -l` で yaml の更新時刻が変わっていないこと）。標準偏差が δ_lift・δ_elbow で 0.5° 以下、δ_wrist_flex で 1.5° 以下（満たさない δ は「求まらず」と出る）。ID 0 の RMS 3 mm 以下 | `result: FAILED`（exit=2。貼る行は出ない。報告） |
| **参考の行**（結果の下。参考であって、結果ではない）: `reference (not used for the result): ID 0 points with the tag at most 0.19 m high, N of M`、`low points only, increments [deg] (sd): shoulder_lift … elbow_flex … wrist_flex …; 3D rms of its own residual … mm (ID 0 points only), sigma factor …`（**この rms は、低い点だけで fit し直した fit 自身の残差。次の行の本体の残差とは別の量**）、`3D rms of the residual of the main fit (… ID 1 not included) [mm]: low … (n points), high … (m points)`（**定義: 全点を一緒に fit した本体の残差の、x y z のベクトルの長さの二乗平均平方根。ID 1 は含まない。低い・高いは 0.19 m で分ける**） | 低い点が 8 点未満なら `low points only: too few (N)` の 1 行だけ（**エラーではない。終了コードも変わらない**）。参考の fit が失敗したら `low points only: not computed (…)` の 1 行（同じ） |
| **`R check R3 against R1: drift … mm (ok); observed … mm, explained by the arm … mm, unexplained … mm (fitted rotation)`**（`rlast`・`auto` の `r_drift` の行も同じ形で、最後が `(rough rotation)`）。**`drift` は `unexplained`（説明できない分）**: 見えた動き（`observed`）から、腕の関節角の差で説明できる動き（`explained by the arm`。FK で計算）をベクトルとして引いた残りの長さ（長さどうしは引き算にならない）。上限は 2 mm。**粗い回転（`rough`）と fit の回転（`fitted`）は数度違うので、同じ R3 でも `drift` が 0.1 mm ほど違う**（S5: 1.66 と 1.73 mm） | |
| **`tag side ID 0: … m` と `tag side ID 1: … m` の行**（使った一辺。`no tag block: assumed legacy 60 mm` は、一辺の記録が無い古い meta を 60 mm と見たという意味）と、**`scale …: |scale - 1| = <5 桁の値> <= 0.005 (decision P, …: met)` または `… > 0.005 (decision P, …: NOT met)` の行**（この 1 セッションだけの条件。止まらない）。ID 0 と ID 1 の meta の tags.yaml が違えば `refused: …`（`exit=2`） | 報告に、一辺の行と `scale` の行を貼る。`refused` なら、記録をやり直す（新しい `--session`） |
| `r_drift … 未検査` の行が**無い** | あれば、その比較はしていない（腕が R に着いていなかった）。報告 |
| | `session INVALID: …`（`no result is shown`。**無効。報告して、新しい `--session` で段 2 から**） |

**記録するもの（そのまま報告に貼る）**: ① 本体の結果（値・sd・合否・`exit`）、② **参考の 3 行（そのまま）**。**どちらも、直さずに貼る。** 反映は S5 の中では行わない。 反映を決める基準（S4 との、低い点だけの増分の比較）は、計画 8.1 節の決定 P。 **`result: accepted` のときは、貼る行の直前に識別子のブロック（`--- inputs of this fit`。校正 yaml・URDF・tags.yaml の sha256、記録のときの `zero_offset_deg`、4 つの入力ファイルの名前と sha256。表示だけ。値が無ければ `none`、ID 0 と ID 1 で違えば別々の行）も出て、この `tee` のログに残る**（どの校正値に対する増分かを、後から照合するため）。

### 段 8. 停止

1. **腕を支える**（R にいる。**出発点へ戻す段は入れない**）。端末 A で **Ctrl-C を 1 回**（`stop_procedures.md` の「launch を止める」。トルク OFF で腕が落ちる）。
2. A の最後の行 `exit=…`（`exit=0` が期待。A のログ `a_arm_launch.log` の最後の行にも残る）を貼る。**貼ってから、ps を実行する**。
3. A のログに `[deactivate] torque OFF and Lock=1 confirmed (read back) on all joints` と `deactivated. reads=…` の 2 行。`grep -c "clamp: '" $D/a_arm_launch.log` が 0。無ければ、腕を支えて 12 V を切る（`stop_procedures.md` の「12 V を切る」）。
4. 端末 B を Ctrl-C で止める（10 秒待って止まらなければ報告。`kill -9`・`pkill`・`killall` はしない）。
5. 数秒待ってから、端末 D（`--no-daemon` を付ける）:

```bash
ps aux | grep -E "ros2_control_node|move_group|robot_state_pub|rviz2|controller_manager/spawner|ik_move_run|camera_auto_run|apriltag|realsense" | grep -v -E "grep|gvfsd"
ros2 node list --no-daemon
```

| 見るもの | 予測 | 止める条件 |
|---|---|---|
| `ps` の出力 | 空 | 残りがある（**パターンで止めない。報告**） |
| `ros2 node list --no-daemon` | 空 | 残りがある。**`--no-daemon` だけに残り、`ps` が空なら、数秒待ってもう一度**。それでも残るなら報告して指示を待つ（`ros2 daemon` には触らない） |

6. 記録の sha256（端末 D。`$D` の中身が確定してから、最後に 1 回）:

```bash
ls $D/SHA256SUMS_all.txt
(cd $D && sha256sum * > SHA256SUMS_all.txt) && cat $D/SHA256SUMS_all.txt
```

（道具の `$D/SHA256SUMS.txt` は、**道具が書くファイル（`state.json`・`events.log`・`*.csv`・`*.csv.meta.yaml`）の行だけ**。ログは入らない。上書きしないよう、名前を分けた。全部のファイルは、この `SHA256SUMS_all.txt`。）

## 3. 止まったときの表（段ごと。第三者が次にすること）

出たら、その場で止める。**動いている最中は、「launch を止める」か「12 V を切る」（`stop_procedures.md`）。** 原因を報告してから再開する。「次」は、**やり直す**（同じ段をもう一度）、**飛ばす**（その点・その段を使わずに先へ）、**終える**（そこで終わり。報告）の 3 つのどれか。

| 段 | 止まり方（出たもの） | 次 |
|---|---|---|
| どの段でも（A のログ） | `COMMUNICATION LOST`・`FAULT:`・`read failed`・`clamp: '` | **終える**: 12 V を切り、USB をつなぎ直す。報告。**起動し直したら、段 2 から新しい `--session` でやり直す** |
| 1 | `REFUSED: the arm is not at T` | **やり直す**: RViz で T へ戻して、段 1 をもう一度 |
| 1 | `no fresh joint angles`・`no camera_info or no camera_link TF`（終了コード 5） | **やり直す**: A・B のログを見て、起動を直してから段 1 をもう一度 |
| 2 | `STOP at …`（`PLAN_REFUSED`・`ARM_MOVED`・`NOT_CONFIRMED`・0.06 rad を超える `SHORT`） | **終える**: 再試行しない。報告。腕を支え、T へ戻して、新しい `--session` で段 2 からやり直す |
| 2 | `only N coarse points were seen`（終了コード 3） | **終える**: 報告。カメラを置き直して、新しい `--session` で段 2 から |
| 2 | `no candidate for R …`（終了コード 3）または `CAMERA_TOO_CLOSE` | **終える**: カメラを引いて置き直し、新しい `--session` で段 2 から |
| 2 | `CAMERA_TOO_FAR`・`CAMERA_TOO_LOW`（止まらない） | **続ける・終えるを決めて記録**（置き直すなら新しい `--session`） |
| 2-c | `sha256sum` の値と `id0.csv.meta.yaml` の `follower_calibration_sha256` が違う | **終える**: yaml がセッションの途中で変わった。報告。新しい `--session` で段 2 から |
| 2-c | 記録の値が、2-c の値と違う（校正値を変えた） | **続ける**: 別の校正値のセッションとして扱う。理由を報告と、そのセッションの記録（`docs/records/`）に書く。`$D` と `events.log` には書かない。2-c の値は新しい値に直す |
| 3 | `STOP ALREADY_AT_GOAL: the arm is already at the goal …`（`exit=2`。何も送っていない） | **続ける**: 失敗ではない。報告に書いて、3b へ進む。`NOT_CONFIRMED` は別（上の表） |
| 3 | `R candidate N does not show the ID 0`（終了コード 3） | **やり直す**: T へ戻して、次の R の候補で 3a から |
| 3 | `no candidate of R shows the ID 0`（終了コード 3） | **終える**: 報告。カメラを置き直して、新しい `--session` で段 2 から |
| 3 | `REFUSED: the arm is not at R` | **やり直す**: 3a から |
| 3 | `ARM_MOVED`・`NOT_CONFIRMED`・`PLAN_REFUSED`・0.06 rad を超える `SHORT` | **終える**: 再試行しない。報告 |
| 4 | `REFUSED: the arm is not at R`（終了コード 2） | **やり直す**: 段 3 から |
| 4 | `only N takes were seen`（終了コード 3） | **終える**: 報告（段 4 は測定だけ。飛ばして段 5 へ進んでもよいが、報告に書く） |
| 5-0 | **`no place for ID 1: every one of the N grid points fails (…)`**（点が 0。終了コード 2） | **終える**: カメラを置き直して、新しい `--session` で段 2 から。**半径は縮めない**。報告に、1 行をそのまま貼る |
| 5-0 | `no 2 places can be chosen …`（点はあるが 2 か所が組めない。終了コード 2） | **終える**: 同じ |
| 5-0 | `refused: choose R first …`（終了コード 2） | **やり直す**: 段 2・3 を終えてから |
| 5a・5b | `ID 1 is not seen at Enter`（**`not seen`。終了コード 3**。何も書かれない） | **やり直す**: 台紙を、案内の点の近くで、カメラから見える向きに置き直して、同じコマンドをもう一度。続けて 3 回なら **終える**（報告） |
| 5a・5b | **`the input ended before Enter`（入力が尽きた。終了コード 2）** | **やり直す**: パイプやリダイレクトを付けずに、同じコマンドをもう一度 |
| 5a・5b | `not recorded: the sheet is … cm from the place …`（止まらない） | **続ける**: 案内に従って動かし、`OK` が出てから Enter |
| 5a・5b | ID 1 の警告（`NEAR_R`・`IN_SHADOW`・`SPOTS_CLOSE`・`DEPTH_DIFF_SMALL`・`TOO_NEAR_BASE`。終了コード 2。何も書かれない） | **やり直す**: 示された向きと量で置き直して、同じコマンドをもう一度。回数と警告を記録 |
| 5a・5b | `ID 1 is not seen (or the incidence is over 50 deg)`・`R: the ID 0 is not seen`（終了コード 3） | **やり直す**: 台紙を置き直す。続けて 3 回なら **終える**（報告） |
| 5b | `session INVALID: CAMERA_MOVED` | **終える**: 新しい `--session` で段 2 から |
| 5b | `r_drift … 未検査` | **終える**: 報告して、段 5a から撮り直すか指示を待つ（無効とは数えない） |
| 6 | `the tag is not seen (skipped)` | **飛ばす**: 予備の点が使われる |
| 6 | `P7: REFUSED (skipped): … nothing was sent`（`--skip-refused` を付けたときだけ。止まりではない） | **続ける**: 失敗ではない。数と理由を報告に書く。承認の画面の `--skip-refused: on` を見て始めたことを確かめる |
| 6 | `STOP at …`（0.06 rad を超える `SHORT`・`PLAN_REFUSED`・`ARM_MOVED`・`NOT_IN_LIST`。`--skip-refused` を付けても、飛ばせない拒否はここに来る） | **やり直す**（条件を満たすとき）: 段 6 の「同じ `--session` で auto をやり直す」。**条件**: `session INVALID` が出ていない。それ以外は **終える** |
| 6 | `summary: unavailable (…)` | **続ける**: 止まりではない。報告に書く |
| 6 | `session INVALID: CAMERA_MOVED`・`ID1_MOVED` | **終える**: 推定しない。新しい `--session` で段 2 から |
| 6 | `only N poses can be chosen`・`not enough points`（終了コード 3。`not enough points` は、飛ばした点や見えなかった点が多いときにも出る） | **終える**: 推定しない。報告 |
| 6 | `r_drift … 未検査` | **飛ばす**: その比較はしていない。報告に書く（無効とは数えない） |
| 7 | `result: FAILED`（exit=2） | **終える**: 報告。参考の行も貼る |
| 7 | `session INVALID: …` | **終える**: 推定しない。新しい `--session` で段 2 から |
| 7 | `low points only: too few (N)`・`low points only: not computed (…)` | **飛ばす**（エラーではない）: 本体の結果だけ貼り、その行も貼る。S4 との比較は「できない」と書く |
| どの段でも | 道具の Ctrl-C（終了コード 130。段 7 の `camera_offsets_fit_run` は `exit=` の行が残らない。4 章） | **やり直す**: 送った後のゴールは止まらない。腕が止まったのを見てから、同じ段をもう一度 |

## 4. 記録

- **置き場所**: `$HOME/so_arm101_check/c4_s5_<日付>/`（`$D`）。ログは `tee -i` で残し、終了コードは最後の行 `exit=N` として同じログに追記する（`rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia …`。上のコマンドのとおり）。`exit=` の行は、段の終わりに 1 行ずつ。**Ctrl-C で止めた段 7 のログには、`exit=` の行が残らない**（`camera_offsets_fit_run` は Ctrl-C を捕まえず、1 行の後半が実行されない。意味は `docs/reference/exit_codes.md` の 6 章）。最後の行が `exit=` でなければ、止めた、または途中で終わった印なので、報告に書く（原因は決めつけない）。
- **道具が残すもの**: `state.json`（段、粗い外部パラメータ、R の候補と選んだもの、ID 1 の位置、R の観測、選んだ点、飛ばした点（見えなかった `skipped`）、拒否されて飛ばした点（`refused`。`--skip-refused` のとき。実行ごとに置き換わる））、`events.log`、`id0.csv`・`id1.csv`・`rstill.csv`（と `.meta.yaml`。C2 の CSV の形式。`rstill.csv` は推定に使われない）、`moves.csv`（`ik_move` の 1 回 1 行）、`SHA256SUMS.txt`。
- **最後に sha256**（段 8 の 6）。値は報告に貼る。
- **反映は、この手順の外。**
- **報告に書くもの**: 段 2-c の校正値の確認の結果（違ったときは理由）／段 4 の rstill の結果（閾値 2 mm に対して）／段 5 の置き直しの回数と警告の数（ID 1 の警告の数字、たとえば `DEPTH_DIFF_SMALL` の 0.08 m が妥当だったか）／粗い点と選んだ点の検出の成功率（`recorded`・`not seen`・`refused` の数。予備の点がどれだけ使われたか）／カメラの置き方が 1.1 の 3 つの条件で足りたか（`coarse` の警告）／各段の所要時間（5 章と比べる）。

## 5. 所要時間（S5 の実測。目安）

S5（2026-11-25、家）の `events.log`（UTC）と、ログのファイルの時刻から出した。**これは S5 の実測で、次の実施の目安**（段ごとの時刻とそのときの版は `docs/records/camera_c4_s5_results.md` の 2 節。**この章の時刻（時:分:秒）は UTC**。JST は +9 時間）。計算は `~/so_arm101_check/c4_s5_20261125/analysis/stage_times.py`（出力 `stage_times_out.txt`）。**開始がログに残らない段は「未測定」。待ち（コードや手順書を直していた時間）は、作業の時間に入れない。**

| 段 | 実測 | 出典（凍結した S5 の `events.log` の行。この手順書の行ではない） | 備考 |
|---|---|---|---|
| 準備と段 1 | 約 6 分 53 秒（上限） | A の launch の最初の行 09:56:01 → `:1` 10:02:55 | launch・T へ・段 1 を含み、分けられない |
| 2 coarse | 動作 1 分 9 秒 | `:2` 承認 → `s2_coarse.log` の時刻 | 承認の前に一覧を読んだ時間が 2 分 9 秒（`:1` → `:2`）。別に数える |
| 2b | 未測定 | `:17` | S5 のセッションだけの段 |
| 3 | 約 1 分 8 秒（上限） | `s3_r2_dry.log` の時刻 → `:18` | 3a の dry-run の後から 3b の終わりまで |
| 4 rstill | 1 分 37 秒 | `:19` → `:28` | 1 回目から 10 回目まで。開始は未記録（前の段の終わりの 25 秒後に 1 回目） |
| 5-0 plan | 58 秒以下 | `:35-36` | 入力の時間を含む |
| 5a | 40 秒 | `:38` → `:40` | 台紙を置く時間が大半 |
| 5b | 3 分 33 秒 | `:42` → `:46` | 台紙を置き直す時間が大半（Enter まで 3 分 23 秒） |
| 6 auto | 6 分 0 秒 | `:49` 承認 → `:114` | 移動は 5 分 41 秒（`:113` の `home_end`）。下の注 |
| 6b rlast | 未測定 | `:115-118` | 測定は約 10 秒（道具の表示）。開始は未記録 |
| 7 | 未測定 | ログの時刻だけ | 開始は未記録 |
| 8 | 約 27 秒 | A のログの torque OFF → `SHA256SUMS_all.txt` の時刻 | Ctrl-C の時刻は未記録 |

**待ち（上の表に入れない）**: ① 段 2 の終わり（10:06:13 UTC）から `rechoose`（`:17` 11:54:08 UTC）まで 1 時間 47 分 54 秒（この間にコードと手順書が直された。決定 Q のコミット 093dd8d は 11:41 UTC）。② 最後の確認の失敗（`:114` 12:22:22 UTC）から `rlast`（`:115-118` 13:23:52 UTC）まで 1 時間 1 分 30 秒（決定 S のコミット 12d7c58 は 12:47 UTC）。

**段 6 の注**

- S5 の段 6 の数字（脚の数、一覧の点、記録した点と飛ばした点、`STOP`・拒否・`session INVALID`・再開の回数）は、`docs/records/camera_c4_s5_results.md` の 4 節・4.1 節。
- auto が最後の確認（ID 1 の 2 か所目と R の撮り直し）で ID 1 または R を見失って止まると、`events.log` に `the last look at ID 1 / R failed: stop` の行が出て、`state.json` の reason が `ID 1 or R was not seen at the end` になる（`auto_session.py` の `LAST_LOOK_REASON`）。何が見えなかったかは記録に残らない。段 6b の `rlast` は、その後に R3 だけを撮る。S5 の例と終了コードは records の 4.2 節。

## 6. 家の実機の確認

同じ流れで行う。**家のカメラ（C3-b）は +y 側（x 0.45、y 0.31、z 0.64）**で、作業領域の中心から 0.66 m、高さ 0.64 m（1.1 の条件を**そのまま**満たす。例外は無い。R の候補は 81 通り）。道具は粗い値から選ぶので、会場と家の両方で動く。
