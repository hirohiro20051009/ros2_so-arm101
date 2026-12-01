# クイックマニュアル: 電源投入から 3 セッション、データをまとめて終えるまで

読み手: ROS 2 を知らない人。自分の PC で `git clone` と `colcon build --symlink-install` ができる。腕の電源を入れてから、センターキャリブレーション、3 セッション、データをまとめるところまでを、この 1 本で通す。**実行するのはあなただけ。**

状態: 2026-11-27 に書いた。**実機で最初から最後まで通したことは、まだ無い**（`9609c35:docs/inventory.md` の「未確認のまま」）。想定外の表示が出たら、**そこまでのデータをまとめて終える**（7 章）。

各コマンドの元の手順書（S5）は、コミット c674765 の `docs/manual/camera_c4_s5_real_check.md` から取り出せる。

## 0. 冒頭の約束（先に読む）

| 約束 | 内容 |
|---|---|
| 毎回まっさらから | 毎回、キャリブレーション（センターキャリブレーション）もやり直す。前の回の校正値は使わない。`git pull` の前に、変更を退避する（2.1） |
| build | build は、いつも `colcon build --symlink-install`。**`config/` の下にファイルが増えたときだけ**、build し直す（`git pull` の後など）。値を書き換えただけなら、build は要らない |
| 先に | `docs/manual/session_pc_setup.md`（準備）と preflight を済ませる。preflight の出力は `tee` で保存する（1 章） |
| オフセット | **会場では、オフセットを自分では反映しない**（`zero_offset_deg` は、apply が書いた値のまま。`elbow_flex` は既定値 −5.1、ほかは 0）。3 セッションの途中で、校正を取り直さない |
| タグの設定 | `tags.yaml` と `tag_mount.yaml` は、**1 回目のセッションの前に決め、3 セッションの途中で変えない**（`tags.yaml` のハッシュが記録の identity に入り、別の一辺のセッションは同じものとして数えられない） |
| 持ち物 | **タグ 2 枚**（どちらも印刷して、一辺を測っておく。3 章）: **ID 0**（グリッパーに付ける）と、**ID 1 の台紙**（机に置く。白い余白を含む外形が 70 mm 角以内。5.5 で使う） |
| 道具 | `camera_extrinsics_run.py` は、5 章では使わない（8 章でだけ使う） |
| 腕 | 腕を動かす間は、**腕を支え、片手を AC アダプタ（12 V）の近くに置く** |
| 止め方 | **腕を支えて、launch の端末で Ctrl-C を 1 回。** launch が応じない、または止めても腕が固いまま（トルクが抜けない）なら、AC アダプタを抜く（最後の手段）。腕は非力で、手で押さえ込める。**2 回目の Ctrl-C は打たない。** `kill -9`・`pkill`・`killall`・端末を閉じる・PC の電源を切るは使わない。詳細は `docs/manual/stop_procedures.md` |
| 向きの言葉 | 台座から腕の前を向いて: 前 = +x（腕の先の向き）、後ろ = −x、**左 = +y、右 = −y** |
| 想定外のとき | 想定外の表示が出たら、腕を動かす操作を止めて、**そこまでのデータをまとめて終える**（7 章）。「報告して指示を待つ」は、すべてこれに置き換える |
| daemon | `ros2 daemon` には触らない（stop も start もしない）。`ros2 node list` には `--no-daemon` を付ける |

## 1. 準備と事前確認（preflight）

1. `docs/manual/session_pc_setup.md` を、1 章から 10 章まで済ませる（ROS 2 のインストール、rosdep、dialout、udev、clone、build、データの置き場所）。
2. 腕の AC アダプタをつなぎ、USB でカメラとサーボのボードをつなぐ。
3. 新しい端末（conda を activate していない端末）で:

```bash
source ~/ros2_so-arm101/scripts/so_arm101_env.sh
cd ~/ros2_so-arm101
python3 scripts/so_arm101_preflight.py 2>&1 | tee ~/preflight_$(date +%Y%m%d-%H%M%S).txt
```

最後の行が `preflight: OK n / WARN n / NG n`。**NG が 0 になるまで、先へ進まない**（NG の行の `->` に従う。直らなければ、そこまでの出力をまとめて終える）。

`サーボのシリアル` が WARN（launch の既定 `/dev/ttyACM0` が無い、またはポートが 2 つ以上）のときは、`ls -l /dev/serial/by-id/` で腕のボードのポートを確かめてから、先へ進む。`/dev/ttyACM0` が腕でないときは、2.2 の校正の道具 `so_arm101_calib` には `--port <ポート>`、4 章の A の launch には `serial_port:=<ポート>` を付ける（環境変数はない。2.2 は `calibration_new_arm_remote.md` の `export PORT=` が、そのまま使える。`tools/` の道具とカメラの launch はポートを使わない）。4 章の A の launch の行そのものは、ポートが既定のときは、このまま変えない。

出所: `session_pc_setup.md` の 9〜11 章（9 章は `source` の行、11 章は preflight の行と表）。

## 2. センターキャリブレーション

**カメラだけが動いたときは、この章を飛ばして 8 章へ。**

### 2.1 始める前に

```bash
cd ~/ros2_so-arm101
git status --short
```

出力が**空**であること。空でなければ、変更を退避する（元に戻さない。キャリブレーションはやり直す）:

```bash
git stash
git pull
git status --short
```

もう一度、出力が空であること。`git pull` で `config/` の下にファイルが増えたら、`colcon build --symlink-install` をやり直す（そのあと `source ~/ros2_so-arm101/scripts/so_arm101_env.sh`）。

### 2.2 キャリブレーション

`docs/manual/calibration_new_arm_remote.md` の 0 章から 8 章までを、書いてある順に実行する（backup、measure を 1 回、apply、読み取り専用で起動して `[diag]` を確かめる、停止）。**その手順書の `CAL=~/ros2_so-arm101/data` は、校正のログの置き場所**（この文書のセッションの `D` とは別の変数）。腕は、校正の間は手で動かす（トルク OFF）。

- 校正が終わると、`src/so_arm101_hardware/config/follower_calibration.yaml` がこの腕の値に書き換わる（`git diff` で差分が出る。`git stash` した変更は戻さない）。
- apply は、全関節を書くとき、yaml の `zero_offset_deg` を持ち越さず、`elbow_flex` に既定値 −5.1 を書き、ほかの関節は 0 にする（キーを書かない）。
- apply は、gripper 以外の 5 関節の Min/Max_Position_Limit（EEPROM と yaml）を、測った値から 20 tick 内側で書く（手順書の 6 章）。
- **この yaml の `zero_offset_deg` は、apply が書いた値のまま**（`elbow_flex` = −5.1、ほかは 0）。apply の後は手で変えない（`vr_follow_quickstart.md` の 2 章）。
- 校正が終わったら、launch を止め、`ps` と `ros2 node list --no-daemon` で残りが無いことを確かめる（8 章の最後。この文書の 8 章と同じ式）。

出所: `calibration_new_arm_remote.md` の「前提と、この手順の約束」と 0〜8 章、`vr_follow_quickstart.md` の 2 章。

## 3. タグの設定（1 回目のセッションの前に決める）

- 使うタグが、**リポジトリの値と同じ大きさ**（公称 60 mm）なら、タグを印刷したら**一辺を測る**:
  1. 黒い正方形の外縁の一辺を、縦・横とも測る（ノギス）。平均 ÷ 公称（0.060 m = 60 mm）が `scale`（例: 平均 59.6 mm → 0.9933）。
  2. `~/ros2_so-arm101/src/so_arm101_camera/config/tags.yaml` の、印刷した役割（`arm` = ID 0（グリッパーのタグ）、`ground` = ID 1（机の台紙））の **`scale:` の 1 行と、`measured:` の 4 行**（縦・横・日付・メモ）を書き換える。ほかのファイルは変えない。
  3. **build は要らない**（`--symlink-install`）。確かめ: `ls -l ~/ros2_so-arm101/install/so_arm101_camera/share/so_arm101_camera/config/tags.yaml` の行に `->` が出る。次の launch（4 章）が、書き換えた値を読む。
- **グリッパーのタグ（ID 0）の取り付け**は、`src/so_arm101_camera/config/tag_mount.yaml`（値と軸の説明: `docs/reference/tag_mount/README.md`）。リポジトリの値は、今の取り付けのもの。**同じ取り付けなら、変えない。**
- **タグの大きさが違う、取り付けが違うとき**は、この章の最後の「別のサイズのタグ」を見る。
- **3 セッションの途中で、`tags.yaml`・`tag_mount.yaml` を変えない。**

### 別のサイズのタグ

直す場所の一覧（`9609c35:docs/inventory.md` の「棚卸し 10」の要約。ファイルは名前で引く）:

| 何が違うか | 直す場所 |
|---|---|
| タグの一辺（ID 0 も ID 1 も） | `src/so_arm101_camera/config/tags.yaml` の `nominal_size_m`（印刷した大きさ）、`scale`、`measured`。**ID 0 と ID 1 の両方** |
| ID 1 の台紙（白い余白を含む外形）が、70 mm 角から変わる | `id1_placement.py` の `SHEET_SIDE_M`（0.070）、`pose_selection.py` の `EXCLUDE_RADIUS_M`（0.09。台紙の半対角線から決めた値）と、その上のコメント |
| ID 1 の台紙の厚みが、2.8 mm から変わる | `joint_offsets.py` の `Z_FACE_M`（0.0004 = −0.0024 + 0.0028。台紙の厚みの分を入れ替える） |
| ID 0 の取り付け（台紙の厚み、タグの中心の高さ） | `tag_mount.yaml` の `ref_to_tag_gripper_frame_m` の x（前向きが −x。台紙の厚み）と z（上向きが −z。基準点 z = 0.0063 から測る）、`measured_note`。y は左右の中央に貼れば 0 |
| 直さないもの | `apriltag.yaml`、`camera.launch.py`（`tags.yaml` から自動で計算する） |

- どれも、**build は要らない**（`--symlink-install`。`.py` の定数も、install 側が src へのリンク）。**プロセスの起動し直しは要る**（4 章の B の launch）。
- 道具は、起動中の apriltag ノードの一辺が `tags.yaml` と合っているかを確かめ、違えば `refused:` で止まる。そのときは、B の launch を起動し直す。

出所: `9609c35:docs/inventory.md` の「棚卸し 10」、`id1_placement.py`・`pose_selection.py`・`joint_offsets.py` の定数（2026-11-27 に grep で確認）。

## 4. 端末と launch

**端末は 4 つ**（新しい端末を開くたびに、1 つ目の準備を実行する）:

| 端末 | 用途 |
|---|---|
| A | 腕の launch。ログを流すだけ。**操作しない** |
| B | カメラの launch。ログを流すだけ。操作しない。**最後まで止めない** |
| C | 腕を動かす道具（`ik_move_run.py`・`camera_auto_run.py`。1 回目の T は RViz なので、道具は使わない）。**同時に 2 つ起動しない** |
| D | 確認のコマンド（`ls`・`ps`・`sha256sum`・`ros2 topic echo`・`camera_offsets_fit_run.py`） |

**どの端末でも、最初に**（毎回）:

```bash
source ~/ros2_so-arm101/scripts/so_arm101_env.sh
cd ~/ros2_so-arm101
echo "ROS_DOMAIN_ID=[${ROS_DOMAIN_ID-unset}]"
```

最後の行の出方で決める: **`ROS_DOMAIN_ID=[unset]` か `[0]` なら、続ける。それ以外（`[87]` など）なら、その端末を閉じて、新しい端末を開き、この「どの端末でも、最初に」からやり直す**（87 はモック用。ほかの値が残っていると、A・B の launch と道具が別のネットワークになり、互いに見えない）。校正 yaml は、`src/so_arm101_hardware/config/follower_calibration.yaml`（2 章で書き換えたもの）。**`SO_ARM101_CALIBRATION_FILE` は設定しない**（設定してあると、`so_arm101_env.sh` の最後の行にパスが出る。出たら `unset SO_ARM101_CALIBRATION_FILE`）。

**1 つ目のセッションのディレクトリを作る**（端末 A・B・C・D で同じ値にする。`<日付>` は実行する日。例 `20261127`）:

```bash
D=$HOME/ros2_so-arm101/data/venue_<日付>_s1
ls -d $D
mkdir -p $D
```

`ls -d` は `No such file or directory` が正常（同名が無いこと）。

**端末 A（腕の launch。腕を折りたたみ姿勢にして支えてから）:**

```bash
ls $D/a_arm_launch.log
ros2 launch so_arm101_bringup bringup.launch.py mock:=false read_only:=false torque_limit:=500 2>&1 \
  | tee -i $D/a_arm_launch.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/a_arm_launch.log
```

**トルク ON の直後の引き戻し（正常）:** 折りたたみ姿勢は、縮めた範囲（校正の apply が書く、端から 20 tick 内側）の外にあることがある。そのとき、トルク ON の直後に、関節が端の内側へ 1〜2° 程度引き戻される。**正常**。トルク ON の直後に、`elbow_flex` の `clamp: '` の WARN が出ることがある（`zero_offset_deg` −5.1 で、max 側の許容が 109 tick に広がるため。`clamp: 'elbow_flex' command maps to raw …, beyond the max end … by … ticks`）。**最初に腕を動かす（RViz で T へ）と止まる見込み**（コードからの推論で、実機では確かめていない）。**正常**。腕を動かした後も出続ける、またはほかの関節で出たら、今までどおり止める。

起動できた印: `initialized: port=/dev/ttyACM0 calibration=…/follower_calibration.yaml`（`serial_port:=` を付けたときは、付けたポート）、`write mode active: torque ON, Lock=1, …`、`Configured and activated` が 3 つ（`arm_controller`・`joint_state_broadcaster`・`gripper_controller`）。`read failed`・`step limit`・`clamp: '`・`FAULT`・`COMMUNICATION LOST` が出ていないこと（ただし、トルク ON の直後から最初に腕を動かす（RViz で T へ）までに出る `clamp: 'elbow_flex'` の WARN は除く。腕を動かした後も出続ける、またはほかの関節で出たら、今までどおり止める。起動時に `zero_offset_deg: elbow_flex -5.10 deg …` の INFO の行が出るのは正常）（RViz の窓も開く。`ERROR` のうち、octomap の `No 3D sensor plugin(s)` と、rviz の `/recognize_objects not available` は、いつも出る）。

**端末 B（カメラの launch）:**

```bash
ls $D/b_camera_launch.log
ros2 launch so_arm101_camera camera.launch.py use_apriltag:=true publish_extrinsics_tf:=false 2>&1 \
  | tee -i $D/b_camera_launch.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/b_camera_launch.log
```

ログの最初に `apriltag sides from config/tags.yaml: arm: id 0 … = 0.0xxxxx m | ground: …` の行が出る。**その `= 0.0xxxxx m` が、書いた一辺（公称 × scale）と一致していること。** 行の最後に ` | the mean of measured …` が付いたら、`scale` と `measured` が合っていない（3 章をやり直して、B の launch を起動し直す）。

**launch を立て直したとき**も、必ず `tee` で `$D` に残す（名前は `a_arm_launch_2.log`・`b_camera_launch_2.log` など。書く前に `ls`）。

## 5. セッション（3 回。1 回ごとに、同じ手順）

**セッションごとに、新しいディレクトリ**（`_s1`・`_s2`・`_s3`）を使う。**カメラも、`tags.yaml` も、校正の yaml も、3 セッションの間は動かさない・変えない。** ID 1 の台紙は、セッションごとに置く。

**2・3 回目の始まり**は、次のようにする:
1. 端末 C・D で、`D=$HOME/ros2_so-arm101/data/venue_<日付>_s2`（3 回目は `_s3`）にして、`ls -d $D`、`mkdir -p $D`。
2. **腕は、前のセッションの `auto` の後、R にいる。** coarse は T から始まるので、**5.1 の「R から T へ」を先にやる。**
3. A と B の launch は、そのまま動かしておく。2・3 回目は、端末 C の道具が **`WARNING calibration: …`**（`$D` に A の launch のログが無い、の意味）を出して続けることがある。A と B のログは、1 回目の `_s1` に書き続けるので、`_s2`・`_s3` には `a_arm_launch*.log` も `b_camera_launch.log` も無い。**これは正常で、止める理由ではない**（道具は続ける。校正の突き合わせは、5.3 の 2-c が代わりにする）。

道具のコマンドはすべて、`2>&1 | tee -i … ; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia …` の形（`exit=` の値が、道具の終了コード。意味は 6 章）。**書く前に、同名が無いこと（`ls`）。**

### 5.1 腕を T へ置く（1 回目は RViz、2・3 回目は端末 C）

T = shoulder_pan 0、shoulder_lift −22、elbow_flex +30、wrist_flex +83、wrist_roll 0（度。gripper は触らない）。

**1 回目（折りたたみ姿勢から）** — RViz の MotionPlanning で、名前付き姿勢 `initial`（= T）へ:

1. **腕が止まっていること**（端末 D: `ros2 topic echo --once --no-daemon --field position /joint_states` を 10 秒あけて 2 回読み、差が 0.005 rad 以内）。
2. A の launch が開いた RViz の MotionPlanning で、Planner を OMPL、Velocity Scaling と Acceleration Scaling を 0.1 のままにする。
3. Planning タブの Start State は `<current>` のまま（変えない）。Goal State で `initial` を選ぶ。
4. Plan → アニメーションを見る → Execute。動いている間は、AC アダプタの近くに片手、もう片手で腕を支える。

Plan が失敗する（経路が出ない）、または Execute の後に腕が止まらない・明らかに T と違う姿勢のときは、6 章の対応表のとおり。5.2 の coarse が始めに `REFUSED: the arm is not at T`（`exit=2`）を出したときも、6 章の対応表のとおり。

**2・3 回目（R から）** — `ik_move_run.py`:

```bash
ls $D/c_to_t_dry.log
python3 -u tools/ik_move_run.py --joints-deg 0 -22 30 83 0 --dry-run 2>&1 | tee -i $D/c_to_t_dry.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/c_to_t_dry.log
```

`DRY_RUN` と `exit=0` を見てから、別に実行する（腕を支える。確認が 2 回ある: `Start from this state?` と `Send this trajectory?`。それぞれ `y` と Enter で答える。Enter だけは「しない」。時間切れは無い）:

```bash
ls $D/c_to_t_move.log $D/c_to_t_move.csv
python3 -u tools/ik_move_run.py --joints-deg 0 -22 30 83 0 --csv $D/c_to_t_move.csv 2>&1 | tee -i $D/c_to_t_move.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/c_to_t_move.log
```

`REACHED` と `exit=0`。`ARRIVAL SHORT`（`exit=4`）でも、表示の `q_meas - q_goal [rad]` の 5 つの値がすべて ±0.06 以内なら正常。`STOP ALREADY_AT_GOAL`（`exit=2`）も失敗ではない。拒否されたら、1 回目と同じ RViz の手順（`initial`）で T へ。

### 5.2 coarse（粗い点。端末 C）

```bash
ls $D/s2_coarse.log
python3 -u tools/camera_auto_run.py coarse --session $D 2>&1 | tee -i $D/s2_coarse.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s2_coarse.log
```

腕を支え、AC アダプタの近くに片手。承認の画面で、**一覧を見てから** `y` と Enter（1 回）。**最初の行は `mid_C1`、最後の行（`home`）が T。`TCP z` がすべて 58 以上。**

終わりの印: `move to C1 (coarse)` … `C1: recorded (1 seen)` の行が点ごとに出る。**`recorded (3 seen)` 以上**。最後に `move to home`（T へ戻る）と `rough camera position (base_link): [x, y, z]`。`C1: SHORT 11.2 mm accepted (every joint within 0.06 rad of the goal, …)` の行は正常（0.06 rad を超えたときだけ `STOP at …: SHORT`）。`R candidate 1/N: [..] deg` の下の `dry-run:` `run:` `then:` の 3 行の **`dry-run:` と `run:` の行（R の 5 つの角度）を控える**（5.4 で使う）。`ls $D` に `state.json`・`id0.csv`・`id0.csv.meta.yaml`。

警告 `CAMERA_TOO_CLOSE`（0.63 m 未満）・`CAMERA_TOO_FAR`（0.82 m 超）・`CAMERA_TOO_LOW`（高さ 0.45 m 未満）が出たら、**そこまでのデータをまとめて終える**（カメラの置き方は、ユーザーが決める）。`no candidate for R …`（`exit=3`）も同じ。

### 5.3 校正値の確認（2-c。端末 D。腕は動かさない）

```bash
sha256sum "${SO_ARM101_CALIBRATION_FILE:-$HOME/ros2_so-arm101/install/so_arm101_hardware/share/so_arm101_hardware/config/follower_calibration.yaml}"
grep follower_calibration_sha256 $D/id0.csv.meta.yaml
```

- **1 回目のセッション**: 上の 2 行の値が同じであること（道具が保証する。違えば、coarse の途中で yaml が変わった。**そこまでのデータをまとめて終える**）。**その値を、端末の出力に残して控える**（3 セッションの基準）。
- **2・3 回目のセッション**: 同じ 2 行を打ち、**1 回目と同じ値か**を見る。**違えば、校正を取り直した、または yaml を書き換えた。そこまでのデータをまとめて終える。**

### 5.4 R へ移し、R で ID 0 が見えることを確かめる（段 3）

**5.4a. T から R へ**（`<…>` は、5.2 で控えた R の 5 つの値）:

```bash
ls $D/s3_r_dry.log
python3 -u tools/ik_move_run.py --joints-deg <5 つの値> --dry-run 2>&1 | tee -i $D/s3_r_dry.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s3_r_dry.log
```

`DRY_RUN` と `exit=0` を見てから、別に実行する（腕を支える。確認が 2 回ある）:

```bash
ls $D/s3_r_move.log $D/s3_r_move.csv
python3 -u tools/ik_move_run.py --joints-deg <同じ 5 つの値> --csv $D/s3_r_move.csv 2>&1 | tee -i $D/s3_r_move.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s3_r_move.log
```

`REACHED`、`exit=0`。`ARRIVAL SHORT`（`exit=4`）でも、`q_meas - q_goal [rad]` の 5 つの値がすべて ±0.06 以内なら正常。`STOP ALREADY_AT_GOAL`（`exit=2`）も失敗ではない。

**5.4b. R で ID 0 が見えるか**（ID 1 を置く前。腕に触れない）:

```bash
ls $D/s3_rcheck.log
python3 -u tools/camera_auto_run.py id1 --r-check-only --session $D 2>&1 | tee -i $D/s3_rcheck.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s3_rcheck.log
```

`R: the ID 0 is seen` と `R is fine. …`、`exit=0`。`R candidate N does not show the ID 0`（`exit=3`）なら、**T へ戻してから**（5.1 の `ik_move_run.py` の T への 2 本のコマンド。ログの名前は `s3_back_t*.log`、`--csv $D/s3_back_t.csv`）、次の候補の `run:` の値で 5.4a からやり直す。`no candidate of R shows the ID 0` は、**そこまでのデータをまとめて終える**。

### 5.5 ID 1 の台紙（段 5）

**台紙の位置を測らない。印に合わせない。** 道具が出す案内に従って置くだけ（腕には触れない）。

**1 か所目と 2 か所目**（1 回の実行で続ける。`id1` を打つと、最初に 1 か所目の案内（`place ID 1 at x … y … (1/2), anywhere within 3 cm; the line below follows the sheet, press Enter when it says OK`）が出る。台紙をその点の近くに置いてから Enter。2 か所目の案内は、1 か所目を保存した後（`Move the sheet to the second place`）に出る）:

```bash
ls $D/s5_id1.log
python3 -u tools/camera_auto_run.py id1 --session $D 2>&1 | tee -i $D/s5_id1.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s5_id1.log
```

その下の 1 行が 5 Hz で書き換わる（`now x … y …  forward 3.2 cm, left 1.5 cm`。台紙を動かす向きと量）。**3 cm 以内に入って `OK (press Enter)` が出てから Enter。** 1 か所目の終わりの印: `recorded S1 and R1. Move the sheet to the second place (do not touch the arm).`（続けて 2 か所目の案内に進む。`exit=0` はまだ出ない）。警告（`NEAR_R`・`IN_SHADOW`・`SPOTS_CLOSE`・`DEPTH_DIFF_SMALL`・`TOO_NEAR_BASE`。何も書かれない。`exit=2`）が出たら、**示された向きと量で置き直して、同じコマンドを、ログ名を変えてもう一度**（`s5_id1_2.log`・`s5_id1_3.log` のように、まだ無い名前にする。`ls` で確かめる。同じ名前だと、`tee` が前のログを上書きする。回数と警告の名前を控える）。`ID 1 is not seen …`（`exit=3`）は、置き直して、同じように別のログ名で同じコマンドをもう一度。**続けて 3 回出たら、そこまでのデータをまとめて終える。**

`no place for ID 1 …`・`no 2 places can be chosen …` は、`id1` の最初の案内の代わりに出る（`exit=2`）。**そこまでのデータをまとめて終える。**

**2 か所目**（同じ実行が続く。**腕に触れない**。台紙を、2 か所目の案内の点へ置き直し、同じように `OK (press Enter)` が出てから Enter）。1 か所目の後で止めたら、**同じコマンドをもう一度**打てば 2 か所目から始まる（段は `state.json` から選ぶ。ログは上書きされないよう、`s5_id1_2.log` のように別名で。`ls` で確かめる）。

`r_drift R2 / R1: … mm (ok)`（2 mm 以下）、`recorded S2 and R2. Take the ID 1 sheet off the desk now (the arm can hit it during auto). Next: auto …`、`exit=0`。`session INVALID: CAMERA_MOVED`・`r_drift … 未検査` が出たら、**そこまでのデータをまとめて終える。**

**2 か所目の `recorded S2 and R2.` が出たら、ID 1 の台紙を机から片付ける**（auto で腕が当たることがある。台紙の位置は、もう記録してある）。

### 5.6 auto（自動撮影。端末 C）

**ID 1 の台紙が机に残っていないこと**（5.5 の終わりで片付けた）を確かめてから始める。腕を支え、AC アダプタの近くに片手。

```bash
ls $D/s6_auto.log
python3 -u tools/camera_auto_run.py auto --skip-refused --session $D 2>&1 | tee -i $D/s6_auto.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s6_auto.log
```

- 承認の画面に `--skip-refused: on` が出ていること。一覧（pick・extra の点、最後は R → T → R）を見てから `y` と Enter。
- `--skip-refused` は、**`auto` だけ**に付く。点が `ik_move` に拒否された（何も送られていない）とき、**拒否を記録して、その点を飛ばして次へ進む**。飛ばせるのは、`START_REFUSED` の `BRANCH_SWITCH`・`MOVE_TIP_TOO_FAR`・`MOVE_JOINT_TOO_FAR` と、`PLAN_REFUSED` の `PATH_RANGE`・`PATH_FLOOR`・`DURATION` だけ。via・mid・home の拒否と、ほかの拒否は止まる。
- 終わりの印: `move to P1 (pick)` … `P1: recorded` の行が点ごとに出る。`P1: SHORT … accepted` は正常。最後に R → T → R と動き、`r_drift R3 / R1: … mm (ok)`。`summary: … stop none`。`done: N points picked. Next: tools/camera_offsets_fit_run.py …`、`exit=0`。**N が 7 以上、粗い点を含めて ID 0 が 11 点以上。**
- `P7: REFUSED (skipped): … nothing was sent` と `the tag is not seen (skipped)` は、失敗ではない（数と理由を控える）。
- **道具の Ctrl-C は、動いている腕を止めない**（送った軌道は最後まで進む）。止めたいときは、0 章の止め方。
- `STOP at …`（0.06 rad を超える `SHORT`・`PLAN_REFUSED`・`ARM_MOVED`・`NOT_IN_LIST`。`--skip-refused` でも飛ばせない拒否）、`session INVALID: …`、`only N poses can be chosen`・`not enough points`（`exit=3`）、最後の R3 の確認が見えなかった（`exit=3`、`state.json` が `aborted`）は、**そこまでのデータをまとめて終える。**

### 5.7 推定（fit。端末 D。ROS は使わない。反映はしない）

```bash
ls $D/s7_fit.log
python3 -u tools/camera_offsets_fit_run.py --csv $D/id0.csv --id1-csv $D/id1.csv 2>&1 | tee -i $D/s7_fit.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s7_fit.log
```

`result: accepted` と `exit=0` が期待。`result: FAILED`（`exit=2`）は、失敗の記録として、そのまま残す（**やり直さない。ファイルには何も書かれない**）。**値は、校正 yaml に反映しない。** 参考の行（`reference (not used for the result): …`）も、そのまま残す。 `result: accepted` のときは、貼る行の直前に出る識別子のブロック（`--- inputs of this fit`。校正 yaml・URDF・tags.yaml の sha256、記録のときの `zero_offset_deg`、4 つの入力ファイルの名前と sha256。表示だけ）も、同じログに残る。

### 5.8 次のセッションへ

腕は R にいる（A・B の launch は動かしたまま）。**2 回目・3 回目のセッションは、5.1 から、`D` を `_s2`・`_s3` に変えて繰り返す。** 3 回目が終わったら、6 章の確認をして、7 章へ。

## 6. 終了コードと、止まったときの対応

終了コードの意味は `docs/reference/exit_codes.md`。**「続ける」＝同じ段を、そのまま先へ。「再開」＝同じセッションで、同じコマンドをもう一度（または示された段へ戻る）。「まとめて終える」＝そのセッションの、そこまでのデータを 7 章でまとめる（新しいセッションで取り直すかは、あとで決める）。**

| 場面 | 出たもの | 対応 |
|---|---|---|
| どの段でも（A のログ） | `COMMUNICATION LOST`・`FAULT:`・`read failed`・`clamp: '`・`step limit`（ただし、トルク ON の直後から最初に腕を動かす（RViz で T へ）までに出る `clamp: 'elbow_flex'` の WARN は除く。腕を動かした後も出続ける、またはほかの関節で出たら、今までどおり止める） | 腕を支えて launch を Ctrl-C（0 章）。**そこまでのデータをまとめて終える** |
| どの段でも | `refused: the apriltag node has … but tags.yaml says …`（`exit=2`） | B の launch を止めて（Ctrl-C）、同じコマンドで起動し直し、道具をもう一度（再開）。それでも出たら、**まとめて終える** |
| どの段でも | `refused: the calibration yaml of the launch differs …`（`exit=2`）、画角の検査の `refused:`（`exit=2`） | **そこまでのデータをまとめて終える** |
| どの段でも | `WARNING calibration: …`（A のログが `$D` に無い） | 続ける（止まりではない。2・3 回目で出る） |
| 5.1〜5.2 | `REFUSED: the arm is not at T` | 再開: 5.1 で T へ置き直して、もう一度 |
| 5.1 | RViz で、Plan が失敗する（経路が出ない）、または Execute の後に腕が止まらない・明らかに T と違う姿勢。2・3 回目に `ik_move_run.py` が拒否され、RViz でもそうなる場合も同じ | **腕を支えて、A の launch の端末で Ctrl-C。データをまとめて終える** |
| 5.1〜5.2 | `exit=5`（`no fresh joint angles`・`no camera_info or no camera_link TF`） | A・B のログを見て、起動を直してから、もう一度（再開） |
| 5.2 | `STOP at …`（`PLAN_REFUSED`・`ARM_MOVED`・`NOT_CONFIRMED`・0.06 rad を超える `SHORT`） | **まとめて終える**（再試行しない） |
| 5.2 | `only N coarse points were seen`（`exit=3`）、`no candidate for R …`、`CAMERA_TOO_CLOSE` | **まとめて終える** |
| 5.2 | `CAMERA_TOO_FAR`・`CAMERA_TOO_LOW`（止まらない） | **まとめて終える**（カメラの置き方は、ユーザーが決める） |
| 5.3 | 値が違う | 5.3 のとおり、**まとめて終える** |
| 5.4 | `STOP ALREADY_AT_GOAL` | 続ける（失敗ではない） |
| 5.4 | `R candidate N does not show the ID 0` | 再開: T へ戻して、次の候補で 5.4a から |
| 5.4 | `REFUSED: the arm is not at R` | 再開: 5.4a から |
| 5.4 | `no candidate of R shows the ID 0`、`ARM_MOVED`・`NOT_CONFIRMED`・`PLAN_REFUSED`・0.06 rad を超える `SHORT` | **まとめて終える** |
| 5.5 | `no place for ID 1 …`、`no 2 places can be chosen …`（`id1` の最初の案内の代わりに出る。`exit=2`） | **まとめて終える** |
| 5.5 | `ID 1 is not seen at Enter`（`exit=3`）、ID 1 の警告（`exit=2`） | 再開: 置き直して、同じコマンドをもう一度。続けて 3 回なら、**まとめて終える** |
| 5.5 | `the input ended before Enter`（`exit=2`） | 再開: パイプやリダイレクトを付けずに、同じコマンドをもう一度 |
| 5.5 | `session INVALID: CAMERA_MOVED`、`r_drift … 未検査` | **まとめて終える** |
| 5.6 | `the tag is not seen (skipped)`、`P7: REFUSED (skipped)`、`summary: unavailable (…)` | 続ける（止まりではない） |
| 5.6 | `r_drift … 未検査` | 続ける（その比較をしていない印。控える） |
| 5.6 | `STOP at …`、`session INVALID: …`、`not enough points`・`only N poses can be chosen`（`exit=3`） | **まとめて終える** |
| 5.7 | `result: FAILED`、`session INVALID: …` | そのまま残して、次のセッションへ（または**まとめて終える**） |
| どの段でも | 道具の Ctrl-C（`exit=130`） | どの道具も、送った後の腕は止まらない。腕が止まったのを見てから、再開 |

## 7. データをまとめて終える

**終えるときは、腕を支えて、A の launch で Ctrl-C を 1 回**（0 章）。そのあと、B の launch を Ctrl-C で止める。

1. A のログの最後の行 `exit=…`（`exit=0` が期待）。A のログに、次の 2 行があること:
   - `[deactivate] torque OFF and Lock=1 confirmed (read back) on all joints`
   - `deactivated. reads=…`

   無ければ、**腕を支えたまま、AC アダプタを抜く。**
2. 数秒待ってから（端末 D）、残りが無いことを確かめる:

```bash
ps aux | grep -E "ros2_control_node|move_group|robot_state_pub|rviz2|controller_manager/spawner|static_transform_publisher|ik_move_run|camera_auto_run|apriltag|realsense" | grep -v -E "grep|gvfsd"
ros2 node list --no-daemon
```

どちらも空。`--no-daemon` にだけ残り、`ps` が空なら、数秒待って、もう一度。それでも残るなら、そのまま記録して終える（プロセスは止まっている）。**パターンで止めない**（`pkill`・`killall`・`kill -9` は使わない）。

3. 各セッションのディレクトリの一覧と、ハッシュ（セッションごとに、端末 D で）:

```bash
ls -l $D
ls $D/SHA256SUMS_all.txt
(cd $D && sha256sum * > SHA256SUMS_all.txt) && cat $D/SHA256SUMS_all.txt
```

`$D` の中身が確定してから、最後に 1 回（`ls $D/SHA256SUMS_all.txt` は `No such file or directory` が正常）。道具が書く `SHA256SUMS.txt` とは別のファイル（ログも入る）。

4. **渡すもの**:
   - 3 セッションのディレクトリ一式（`~/ros2_so-arm101/data/venue_<日付>_s1` など。ログ、`state.json`、`id0.csv`、`id1.csv`、`events.log`、`SHA256SUMS_all.txt` を含む）
   - 端末の出力（各コマンドの `exit=` の行を含む。ログに残らない行は、端末から貼る）
   - preflight の出力（`~/preflight_….txt`）
   - 校正のログ（`~/ros2_so-arm101/data/calib_new_*.log` と、`calibration_new_arm_remote.md` の「終わった後の連絡事項」の 6 項目）
   - 気づいたこと（表示の見にくさ、想定外の表示、置き直しの回数と出た警告、カメラの置き方）。**文章は `$D` には書かず、別のファイルか、メッセージに書く。**
5. **`~/ros2_so-arm101/data` は、渡すまで消さない。**

## 8. カメラだけが動いたとき（センターキャリブレーションを飛ばして、TF だけ求め直す）

0 章の「毎回まっさらから」は、3 セッションの測定のための約束で、変えない。**この章は、同じ腕・同じ PC・同じ校正 yaml のまま、カメラだけが動いたとき**に、2 章を飛ばして、`base_link` から `camera_link` への TF だけを求め直す手順。

状態: 2026-11-28 に書いた。`camera_extrinsics_run.py` に、同じ日の `venue_20261128_s1/id0.csv` を渡して、合格することは、ファイルの上で確かめた（20 点、RMS 1.89 mm、最大の LOO 4.47 mm、scale 0.9960。何も書いていない）。**この章の手順を、実機で最初から最後まで通したことは、まだ無い。**

### 8.1 使える条件（全部満たすこと）

次の 1 つでも満たさなければ、この章は使わない（2 章からやる）:

- **同じ腕、同じ PC、同じ校正 yaml。** 腕を組み直した、サーボを外した、別の腕にした、校正をやり直したときは使わない。
- `cd ~/ros2_so-arm101; git status --short` の出力が空。
- 校正 yaml の sha256 が、**前のセッションの `id0.csv.meta.yaml` の `follower_calibration_sha256` と同じ**:

```bash
source ~/ros2_so-arm101/scripts/so_arm101_env.sh
cd ~/ros2_so-arm101
sha256sum src/so_arm101_hardware/config/follower_calibration.yaml
grep follower_calibration_sha256 <前のセッションの $D>/id0.csv.meta.yaml
```

- 4 章の A の launch が、起動を拒否しない（EEPROM と yaml が食い違うと、`MISMATCH … refusing to start in write mode` で起動しない）。

### 8.2 手順

1. **2 章を飛ばし、4 章から。3 章は、タグとその取り付けを前から変えていなければ飛ばす（変えたなら 3 章をやる）。**
2. **5 章（5.1〜5.7）は、全部通す。** ID 1 の台紙も、5.5 のとおり置く。`D` は新しい `_s1`（前の記録とは別のディレクトリ）。**7 章も同じ。**
3. **5.7 の後に、TF を書く**（端末 D。ROS は使わない）。まず、書かずに見る:

```bash
ls $D/s8_extrinsics.log
python3 -u tools/camera_extrinsics_run.py $D/id0.csv 2>&1 | tee -i $D/s8_extrinsics.log; rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -ia $D/s8_extrinsics.log
```

   - `result: accepted`、`exit=0` が合格。`--joint-offset` は付けない（meta に記録された補正を、二重に数える）。`exit=2` は何も書かれない。
   - `rows used` が 6 以上、`RMS` が 5 mm 以下、`largest leave-out error` が 8 mm 以下、`scale` が 0.95〜1.05、`smallest` の広がりが 25 mm 以上。
4. 合格したら、書く。リポジトリにある古いファイルを置き換えるので、`--force` が要る:

```bash
python3 -u tools/camera_extrinsics_run.py $D/id0.csv --write --force 2>&1 | tee -ia $D/s8_extrinsics.log
```

   `written: …/camera_extrinsics.yaml and …/camera_extrinsics.yaml.meta.yaml` が出る。**`git status --short` に、`M src/so_arm101_camera/config/camera_extrinsics.yaml` と `M …meta.yaml` が出る。** 次に 2.1 を使う前に、この変更を `git stash` か commit で片付ける。
5. **使うとき**は、B の launch を止め（0 章の止め方）、`publish_extrinsics_tf:=true`（既定）で起動し直す:

```bash
ls $D/b_camera_launch_tf.log
ros2 launch so_arm101_camera camera.launch.py use_apriltag:=true 2>&1 | tee -i $D/b_camera_launch_tf.log
```

   確かめ（別の端末）:

```bash
timeout 10 ros2 run tf2_ros tf2_echo base_link camera_link 2>&1 | head -20
```

   `Translation` が、書いた値（`$D/s8_extrinsics.log` の `translation_m`）と同じになる。

### 8.3 この章でやらないこと

- `zero_offset_deg` の変更・反映（0 章のとおり、会場では反映しない）。
- 5.7 の fit の値の反映（`--joint-offset` で、あとから補正を足すことも）。
