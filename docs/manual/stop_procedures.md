# 止め方の手順（実機。腕のある launch と、動かす道具）

読み手: 会場や家で、実機を止める人。**この文書は、各手順書に散らばっていた「止め方」を 1 か所に集めた要約**で、出典（ファイルと節の名前）を節の最後に付けた。元の手順書と食い違うときは、この文書を正とする（食い違いの決め方は 6 章）。

基準: ROS の launch は `/opt/ros/humble`（ros-humble-launch 1.0.16-1jammy.20261031.121509）。`docs/records/` は凍結なので、凍結した記録のログだけは行で引いてよい（3 章の実機の例）。それ以外は、節の名前・定数の名前で引く。

## 0. 緊急時に、1 画面で読む表

**まず、腕を支える。** 腕が落ちるのは、トルクが切れたとき（launch を止めたとき、AC アダプタを抜いたとき）。腕は非力で、手で押さえ込める。

**止め方は、どの行も同じ順**: ① **腕を支えて、launch の端末で Ctrl-C を 1 回**。② launch が応じないとき、または止めても腕が固いまま（トルクが抜けない）なら、**AC アダプタ（12 V）を抜く**（最後の手段。1 回だけ）。止める前に、片手で腕を支え、もう片手を AC アダプタの近くに置く。

| 今の状況 | 何が起きているか | やること |
|---|---|---|
| 確認の画面（`Start from this state?`、`Send this trajectory?`） | 何も送っていない。腕は動いていない | `n` と Enter、または Ctrl-C。`y`（または `yes`）と Enter 以外は、何も送らずに終わる（Enter だけも「しない」）。時間切れは無いので、答えるまで待つ |
| 計画の最中（確認の後、送る前） | 何も動いていない | 道具で Ctrl-C |
| **腕が動いている最中**（道具が送った後） | **道具（`ik_move_run.py` など）の Ctrl-C は腕を止めない。** 送った軌道は最後まで進む（終了コード 130）。RViz の Execute の後も同じ | **腕を支えて、launch の端末で Ctrl-C を 1 回**（腕が落ちる）。launch が応じない、または止めても腕が固いままなら、AC アダプタを抜く |
| 腕が止まらない、床・体・物に向かう | 異常 | **腕を支えて、launch の端末で Ctrl-C を 1 回。** 応じない、または止めても腕が固いままなら、AC アダプタを抜く |
| 異音・焦げた匂い・煙・触れない熱さ | 異常 | **腕を支えて、launch の端末で Ctrl-C を 1 回。** 応じない、または止めても腕が固いままなら、AC アダプタを抜く |
| ログに `COMMUNICATION LOST` | 通信が切れた。**ソフトからトルクを OFF にできない**（launch を止めても、腕が固いままのことがある） | **腕を支えて、launch の端末で Ctrl-C を 1 回。** 応じない、または止めても腕が固いままなら、AC アダプタを抜く。USB をつなぎ直して、起動し直す |
| ログに `FAULT:`（`commands were invalid`・保護エラー・電源断のリセット） | 送信は止まっている | 腕を支えて、launch の端末で Ctrl-C を 1 回。原因を報告（戻し方は 5.5 章） |
| ログに `read failed`・`step limit`・`clamp: '`（グリッパーの `ramping toward it` は除く。トルク ON の直後から、最初に腕を動かす（RViz で T へ）までに出る `clamp: 'elbow_flex'` の WARN は除く。腕を動かした後も出続ける、またはほかの関節で出たら、今までどおり止める）、異音、予想しない動き | 異常。`clamp: '` は elbow_flex の指令が範囲を超えた印 | その場で止めて、腕を支えて、launch の端末で Ctrl-C を 1 回。原因を報告してから再開する |
| launch を止めた後（Ctrl-C を 1 回）、ログに `[deactivate] torque OFF and Lock=1 confirmed (read back) on all joints` が出ない（`could NOT confirm Lock=1` の ERROR が出た場合も含む） | トルクが ON のまま残っているかもしれない（腕が固いまま） | **腕を支えたまま、AC アダプタを抜く。** 時間で決めない。**ログの行で決める**。2 回目の Ctrl-C は打たない（3 章） |
| 普通に終えるとき | 折りたたみ姿勢へ自動で戻る道具は無い（5 章） | **腕を支えて、launch の端末で Ctrl-C を 1 回**（そのままの姿勢で止める） |
| 止めた後 | | `ps` で残りが無いことを確かめる（4 章） |

- **終了コード**: 道具の Ctrl-C は 130。ほかの終了コードは `docs/reference/exit_codes.md`。
- **してはいけないこと**: `kill -9`・`pkill`・`killall`・端末を閉じる・PC の電源を切る（4 章）。2 回目の Ctrl-C。
- Claude Code が作業するときの決まり: CLAUDE.md の「実機（サーボ）を動かすコマンドは実行しない」「起動したものを止めた後は、ps と ros2 node list --no-daemon」「pkill や killall など、名前・パターンでプロセスを止めない」に従う。

## 1. 道具の Ctrl-C と、確認の画面

**人が取れる操作**

- 確認の画面（`[y/N]`）では、`n` と Enter、Enter だけ、または Ctrl-C で、何も送らずに終わる。`y` か `yes` と Enter だけが「する」。腕は動いていない。
- 計画の最中の Ctrl-C も、何も送らずに終わる（終了コード 130）。
- **送った後の Ctrl-C は、どの道具も何も取り消さない**（`ik_move_run.py`・`camera_auto_run.py` など）。道具は終わるが、進行中のゴールは軌道の最後まで進む。RViz の Execute の後も同じ。腕を止めたいときは、2 章に進む。
- 記録の道具（`camera_record_run`・`zero_offset_record_run`）は、何も送らない。Ctrl-C は `interrupted: nothing was sent by this tool`、終了コード 130。

**出典**: `docs/manual/large_move_real_check.md` の「止め方」（モックで確かめた事実。16.6 の d）、`docs/records/camera_c2_real_check.md` の「止め方」、`docs/records/zero_offset_calib_real_check.md` の「止め方と中止の基準」。`tools/ik_move_run.py`・`tools/diff_mode_run.py` の冒頭のコメントも同じ内容（向け直しは別コミット）。

Claude Code の決まり: CLAUDE.md の「実機（サーボ）を動かすコマンドは実行しない」に従う（実機を動かすコマンドは、Claude Code は実行しない）。

## 2. launch を止める（腕のトルクが OFF になる。腕が落ちる）

**人が取れる操作**

1. **腕を支える。** 止める前に支える（Ctrl-C でトルクが OFF になり、腕は落ちる）。折りたたみ姿勢へ戻す必要は無い（5 章）。もう片手は AC アダプタの近く。
2. launch の端末で、**Ctrl-C を 1 回だけ**。終わるまで待つ（launch は、10 秒でノードを強制終了する。3 章）。
3. ログに、次の 2 行が出ることを確かめる:
   - `[deactivate] torque OFF and Lock=1 confirmed (read back) on all joints`
   - `deactivated. reads=…`
   無ければ（または `could NOT confirm Lock=1` の ERROR が出たら）、**腕を支えたまま、AC アダプタを抜く**。判断は、時間ではなく、この行の有無で決める。launch が Ctrl-C に応じないときも同じ。
   実際の文言は、`[deactivate] torque OFF and Lock=1 confirmed (read back) on all joints`（`[deactivate]` は呼び出し側が付ける）と、`deactivated. reads=…`。確認できなかったときは、`could NOT confirm Lock=1` の ERROR。（出典のファイル:行は `docs/inventory.md` の「止め方の手順書: 出典の行の移動」。）
4. カメラの launch（端末 B）は、Ctrl-C を 1 回。腕は落ちない。止まったかは、4 章の `ps` で確かめる。残っていれば、報告して指示を待つ（パターンで止めない）。
5. 4 章の確認をする。

**終了時の `move_group`・`rviz2` の exit code -11 は既知**（無視してよい）。`ros2_control_node` が -11 で終わった場合は、3 の 2 行が出ているかで判断する（出ていれば、ハードウェアの `deactivate` は終わっている。`docs/records/servo_real_check.md` の「停止したあとの確認」 のモックの調査）。

**出典**: `docs/manual/vr_follow_quickstart.md` の「7. 停止の手順」（7 章の 1〜3）、`docs/manual/camera_c4_s5_real_check.md`（削除済み。c674765 から取り出せる） の「段 8. 停止」（段 8 の 1〜4）、`docs/manual/feetech_write_check.md` の「共通の約束」の項目 1、`docs/records/gripper_stage1_real_check.md` の「7. 止め方」、共通の止める条件（`read failed`・`step limit`・`clamp: '`・異音）は `docs/records/zero_offset_apply_real_check.md` の「共通の止める条件」・`docs/records/camera_c4_real_check.md` の「共通の止める条件」・`docs/records/p6_real_check.md` の「共通の止める条件」。

Claude Code の決まり: CLAUDE.md の「起動したものを止めた後は…」「名前・パターンでプロセスを止めない」に従う。

## 3. 2 回目の Ctrl-C を打たない理由（ソースで確かめた事実）

`/opt/ros/humble/lib/python3.10/site-packages/launch/` のソースで確かめたこと（`ros2 launch` で起動した launch に限る）:

1. **1 回目の Ctrl-C で、launch は終了の手順に入る。** ros-humble-launch の `launch_service.py`（`_on_sigint` が `_shutdown` を呼ぶ）。
2. **2 回目の Ctrl-C は、launch が無視する。** ログに `user interrupted with ctrl-c (SIGINT) again, ignoring...` と出るだけで、何も送らない（ros-humble-launch の `launch_service.py`）。つまり、2 回目を打っても launch は何も早くならない。
3. **launch は、自分から子プロセスへ SIGINT を送らない。** 端末で打った Ctrl-C のとき、`send_sigint=not due_to_sigint or context.noninteractive` が偽になるため（ros-humble-launch の `actions/execute_local.py`）。子プロセス（`ros2_control_node` など）は、端末が配る SIGINT を直接受ける。
4. **終了の手順に入った時から、タイマーが動く。** 既定で 5 秒後に SIGTERM、その 5 秒後（合計 10 秒）に **SIGKILL** をノードへ送る（ros-humble-launch の `actions/execute_local.py`。既定値、タイマーの開始、SIGKILL の送信）。`bringup.launch.py` の `ros2_control_node` は、この既定のままで（`sigterm_timeout`・`sigkill_timeout` の指定は `src/so_arm101_*/launch/` に無い）、**10 秒以内に終わらなければ、SIGKILL で強制終了される**。SIGKILL は捕捉も無視もできないので、10 秒の時点では、ノードのプロセスは消えている（OS の一般的な動作。実機で 10 秒の側は観察していない）。強制終了された場合、ハードウェアの `deactivate`（トルク OFF の読み戻し）が終わらないことがある。
5. **実機の例（1 回）**: `~/so_arm101_check/c4_s5_20261125/a_arm_launch.log`。`ros2_control_node` が SIGINT を受けた行（`:1099`、`signal_handler(SIGINT/SIGTERM)`）から、`[deactivate] torque OFF and Lock=1 confirmed (read back) on all joints` の行（`:1113`）まで、**約 12.5 ms**（`:1099` の時刻 1795613306.807001 と `:1113` の 1795613306.819482 の差）。時刻は epoch 秒（UTC に直すと 2026-11-25 13:28:26。JST では 22:28:26）。launch の `user interrupted with ctrl-c (SIGINT)` の行（`:1097`）には時刻が付いていないので、起点は `:1099` にした。

そのため、**AC アダプタを抜くかどうかは、時間ではなく、ログの行で決める**。launch を止めた後に `[deactivate] torque OFF and Lock=1 confirmed` の行が出なければ、**腕を支えたまま、AC アダプタを抜く**。10 秒待つ必要はない（10 秒の時点では、プロセスは消えているので、待っても行は増えない）。

**未確認**:
- 2 回目の Ctrl-C を端末で打つと、端末は、子プロセスにもう一度 SIGINT を配る（一般的な端末の動作。launch のソースには書かれていない）。ノードがそれをどう扱うかは、確かめていない。**そのため、2 回目は打たない**（食い違い 1。6 章）。
- `deactivate` の所要時間は、上の 1 回（約 12.5 ms）の例だけ。ほかの回・ほかの起動のログは見ていない。

## 4. 止めた後の確認（ps を正とする）

**人が取れる操作**（端末 D。`--no-daemon` を付ける。ros2 daemon には触らない）:

```bash
ps aux | grep -E "ros2_control_node|move_group|robot_state_pub|rviz2|controller_manager/spawner|static_transform_publisher|ik_move_run|diff_mode_run|send_joint_delta|vr_follow|camera_auto_run|apriltag|realsense" | grep -v -E "grep|gvfsd"
ros2 node list --no-daemon
```

| 見るもの | 期待 | 違うとき |
|---|---|---|
| `ps` | 空 | 残りがある: **パターンで止めない。** 報告して指示を待つ（自分で起動したものを止めるのは、控えた PID に `kill -INT` だけ） |
| `ros2 node list --no-daemon` | 空 | **ps が空で、こちらにだけ残る**: 数秒待って、もう一度。それでも残るなら、**プロセスは止まっているので腕は安全**。残りの名前を記録して報告する。**`ps` が空なら、次の launch を起動してよい。** 起動した後に `ros2 node list --no-daemon` で、**同じ名前のノードが重複していない**ことを確かめる。重複していたら、止めて報告する。ros2 daemon の stop・start はしない |

**この式の作り方**（`grep` して取った実行ファイル名。節の名前で引く）: `src/so_arm101_bringup/launch/bringup.launch.py` の `robot_state_publisher`・`ros2_control_node`、`src/so_arm101_moveit_config/launch/` の `move_group`、`bringup.launch.py` の controller spawner（`spawn_controllers.launch.py`）と `moveit_rviz.launch.py` 経由の `rviz2`（この 2 つの実行ファイル名は、リポジトリの launch には直に書かれていない。MoveIt の標準の launch が起動する。名前は `servo_real_check.md` の「共通の約束」の項目 8 などの旧い式から採った）、`src/so_arm101_camera/launch/` の `apriltag_node`・`static_transform_publisher`・`realsense`、`src/so_arm101_ik/launch/` の `vr_follow`、`tools/` の `ik_move_run`・`diff_mode_run`・`send_joint_delta`・`camera_auto_run`。`servo_node_main` は、Servo が削除済みなので入れない。**`spawner` は `controller_manager/spawner` と書く**（`spawner` だけだと、無関係のプロセスにも一致する。`missioncenter-spawner`（Flatpak のシステムモニタ）、`gvfsd-… --spawner`）。モックの launch の起動中に `ps` で見た実際の行は `/usr/bin/python3 /opt/ros/humble/lib/controller_manager/spawner arm_controller --ros-args …`（`gripper_controller`・`joint_state_broadcaster` も同じ形）。この式は、この 3 行に一致し、`missioncenter-spawner` と `gvfsd` の行には一致しない（2026-11-27 に確かめた）。**spawner は、コントローラを有効にした後、数秒で終わる**ので、止めた後に残っていれば異常である。**この式は、残りを探すだけで、止めるのには使わない。**

**kill を使わない理由**:
- `pkill`・`killall`: 自分が起動していないプロセス（ほかの人の launch、ros2 daemon）まで止める。実機の launch を止めると、トルクが切れて腕が落ちる。
- `kill -9`: 終了時の処理（トルク OFF の確認）が走らず、トルクが ON のまま残る。端末を閉じる・PC の電源を切るも同じ。
- 止めてよいのは、**自分で起動したプロセスを、控えた PID で `kill -INT` する**ことだけ。

**出典**: `docs/manual/vr_follow_quickstart.md` の「7. 停止の手順」（7 章の 4。kill の理由は 205）、`docs/manual/camera_c4_s5_real_check.md`（削除済み。c674765 から取り出せる） の「段 8. 停止」の項目 4、`docs/manual/feetech_write_check.md` の「共通の約束」の項目 2・「共通の約束」の項目 8、`docs/manual/calibration_new_arm_remote.md` の「8. 読み取り専用で起動 → [diag] の確認 → 停止」。

Claude Code の決まり: CLAUDE.md の「起動したものを止めた後は、ps と ros2 node list --no-daemon」「名前・パターンでプロセスを止めない」に従う。

## 5. 作業を普通に終えるとき（折りたたみ姿勢へ戻す段は入れない）

**人が取れる操作**: 腕を支えて、2 章の手順で止める。そのままの姿勢で止める。手で腕を戻す段は入れない（手間を少なくする方針）。

**自動で折りたたみ姿勢へ戻る道具・引数は、今は無い**（この表を書いた時点）:

| 道具 | 自動で戻る動作 | 出典 |
|---|---|---|
| `tools/ik_move_run.py` | 無し。`--goal`・`--offset`・`--joints-deg` で指定した 1 回の移動だけ。折りたたみ姿勢からは `START_FLOOR_MEASURED` で拒否される（`camera_c4_s5_real_check.md`（削除済み。c674765 から取り出せる） の「1.2 そのほか」の項目 2） | `ik_move_run.py`（終了時の処理） |
| `tools/diff_mode_run.py` | 無し | `diff_mode_run.py`（終了時の処理） |
| `tools/send_joint_delta.py` | 無し（1 関節の差分だけ） | `send_joint_delta.py`（引数の上限） |
| `vr_follow`（ノード） | 無し。クラッチを離すと止まり、JTC が最後の点を保持する | `vr_follow_quickstart.md` の「6. 状態と止まる条件、再開」 |
| `tools/camera_auto_run.py` | **折りたたみ姿勢へは戻らない。** `coarse` は T へ戻る、`auto` は出発の姿勢（home。S5 では R）へ戻る。どちらも終わった後の姿勢で止まる | `camera_auto_run.py` の冒頭の説明、`auto_session.py` |
| 校正の道具（`so_arm101_calib`・`zero_offset_record_run`・`camera_record_run`） | 腕を動かさない（読み取り専用）。トルク OFF のまま、人が腕を動かす | `src/so_arm101_calibration/`・`tools/` を `send_goal`・`create_publisher` で grep して、見つからなかった |

**書き込みモード（`feetech_write_check.md`）の W4 は例外**: 開いた姿勢のまま Ctrl-C すると腕が落ちるので、戻す先と手順は、その手順書の「W4. MoveIt（RViz）から」の「止め方」の項に従う。この文書の方針（戻す段を入れない）は、**通常の作業の終わり**に当てはまり、W4 の試験の手順には当てはめない。

**出典の欄: 採らなかったもの**: `docs/records/p6_real_check.md` の「5. 終わり」の項目 1 と `docs/manual/feetech_write_check.md` の「W4. MoveIt」 の「手で（または `send_joint_delta.py` で）折りたたみ姿勢へ戻してから止める」は、手間を少なくする方針で、この文書には採らない（W4 の例外を除く）。

## 5.5 サーボの保護が入ったとき（見え方と戻し方）

- **見え方（グリッパーの電流・過負荷。書き込みモード）**: `WARN servo ERR tolerated on joint 'gripper' id=6: 0x20 (overload); … The servo protection is active and the arm keeps running; release the grip soon` が 5 秒に 1 回。FAULT にはならず、6 関節の読みと送信は続く（コード: `sts3215_system.hpp` の `kGripperToleratedError`＝0x28 と、`sts3215_system.cpp` の `read` 中の WARN。2026-11-24 の実機の記録で、FAULT なし・`read failed` なしを確かめた）。保持中の load が 20 % に落ちて 0x20 が出るのも、この保護と解釈している（[gripper_monitor.md](gripper_monitor.md) の「保持中の load と EEPROM の保護」。データシートでは未確認）。
- **FAULT になる場合（コードの読み）**: gripper の電流・過負荷**以外**のビット（電圧・センサ・温度・角度）や、gripper 以外の関節の ERR は、書き込みモードで `FAULT: servo protection error while reading: …` になる。送信が止まり、**トルクは入ったまま**で、同じプロセスでは再開しない（`Restart the launch (process) to recover.`。再度 activate しても `refusing to activate` で拒否する）。読み取り専用では、gripper の ERR も読みの失敗（`read failed`）になる。
- **戻し方**（上から順に。下へ進むのは、上で戻らないとき）:
  1. **負荷を外す**: つかんでいる物を離す（`/gripper/command` で開く）。腕の異常なら、腕を支える。グリッパーの ERR は、開く、または自然に止まった（2026-11-24 の記録: 木片で 約 0.1 秒・約 5.7 秒、スポンジは開くまで約 85 秒続いた）。**確かめた**（グリッパーの ERR のみ）。
  2. **launch を Ctrl-C で止めて、起動し直す**（腕を支えてから。0 章・2 章）。起動のたびに、ドライバは `Torque_Enable=1` を書いて読み戻す（`sts3215_system.cpp` の activate の「6. Torque_Enable=1」）ので、保護で外れたトルクは、再起動で書き直される**はず**（**コードからの推測。保護で実際に外れたトルクが戻ることは、実機で確かめていない**）。FAULT の後は、この方法だけ（上のとおり）。
  3. **AC アダプタを抜いて、入れ直す**: 上で戻らないとき（**未確認**。サーボの電源を入れ直す操作で、0 章・2 章の「AC アダプタを抜く」と同じ。保護の解除として確かめたことはない）。
- **保護の設定値（EEPROM の Overload_Torque・Protective_Torque・Protection_Time など）は変えない**。LeRobot が書いた値で、このリポジトリは変えない（[gripper_monitor.md](gripper_monitor.md) の「保持中の load と EEPROM の保護」）。

## 6. 出典と、手順書どうしの食い違いの決め方

### 6.1 食い違い

| 項目 | 食い違い | 決め方 | 理由・出典 |
|---|---|---|---|
| 1. 2 回目の Ctrl-C | `camera_real_check.md` の「止め方」（腕が無い時期）は「10 秒待っても止まらないときだけ」。`camera_c2_real_check.md` の「止め方」・`camera_c4_s5_real_check.md`（削除済み。c674765 から取り出せる） の「段 8. 停止」の項目 4 は「10 秒待って止まらなければ報告」 | **打たない。12 V を切るかは、時間ではなく `[deactivate]` の行の有無で決める**（行が無ければ、腕を支えたまま 12 V を切る） | 3 章（ソースで確かめた事実と、未確認の事項） |
| 2. 12 V を切る（AC アダプタを抜く）条件 | `servo_real_check.md` の「止め方の表」 の (a)〜(d) は「S1〜S4 が効かないとき」が前提。`gripper_stage1_real_check.md` の「7. 止め方」 は「FAULT のとき切る」 | **どの行も同じ順**（0 章）: 腕を支えて launch を Ctrl-C。launch が応じないとき、または止めても腕が固いまま（トルクが抜けない）なら、AC アダプタを抜く（`COMMUNICATION LOST`・異音・床や体に向かう動き・`[deactivate]` の 2 行が無いときも同じ。腕は非力で、手で押さえ込める）。`FAULT: commands were invalid`・保護エラー・電源断のリセットは、支えて Ctrl-C を 1 回 | `servo_real_check.md` の「止め方の表」、`feetech_write_check.md` の「共通の約束」の項目 3・「ログの読み方」。通信が切れると、ソフトからトルクを OFF にできない |
| 3. node list にだけ残る | `servo_real_check.md` の「共通の約束」の項目 8（「daemon の古い一覧（既知）」）、`feetech_write_check.md` の「共通の約束」の項目 8（`ros2 daemon stop; start`）、`vr_follow_quickstart.md` の「7. 停止の手順」・`camera_c4_s5_real_check.md`（削除済み。c674765 から取り出せる） の「段 8. 停止」（数秒待って再確認） | **ps を正とする。** ps が空なら次の launch を起動してよい。起動後に node list で同名の重複が無いことを確かめる（4 章） | CLAUDE.md の「起動したものを止めた後は…」（ros2 daemon には触らない）。`feetech_write_check.md` の「共通の約束」の項目 8 の `daemon stop; start` は、CLAUDE.md の「ros2 daemon には触らない」と衝突する。直す案は inventory に書いた |
| 4. kill を使わない理由 | `vr_follow_quickstart.md` の「7. 停止の手順」 にだけ、理由がある | 4 章に、理由を 1 か所に集めた | CLAUDE.md の「名前・パターンでプロセスを止めない」 |
| 5. ps の式 | 手順書ごとにプロセス名が違う | 4 章の 1 本の式 | `vr_follow_quickstart.md` の「7. 停止の手順」、`camera_c4_s5_real_check.md`（削除済み。c674765 から取り出せる） の「段 8. 停止」、`servo_real_check.md` の「共通の約束」の項目 8、`feetech_write_check.md` の「共通の約束」の項目 8、`calibration_new_arm_remote.md` の「8. 読み取り専用で起動 → [diag] の確認 → 停止」（全部の和から `servo_node_main` を除く） |

### 6.2 集めなかったもの

- **Servo の止め方（`servo_real_check.md` の「止め方の表」 の S1〜S4）**: Servo は削除済みで、今の系の道具が使わない（`camera_c2_real_check.md` の「止め方」）。`pause_servo`・JTC への手動の切り替え・`servo_node_main` の kill は、この文書に入れない。
- `servo_real_check.md` の 「R3. 停止の確認」・「W2」・「W4. 停止の試験」・「W5」、終了時の segfault の調査（「停止したあとの確認」）: Servo 固有。
- `camera_c4_s5_real_check.md`（削除済み。c674765 から取り出せる）の「3. 止まったときの表」にあたる、段ごとの次にすることは、`venue_quickstart.md` の 6 章の表に引き継いだ。
- `camera_c4_relative_real_check.md` の「3. 止める条件」の「止める条件（まとめ）」: 段ごとの次にすること。段に固有なので、元の手順書に残す。
- `p6_real_check.md` の「共通の止める条件」 の `HOLD_RANGE`・`BLOCKED`・`BUSY`・偽入力の ±30 mm: p6 の段に固有。
- 終了コード一覧: 後で作る `docs/reference/` へ。

### 6.3 古い番号との対応

古い番号は、この文書では使わない。節の名前で呼ぶ。

| 古い番号 | 出典 | この文書の節 |
|---|---|---|
| S1・S2・S3・S4 | `servo_real_check.md` の「止め方の表」 | 集めない（Servo は削除済み。6.2） |
| S5（launch を Ctrl-C） | `servo_real_check.md` の「止め方の表」、`large_move_real_check.md` の「止め方」 ほか | 2 章「launch を止める」 |
| S6（12 V を切る） | `servo_real_check.md` の「止め方の表」 ほか | 0 章の表、6.1 の項目 2 |
| `tools/ik_move_run.py` の冒頭のコメントの「止め方 S5・S6」 | | 2 章・0 章 |
| `tools/diff_mode_run.py` の冒頭のコメントの「止め方 S1〜S6」 | | 2 章・0 章（S1〜S4 は無い） |

注意: `camera_c4_s5_real_check.md`（削除済み。c674765 から取り出せる） の「S5」は、止め方の番号ではなく、2026-11-25 のセッションの名前。

### 6.4 未確認

- 3 章の未確認の事項: 2 回目の Ctrl-C のときの子プロセスの動き。`deactivate` の所要時間は 1 回の例（約 12.5 ms）だけで、ほかの回は見ていない。
- `calibration_new_arm_remote.md` の「8. 読み取り専用で起動 → [diag] の確認 → 停止」 の確認は `ros2 node list`（`--no-daemon` が無い）。直す候補。
