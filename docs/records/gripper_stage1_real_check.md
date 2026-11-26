# グリッパーの段 1 の実機の確認の手順書（gripper_stage1_real_check）

対象: こちらの腕（開発用）。**ユーザーが行う。** 2026-11-24 に行い、すべて合格（結果は `docs/inventory.md` の「グリッパーの段 1」）。この手順書は、その結果を受けて直した。実装は `so_arm101_hardware`（`Sts3215Bus::set_tolerated_error`、`Sts3215System`）。範囲と試験は `docs/inventory.md` の「グリッパーの段 1」。

## 0. 確認の目的と、約束

目的: gripper が電流・過負荷の保護（ERR 0x08・0x20）を立てても、**FAULT で全体が止まらず、6 関節の読みと送信が続く**ことを、実機で確かめる。

**約束（必ず守る）**

- **dry-run と実行は別のコマンド**。腕を動かすコマンドは、先に `--dry-run` を見てから、別に実行する。
- **腕を支える**。トルク ON の腕は、止めるとき（Ctrl-C）に力が抜けて落ちる。
- **12 V の電源の近くに、片手を置く**。
- **硬いものを掴んだまま、長く置かない。** 木片は**最長 10 秒**まで（この手順は、温度を読まないため。30 秒などは、負荷の監視（段 2）の後）。
- 異常（下の「止める条件」）が出たら、その場で止めて、記録して、報告する。

## 1. 準備

```bash
mkdir -p $HOME/so_arm101_check/gripper_stage1_<日付>
D=$HOME/so_arm101_check/gripper_stage1_<日付>      # 以下の $D
```

ビルドと source（端末ごと）:

```bash
cd ~/ros2_so-arm101
source /opt/ros/humble/setup.bash
colcon build --packages-select so_arm101_hardware
source install/setup.bash
```

物: 柔らかいもの（スポンジなど）、木片（手で握れる大きさ。グリッパーの口に入る幅）。

## 2. 起動（端末 A。ログを保存する）

腕を折りたたみ姿勢にして支える。`tee -i` は Ctrl-C で止まらずに最後まで保存する。

```bash
cd ~/ros2_so-arm101
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch so_arm101_bringup bringup.launch.py mock:=false read_only:=false torque_limit:=500 2>&1 | tee -i $D/g1_launch.log
```

- `calibration_file:=` は、この腕では省略できる（リポジトリの yaml）。引数のパスに `~` を使わない。
- 起動の直後、ログに次の行が出ることを確かめる（**これが出ないと、許容は働いていない**）:

```bash
grep -a "tolerating servo ERR" $D/g1_launch.log
```

  期待: `tolerating servo ERR bits 0x28 (current+overload) on joint 'gripper' id=6 (kind LinearPercent)`。
- `vr_follow` は起動しない。

## 3. 作業姿勢 T へ移す（端末 B）

作業姿勢 T = 関節 0, −22, 30, 83, 0 度。**腕を支える。** 各段で先に `--dry-run` を見て、拒否されなければ別に実行する（`docs/manual/vr_follow_quickstart.md` の「作業姿勢への移り方」と同じ）。

```bash
cd ~/ros2_so-arm101
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 -u tools/ik_move_run.py --dry-run --joints-deg 0 -55 60 40 0
python3 -u tools/ik_move_run.py --joints-deg 0 -55 60 40 0
python3 -u tools/ik_move_run.py --dry-run --joints-deg 0 -22 30 83 0
python3 -u tools/ik_move_run.py --joints-deg 0 -22 30 83 0
```

結果は `REACHED`。**dry-run が拒否したら、実行しない。**

- **出発点の先端 z が 0.045 m 未満だと、1 段目の dry-run が `START_FLOOR_MEASURED` で拒否される**（2026-11-24 は z = 0.0405 m。出発点の折りたたみ方で変わる）。そのときは、`docs/records/p6_real_check.md` の対処どおり、**ik_move を使わず、RViz で T へ行く**（`docs/records/zero_offset_apply_real_check.md` の段 c の「T へ」の設定。**elbow_flex は +91° より上にしない**）。腕を支える。
- T に着いたら、**コマンド A**（`docs/records/servo_real_check.md` の「止まっていることの確認」。位置を 0.6 秒あけて 2 回読み、5 関節の差が 0.003 rad 以内）で `STOPPED` を確かめてから、グリッパーを動かす。
- 着いた後の読みと T の目標の差の目安（2026-11-24 の実績）: elbow_flex が最大 +0.0208 rad、ほかは 0.0125 rad 以内。**0.04 rad を超えたら、止めて報告。**

## 4. グリッパーを動かすコマンド（端末 B）

GripperCommand のアクション（`/gripper_controller/gripper_cmd`）。位置は rad で、**全開 1.0、全閉 0.05**（`docs/manual/vr_follow_quickstart.md` の 4 章）。`max_effort` は、Humble のコントローラでは使われない（0.0 のまま）。

```bash
# 開く
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 1.0, max_effort: 0.0}}"
# 閉じる
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.05, max_effort: 0.0}}"
```

- `send_goal` に `--no-daemon` の引数は無い（このコマンドは daemon を使わない）。
- 閉じるコマンドは、**物に当たって止まっても、目標は 0.05 のまま**。木片では、止まりの判定で `ABORTED`（`stalled: true`、位置は約 0.16）と結果が返った（2026-11-24 の回 2・3）。返らないことがある（柔らかいもの。止まりの判定にかからず押し続けた見込み）。**閉じる `send_goal` を Ctrl-C で止めない**（ゴールのキャンセルの扱いは確かめていない）。閉じるは**後ろ（`&`）へ回し**、開くを別に送る（下の 5 章）。
- **手で秒数を数えない。** 1 回目（スポンジ）は、閉じてから開くまでの操作に間があき、保護の ERR が約 85 秒続いた。5 章の 1 回のコマンド列で、時間を決める。
- グリッパーの目標は階段で、ドライバが 1 周期の上限で追う。ログに `step limit: 'gripper' … ramping toward it` の WARN が出てよい。

## 5. 段の手順（柔らかいもの → 木片）

各回の**前**に、ログの行数を控える（`wc -l $D/g1_launch.log`。この数を `<N>` とする）。各回で、次の 3 つを行う。

1. **前**: `/joint_states` の位置を 1 回読む（NaN が無いこと、gripper の値）。
   ```bash
   ros2 topic echo --no-daemon --once --field position /joint_states > $D/g1_state_<回>_before.txt
   ```
2. **閉じる → 掴んでいる間に読む → 開く、を 1 回のコマンド列で行う。** 秒数を決めて、端末 B に貼る（回 2 は `N_HOLD=4`、回 3 は `N_HOLD=10`、回 1 は `N_HOLD=3`。**それより長くしない**）。閉じるの `send_goal` は後ろ（`&`）へ回し、**Ctrl-C で止めない**:
   ```bash
   N_HOLD=4   # 回 2。回 3 は 10、回 1 は 3
   R=2        # 回の番号
   ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.05, max_effort: 0.0}}" > $D/g1_close_$R.txt 2>&1 &
   sleep 1.5
   timeout 2 ros2 topic echo --no-daemon --once --field position /joint_states > $D/g1_state_${R}_during.txt 2>&1
   sleep $((N_HOLD - 2))   # 掴んでいる時間は、およそ N_HOLD 秒（読みの時間を含む）
   ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 1.0, max_effort: 0.0}}" > $D/g1_open_$R.txt 2>&1
   wait
   ```
   - 閉じるの結果（`g1_close_<回>.txt`）に `ABORTED`・`stalled: true` が出てよい（木片。位置は約 0.16）。開くの結果は `SUCCEEDED`・`reached_goal: true` が期待。
   - 掴んでいる間の読み（`during`）が NaN でなく、6 関節の値が出ること。
3. **後**: 開いた後に、もう一度 `/joint_states` の位置を読む（`g1_state_<回>_after.txt`）。

| 回 | 物 | 掴む時間 | 進む条件 |
|---|---|---|---|
| 1 | 柔らかいもの | 数秒（下の 1 回のコマンド列で時間を決める） | **FAULT が出ない**。許容の WARN は、**出てもよい**（柔らかいものでも、閉じる目標 0.05 が接触の位置より奥なら、サーボは保護（過負荷）に入る。2026-11-24 の実績） |
| 2 | 木片 | **5 秒以内** | 下の「各回の確認」がすべて合格 |
| 3 | 木片 | **10 秒まで**（それより長くしない） | 同上 |

- 回 2 から先は、**問題が無ければ**進む。問題があれば、そこで止めて記録する。
- 回と回の間は、グリッパーを開いたまま 1 分以上あける（サーボを冷ます。温度は読まない）。**掴んだ時間が長かった回（保護の ERR が数十秒続いた回など）の後は、1 分より長く待ち、gripper のサーボに指で触れて、熱くないことを確かめる**（`docs/records/servo_real_check.md` の止める条件 (b)「触れない熱さ」）。熱ければ次へ進まず、冷めるまで待つ。

## 6. 各回の確認（ログから）

各回の後、保存したログから、**その回の前に控えた行数 `<N>` の次の行から**抜き出す（`-a` を付ける。`tail -n +<N+1>` は N + 1 行目から）:

```bash
tail -n +<N+1> $D/g1_launch.log | grep -a -E "FAULT:|COMMUNICATION LOST|servo ERR tolerated|tolerating servo ERR|read failed|read recovered|Torque_Enable|powered off or reset|step limit"
```

（例: 控えた行数が 245 なら `tail -n +246`。`step limit` は、gripper の目標の段差で出てよい WARN。）全体を見るときは、`<N>` の指定をやめて `$D/g1_launch.log` をそのまま grep する。

| 確かめること | 期待 | 違ったとき |
|---|---|---|
| `FAULT:` の行 | **出ない** | 出たら止める。行をそのまま記録する |
| 許容した ERR の WARN | 木片のとき `servo ERR tolerated on joint 'gripper' id=6: 0x20 (overload)`（や `0x08`、`0x28`）が **5 秒に 1 回まで**。ビットの名前と回数が出る | 柔らかいものでも出てよい（接触の位置より奥へ閉じる目標のとき）。木片で一度も出ない場合は、サーボの保護が働いていない（記録する。失敗ではない） |
| monitor の Torque_Enable の確認 | `Torque_Enable=0` や `powered off or reset` の **FAULT が出ない** | 出たら、**保護に入ったサーボ（gripper）がトルクを切った**ことになる。脱力するのはグリッパーで、**掴んだ物が落ちる**。腕の 5 関節は、トルク ON のまま最後の目標を保持する（ドライバは FAULT で Goal_Position の送信を止めるだけで、トルクは切らない。`set_fault` のログ: `Torque stays as it is`。`sts3215_system.cpp` の `set_fault` と、`write_goal_positions` の `fault_` での早期 return）。ただし、ほかのサーボが電源断・リセットで脱力した場合は、その関節が落ちる（FAULT の行の `joint <名前>` で分かる）。記録して止める |
| 6 関節の `/joint_states` | 掴んでいる間も NaN にならず、値が出る | NaN が出たら止める（読みの失敗が続いた） |
| ERR を立てた応答に位置のデータが付いているか | `read failed (…)` の行が **出ない**（特に `unexpected data length`） | 出たら、**段 1 の前提が崩れている**（サーボが ERR の応答にデータを付けない）。記録して止める。ドライバの方針の見直しが要る |
| TF の gripper_link | NaN の `TF_DENORMALIZED_QUATERNION` が出ない（RViz の腕が消えない） | 出たら止める |

## 7. 止め方

- **止めるだけなら、腕を支えてから** 端末 A で Ctrl-C。出発点（折りたたみ）へ戻す段は入れない。
- 止めた後のログの最後に、次の 2 行があること（`tolerated_err=<n>` の n と、バスのカウンタ）:
  ```bash
  grep -a -E "torque OFF and Lock=1 confirmed|deactivated\." $D/g1_launch.log
  ```
  - 木片を掴んだ回があれば、`tolerated_err=<n>` の **n は 0 より大きい**。柔らかいものだけなら 0 でよい。
  - `failed_cycles=0`、バスのカウンタ（`timeouts`・`bad_checksum`・`id_mismatch` など）は 0 が期待。
- **FAULT や COMMUNICATION LOST のとき**: **腕を支えて 12 V を切る**。USB をつなぎ直して、起動し直す（保護の FAULT は、再起動するまで解除されない）。
- 止めた後は、`ps` と `ros2 node list --no-daemon` で、起動したものが残っていないことを確かめる。

## 8. 記録の残し方

- 保存するもの: `$D/g1_launch.log`（全体）。各回の `/joint_states` の出力（`$D/g1_state_<回>_<前・中・後>.txt`）。回ごとの所見（掴んだ時間、木片の様子、異常の有無）を、`$D/g1_notes.txt` に書く。
- 抜き出す行（報告に貼る）:
  ```bash
  grep -a -E "FAULT:|COMMUNICATION LOST|servo ERR tolerated|tolerating servo ERR|read failed|read recovered|torque OFF and Lock=1|deactivated\." $D/g1_launch.log
  sha256sum $D/*
  ```
- リポジトリには入れない（`$HOME/so_arm101_check/` に置く。git 管理外）。報告を受けて、`docs/inventory.md` に結果を書く。

## 9. この手順で確かめないこと

- **温度・電流・負荷の値**: 読まない（バスの取り合いになるため、bringup が動いている間に別のツールで読む手順は無い）。段 2（負荷の監視）でまとめて扱う。
- 掴む力の制限（段 1.5）、接触での目標の戻し（段 3）。
- VR での操作。
