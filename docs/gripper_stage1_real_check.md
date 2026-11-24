# グリッパーの段 1 の実機の確認の手順書（gripper_stage1_real_check）

対象: こちらの腕（開発用）。**ユーザーが行う。** 実装は `so_arm101_hardware`（`Sts3215Bus::set_tolerated_error`、`Sts3215System`）。範囲と試験は `docs/inventory.md` の「グリッパーの段 1」。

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

作業姿勢 T = 関節 0, −22, 30, 83, 0 度。**腕を支える。** 各段で先に `--dry-run` を見て、拒否されなければ別に実行する（`docs/vr_follow_quickstart.md` の「作業姿勢への移り方」と同じ）。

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

## 4. グリッパーを動かすコマンド（端末 B）

GripperCommand のアクション（`/gripper_controller/gripper_cmd`）。位置は rad で、**全開 1.0、全閉 0.05**（`docs/vr_follow_quickstart.md` の 4 章）。`max_effort` は、Humble のコントローラでは使われない（0.0 のまま）。

```bash
# 開く
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 1.0, max_effort: 0.0}}"
# 閉じる
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.05, max_effort: 0.0}}"
```

- `send_goal` に `--no-daemon` の引数は無い（このコマンドは daemon を使わない）。
- 閉じるコマンドは、**物に当たって止まっても、目標は 0.05 のまま**で、アクションは結果を返さないことがある（Ctrl-C で止めてよい。その後すぐ、開くコマンドを実行する）。
- グリッパーの目標は階段で、ドライバが 1 周期の上限で追う。ログに `step limit: 'gripper' … ramping toward it` の WARN が出てよい。

## 5. 段の手順（柔らかいもの → 木片）

各回の前後に、**ログの行数を控える**（`wc -l $D/g1_launch.log`）。各回で、次の 3 つを行う。

1. **前**: `/joint_states` を 1 回読む（NaN が無いこと、gripper の値）。
   ```bash
   ros2 topic echo --no-daemon --once /joint_states
   ```
2. **閉じて、時間を数える**（秒数は下の各回のとおり）。**掴んでいる間**に、もう一度 `/joint_states` を読む（上と同じコマンド。別の端末で、閉じるコマンドの直後に）。6 関節が NaN でなく、値が出ること。
3. **開く**。**後**に、もう一度 `/joint_states` を読む。

| 回 | 物 | 掴む時間 | 進む条件 |
|---|---|---|---|
| 1 | 柔らかいもの | 数秒 | FAULT も、許容の WARN も出ない |
| 2 | 木片 | **5 秒以内** | 下の「各回の確認」がすべて合格 |
| 3 | 木片 | **10 秒まで**（それより長くしない） | 同上 |

- 回 2 から先は、**問題が無ければ**進む。問題があれば、そこで止めて記録する。
- 回と回の間は、グリッパーを開いたまま 1 分以上あける（サーボを冷ます。温度は読まない）。

## 6. 各回の確認（ログから）

各回の後、保存したログから次を抜き出す（`-a` を付ける）:

```bash
grep -a -E "FAULT:|COMMUNICATION LOST|servo ERR tolerated|tolerating servo ERR|read failed|read recovered|Torque_Enable|powered off or reset" $D/g1_launch.log
```

| 確かめること | 期待 | 違ったとき |
|---|---|---|
| `FAULT:` の行 | **出ない** | 出たら止める。行をそのまま記録する |
| 許容した ERR の WARN | 木片のとき `servo ERR tolerated on joint 'gripper' id=6: 0x20 (overload)`（や `0x08`、`0x28`）が **5 秒に 1 回まで**。ビットの名前と回数が出る | 柔らかいものでは出なくてよい。木片で一度も出ない場合は、サーボの保護が働いていない（記録する。失敗ではない） |
| monitor の Torque_Enable の確認 | `Torque_Enable=0` や `powered off or reset` の **FAULT が出ない** | 出たら、**保護でサーボがトルクを切った**ことになる。腕が落ちる。記録して止める |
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
