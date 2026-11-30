# グリッパーのモニタと把持力の上限（gripper_monitor）

グリッパーの負荷・電流・電圧・温度を読んで出し、把持力の上限（Torque_Limit）を外から決める。
**実機での確認（2026-11-30）**: 握りの記録から、load の向きと大きさ・保持中の load・EEPROM の保護の影響（下の「load_raw の解き方」「保持中の load と EEPROM の保護」）を確かめた。PlotJuggler では `/gripper/position` の波形が手の動きに応じて流れた（下の「PlotJuggler」）。
**まだ**: RViz のオーバーレイを実機で表示する操作、PlotJuggler での `/gripper/current_raw`・`/gripper/load` の波形、`state` のしきい値（仮の値）。オーバーレイは、モックでトピックが出ることだけ確かめた。モックでは負荷・電流・電圧・温度は NaN。

## 必要なもの（apt）

- `ros-humble-plotjuggler-ros`（波形の表示）
- `ros-humble-rosbag2-storage-mcap`（mcap の記録）
- 任意: `ros-humble-rviz-2d-overlay-plugins`（RViz の数値のオーバーレイ。入っていなければノードは INFO を 1 回出して、オーバーレイ無しで動く）

## 起動の順

1. `ros2 launch so_arm101_bringup bringup.launch.py …`（mock:=true か実機）
2. `ros2 launch so_arm101_ik gripper_monitor.launch.py`（`gripper_torque_controller` を有効にして、`gripper_monitor` ノードを起動する）

止めるのは、どちらも Ctrl-C の 1 回（実機の bringup は `stop_procedures.md`）。

## トピック

| トピック | 型 | 向き | 意味・単位 |
|---|---|---|---|
| `/gripper/command` | `std_msgs/Float64` | 入力 | 0＝全開〜1＝全閉。`open_rad`〜`closed_rad` の間で線形に rad にして `gripper_controller` のアクションへ送る（既定は SRDF の open＝1.0 rad、close＝0.0 rad） |
| `/gripper/torque_limit` | `std_msgs/Float64` | 入力 | 0〜1。`/gripper_torque_controller/commands` に転送。ドライバが 〔値 × 起動時に読んだ Max_Torque_Limit〕 を四捨五入して SRAM の Torque_Limit に書く（EEPROM には書かない）。書き込みモード（`read_only:=false`）のときだけ |
| `/gripper/load` | `Float64` | 出力 | 符号つきの負荷。単位は 0.1 %（1000 で 100 %）。閉じる向きが ＋、開く向きが −。**この単位は、実機の記録（2026-11-30）からの解釈で、データシートで確かめたものではない**。`state` の判定に使う |
| `/gripper/load_raw` | `Float64` | 出力 | Present_Load のレジスタの 2 バイト。**未換算**（記録用。解き方は下の「load_raw の解き方」） |
| `/gripper/current_raw` | `Float64` | 出力 | Present_Current のレジスタの 2 バイト。**未換算** |
| `/gripper/voltage` | `Float64` | 出力 | V |
| `/gripper/temperature` | `Float64` | 出力 | ℃ |
| `/gripper/position` | `Float64` | 出力 | `/joint_states` の gripper の位置 [rad] |
| `/gripper/state` | `std_msgs/String` | 出力 | `holding`・`empty`・`moving`・`idle`（しきい値は仮。`config/gripper_monitor.yaml`） |
| `/gripper/overlay` | `rviz_2d_overlay_msgs/OverlayText` | 出力 | `rviz_2d_overlay_msgs` が入っているときだけ（状態・load（%）・torque_limit・温度の 4 行。モックで、トピックが出ることを確かめた。RViz での表示の操作は確かめていない） |

**gripper の 0 rad の意味**: `/joint_states` の gripper は 0〜100 % の開き具合を 0〜1.745 rad にした値で、**0 rad は爪が閉じきった姿勢**（実機で閉じきると約 0.012 rad）。
`third_party` の原本の URDF は、この 0 点と 0.21 rad ずれている（原本の q = 0 は、閉じきりから約 0.21 rad 開いた姿勢）。生成する URDF では、gripper 関節の origin の回転を直して合わせている（`src/so_arm101_description/third_party/SO-ARM100/SOURCE.md`）。
原本の URDF をほかのツールで直接使うときは、この差に注意すること。ドライバの値は変えていない。

### load_raw の解き方

- 大きさ ＝ `load_raw & 1023`（下位 10 bit）、向き ＝ bit10（1024）。bit10 が 0 のとき閉じる向き（＋）、1 のとき開く向き（−）。
- 実機の記録では、bit10 は、開く間は 1、閉じる間は 0 で、止まっている間は直前の向きを保つ。
- 保持中の大きさは、上限（Torque_Limit の生の値）で頭打ちになる（記録では、上限 0.6 で 300、0.3 で 150）。上限が小さいほど、保持中の load は上限で決まり、物の硬さの違いは出にくい。
- `current_raw` は、保持中の値が小さく（10〜29）、0 に落ちることもあるため、判定には使わない（記録用に出し続ける）。

### 保持中の load と EEPROM の保護（記録 2026-11-30 からの解釈）

- 保持中の load は、上限 1.0・0.6 でも、掴んだ直後は大きく（上限 1.0 で 280〜500、0.6 で 260〜300）、1.7〜2.0 秒後に **200（20 %）** に落ちて落ち着いた。落ちた時刻に、overload の警告（ERR 0x20）が出ている（6 区間のうち上限 1.0・0.6 の 4 区間。落ちた時刻と警告の時刻は、サンプル周期の 20 ms の範囲で一致）。上限 0.3 では 150 のままで、警告は出なかった。
- サーボの EEPROM の保護の値（gripper は Overload_Torque 25、Protective_Torque 20、Protection_Time 200。LeRobot が書いた値で、このリポジトリは変えない）による動きと解釈している。**データシートでは未確認。** Protection_Time の単位（落ちるまでの 1.7〜2.0 秒との関係）は、推測。
- そのため、握り続ける力を変えられるのは、上限がおよそ 0〜0.4 のとき。上限を上げても、増えるのは掴んだ直後の 2 秒ほどだけで、その後は 200 に落ちる。
- 上限を 0.2 以下にすると、保持中の load が `load_threshold`（100）に届かず、holding にならない（上限 0.3 の 150 が記録の最小。0.2 以下は記録していないので、この点は予想）。
- 合わない点: 上限 0.3 の 150 は、保護の値（Protective_Torque 20＝200）より小さい。保護が働く前から 150 で、警告も出ていないので、矛盾はないが、「0.4 付近で保護が効き始める」という境は、記録していない（0.4 と 0.5 は未測定）。

### 状態の判定

`state` は、止まっていて（速さが `stop_speed` 以下）、符号つきの load が `load_threshold` 以上（閉じる向き）で、全閉から `hold_margin` 以上開いているとき `holding`。全閉から `empty_margin` 以内で止まっていれば `empty`、動いていれば `moving`、それ以外と NaN は `idle`。`config/gripper_monitor.yaml` のしきい値（`load_threshold` 100 など）は**仮の値**。

読みが失敗した周期は、load_raw・load・current_raw・voltage・temperature が NaN になる（位置の読みには影響しない）。

## 指令の例

```
ros2 topic pub --once /gripper/command std_msgs/msg/Float64 "{data: 1.0}"        # 閉じる
ros2 topic pub --once /gripper/command std_msgs/msg/Float64 "{data: 0.0}"        # 開く
ros2 topic pub --once /gripper/torque_limit std_msgs/msg/Float64 "{data: 0.4}"   # 上限を 40 %
```

## PlotJuggler

レイアウトは `src/so_arm101_ik/config/gripper_plotjuggler.xml`（`/gripper/current_raw`・`/gripper/load`・`/gripper/position` の 3 つの波形。torque_limit は、上限を送ったときしか値が無いので外した。上限はオーバーレイと bag で見る）。
起動の例: `ros2 run plotjuggler plotjuggler -l <レイアウトのパス>`（`-l, --layout` は、`plotjuggler --help` に載っている。版は plotjuggler 3.17.2、plotjuggler-ros 2.3.1）。
起動したら、左の Streaming で **ROS2 Topic Subscriber** を選んで **Start** し、トピック（`/gripper/current_raw`・`/gripper/load`・`/gripper/position`）を選ぶ。曲線が出ないときは、左のツリーから欄へトピックをドラッグする。

確かめたこと（2026-11-30、実機の PlotJuggler 3.17.2）:
- このレイアウトは、実機の PlotJuggler で保存し直したファイル。読み取り専用の起動で、`/gripper/position` の波形が、手の動きに応じて流れた。
- 前のレイアウト（手で書いたもの）は、読み込めたが曲線が出ず、Start のあとにツリーから欄へドラッグすると波形が流れた。
- ファイルには、ROS2 Topic Subscriber の選択済みトピック（上の 3 つ）と、前回使った Streamer の名前が入っている。これで Start のときにトピックが選ばれた状態になるかは、確かめていない。
- **確かめていない**: `/gripper/current_raw` と `/gripper/load` の波形の表示（書き込みモードでの握りの記録中に、PlotJuggler で見ていない）。

## 記録（rosbag2 / mcap）

```
ros2 bag record --include-hidden-topics -s mcap -o gripper_<名前> /gripper/command /gripper/torque_limit /gripper/load /gripper/load_raw /gripper/current_raw /gripper/voltage /gripper/temperature /gripper/position /gripper/state /joint_states /dynamic_joint_states /gripper_controller/gripper_cmd/_action/status
```

`/gripper_controller/gripper_cmd/_action/status` は、`ros2 topic list --include-hidden-topics` でだけ見える（モックで、名前を確かめた）。
