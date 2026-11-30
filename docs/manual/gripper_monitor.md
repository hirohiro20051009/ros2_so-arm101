# グリッパーのモニタと把持力の上限（gripper_monitor）

グリッパーの負荷・電流・電圧・温度を読んで出し、把持力の上限（Torque_Limit）を外から決める。
**実機では未確認**（モックで、トピックが出ること・指令が通ること・オーバーレイが出ることだけ確かめた）。モックでは負荷・電流・電圧・温度は NaN。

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
| `/gripper/load_raw` | `Float64` | 出力 | Present_Load のレジスタの 2 バイト。**未換算**（符号・単位は未確認） |
| `/gripper/current_raw` | `Float64` | 出力 | Present_Current のレジスタの 2 バイト。**未換算** |
| `/gripper/voltage` | `Float64` | 出力 | V |
| `/gripper/temperature` | `Float64` | 出力 | ℃ |
| `/gripper/position` | `Float64` | 出力 | `/joint_states` の gripper の位置 [rad] |
| `/gripper/state` | `std_msgs/String` | 出力 | `holding`・`empty`・`moving`・`idle`（しきい値は仮。`config/gripper_monitor.yaml`） |
| `/gripper/overlay` | `rviz_2d_overlay_msgs/OverlayText` | 出力 | `rviz_2d_overlay_msgs` が入っているときだけ（状態・current_raw・torque_limit・温度の 4 行。モックで、トピックが出ることを確かめた。RViz での表示の操作は確かめていない） |

読みが失敗した周期は、load_raw・current_raw・voltage・temperature が NaN になる（位置の読みには影響しない）。

## 指令の例

```
ros2 topic pub --once /gripper/command std_msgs/msg/Float64 "{data: 1.0}"        # 閉じる
ros2 topic pub --once /gripper/command std_msgs/msg/Float64 "{data: 0.0}"        # 開く
ros2 topic pub --once /gripper/torque_limit std_msgs/msg/Float64 "{data: 0.4}"   # 上限を 40 %
```

## PlotJuggler

レイアウトは `src/so_arm101_ik/config/gripper_plotjuggler.xml`（`/gripper/current_raw`・`load_raw`・`position`・`torque_limit` の 4 つの波形）。
起動の例: `ros2 run plotjuggler plotjuggler -l <レイアウトのパス>`（`-l, --layout` は、`plotjuggler --help` に載っている。版は plotjuggler 3.17.2、plotjuggler-ros 2.3.1）。

確かめたことと、確かめていないこと:
- 確かめた: XML として正しい。タグ・属性の名前（`tabbed_widget`・`Tab`・`tab_name`・`containers`・`DockSplitter`・`DockArea`・`plot`・`mode`・`style`・`limitY`・`curve`・`range`・`currentTabIndex` など）が、インストールされた PlotJuggler の実行ファイルの文字列に含まれている。
- **確かめていない**: 実際に読み込めること、4 つの波形が出ること（GUI の操作はしていない）。レイアウトの構造（入れ子・属性の値）が、この版の形式と合っているか。読み込めないときは、PlotJuggler の画面でトピックから波形を作り、レイアウトを保存し直す。

## 記録（rosbag2 / mcap）

```
ros2 bag record --include-hidden-topics -s mcap -o gripper_<名前> /gripper/command /gripper/torque_limit /gripper/load_raw /gripper/current_raw /gripper/voltage /gripper/temperature /gripper/position /gripper/state /joint_states /dynamic_joint_states /gripper_controller/gripper_cmd/_action/status
```

`/gripper_controller/gripper_cmd/_action/status` は、`ros2 topic list --include-hidden-topics` でだけ見える（モックで、名前を確かめた）。
