# 版の表（この版で動かした実績がある）

「この版の組み合わせで動かした（または、この PC に入っている）」という記録。**他の版を禁止するものではない。** 版が違うときは、`scripts/so_arm101_preflight.py` の出力と一緒に報告する。
準備の手順は [manual/session_pc_setup.md](../manual/session_pc_setup.md)。

読んだ日: 2026-11-27。読んだ PC: 開発用 PC（HEAD e459fa8）。

| 項目 | 版 | 補足 |
|---|---|---|
| Ubuntu | 22.04.5 LTS | |
| ROS 2 Humble（`ros-humble-desktop`） | 0.10.0 | |
| MoveIt（`ros-humble-moveit`） | 2.5.10 | |
| ros2_control / ros2_controllers | 2.54.4 / 2.54.1 | |
| `ros-humble-realsense2-camera` | 4.59.2 | 実機の実績は 4.58.4（C1）まで |
| `ros-humble-librealsense2` | **2.59.2** | **必須**。ノードがリンクしているのはこれだけ。2.59.2 は、この PC に入っている版で、実機の実績は 2.58.4 まで |
| `ros-humble-rmw-cyclonedds-cpp` | 1.3.6 | `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`（`so_arm101_env.sh` が設定する） |
| `librealsense2-udev-rules`（RealSense のリポジトリ版） | この PC は 2.56.5。リポジトリから入れると、その時点の最新（2026-11-27 は 2.59.2） | **udev ルールの入手元としてだけ**使う。どちらも `60-librealsense2-udev-rules.rules` を置く。リポジトリ版の `librealsense2` 本体は入れない |

読んだコマンド:

```bash
lsb_release -ds
dpkg -l | awk '/^ii/ && $2 ~ /^ros-humble-(desktop|moveit|ros2-control|ros2-controllers|realsense2-camera|librealsense2|rmw-cyclonedds-cpp)$/ {print $2, $3}'
dpkg -s librealsense2-udev-rules | grep ^Version
```

- 実機の実績の版（2.58.4）の出典は、`9609c35:docs/inventory.md` の C1 の記録（Built with・Running with とも 2.58.4）。
- 2.59.2 は `60-librealsense2-mipi-udev-rules.rules` も入れる（D415 は USB なので関係しない）。入る先は同じ `/lib/udev/rules.d/`、依存も `at`・`rsync`・`v4l-utils` のまま。
- この PC の ROS の apt は旧方式（`/etc/apt/sources.list.d/ros2.list`）で動かしている。手順書は、公式の新方式（`ros2-apt-source`）で書いた。
