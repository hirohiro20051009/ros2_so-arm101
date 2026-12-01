# セッション用 PC の準備（Ubuntu 22.04 に、ホストへ直接入れる）

読み手: 会場のセッションを、自分の PC で行う人。端末でコマンドは打てるが、ROS 2 の知識は前提にしない。
Docker などの仮想環境は使わない。この文書は「準備」だけ。電源投入からの手順は別の手順書で書く。

版の一覧は [reference/versions.md](../reference/versions.md)。この文書は、各コマンドを上から順に 1 つずつ実行する。**途中でエラーが出たら、先へ進まずに止まって報告する。**

## 1. 前提

- Ubuntu 22.04（jammy）。他の版は、この手順の対象外。
- USB 3 のポートが要る（カメラ用。preflight が速度を見る）。
- conda を使っているなら、無効にする。使っているかは、端末の行頭に `(base)` が出るかで分かる。
  - 今の端末だけ: `conda deactivate`
  - 自動で base にならないようにする: `conda config --set auto_activate_base false`（その後、端末を開き直す）

## 2. ROS 2 Humble を入れる

公式の手順: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html
そのページの「Set locale」「Setup Sources」「Install ROS 2 packages」を、**Desktop Install（`ros-humble-desktop`。RViz を使うため）まで、書かれたとおりに行う。** コマンドはここに写さない。**ここの説明が公式と食い違ったら、公式に従う。**

その後に、このリポジトリで足すものを入れる。

```bash
sudo apt install python3-rosdep python3-colcon-common-extensions git
```

## 3. rosdep

```bash
sudo rosdep init        # この PC で初めてのときだけ（「すでにある」と出たら飛ばす）
rosdep update
```

## 4. シリアルポートの権限（dialout）

```bash
sudo usermod -aG dialout $USER
```

**その後、いったんログアウトして、ログインし直す**（端末を開き直すだけでは反映されない）。
preflight は次の 2 通りで知らせる。

- `dialout に入っていない`（NG）: この段をやっていない。もう一度実行して、ログインし直す。
- `getent には dialout にいるが、今の端末の id には出ない`（WARN）: 実行はできているが、ログインし直していない。ログインし直す。

## 5. RealSense の udev ルール

カメラ（RealSense）をふつうのユーザーで使うための udev ルールだけを入れる。**RealSense のリポジトリ版の librealsense 本体（`librealsense2`・`librealsense2-dkms` など）は入れない**（本体は、手順 7 の rosdep が `ros-humble-librealsense2` として入れる。ノードがリンクするのはこれだけ）。
RealSense のリポジトリ（`librealsense.realsenseai.com`）を足し、`librealsense2-udev-rules` だけを入れる。
元の案内: https://github.com/IntelRealSense/librealsense の `doc/distribution_linux.md`。**食い違ったら、そちらに従う。** リポジトリのアドレスは `librealsense.realsenseai.com`。docs.ros.org に残っている古い案内（`librealsense.intel.com`・`librealsense.pgp`）の鍵では、署名を確かめられない（`NO_PUBKEY FB0B24895113F120`）ので使わない。

```bash
sudo mkdir -p /etc/apt/keyrings
curl -sSf https://librealsense.realsenseai.com/Debian/librealsenseai.asc | gpg --dearmor | sudo tee /etc/apt/keyrings/librealsenseai.gpg > /dev/null
echo "deb [signed-by=/etc/apt/keyrings/librealsenseai.gpg] https://librealsense.realsenseai.com/Debian/apt-repo $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/librealsense.list
sudo apt-get update
sudo apt-get install librealsense2-udev-rules
```

- 入るもの: `/lib/udev/rules.d/60-librealsense2-udev-rules.rules`（preflight が検査するパスと同じ）。依存は `at`・`rsync`・`v4l-utils` だけ。
- **入れた後、カメラの USB を挿し直す**（挿したままだと、ルールが効かない）。
- 上の `apt-get install` に、`librealsense2` や `librealsense2-dkms` が出てきたら、`n` で止めて報告する。

## 6. このリポジトリを clone する

```bash
cd ~
git clone https://github.com/hirohiro20051009/ros2_so-arm101.git
cd ~/ros2_so-arm101
```

フォルダの名前は変えない（`~/ros2_so-arm101`）。

## 7. 依存を入れる

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y --skip-keys warehouse_ros_mongo
```

**先に ROS を source する**: source しないと、rosdep が依存のキーを引けない（引けないのに、エラーにならず終わることがある）。

## 8. build

```bash
cd ~/ros2_so-arm101
colcon build --symlink-install
```

- `--symlink-install` は、**以後の build でも必ず付ける**（付けたり外したりすると、build が失敗することがある）。
- 校正の yaml などは、build 済みの install 側が src へのリンクになる。**`config/` の下にファイルが増えたとき（git pull の後など）は、build し直す。**

## 9. 端末ごとの環境

端末を新しく開くたびに、次を実行する。

```bash
source ~/ros2_so-arm101/scripts/so_arm101_env.sh
```

## 10. データの置き場所

```bash
mkdir -p ~/ros2_so-arm101/data
```

道具が、記録をここへ書く（フォルダを自分では作らない道具がある）。

data/ は記録の置き場所で、git では追跡しない。消えても、まっさらから始めれば困らない。

## 11. 事前確認（preflight）

```bash
cd ~/ros2_so-arm101
python3 scripts/so_arm101_preflight.py 2>&1 | tee ~/preflight_$(date +%Y%m%d-%H%M%S).txt
```

読み取りだけで、何も書き換えない。カメラとサーボのボードを USB でつないでから実行する。

| 表示 | 意味 | すること |
|---|---|---|
| `[OK  ]` | 問題なし | なし |
| `[WARN]` | 今は動くが、直したほうがよい（つなぎ忘れ、`source` 忘れなど） | 次の行の `->` に従う |
| `[NG  ]` | このままでは先へ進めない | 次の行の `->` に従い、直したらもう一度実行する |
| `[INFO]` | 情報だけ（判定しない） | なし。ただし、報告のときに一緒に見せる |

- 最後の行が `preflight: OK n / WARN n / NG n`。**NG が 0 になるまで、先へ進まない。** NG が出たら、その行の `->` の対処に従う。
- WARN の `RMW: RMW_IMPLEMENTATION=(未設定)` は、手順 9 の `source` をしていない端末で出る。
- WARN の `サーボのシリアル` は、launch の既定 `/dev/ttyACM0` が無い、またはポートが 2 つ以上あるときに出る（`[by-id: …]` に、ボードの名前と実体が出る）。`ls -l /dev/serial/by-id/` でどれが腕のボードかを確かめる。`/dev/ttyACM0` が腕でなければ、使うポートを指定する: 校正の道具 `so_arm101_calib` は `--port <ポート>`、launch は `serial_port:=<ポート>`（環境変数はない。省略すると、どちらも `/dev/ttyACM0`）。
- **出力のファイル（`~/preflight_日時.txt`）は消さない。** 後で、他のデータと一緒にまとめる。
