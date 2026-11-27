# so_arm101 の端末の設定。全部の端末で、これを source するだけにする（実行ではなく source）:
#   source ~/ros2_so-arm101/scripts/so_arm101_env.sh
# 中身: ROS 2 Humble の source、このワークスペースの install の source、RMW。
# source されるので、set -e・set -u・exit は使わない（呼んだ端末を壊さないため）。
# ROS_DOMAIN_ID は設定しない。conda は activate しない。

_so_ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
else
  echo "so_arm101_env: WARN /opt/ros/humble/setup.bash がありません（ROS 2 Humble が入っていない）" >&2
fi

if [ -f "$_so_ws/install/setup.bash" ]; then
  source "$_so_ws/install/setup.bash"
else
  echo "so_arm101_env: WARN $_so_ws/install/setup.bash がありません（先に colcon build --symlink-install）" >&2
fi

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# 校正 yaml は、リポジトリで追跡している src の yaml を直接書き換えて使う（colcon build --symlink-install で、
# install 側が src へのリンクになる）。このスクリプトは SO_ARM101_CALIBRATION_FILE に値を入れない。
# 自分で export してあれば、そのまま尊重する（launch・so_arm101_calib・camera の道具が、引数を省略したとき読む。
# 引数 > 環境変数 > install 側の順）。
echo "so_arm101_env: workspace=$_so_ws RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
if [ -n "${SO_ARM101_CALIBRATION_FILE:-}" ]; then
  echo "so_arm101_env: SO_ARM101_CALIBRATION_FILE=$SO_ARM101_CALIBRATION_FILE （すでに設定されていた。unset すれば install 側＝src の yaml）"
  if [ ! -f "$SO_ARM101_CALIBRATION_FILE" ]; then
    echo "so_arm101_env: WARN そのファイルがありません。launch も道具も、この値のままでは動かない" >&2
  fi
fi

unset _so_ws
