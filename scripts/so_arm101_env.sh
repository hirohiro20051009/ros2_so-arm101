# so_arm101 の端末の設定。全部の端末で、これを source するだけにする（実行ではなく source）:
#   source ~/ros2_so-arm101/scripts/so_arm101_env.sh
# 中身: ROS 2 Humble の source、このワークスペースの install の source、RMW、校正 yaml の指定。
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
  echo "so_arm101_env: WARN $_so_ws/install/setup.bash がありません（先に colcon build）" >&2
fi

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# 校正 yaml は SO_ARM101_CALIBRATION_FILE の 1 か所で決める（launch の calibration_file、so_arm101_calib、
# camera の道具の --calibration-yaml が、引数を省略したとき読む）。決め方:
#   1. すでに設定されていればそのまま（このスクリプトの前に export しておく）
#   2. 無ければ、別の腕の校正の手順書（docs/manual/calibration_new_arm_remote.md）が作るコピー
#      $HOME/so_arm101_check/follower_calibration_new_arm.yaml があればそれ
#   3. どちらも無ければ設定しない（install 側＝この開発用の腕の yaml が使われる）
if [ -n "${SO_ARM101_CALIBRATION_FILE:-}" ]; then
  _so_cal_from="すでに設定されていた"
elif [ -f "$HOME/so_arm101_check/follower_calibration_new_arm.yaml" ]; then
  export SO_ARM101_CALIBRATION_FILE="$HOME/so_arm101_check/follower_calibration_new_arm.yaml"
  _so_cal_from="別の腕のコピーが見つかった"
else
  unset SO_ARM101_CALIBRATION_FILE
  _so_cal_from="未設定（install 側の yaml。この開発用の腕のもの）"
fi

echo "so_arm101_env: workspace=$_so_ws RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
if [ -n "${SO_ARM101_CALIBRATION_FILE:-}" ]; then
  echo "so_arm101_env: SO_ARM101_CALIBRATION_FILE=$SO_ARM101_CALIBRATION_FILE ($_so_cal_from)"
  if [ ! -f "$SO_ARM101_CALIBRATION_FILE" ]; then
    echo "so_arm101_env: WARN そのファイルがありません。launch も道具も、この値のままでは動かない" >&2
  fi
else
  echo "so_arm101_env: SO_ARM101_CALIBRATION_FILE $_so_cal_from"
fi

unset _so_ws _so_cal_from
