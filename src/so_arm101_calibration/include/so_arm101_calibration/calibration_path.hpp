// Copyright 2026 so_arm101 authors. MIT License.
//
// so_arm101_calib が読む校正 yaml の決め方（引数 → 環境変数 SO_ARM101_CALIBRATION_FILE → install 側）。
// bringup.launch.py とカメラの道具（camera_config.resolve_calibration_yaml）も同じ順で決める。
#pragma once

#include <filesystem>
#include <string>

namespace so_arm101_calibration
{
inline constexpr const char * kCalibrationEnv = "SO_ARM101_CALIBRATION_FILE";

/// 記録（EEPROM のバックアップ、measure の結果、yaml の退避先）を置く場所。設定は置かない。
/// 名前を変えるときは、ここの 1 か所だけを直す。home が無ければ "."。
inline std::string data_dir(const char * home)
{
  return std::string((home != nullptr && home[0] != '\0') ? home : ".") + "/ros2_so-arm101_data";
}

/// 引数があればそれ。無ければ環境変数（空でなければ）。それも無ければ installed。
/// 環境変数のファイルが無いときは false（err に理由）。別の腕の yaml に黙って戻さない。
inline bool resolve_calibration_path(
  bool has_argument, const std::string & argument, const char * env_value, const std::string & installed,
  std::string * path, std::string * err)
{
  if (has_argument) {*path = argument; return true;}
  if (env_value == nullptr || env_value[0] == '\0') {*path = installed; return true;}
  std::error_code ec;
  if (!std::filesystem::is_regular_file(env_value, ec)) {
    if (err) {*err = std::string(kCalibrationEnv) + "=" + env_value + " is not a file";}
    return false;
  }
  *path = env_value;
  return true;
}
}  // namespace so_arm101_calibration
