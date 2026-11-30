// Copyright 2026 so_arm101 authors. MIT License.
//
// apply: 測定ファイルの値を EEPROM（Homing_Offset と Min/Max_Position_Limit）へ書く。
//  - 既定は dry-run。書くのは write=true かつ confirm() が true のときだけ。
//  - 書く前に: 全関節の機種番号 777・Torque_Enable=0、今の EEPROM がバックアップと一致していること、
//    測定ファイルが検査済み（valid）で、測定時の Homing_Offset が今の EEPROM と一致していること。
//  - 途中で失敗したら、その回で書いた全関節をバックアップの値に戻そうとする。戻せなかった項目は
//    関節ごと・レジスタごとに 旧/新/不明 を表示し、restore のコマンド例を出して非ゼロで終了する。
//  - yaml を更新するのは、全関節を 1 回の適用で書き、読み戻しを確認した後の 1 回だけ（一部の関節だけなら更新しない）。
#pragma once

#include <functional>
#include <iosfwd>
#include <string>
#include <utility>
#include <vector>

#include "so_arm101_calibration/calib_write_bus.hpp"
#include "so_arm101_calibration/eeprom_backup.hpp"
#include "so_arm101_calibration/eeprom_ops.hpp"
#include "so_arm101_calibration/measure.hpp"

namespace so_arm101_calibration
{

/// 補正値 zero_offset_deg を持つ関節の center がこの tick 数以上動いたら、apply が警告を出す（約 0.9°）。
/// 補正値は古い center との組なので、再確認を促す。9609c35:docs/design/joint_offset_plan.md 2.2・2.3
constexpr double kCenterShiftWarnTicks = 10.0;

/// gripper 以外の関節は、測った min・max から、この tick 数だけ内側の値を EEPROM と yaml に書く（端に当たり続けないため）。
/// center は測った min・max の中点のまま（左右を同じだけ縮める）。Homing_Offset も変えない。測定ファイルには測った値が残る。
constexpr int kLimitInsetTicks = 20;
/// 縮めない関節（関節名で判断する）。測った値のまま書く。
constexpr const char * kNoInsetJoint = "gripper";

/// 全関節の apply が yaml に書く zero_offset_deg の既定値（度）。elbow_flex だけで、ほかの関節は書かない（0）。
/// 出所: 2026-11-27 の家の腕の fit（zero_offset_deg 0 で撮影、全点で accepted）の elbow_flex の増分 −5.11°。
/// 構造から来るとみられる一定のずれ（暫定値 −6.3°、低い点だけの fit −5.83°。どれも同じ向き）。
constexpr const char * kDefaultZeroOffsetJoint = "elbow_flex";
constexpr double kDefaultZeroOffsetDeg = -5.1;

/// 全関節の apply が、その関節に書く zero_offset_deg（既定値の関節はその値、ほかは 0）。
inline double default_zero_offset_deg(const std::string & joint_name)
{
  return joint_name == kDefaultZeroOffsetJoint ? kDefaultZeroOffsetDeg : 0.0;
}

/// apply が書く Min/Max_Position_Limit（縮めた後。gripper は測った値のまま）。
std::pair<int, int> written_limits(const MeasuredJoint & j);

struct ApplyArgs
{
  MeasureFile measure;
  std::string measure_path;
  Backup backup;
  std::string backup_path;
  std::vector<JointId> all;
  std::vector<uint8_t> selected;   // 空なら全関節
  Options opt;
  bool write{false};
  std::string yaml_path;           // 読んで更新する yaml（シンボリックリンクは解決して、実体を更新する）
  std::string fallback_yaml_path;  // yaml を更新できなかったときの退避先
};

int run_apply(
  CalibWriteBus & bus, const ApplyArgs & args, const std::function<bool()> & confirm, std::ostream & out);

/// 更新後の yaml のテキスト（従来の yaml と同じ形式。direction・bus・conversion は元の yaml から引き継ぐ。
/// zero_offset_deg は引き継がず、kDefaultZeroOffsetJoint の行にだけ kDefaultZeroOffsetDeg を書く。ほかの関節は書かない（0））。
std::string render_calibration_yaml(
  const std::string & old_yaml_path, const MeasureFile & m, const std::string & backup_path,
  const std::string & measure_path, const std::string & applied_at);

/// yaml を実体の場所に、一時ファイル → 読み直して検査（zero_offset_deg が、既定値の関節は既定値、ほかの関節は 0 であることを含む）
/// → rename で書く。
bool update_calibration_yaml(const std::string & yaml_path, const std::string & text, std::string * err);

}  // namespace so_arm101_calibration
