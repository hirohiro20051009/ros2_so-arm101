// Copyright 2026 so_arm101 authors. MIT License.
//
// EEPROM の読み書きの共通部品（restore と、段階2c-2 の apply が使う）。
//  - 再試行は通信エラー（Timeout / BadFrame / BadChecksum）のときだけ。値の不一致はすぐ失敗にする。
//  - EEPROM に書いた後は wait_ms だけ待ってから読み戻す。
#pragma once

#include <cstdint>
#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

#include "so_arm101_calibration/calib_write_bus.hpp"
#include "so_arm101_calibration/eeprom_backup.hpp"

namespace so_arm101_calibration
{

/// 終了コード（計画 9609c35:docs/design/stage2c_plan.md 2 章）。
enum ExitCode
{
  kExitOk = 0,           // 全成功
  kExitFailedAllOld = 1,  // 失敗したが、全関節が実行前の値で Lock=1 に戻っている
  kExitPartial = 2,      // 一部が実行前でも目標でもない／目標のまま残った、または Lock=1 を確認できなかった
  kExitPrecondition = 3,  // 前提の確認の失敗（何も書いていない）
  kExitInput = 4,        // 入力・検査の不合格、確認文字列の不一致（何も書いていない）
};

struct Options
{
  int wait_ms{50};   // EEPROM 書き込み後、読み戻すまでの待ち（仮置き。C0.5 で実測して決める）
  int retries{3};    // 通信エラーのときの再試行回数
  bool rewrite_same{false};  // 同じ値でも書く（復元経路の実機確認用）
};
constexpr int kMaxWaitMs = 1000;
constexpr const char * kConfirmText = "WRITE-EEPROM";  // 書き込みの確認文字列（手入力）

struct JointId
{
  uint8_t id;
  std::string name;
};

/// 1 台の 3 レジスタの生の値（読めなければ nullopt）。
struct JointRegs
{
  std::optional<uint16_t> v[kNumCalibRegs];
};

so_arm101_hardware::Status read_calib_reg(
  so_arm101_hardware::Sts3215Bus & bus, uint8_t id, CalibReg r, int retries, uint16_t * out);
JointRegs read_joint_regs(so_arm101_hardware::Sts3215Bus & bus, uint8_t id, int retries);
/// 独立に 2 回読み、2 回とも読めて同じ値のレジスタだけを返す（違う・読めないものは nullopt）。最終の状態表用。
JointRegs read_joint_regs_confirmed(so_arm101_hardware::Sts3215Bus & bus, uint8_t id, int retries);
/// Lock の現在値（読めなければ -1）。
int read_lock(so_arm101_hardware::Sts3215Bus & bus, uint8_t id, int retries);

struct StepResult
{
  bool ok{true};
  std::string msg;
};
/// 書く → wait_ms 待つ → 読み戻して一致を確認。書き込みの通信エラーは同じ値を再送、読み戻しの通信エラーは再読み。
/// 値の不一致、通信エラーの再試行切れ、サーボのエラー応答は失敗。
StepResult write_calib_verified(CalibWriteBus & bus, uint8_t id, CalibReg r, uint16_t raw, const Options & opt);
/// Lock を書いて読み戻す（待ちなし。SRAM）。
StepResult set_lock_verified(CalibWriteBus & bus, uint8_t id, bool locked, const Options & opt);

/// 1 台に Lock=0 → （値のある）レジスタを順に書く → Lock=1 を行う。値の無い（nullopt）レジスタは書かない。
/// Lock=0 を試みたら、途中で失敗しても Lock=1 を必ず試みる。失敗したレジスタより後ろは書かない。
struct JointWriteResult
{
  bool ok{true};          // 全部書けて読み戻しが一致し、Lock=1 を確認できた
  bool touched{false};    // Lock=0 を試みた（EEPROM に書いた可能性がある）
  bool lock_ok{true};     // 最後の Lock=1 を確認できた
  std::vector<std::string> problems;
};
JointWriteResult write_joint_sequence(
  CalibWriteBus & bus, uint8_t id, const std::optional<uint16_t> (&values)[kNumCalibRegs], const Options & opt,
  std::ostream * progress = nullptr, const std::string & name = "");

/// 全関節: 機種番号 777 と Torque_Enable=0 を確認する。満たさなければ false（理由を out へ）。
bool preflight(
  so_arm101_hardware::Sts3215Bus & bus, const std::vector<JointId> & all, int retries, std::ostream & out);

/// 1 レジスタの状態。target と一致なら "target"、before と一致なら "before"（両方なら "same"）、他は "unknown"。
std::string classify(const std::optional<uint16_t> & cur, uint16_t before, uint16_t target);
/// 表示用の値（符号付きの Homing_Offset も添える）。
std::string show_value(CalibReg r, const std::optional<uint16_t> & v);

}  // namespace so_arm101_calibration
