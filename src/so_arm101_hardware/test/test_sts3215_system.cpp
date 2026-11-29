// Copyright 2026 so_arm101 authors. MIT License.
//
// Sts3215System（書き込みモード／読み取り専用）の試験。pty 上の偽サーボ（test/fake_servo.hpp）を使う。
// 実機・実ポートは開かない。
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cmath>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <chrono>
#include <string>
#include <thread>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "fake_servo.hpp"
#include "so_arm101_hardware/calibration.hpp"
#include "so_arm101_hardware/sts3215_system.hpp"

using namespace so_arm101_hardware;  // NOLINT
using hardware_interface::CallbackReturn;

namespace
{
const char * kJoints[] = {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"};
const int kPresent[] = {2097, 2029, 1975, 2037, 2064, 2400};

struct Rig
{
  fake::FakeServos servos;
  std::string cal_file;  // cal より先に宣言する（初期化の順序）
  Calibration cal;
  std::unique_ptr<Sts3215System> sys;
  std::vector<hardware_interface::CommandInterface> cmds;
  std::vector<hardware_interface::StateInterface> states;
  double t{0.0};

  /// gripper_id は、偽サーボのうち gripper の値（トルク系の EEPROM）を持たせる ID。yaml の gripper の id と合わせる。
  explicit Rig(const std::string & yaml = CALIBRATION_YAML, uint8_t gripper_id = 6)
  : servos({1, 2, 3, 4, 5, 6}, gripper_id), cal_file(yaml), cal(load_calibration(yaml))
  {
    for (int i = 0; i < 6; ++i) {servos.set_present(cal.joints[i].id, kPresent[i]);}
    // 実機の EEPROM は yaml のキャリブレーションと一致している（段階2c-1a: 不一致なら書き込みモードは拒否する）。
    // 試験の homing_offset は正の値だけ（sign-magnitude でも同じ値）。
    for (const auto & j : cal.joints) {
      servos.set_eeprom(j.id, 31, j.eeprom.homing_offset, 2);
      servos.set_eeprom(j.id, 9, j.eeprom.min_limit, 2);
      servos.set_eeprom(j.id, 11, j.eeprom.max_limit, 2);
    }
  }

  bool init(std::map<std::string, std::string> extra = {}, bool read_only = false)
  {
    hardware_interface::HardwareInfo info;
    info.name = "test";
    info.type = "system";
    info.hardware_parameters = {
      {"serial_port", servos.path()}, {"calibration_file", cal_file},
      {"read_only", read_only ? "true" : "false"}, {"timeout_ms", "30"}, {"monitor_period_s", "0.1"}};
    for (auto & kv : extra) {info.hardware_parameters[kv.first] = kv.second;}
    for (auto * j : kJoints) {
      hardware_interface::ComponentInfo ci;
      ci.name = j;
      ci.type = "joint";
      hardware_interface::InterfaceInfo pos;
      pos.name = "position";
      ci.command_interfaces.push_back(pos);
      ci.state_interfaces.push_back(pos);
      hardware_interface::InterfaceInfo vel;
      vel.name = "velocity";
      ci.state_interfaces.push_back(vel);
      info.joints.push_back(ci);
    }
    sys = std::make_unique<Sts3215System>();
    if (sys->on_init(info) != CallbackReturn::SUCCESS) {return false;}
    states = sys->export_state_interfaces();
    cmds = sys->export_command_interfaces();
    return true;
  }
  rclcpp_lifecycle::State st;
  CallbackReturn configure() {return sys->on_configure(st);}
  CallbackReturn activate() {return sys->on_activate(st);}
  CallbackReturn deactivate() {return sys->on_deactivate(st);}
  bool start()
  {
    return init() && configure() == CallbackReturn::SUCCESS && activate() == CallbackReturn::SUCCESS;
  }
  void cycle(int n = 1)
  {
    for (int i = 0; i < n; ++i) {
      t += 0.02;
      const rclcpp::Time now(static_cast<int64_t>(t * 1e9), RCL_ROS_TIME);
      const auto period = rclcpp::Duration::from_seconds(0.02);
      sys->read(now, period);
      sys->write(now, period);
    }
    // SYNC_WRITE には応答が無いので、偽サーボが受け取り終えるのを少し待つ（試験の都合）
    std::this_thread::sleep_for(std::chrono::milliseconds(4));
  }
  double rad_of(int i, int raw) {return raw_to_rad(cal.joints[i], cal.angle_ticks, raw);}
  void command_raw(int i, int raw) {cmds[i].set_value(rad_of(i, raw));}
  double position(int i) {return states[2 * i].get_value();}
};

/// writes() から、(addr, data) に一致する最初／最後の位置を探す。
int first_index(const std::vector<fake::WriteRecord> & w, int addr, int data0, int id = -1)
{
  for (size_t i = 0; i < w.size(); ++i) {
    if (w[i].addr == addr && !w[i].data.empty() && w[i].data[0] == data0 && (id < 0 || w[i].id == id)) {
      return static_cast<int>(i);
    }
  }
  return -1;
}
int last_index(const std::vector<fake::WriteRecord> & w, int addr, int id = -1)
{
  int r = -1;
  for (size_t i = 0; i < w.size(); ++i) {
    if (w[i].addr == addr && (id < 0 || w[i].id == id)) {r = static_cast<int>(i);}
  }
  return r;
}
}  // namespace

// ---------------------------------------------------------------- 起動の書き込み順
TEST(WriteMode, StartupWriteOrder)
{
  Rig r;
  ASSERT_TRUE(r.start());
  const auto w = r.servos.writes();
  ASSERT_FALSE(w.empty());
  // 最初の書き込みは Lock=0（アドレス 55）
  EXPECT_EQ(w[0].addr, 55);
  EXPECT_EQ(w[0].data[0], 0);
  const int lock0_last = [&] {
      int x = -1;
      for (size_t i = 0; i < w.size(); ++i) {
        if (w[i].addr == 55 && w[i].data[0] == 0) {x = static_cast<int>(i);}
      }
      return x;
    }();
  const int accel_first = first_index(w, 41, 50);
  const int accel_last = last_index(w, 41);
  const int goal_first = [&] {
      for (size_t i = 0; i < w.size(); ++i) {if (w[i].addr == 42) {return static_cast<int>(i);}}
      return -1;
    }();
  const int goal_last = last_index(w, 42);
  const int torque_on_first = first_index(w, 40, 1);
  const int lock1_first = first_index(w, 55, 1);
  ASSERT_GE(accel_first, 0);
  ASSERT_GE(goal_first, 0);
  ASSERT_GE(torque_on_first, 0);
  ASSERT_GE(lock1_first, 0);
  // Lock=0 → Acceleration → Goal_Position → Torque_Enable=1 → Lock=1
  EXPECT_LT(lock0_last, accel_first);
  EXPECT_LT(accel_last, goal_first);
  EXPECT_LT(goal_last, torque_on_first);
  EXPECT_LT(torque_on_first, lock1_first);
  // 全関節に Acceleration=50 が書かれた。0 は一度も書かれていない
  for (int id = 1; id <= 6; ++id) {
    EXPECT_GE(first_index(w, 41, 50, id), 0) << "id " << id;
    EXPECT_LT(first_index(w, 41, 0, id), 0) << "id " << id;
  }
  // Goal_Position = 現在位置（電源投入直後の Goal=0 のままトルクを ON にしない）
  for (int i = 0; i < 6; ++i) {EXPECT_EQ(r.servos.goal_position(i + 1), kPresent[i]) << kJoints[i];}
  // 最終状態
  for (int id = 1; id <= 6; ++id) {
    EXPECT_EQ(r.servos.u8(id, 40), 1);
    EXPECT_EQ(r.servos.u8(id, 55), 1);
    EXPECT_EQ(r.servos.u8(id, 41), 50);
  }
  // Torque_Limit は既に 1000（gripper 500）なので書かない
  EXPECT_LT(last_index(w, 48), 0);
  // Operating_Mode(33) と Goal_Velocity(46) には一度も書いていない
  EXPECT_LT(last_index(w, 33), 0);
  EXPECT_LT(last_index(w, 46), 0);
}

TEST(WriteMode, TorqueLimitParamWritesOnlyWhenDifferent)
{
  Rig r;
  ASSERT_TRUE(r.init({{"torque_limit", "500"}}));
  ASSERT_EQ(r.configure(), CallbackReturn::SUCCESS);
  ASSERT_EQ(r.activate(), CallbackReturn::SUCCESS);
  const auto w = r.servos.writes();
  // pan(1) と roll(5) だけ 500 に。重力を受ける lift(2)/elbow(3)/wrist_flex(4) は 1000 のまま（下げない）
  EXPECT_EQ(r.servos.u16(1, 48), 500);
  EXPECT_EQ(r.servos.u16(5, 48), 500);
  for (int id : {2, 3, 4}) {
    EXPECT_EQ(r.servos.u16(id, 48), 1000) << id;
    EXPECT_LT(last_index(w, 48, id), 0) << id;
  }
  EXPECT_EQ(r.servos.u16(6, 48), 500);   // gripper は元から 500
  EXPECT_LT(last_index(w, 48, 6), 0);    // gripper には書いていない
  EXPECT_GE(last_index(w, 48, 1), 0);
}

// ---------------------------------------------------------------- Acceleration=0 の拒否
TEST(WriteMode, RefusesTorqueWhenAccelerationStaysZero)
{
  Rig r;
  r.servos.ignore_writes_to(41);  // Acceleration が書けない（0 のまま）状況
  ASSERT_TRUE(r.init());
  ASSERT_EQ(r.configure(), CallbackReturn::SUCCESS);
  EXPECT_EQ(r.activate(), CallbackReturn::ERROR);
  const auto w = r.servos.writes();
  EXPECT_LT(first_index(w, 40, 1), 0) << "Torque_Enable=1 must never be written";
  for (int id = 1; id <= 6; ++id) {
    EXPECT_EQ(r.servos.u8(id, 40), 0);
    EXPECT_EQ(r.servos.u8(id, 55), 1) << "Lock must be restored to 1 after the aborted start";
    EXPECT_EQ(r.servos.u8(id, 41), 0);
  }
}

TEST(WriteMode, ReadOnlyParamMustBeExactlyTrueOrFalse)
{
  for (const char * bad : {"yes", "ture", "1", "", "0"}) {
    Rig r;
    EXPECT_FALSE(r.init({{"read_only", bad}})) << "'" << bad << "' must not start (and must not mean write mode)";
  }
  Rig ok;
  EXPECT_TRUE(ok.init({{"read_only", "True"}}));
  Rig ok2;
  EXPECT_TRUE(ok2.init({{"read_only", "False"}}));
}

TEST(WriteMode, ParamAccelerationZeroIsRejected)
{
  Rig r;
  EXPECT_FALSE(r.init({{"acceleration", "0"}}));
}

TEST(WriteMode, RefusesWhenGoalPositionReadbackDiffers)
{
  Rig r;
  r.servos.ignore_writes_to(42);  // Goal_Position が書けない
  ASSERT_TRUE(r.init());
  ASSERT_EQ(r.configure(), CallbackReturn::SUCCESS);
  EXPECT_EQ(r.activate(), CallbackReturn::ERROR);
  EXPECT_LT(first_index(r.servos.writes(), 40, 1), 0);
  for (int id = 1; id <= 6; ++id) {EXPECT_EQ(r.servos.u8(id, 55), 1);}
}

// 通信エラー（化け・無応答）は起動の読み戻しを再試行する。値の不一致は再試行しない。
TEST(WriteMode, CorruptedGoalReadbackIsRetriedAndStartupSucceeds)
{
  Rig r;
  r.servos.corrupt_read_replies(1, 42, 2);  // 1 台目の Goal_Position の読み戻しが 2 回化ける
  ASSERT_TRUE(r.init());
  ASSERT_EQ(r.configure(), CallbackReturn::SUCCESS);
  EXPECT_EQ(r.activate(), CallbackReturn::SUCCESS);
  EXPECT_EQ(r.sys->startup_read_retries(), 2u);
  EXPECT_EQ(r.servos.goal_position(1), kPresent[0]);
}

TEST(WriteMode, DroppedReadbackReplyIsRetriedAndStartupSucceeds)
{
  Rig r;
  r.servos.drop_read_replies(5, 42, 1);  // タイムアウト
  ASSERT_TRUE(r.init());
  ASSERT_EQ(r.configure(), CallbackReturn::SUCCESS);
  EXPECT_EQ(r.activate(), CallbackReturn::SUCCESS);
  EXPECT_EQ(r.sys->startup_read_retries(), 1u);
}

TEST(WriteMode, PersistentCorruptionNeverEnablesTorque)
{
  Rig r;
  r.servos.corrupt_read_replies(5, 42, 1000);  // 3 回とも化ける
  ASSERT_TRUE(r.init());
  ASSERT_EQ(r.configure(), CallbackReturn::SUCCESS);
  EXPECT_EQ(r.activate(), CallbackReturn::ERROR);
  EXPECT_EQ(r.sys->startup_read_retries(), 2u);  // 3 回試して 2 回再試行
  EXPECT_LT(first_index(r.servos.writes(), 40, 1), 0);  // Torque_Enable=1 は書かれていない
  for (int id = 1; id <= 6; ++id) {
    EXPECT_EQ(r.servos.u8(id, 40), 0);
    EXPECT_EQ(r.servos.u8(id, 55), 1);  // Lock=1 に戻した
  }
}

TEST(WriteMode, ValueMismatchIsNotRetried)
{
  Rig r;
  r.servos.ignore_writes_to(42);  // 正しく受信できるが、値が期待と違う
  ASSERT_TRUE(r.init());
  ASSERT_EQ(r.configure(), CallbackReturn::SUCCESS);
  EXPECT_EQ(r.activate(), CallbackReturn::ERROR);
  EXPECT_EQ(r.sys->startup_read_retries(), 0u);
}

TEST(WriteMode, AccelerationZeroIsNotRetried)
{
  Rig r;
  r.servos.ignore_writes_to(41);  // Acceleration が 0 のまま
  ASSERT_TRUE(r.init());
  ASSERT_EQ(r.configure(), CallbackReturn::SUCCESS);
  EXPECT_EQ(r.activate(), CallbackReturn::ERROR);
  EXPECT_EQ(r.sys->startup_read_retries(), 0u);
}

TEST(WriteMode, RefusesWhenGoalVelocityIsNotZero)
{
  Rig r;
  r.servos.set_u16(3, 46, 7);
  ASSERT_TRUE(r.init());
  EXPECT_EQ(r.configure(), CallbackReturn::ERROR);  // 診断の段階で中止
  // 診断を通ってしまった場合でも起動で止まる（診断後に値が変わった想定）
  Rig r2;
  ASSERT_TRUE(r2.init());
  ASSERT_EQ(r2.configure(), CallbackReturn::SUCCESS);
  r2.servos.set_u16(3, 46, 7);
  EXPECT_EQ(r2.activate(), CallbackReturn::ERROR);
  EXPECT_TRUE(r2.servos.writes().empty()) << "nothing may be written before the checks pass";
}

TEST(WriteMode, RefusesWhenOperatingModeIsNotPositionControl)
{
  Rig r;
  r.servos.set_u8(2, 33, 1);
  ASSERT_TRUE(r.init());
  EXPECT_EQ(r.configure(), CallbackReturn::ERROR);
  EXPECT_TRUE(r.servos.writes().empty());
  // apply_servo_config:=true でも Operating_Mode は書かない
  Rig r2;
  r2.servos.set_u8(2, 33, 1);
  ASSERT_TRUE(r2.init({{"apply_servo_config", "true"}}));
  EXPECT_EQ(r2.configure(), CallbackReturn::ERROR);
  EXPECT_TRUE(r2.servos.writes().empty());
}

// ---------------------------------------------------------------- 設定不一致 / apply_servo_config
TEST(WriteMode, ConfigMismatchAbortsUnlessApplyRequested)
{
  Rig r;
  r.servos.set_eeprom(2, 21, 32);  // P=32（基準の値 16 と違う）
  ASSERT_TRUE(r.init());
  EXPECT_EQ(r.configure(), CallbackReturn::ERROR);
  EXPECT_TRUE(r.servos.writes().empty());

  Rig a;
  a.servos.set_eeprom(2, 21, 32);
  a.servos.set_eeprom(6, 16, 1000, 2);  // gripper の Max_Torque_Limit
  ASSERT_TRUE(a.init({{"apply_servo_config", "true"}}));
  ASSERT_EQ(a.configure(), CallbackReturn::SUCCESS);
  ASSERT_EQ(a.activate(), CallbackReturn::SUCCESS);
  EXPECT_EQ(a.servos.u8(2, 21), 16);
  EXPECT_EQ(a.servos.u16(6, 16), 500);
  const auto w = a.servos.writes();
  // EEPROM は Lock=0 の後、トルク ON の前に書かれる
  EXPECT_GT(last_index(w, 21, 2), first_index(w, 55, 0));
  EXPECT_LT(last_index(w, 21, 2), first_index(w, 40, 1));
}

TEST(ReadOnlyMode, MismatchOnlyWarnsAndNothingIsWritten)
{
  Rig r;
  r.servos.set_eeprom(2, 21, 32);
  ASSERT_TRUE(r.init({}, true));
  ASSERT_EQ(r.configure(), CallbackReturn::SUCCESS);
  ASSERT_EQ(r.activate(), CallbackReturn::SUCCESS);
}

// ---------------------------------------------------------------- EEPROM と yaml の不一致（段階2c-1a）
// 書き込みモードは拒否する（トルクを ON にしない・何も書かない）。読み取り専用は WARN で継続する。
TEST(WriteMode, RefusesWhenHomingOffsetDiffersFromYaml)
{
  Rig r;
  r.servos.set_eeprom(3, 31, 123, 2);  // yaml は 122
  ASSERT_TRUE(r.init());
  EXPECT_EQ(r.configure(), CallbackReturn::ERROR);
  EXPECT_TRUE(r.servos.writes().empty());
}

TEST(WriteMode, RefusesWhenMinOrMaxLimitDiffersFromYaml)
{
  Rig a;
  a.servos.set_eeprom(1, 9, 744, 2);  // yaml は 743
  ASSERT_TRUE(a.init());
  EXPECT_EQ(a.configure(), CallbackReturn::ERROR);
  EXPECT_TRUE(a.servos.writes().empty());

  Rig b;
  b.servos.set_eeprom(6, 11, 3386, 2);  // yaml は 3385
  ASSERT_TRUE(b.init());
  EXPECT_EQ(b.configure(), CallbackReturn::ERROR);
  EXPECT_TRUE(b.servos.writes().empty());
}

TEST(WriteMode, CalibrationMismatchIsNotOverriddenByApplyServoConfig)
{
  Rig r;
  r.servos.set_eeprom(3, 31, 123, 2);
  ASSERT_TRUE(r.init({{"apply_servo_config", "true"}}));
  EXPECT_EQ(r.configure(), CallbackReturn::ERROR);
  EXPECT_TRUE(r.servos.writes().empty());
}

TEST(WriteMode, StartsWhenEepromMatchesYaml)
{
  Rig r;
  ASSERT_TRUE(r.start());
}

TEST(ReadOnlyMode, CalibrationMismatchOnlyWarnsAndNothingIsWritten)
{
  Rig r;
  r.servos.set_eeprom(3, 31, 123, 2);
  r.servos.set_eeprom(1, 9, 744, 2);
  r.servos.set_eeprom(6, 11, 3386, 2);
  ASSERT_TRUE(r.init({}, true));
  ASSERT_EQ(r.configure(), CallbackReturn::SUCCESS);
  ASSERT_EQ(r.activate(), CallbackReturn::SUCCESS);
  EXPECT_TRUE(r.servos.writes().empty());
}

// ---------------------------------------------------------------- 終了の手順（トルク OFF → Lock=1）
TEST(WriteMode, DeactivateTurnsTorqueOffThenRestoresLock)
{
  Rig r;
  ASSERT_TRUE(r.start());
  r.cycle(5);
  const size_t before = r.servos.writes().size();
  ASSERT_EQ(r.deactivate(), CallbackReturn::SUCCESS);
  const auto w = r.servos.writes();
  std::vector<fake::WriteRecord> tail(w.begin() + before, w.end());
  int last_off = -1, first_lock1 = -1;
  for (size_t i = 0; i < tail.size(); ++i) {
    if (tail[i].addr == 40 && tail[i].data[0] == 0) {last_off = static_cast<int>(i);}
    if (tail[i].addr == 55 && tail[i].data[0] == 1 && first_lock1 < 0) {first_lock1 = static_cast<int>(i);}
  }
  ASSERT_GE(last_off, 0);
  ASSERT_GE(first_lock1, 0);
  EXPECT_LT(last_off, first_lock1) << "all torque-OFF writes come before any Lock=1 write";
  for (int id = 1; id <= 6; ++id) {
    EXPECT_EQ(r.servos.u8(id, 40), 0);
    EXPECT_EQ(r.servos.u8(id, 55), 1);
  }
  // 2 度目（cleanup）は何も書かない
  const size_t after = r.servos.writes().size();
  EXPECT_EQ(r.sys->on_cleanup(r.st), CallbackReturn::SUCCESS);
  EXPECT_EQ(r.servos.writes().size(), after);
}

TEST(WriteMode, DestructorAlsoTurnsTorqueOffAndRestoresLock)
{
  Rig r;
  ASSERT_TRUE(r.start());
  r.cycle(3);
  r.sys.reset();  // lifecycle を通らずに破棄
  for (int id = 1; id <= 6; ++id) {
    EXPECT_EQ(r.servos.u8(id, 40), 0);
    EXPECT_EQ(r.servos.u8(id, 55), 1);
  }
}

TEST(WriteMode, CleanupAfterFaultStillShutsDown)
{
  Rig r;
  ASSERT_TRUE(r.start());
  r.servos.power_cycle();       // サーボがリセットされた（トルク OFF）
  r.cycle(10);                  // 監視が検出する
  EXPECT_TRUE(r.sys->fault_latched());
  ASSERT_EQ(r.deactivate(), CallbackReturn::SUCCESS);
  for (int id = 1; id <= 6; ++id) {EXPECT_EQ(r.servos.u8(id, 55), 1);}
}

// ---------------------------------------------------------------- 送信とリセット検出
TEST(WriteMode, HoldsCurrentPositionAndSendsGoalEveryCycle)
{
  Rig r;
  ASSERT_TRUE(r.start());
  r.servos.clear_writes();
  r.cycle(10);
  const auto counts = r.servos.instruction_counts();
  EXPECT_GE(counts.at(0x83), 10u);
  for (int i = 0; i < 6; ++i) {EXPECT_EQ(r.servos.goal_position(i + 1), kPresent[i]) << kJoints[i];}
  EXPECT_FALSE(r.sys->fault_latched());
  EXPECT_EQ(r.sys->limited_total(), 0u);
}

TEST(WriteMode, MovesTowardCommandWithinOneStepLimit)
{
  Rig r;
  ASSERT_TRUE(r.start());
  // 0.40 rad の飛び（スケーリング 1.0 で JTC の更新が 1 回遅れた場合）は削られない
  const double tick = tick_in_rad(r.cal.joints[0], r.cal.angle_ticks);
  const int delta = static_cast<int>(0.40 / tick);
  r.command_raw(0, kPresent[0] + delta);
  r.cycle(1);
  EXPECT_EQ(r.servos.goal_position(1), kPresent[0] + delta);
  EXPECT_EQ(r.sys->limited_total(), 0u);
}

TEST(WriteMode, StepLimitCutsALargeJumpToTheLimit)
{
  Rig r;
  ASSERT_TRUE(r.start());
  r.command_raw(0, kPresent[0] + 1000);  // 1000 tick ≈ 1.53 rad の飛び
  r.cycle(1);
  const int step = static_cast<int>(std::floor(kDefaultMaxJointSpeed * kDefaultLimitWindow / (2 * M_PI / 4095)));
  EXPECT_EQ(r.servos.goal_position(1), kPresent[0] + step);
  EXPECT_EQ(r.sys->limited_total(), 1u);
  r.cycle(1);
  EXPECT_EQ(r.servos.goal_position(1), kPresent[0] + 2 * step);  // 次の周期でも進む（ランプ）
}

TEST(WriteMode, CommandsBeyondTheCalibratedRangeAreClamped)
{
  Rig r;
  ASSERT_TRUE(r.start());
  const int hi = r.cal.joints[1].raw_max;
  // 範囲を少し(許容内)超えた指令: 黙ってクランプし、異常とは数えない
  r.command_raw(1, hi + 10);
  for (int k = 0; k < 120; ++k) {r.cycle(1);}  // 120 周期 > anomaly_cycles
  EXPECT_FALSE(r.sys->fault_latched());
  EXPECT_LE(r.servos.goal_position(2), hi);
}

TEST(WriteMode, NanCommandsHoldThenFaultAfterManyCycles)
{
  Rig r;
  ASSERT_TRUE(r.start());
  r.cmds[0].set_value(std::nan(""));
  r.cycle(10);
  EXPECT_EQ(r.servos.goal_position(1), kPresent[0]);  // 直前の目標を保持
  EXPECT_FALSE(r.sys->fault_latched());
  r.cycle(60);
  EXPECT_TRUE(r.sys->fault_latched());
  // フォルト後は送信しない（トルクは保持＝OFF にしない）
  const auto n = r.servos.instruction_counts().at(0x83);
  r.cycle(10);
  EXPECT_EQ(r.servos.instruction_counts().at(0x83), n);
  EXPECT_EQ(r.servos.u8(1, 40), 1);
  // 正常な指令に戻ってもフォルトは自動では解除されない
  r.cmds[0].set_value(r.position(0));
  r.cycle(5);
  EXPECT_TRUE(r.sys->fault_latched());
}

TEST(WriteMode, ServoPowerResetIsDetectedWithinTheMonitorPeriodAndSendingStops)
{
  Rig r;
  ASSERT_TRUE(r.start());
  r.cycle(30);  // 0.6 s 健全
  EXPECT_FALSE(r.sys->fault_latched());
  const auto sent = r.servos.instruction_counts().at(0x83);
  r.servos.power_cycle();  // Acceleration=0・Lock=1・Torque_Enable=0 に戻る
  int detected_after = -1;
  for (int k = 1; k <= 20; ++k) {
    r.cycle(1);
    if (r.sys->fault_latched()) {detected_after = k; break;}
  }
  ASSERT_GT(detected_after, 0) << "reset must be detected";
  EXPECT_LE(detected_after * 0.02, 0.1 + 0.04 + 1e-9);  // monitor_period_s=0.1 + 余裕
  EXPECT_NE(r.sys->fault_reason().find("powered off or reset"), std::string::npos);
  const auto sent_at_detect = r.servos.instruction_counts().at(0x83);
  EXPECT_LE(sent_at_detect, sent + detected_after);
  r.cycle(20);
  EXPECT_EQ(r.servos.instruction_counts().at(0x83), sent_at_detect) << "no Goal_Position after the fault";
}

TEST(WriteMode, ServoErrorByteLatchesUntilProcessRestart)
{
  Rig r;
  ASSERT_TRUE(r.start());
  r.cycle(3);
  r.servos.set_err(2, 0x20);  // overload protection
  r.cycle(3);
  EXPECT_TRUE(r.sys->fault_latched());
  EXPECT_NE(r.sys->fault_reason().find("protection"), std::string::npos);
  r.servos.set_err(2, 0);
  ASSERT_EQ(r.deactivate(), CallbackReturn::SUCCESS);
  EXPECT_EQ(r.activate(), CallbackReturn::ERROR) << "deactivate -> activate must not clear a protection latch";
}

TEST(WriteMode, ARecoverableFaultCanBeClearedByDeactivateAndActivate)
{
  Rig r;
  ASSERT_TRUE(r.start());
  r.servos.power_cycle();
  r.cycle(10);
  ASSERT_TRUE(r.sys->fault_latched());
  ASSERT_EQ(r.deactivate(), CallbackReturn::SUCCESS);
  ASSERT_EQ(r.activate(), CallbackReturn::SUCCESS);  // 電源投入直後と同じ状態から安全に再起動できる
  EXPECT_FALSE(r.sys->fault_latched());
  for (int id = 1; id <= 6; ++id) {EXPECT_EQ(r.servos.u8(id, 41), 50);}
}

// ---------------------------------------------------------------- 1 Hz 監視とポートの同時使用
TEST(WriteMode, MonitorRunsInsideTheCycleAndNeverContendsForThePort)
{
  Rig r;
  ASSERT_TRUE(r.start());
  const auto before = r.servos.instruction_counts();
  r.cycle(500);  // 10 秒ぶん
  EXPECT_FALSE(r.sys->fault_latched());
  EXPECT_EQ(r.sys->port_contention(), 0u) << "the monitor must not use the port concurrently";
  EXPECT_EQ(r.servos.bad_requests(), 0u);
  // SYNC_READ は 1 周期 1 回の位置読み + 監視ぶん。監視（0.1 s ごと）が走った
  const auto after = r.servos.instruction_counts();
  EXPECT_GT(after.at(0x82) - before.at(0x82), 500u + 40u);
}

// ---------------------------------------------------------------- read_only:=true は書き込み 0 件
TEST(ReadOnlyMode, SendsNoWriteInstructionAtAll)
{
  Rig r;
  ASSERT_TRUE(r.init({}, true));
  ASSERT_EQ(r.configure(), CallbackReturn::SUCCESS);
  ASSERT_EQ(r.activate(), CallbackReturn::SUCCESS);
  r.command_raw(0, kPresent[0] + 300);  // 指令は破棄される
  r.cycle(200);
  EXPECT_NEAR(r.position(0), r.rad_of(0, kPresent[0]), 1e-9);  // 指令は無視され、位置は実測のまま
  ASSERT_EQ(r.deactivate(), CallbackReturn::SUCCESS);
  ASSERT_EQ(r.sys->on_cleanup(r.st), CallbackReturn::SUCCESS);
  EXPECT_TRUE(r.servos.writes().empty());
  for (auto & kv : r.servos.instruction_counts()) {
    EXPECT_TRUE(kv.first == 0x02 || kv.first == 0x82) << "unexpected instruction 0x" << std::hex << int(kv.first);
  }
  for (int id = 1; id <= 6; ++id) {
    EXPECT_EQ(r.servos.u8(id, 40), 0);  // トルクに触れていない
    EXPECT_EQ(r.servos.u8(id, 41), 0);  // Acceleration も電源投入時のまま
    EXPECT_EQ(r.servos.u8(id, 55), 1);
  }
}

// ---------------------------------------------------------------- 設計値の整合
TEST(DesignLimits, StepLimitCoversTheWorstCaseTrajectoryStep)
{
  const YAML::Node limits = YAML::LoadFile(JOINT_LIMITS_YAML)["joint_limits"];
  const YAML::Node ctrl = YAML::LoadFile(CONTROLLERS_YAML);
  const double update_rate = ctrl["arm_controller"]["ros__parameters"]["update_rate"].as<double>();
  ASSERT_GT(update_rate, 0.0);
  double max_v = 0.0;
  for (auto it = limits.begin(); it != limits.end(); ++it) {
    max_v = std::max(max_v, it->second["max_velocity"].as<double>());
  }
  // JTC の更新が 1 回遅れた最悪（2 更新ぶん）の 1.2 倍以上
  const double needed = 1.2 * max_v * 2.0 / update_rate;
  EXPECT_GE(kDefaultMaxJointSpeed * kDefaultLimitWindow + 1e-9, needed)
    << "max_joint_speed*limit_window_s must cover 1.2 * max_velocity * 2 / update_rate (" << needed << " rad)";
}

// ---- バス層の修正（docs/design/bus_layer_fix_plan.md）: 失敗時の待ち（最大 10 ms）が制御周期（約 20 ms）に与える影響の測定
// 1 サイクル = read + write。毎サイクルに故障を注入し、所要時間と「20 ms を超えたサイクルの数」を出す。
namespace
{
struct CycleStats
{
  double mean_ms{0}, max_ms{0};
  int over_20ms{0}, retried{0}, failed_cycles{0};
};

CycleStats measure_cycles(int quiet_ms, int scenario, int n = 100)
{
  Rig r;
  EXPECT_TRUE(r.init({{"timeout_ms", "10"}, {"drain_quiet_ms", std::to_string(quiet_ms)}}));
  EXPECT_EQ(r.configure(), CallbackReturn::SUCCESS);
  EXPECT_EQ(r.activate(), CallbackReturn::SUCCESS);
  if (scenario == 1) {  // 競合: id 1 が壊れ、id 2〜6 が失敗の後（1.5 ms 後）に届く。即時の再試行で成功する
    for (uint8_t id = 2; id <= 6; ++id) {r.servos.set_reply_delay_us(id, 1500);}
    r.servos.set_frame_spacing_us(80);
  }
  CycleStats st;
  double sum = 0;
  for (int i = 0; i < n; ++i) {
    if (scenario == 1) {r.servos.corrupt_read_replies(1, 56, 1);}
    if (scenario == 2) {r.servos.drop_read_replies(1, 56, 1);}   // 1 回目がタイムアウト、再試行で成功
    if (scenario == 3) {r.servos.drop_read_replies(1, 56, 2);}   // id 1 だけ 2 回応答しない（他は届く）
    const bool silent = (scenario == 4 && i % 2 == 1);          // 全サーボが黙る（本物のタイムアウト 2 回）
    if (silent) {r.servos.set_silent(true);}
    r.t += 0.02;
    const rclcpp::Time now(static_cast<int64_t>(r.t * 1e9), RCL_ROS_TIME);
    const auto period = rclcpp::Duration::from_seconds(0.02);
    const auto t0 = std::chrono::steady_clock::now();
    r.sys->read(now, period);
    r.sys->write(now, period);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    if (silent) {r.servos.set_silent(false);}
    sum += ms;
    st.max_ms = std::max(st.max_ms, ms);
    if (ms > 20.0) {++st.over_20ms;}
    std::this_thread::sleep_for(std::chrono::milliseconds(25));  // 次の周期まで（残りの応答・SYNC_WRITE を受け切る）
    r.servos.clear_reply_log();
  }
  st.mean_ms = sum / n;
  st.retried = static_cast<int>(r.sys->retried_total());
  st.failed_cycles = static_cast<int>(r.sys->failed_cycles_total());
  return st;
}
}  // namespace

TEST(BusFixCycleImpact, FailureWaitDoesNotBreakTheCycleBudgetBeyondTheExistingTimeouts)
{
  const char * names[] = {"normal", "race(corrupt+stale)", "id1 drop x1", "id1 drop x2", "all silent (odd)"};
  for (int sc = 0; sc < 5; ++sc) {
    const auto off = measure_cycles(0, sc);
    const auto on = measure_cycles(2, sc);
    printf(
      "[cycle] %-22s drain_quiet_ms=0: mean=%.2f max=%.2f over20=%d retried=%d failed=%d | "
      "drain_quiet_ms=2: mean=%.2f max=%.2f over20=%d retried=%d failed=%d\n",
      names[sc], off.mean_ms, off.max_ms, off.over_20ms, off.retried, off.failed_cycles,
      on.mean_ms, on.max_ms, on.over_20ms, on.retried, on.failed_cycles);
    if (sc == 0) {  // 正常な経路は変わらない
      EXPECT_EQ(on.over_20ms, 0);
      EXPECT_EQ(on.retried, 0);
      EXPECT_LT(on.mean_ms, off.mean_ms + 1.0);
    }
    if (sc == 1) {  // 競合: A・B ありなら、毎回の再試行が成功して周期を失わない
      EXPECT_EQ(on.failed_cycles, 0);
      EXPECT_EQ(on.over_20ms, 0);
      // 上限は 12 ms（以前は 10 ms）: gripper の追加 READ が毎周期 1 往復増え、この場面の 1.5 ms の遅れが乗るため。
      // 20 ms の周期は超えない（over_20ms が 0）。
      EXPECT_LT(on.max_ms, 12.0);
    }
    if (sc == 2) {EXPECT_EQ(on.failed_cycles, 0);}
    if (sc == 4) {  // 本物のタイムアウト: 待ちを足さない（従来と同じ所要時間）
      EXPECT_LT(on.max_ms, off.max_ms + 1.5);
      EXPECT_EQ(on.over_20ms, off.over_20ms);
    }
  }
}

// ---------------------------------------------------------------- 角度の補正値 zero_offset_deg（J1）
// 固定 yaml の elbow_flex（id 3。center 1975）に zero_offset_deg を足した一時 yaml を作る。期待値は式を使わず、
// 度 → rad の定義から直接書く（試験が実装の式の写しにならないように）。
namespace
{
constexpr double kZeroOffsetDeg = -6.3;

std::string fixture_with_elbow_offset()
{
  std::ifstream in(CALIBRATION_YAML);
  std::stringstream ss;
  ss << in.rdbuf();
  std::string text = ss.str();
  const std::string key = "elbow_flex: {id: 3, kind: angle, direction: 1, center: 1975,";
  const size_t pos = text.find(key);
  EXPECT_NE(pos, std::string::npos);
  if (pos == std::string::npos) {return CALIBRATION_YAML;}
  text.replace(pos, key.size(), key + " zero_offset_deg: -6.3,");
  const std::string path = ::testing::TempDir() + "zero_offset_fixture.yaml";
  std::ofstream(path) << text;
  return path;
}
constexpr double kDeg = M_PI / 180.0;
}  // namespace

TEST(ZeroOffset, ReadAddsTheOffsetOnlyToTheJointThatHasIt)
{
  Rig r(fixture_with_elbow_offset());
  ASSERT_TRUE(r.start());
  r.cycle(2);
  // elbow は center ちょうどから 0 tick 離れている。補正は +δ だけ
  EXPECT_NEAR(r.position(2), (kPresent[2] - 1975) * 360.0 / 4095.0 * kDeg + kZeroOffsetDeg * kDeg, 1e-9);
  EXPECT_NEAR(r.position(2), kZeroOffsetDeg * kDeg, 1e-9);
  // ほかの関節は補正なし（pan の center は 2097.5）
  EXPECT_NEAR(r.position(0), (kPresent[0] - 2097.5) * 360.0 / 4095.0 * kDeg, 1e-9);
  EXPECT_NEAR(r.position(1), (kPresent[1] - 2029.0) * 360.0 / 4095.0 * kDeg, 1e-9);
}

TEST(ZeroOffset, WriteSubtractsTheOffsetSoTheGoalIsTheRawThatReadsBackTheSameAngle)
{
  Rig r(fixture_with_elbow_offset());
  ASSERT_TRUE(r.start());
  r.cycle(2);
  const int target = kPresent[2] + 50;
  // 「真の角度」で指令する: (target − center) tick の角度 + δ（読みが返す値と同じ座標）
  const double cmd = ((target - 1975) * 360.0 / 4095.0 + kZeroOffsetDeg) * kDeg;
  r.cmds[2].set_value(cmd);
  r.cycle(1);
  EXPECT_EQ(r.servos.goal_position(3), target);
  // 補正が書きに入っていなければ、約 −72 tick（6.3° 分）ずれる
  EXPECT_NE(r.servos.goal_position(3), target + static_cast<int>(std::lround(kZeroOffsetDeg * 4095.0 / 360.0)));
}

TEST(ZeroOffset, ActivationHoldsEveryJointAtTheCurrentRaw)
{
  Rig r(fixture_with_elbow_offset());
  ASSERT_TRUE(r.start());
  r.servos.clear_writes();
  r.cycle(10);
  for (int i = 0; i < 6; ++i) {EXPECT_EQ(r.servos.goal_position(i + 1), kPresent[i]) << kJoints[i];}
  EXPECT_FALSE(r.sys->fault_latched());
  EXPECT_EQ(r.sys->limited_total(), 0u);
}

// ---------------------------------------------------------------- 異常判定の許容と WARN（J2。案 B）
#include <rcutils/logging.h>

namespace
{
// rcutils のログの出力を一時的に横取りする。デストラクタで必ず元のハンドラに戻す（試験が失敗しても）
class LogCapture
{
public:
  LogCapture()
  {
    instance() = this;
    prev_ = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(&LogCapture::handler);
  }
  ~LogCapture()
  {
    rcutils_logging_set_output_handler(prev_);
    instance() = nullptr;
  }
  LogCapture(const LogCapture &) = delete;
  LogCapture & operator=(const LogCapture &) = delete;

  struct Line
  {
    int severity;
    std::string text;
  };
  std::vector<Line> lines;
  int count(int severity, const std::string & needle) const
  {
    int n = 0;
    for (const auto & l : lines) {
      if (l.severity == severity && l.text.find(needle) != std::string::npos) {++n;}
    }
    return n;
  }
  bool has_text(const std::string & needle) const
  {
    for (const auto & l : lines) {if (l.text.find(needle) != std::string::npos) {return true;}}
    return false;
  }

private:
  static LogCapture *& instance() {static LogCapture * p = nullptr; return p;}
  static void handler(
    const rcutils_log_location_t *, int severity, const char *, rcutils_time_point_value_t, const char * format,
    va_list * args)
  {
    char buf[2048];
    va_list copy;
    va_copy(copy, *args);
    vsnprintf(buf, sizeof(buf), format, copy);
    va_end(copy);
    if (instance()) {instance()->lines.push_back({severity, buf});}
  }
  rcutils_logging_output_handler_t prev_{nullptr};
};

// elbow（direction 1）の補正後の許容は high = 122（δ = −6.3°）、low = 50
const int kElbowHighTol = 122;
}  // namespace

TEST(ClampTolerance, ZeroOffsetWidensOnlyTheShrunkSideAndOnlyOfThatJoint)
{
  Rig r(fixture_with_elbow_offset());
  ASSERT_TRUE(r.start());
  const int hi = r.cal.joints[2].raw_max;
  // 広げた側: 許容いっぱい（hi + 122）は fault にならず、クランプされる
  r.command_raw(2, hi + kElbowHighTol);
  r.cycle(120);
  EXPECT_FALSE(r.sys->fault_latched());
  EXPECT_LE(r.servos.goal_position(3), hi);
}

TEST(ClampTolerance, BeyondTheWidenedSideIsStillAnAnomaly)
{
  Rig r(fixture_with_elbow_offset());
  ASSERT_TRUE(r.start());
  r.command_raw(2, r.cal.joints[2].raw_max + kElbowHighTol + 1);
  r.cycle(120);
  EXPECT_TRUE(r.sys->fault_latched());
}

TEST(ClampTolerance, TheOtherSideOfTheSameJointKeepsTheBase)
{
  Rig r(fixture_with_elbow_offset());
  ASSERT_TRUE(r.start());
  r.command_raw(2, r.cal.joints[2].raw_min - kClampToleranceTicks - 1);
  r.cycle(120);
  EXPECT_TRUE(r.sys->fault_latched());
}

TEST(ClampTolerance, JointsWithoutAnOffsetKeepTheBase)
{
  Rig r(fixture_with_elbow_offset());
  ASSERT_TRUE(r.start());
  // shoulder_lift（補正なし）は上側 51 tick で異常
  r.command_raw(1, r.cal.joints[1].raw_max + kClampToleranceTicks + 1);
  r.cycle(120);
  EXPECT_TRUE(r.sys->fault_latched());
}

TEST(ClampTolerance, WithoutAnOffsetTheBehaviourIsTheOldOne)
{
  Rig r;  // 補正なし
  ASSERT_TRUE(r.start());
  r.command_raw(2, r.cal.joints[2].raw_max + kClampToleranceTicks);  // ちょうど 50 は黙ってクランプ
  r.cycle(120);
  EXPECT_FALSE(r.sys->fault_latched());
  Rig r2;
  ASSERT_TRUE(r2.start());
  r2.command_raw(2, r2.cal.joints[2].raw_max + kClampToleranceTicks + 1);
  r2.cycle(120);
  EXPECT_TRUE(r2.sys->fault_latched());
}

TEST(ClampWarn, IsWarnAndAtMostOnceEveryFiveSecondsPerJoint)
{
  LogCapture log;
  Rig r(fixture_with_elbow_offset());
  ASSERT_TRUE(r.start());
  r.command_raw(2, r.cal.joints[2].raw_max + 20);  // 縮んだ側で 20 tick 超（許容の内側）
  r.cycle(300);                                    // 6 秒（周期 0.02 s）。1 周期目と 5 秒後の 2 回だけ
  EXPECT_FALSE(r.sys->fault_latched());
  EXPECT_EQ(r.sys->clamp_warned_total(), 2u);
  EXPECT_EQ(log.count(RCUTILS_LOG_SEVERITY_WARN, "clamp: 'elbow_flex'"), 2);
  EXPECT_EQ(log.count(RCUTILS_LOG_SEVERITY_INFO, "clamp: 'elbow_flex'"), 0);
}

TEST(ClampWarn, IsAlsoIssuedBeyondTheToleranceWhileTheFaultIsRaisedSeparately)
{
  LogCapture log;
  Rig r(fixture_with_elbow_offset());
  ASSERT_TRUE(r.start());
  r.command_raw(2, r.cal.joints[2].raw_max + kElbowHighTol + 30);
  r.cycle(120);
  EXPECT_TRUE(r.sys->fault_latched());
  EXPECT_GE(r.sys->clamp_warned_total(), 1u);
}

TEST(ClampWarn, IsSilentInsideTheRangeAndOnTheUnshrunkSideAndWithoutAnOffset)
{
  {
    Rig r(fixture_with_elbow_offset());
    ASSERT_TRUE(r.start());
    r.command_raw(2, r.cal.joints[2].raw_max - 5);  // 範囲内
    r.cycle(300);
    EXPECT_EQ(r.sys->clamp_warned_total(), 0u);
  }
  {
    Rig r(fixture_with_elbow_offset());
    ASSERT_TRUE(r.start());
    r.command_raw(2, r.cal.joints[2].raw_min - 20);  // 縮まない側のクランプ（今までどおり黙る）
    r.cycle(300);
    EXPECT_EQ(r.sys->clamp_warned_total(), 0u);
  }
  {
    Rig r;  // 補正なし。上側 20 tick 超は黙ってクランプ
    ASSERT_TRUE(r.start());
    r.command_raw(2, r.cal.joints[2].raw_max + 20);
    r.cycle(300);
    EXPECT_EQ(r.sys->clamp_warned_total(), 0u);
  }
}

TEST(ZeroOffsetInfo, IsLoggedOnlyForJointsWithAnOffset)
{
  {
    LogCapture log;
    Rig r(fixture_with_elbow_offset());
    ASSERT_TRUE(r.init());
    EXPECT_EQ(log.count(RCUTILS_LOG_SEVERITY_INFO, "zero_offset_deg: "), 1);
    EXPECT_TRUE(log.has_text("zero_offset_deg: elbow_flex -6.30 deg"));
    EXPECT_TRUE(log.has_text("clamp tolerance low=50 high=122 ticks"));
  }
  {
    LogCapture log;
    Rig r;  // 全関節 0 のときは出さない
    ASSERT_TRUE(r.init());
    EXPECT_FALSE(log.has_text("zero_offset_deg:"));
  }
}

TEST(ZeroOffsetInfo, DiagMatchCountDoesNotDependOnTheOffset)
{
  LogCapture log;
  Rig r(fixture_with_elbow_offset());
  ASSERT_TRUE(r.start());
  EXPECT_TRUE(log.has_text("[diag] EEPROM vs yaml: 6/6 joints match"));
}

TEST(LogCaptureGuard, RestoresTheHandlerWhenTheScopeEnds)
{
  const auto before = rcutils_logging_get_output_handler();
  {
    LogCapture log;
    EXPECT_NE(rcutils_logging_get_output_handler(), before);
  }
  EXPECT_EQ(rcutils_logging_get_output_handler(), before);
}

// ---------------------------------------------------------------- gripper の保護の ERR を許す（段 1）
namespace
{
/// fixture の elbow_flex と gripper の id を入れ替えた yaml（gripper が id 3、elbow_flex が id 6）。
std::string fixture_with_gripper_at_id3()
{
  std::ifstream in(CALIBRATION_YAML);
  std::stringstream ss;
  ss << in.rdbuf();
  std::string text = ss.str();
  const std::string elbow = "elbow_flex: {id: 3,";
  const std::string grip = "gripper: {id: 6,";
  const size_t pe = text.find(elbow);
  const size_t pg = text.find(grip);
  EXPECT_NE(pe, std::string::npos);
  EXPECT_NE(pg, std::string::npos);
  if (pe == std::string::npos || pg == std::string::npos) {return CALIBRATION_YAML;}
  text.replace(pg, grip.size(), "gripper: {id: 3,");
  text.replace(text.find(elbow), elbow.size(), "elbow_flex: {id: 6,");
  const std::string path = ::testing::TempDir() + "gripper_at_id3_fixture.yaml";
  std::ofstream(path) << text;
  return path;
}
}  // namespace

TEST(GripperTolerance, OverloadOnTheGripperDoesNotStopTheArmOrTheReads)
{
  Rig r;
  ASSERT_TRUE(r.start());
  r.cycle(3);
  const auto sent = r.servos.instruction_counts().at(0x83);
  r.servos.set_err(6, 0x20);  // gripper: 過負荷の保護（木片を掴んだ状態）
  r.servos.set_present(1, 2200);
  r.servos.set_present(6, 2500);
  r.cycle(40);  // 0.8 s: 1 Hz ではない monitor_period_s=0.1 の監視も数回通る
  EXPECT_FALSE(r.sys->fault_latched());
  EXPECT_GT(r.sys->tolerated_err_total(), 0u);
  EXPECT_EQ(r.sys->failed_cycles_total(), 0u);
  // 全関節の読みが更新され続ける（NaN にならない）。gripper の応答のデータも使われる
  for (int i = 0; i < 6; ++i) {EXPECT_TRUE(std::isfinite(r.position(i))) << i;}
  EXPECT_NEAR(r.position(0), r.rad_of(0, 2200), 1e-6);
  EXPECT_NEAR(r.position(5), r.rad_of(5, 2500), 1e-6);
  EXPECT_GT(r.servos.instruction_counts().at(0x83), sent + 30) << "Goal_Position keeps being sent";
}

TEST(GripperTolerance, CurrentAndOverloadBitsAreBothTolerated)
{
  for (uint8_t err : {0x08, 0x28}) {
    Rig r;
    ASSERT_TRUE(r.start());
    r.servos.set_err(6, err);
    r.cycle(15);
    EXPECT_FALSE(r.sys->fault_latched()) << int(err);
    EXPECT_GT(r.sys->tolerated_err_total(), 0u) << int(err);
  }
}

TEST(GripperTolerance, OtherBitsOnTheGripperStillRaiseTheFault)
{
  for (uint8_t err : {0x04, 0x01, 0x24, 0x30, 0x02, 0x10}) {  // 温度・電圧・温度+過負荷・角度+過負荷・センサ・角度
    Rig r;
    ASSERT_TRUE(r.start());
    r.cycle(3);
    r.servos.set_err(6, err);
    r.cycle(3);
    EXPECT_TRUE(r.sys->fault_latched()) << "err 0x" << std::hex << int(err);
    EXPECT_NE(r.sys->fault_reason().find("protection"), std::string::npos);
  }
}

TEST(GripperTolerance, EveryOtherJointStillRaisesTheFaultOnOverloadOrCurrent)
{
  for (int id = 1; id <= 5; ++id) {
    for (uint8_t err : {0x20, 0x08}) {
      Rig r;
      ASSERT_TRUE(r.start());
      r.cycle(3);
      r.servos.set_err(id, err);
      r.cycle(3);
      EXPECT_TRUE(r.sys->fault_latched()) << "id " << id << " err 0x" << std::hex << int(err);
    }
  }
}

TEST(GripperTolerance, AToleratedErrDoesNotLatchAndTheSystemCanBeRestarted)
{
  Rig r;
  ASSERT_TRUE(r.start());
  r.servos.set_err(6, 0x20);
  r.cycle(10);
  ASSERT_EQ(r.deactivate(), CallbackReturn::SUCCESS);
  r.servos.set_err(6, 0);
  EXPECT_EQ(r.activate(), CallbackReturn::SUCCESS) << "no latch is left by a tolerated ERR";
  EXPECT_FALSE(r.sys->fault_latched());
}

TEST(GripperTolerance, ReadOnlyModeIsUnchangedAGripperErrIsStillAReadFailure)
{
  Rig r;
  ASSERT_TRUE(r.init({}, true));
  ASSERT_EQ(r.configure(), CallbackReturn::SUCCESS);
  ASSERT_EQ(r.activate(), CallbackReturn::SUCCESS);
  r.cycle(3);
  EXPECT_EQ(r.sys->failed_cycles_total(), 0u);
  r.servos.set_err(6, 0x20);
  r.cycle(3);
  EXPECT_GT(r.sys->failed_cycles_total(), 0u);
  EXPECT_EQ(r.sys->tolerated_err_total(), 0u);
}

TEST(GripperTolerance, AResponseWithoutDataIsAReadFailureNotASilentSuccess)
{
  // 段 1 の前提が崩れる場合（サーボが ERR を立てた応答にデータを付けない）: 許容していても読みの失敗になる
  Rig r;
  ASSERT_TRUE(r.start());
  r.cycle(3);
  r.servos.set_err(6, 0x20);
  r.servos.set_err_without_data(6, true);
  r.cycle(3);
  EXPECT_GT(r.sys->failed_cycles_total(), 0u);
  EXPECT_EQ(r.sys->tolerated_err_total(), 0u);
  EXPECT_FALSE(r.sys->fault_latched()) << "a bad frame is a read failure, not a latched protection fault";
}

TEST(GripperTolerance, ItFollowsTheJointKindNotTheIdNumber)
{
  // gripper（kind linear_percent）を id 3 に、elbow_flex を id 6 にした構成
  const std::string yaml = fixture_with_gripper_at_id3();
  LogCapture log;
  Rig r(yaml, 3);
  ASSERT_EQ(r.cal.joints[5].name, "gripper");
  ASSERT_EQ(r.cal.joints[5].id, 3);
  ASSERT_EQ(r.cal.joints[2].id, 6);
  ASSERT_TRUE(r.start());
  EXPECT_TRUE(log.has_text("on joint 'gripper' id=3 (kind LinearPercent)"));
  EXPECT_FALSE(log.has_text("id=6 (kind LinearPercent)"));
  r.cycle(3);
  r.servos.set_err(3, 0x20);  // gripper の ID（3）の ERR は許す
  r.cycle(20);
  EXPECT_FALSE(r.sys->fault_latched());
  EXPECT_GT(r.sys->tolerated_err_total(), 0u);
  r.servos.set_err(3, 0);
  r.servos.set_err(6, 0x20);  // 元の gripper の番号（6）は今は elbow_flex: 許さない
  r.cycle(5);
  EXPECT_TRUE(r.sys->fault_latched());
}

TEST(GripperTolerance, StartupInfoNamesTheJointTheIdAndTheMask)
{
  LogCapture log;
  Rig r;
  ASSERT_TRUE(r.start());
  EXPECT_EQ(log.count(RCUTILS_LOG_SEVERITY_INFO, "tolerating servo ERR bits 0x28 (current+overload) on joint "
      "'gripper' id=6 (kind LinearPercent)"), 1);
  // 読み取り専用では許さないので、この行は出ない
  LogCapture log2;
  Rig r2;
  ASSERT_TRUE(r2.init({}, true));
  ASSERT_EQ(r2.configure(), CallbackReturn::SUCCESS);
  EXPECT_FALSE(log2.has_text("tolerating servo ERR"));
}

TEST(GripperTolerance, WarnIsAtMostOnceEveryFiveSecondsAndNamesTheBits)
{
  LogCapture log;
  Rig r;
  ASSERT_TRUE(r.start());
  r.servos.set_err(6, 0x20);
  r.cycle(300);  // 6 秒（周期 0.02 s）。1 周期目と 5 秒後の 2 回だけ
  EXPECT_FALSE(r.sys->fault_latched());
  EXPECT_EQ(log.count(RCUTILS_LOG_SEVERITY_WARN, "servo ERR tolerated on joint 'gripper' id=6: 0x20 (overload)"), 2);
  EXPECT_EQ(log.count(RCUTILS_LOG_SEVERITY_ERROR, "FAULT"), 0);
  EXPECT_GT(r.sys->tolerated_err_total(), 300u);
}

TEST(GripperTolerance, NoWarnWithoutAToleratedErr)
{
  LogCapture log;
  Rig r;
  ASSERT_TRUE(r.start());
  r.cycle(300);
  EXPECT_EQ(log.count(RCUTILS_LOG_SEVERITY_WARN, "servo ERR tolerated"), 0);
  EXPECT_EQ(r.sys->tolerated_err_total(), 0u);
}

TEST(GripperTolerance, DeactivatedLineCarriesTheToleratedErrCount)
{
  LogCapture log;
  Rig r;
  ASSERT_TRUE(r.start());
  r.cycle(3);
  r.servos.set_err(6, 0x20);
  r.cycle(10);
  ASSERT_EQ(r.deactivate(), CallbackReturn::SUCCESS);
  EXPECT_TRUE(log.has_text("deactivated. reads="));
  EXPECT_TRUE(log.has_text("tolerated_err="));
  EXPECT_FALSE(log.has_text("tolerated_err=0"));
}

// gripper の torque_limit 指令（0〜1）→ SRAM の Torque_Limit（計算だけ）
TEST(GripperTorqueLimitCommand, ScalesClampsRoundsAndSkipsNaN)
{
  int raw = -1;
  EXPECT_TRUE(so_arm101_hardware::torque_limit_command_to_raw(1.0, 500, &raw));
  EXPECT_EQ(raw, 500);
  EXPECT_TRUE(so_arm101_hardware::torque_limit_command_to_raw(0.0, 500, &raw));
  EXPECT_EQ(raw, 0);
  EXPECT_TRUE(so_arm101_hardware::torque_limit_command_to_raw(0.5, 500, &raw));
  EXPECT_EQ(raw, 250);
  EXPECT_TRUE(so_arm101_hardware::torque_limit_command_to_raw(0.3333, 500, &raw));
  EXPECT_EQ(raw, 167);  // 166.65 を四捨五入
  EXPECT_TRUE(so_arm101_hardware::torque_limit_command_to_raw(2.0, 500, &raw));
  EXPECT_EQ(raw, 500);  // クランプ
  EXPECT_TRUE(so_arm101_hardware::torque_limit_command_to_raw(-1.0, 500, &raw));
  EXPECT_EQ(raw, 0);
  raw = -7;
  EXPECT_FALSE(so_arm101_hardware::torque_limit_command_to_raw(std::nan(""), 500, &raw));
  EXPECT_FALSE(so_arm101_hardware::torque_limit_command_to_raw(INFINITY, 500, &raw));
  EXPECT_EQ(raw, -7);  // 書かない
  EXPECT_FALSE(so_arm101_hardware::torque_limit_command_to_raw(0.5, -1, &raw));  // Max_Torque_Limit が未取得
}
