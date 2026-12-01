// Copyright 2026 so_arm101 authors. MIT License.
//
// measure / apply の試験。偽サーボ（pty）を使い、実機・実ポートは開かない。
#include <gtest/gtest.h>

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "so_arm101_calibration/apply.hpp"
#include "so_arm101_calibration/calibration_path.hpp"
#include "so_arm101_calibration/measure.hpp"
#include "so_arm101_calibration/version.hpp"
#include "test_rig.hpp"

using namespace so_arm101_calibration;  // NOLINT
using namespace rig;                    // NOLINT
namespace fs = std::filesystem;

namespace
{
/// 偽サーボの Present_Position を、actual（物理位置）から設定する。present = actual − Homing_Offset（mod 4096）。
void set_actual(Rig & r, int id, int actual)
{
  const int h = so_arm101_hardware::decode_sign_magnitude(r.servos.u16(id, 31), 11);
  int p = (actual - h) % 4096;
  if (p < 0) {p += 4096;}
  r.servos.set_present(id, p);
}

const int kCenter[] = {2000, 2100, 2200, 2300, 2064, 2400};
const int kLo[] = {-1300, -1100, -1000, -1200, -1900, -700};
const int kHi[] = {1300, 1100, 1000, 1200, 1901, 700};

struct Measure
{
  Rig & r;
  std::vector<std::string> prompts;
  MeasureIO io;
  int tick{0};
  int moving_gripper{1};  // 0 にすると gripper を動かさない
  explicit Measure(Rig & rig_) : r(rig_)
  {
    io.tick_ms = 0;
    io.center_samples = 3;
    io.wait_enter = [this](const std::string & p) {prompts.push_back(p); return true;};
    io.on_center_sample = [this](int) {
        for (int i = 0; i < 6; ++i) {set_actual(r, i + 1, kCenter[i]);}
      };
    io.on_tick = [this]() {
        ++tick;
        for (int i = 0; i < 6; ++i) {
          const int id = i + 1;
          if (id == 6 && !moving_gripper) {set_actual(r, id, kCenter[i]); continue;}
          const int d = tick == 1 ? kLo[i] : (tick == 2 ? kHi[i] : 0);
          set_actual(r, id, (kCenter[i] + d + 4096) % 4096);
        }
      };
    io.should_stop = [this]() {return tick >= 4;};
  }
  int run(MeasureFile * out, std::string * text = nullptr, const Options & opt = Options())
  {
    std::vector<std::string> kinds(6, "angle");
    kinds[5] = "linear_percent";
    std::ostringstream o;
    const int rc = run_measure(*r.bus, r.all, kinds, opt, io, o, out);
    if (text) {*text = o.str();}
    return rc;
  }
};

/// 偽サーボの今の状態から、検査済みの測定ファイルを作る（apply の試験用）。
MeasureFile make_measure(Rig & r)
{
  MeasureFile m;
  m.created = "2026-11-11T00:00:00";
  m.tool = "test";
  m.port = "fake";
  m.backup_file = "BACKUP.json";
  for (int i = 0; i < 6; ++i) {
    MeasuredJoint j;
    j.id = i + 1;
    j.name = r.all[i].name;
    j.kind = i == 5 ? "linear_percent" : "angle";
    j.actual_center = kCenter[i];
    j.measured_homing_offset = so_arm101_hardware::decode_sign_magnitude(r.servos.u16(j.id, 31), 11);
    j.new_homing_offset = kCenter[i] - 2047;
    j.actual_min = kCenter[i] + kLo[i];
    j.actual_max = kCenter[i] + kHi[i];
    j.new_min = 2047 + kLo[i];
    j.new_max = 2047 + kHi[i];
    j.new_center = (j.new_min + j.new_max) / 2.0;
    j.samples = 100;
    check_measured_joint(&j);
    m.joints.push_back(j);
  }
  return m;
}

struct ApplyRig
{
  Rig r;
  Backup b{r.backup()};
  MeasureFile m{make_measure(r)};
  std::string dir{std::string(::testing::TempDir()) + "apply_" + std::to_string(reinterpret_cast<uintptr_t>(this))};
  std::string yaml;
  ApplyRig()
  {
    fs::create_directories(dir);
    yaml = dir + "/follower_calibration.yaml";
    fs::copy_file(CALIBRATION_YAML, yaml, fs::copy_options::overwrite_existing);
  }
  ~ApplyRig() {std::error_code ec; fs::remove_all(dir, ec);}
  ApplyArgs args(bool write = true)
  {
    ApplyArgs a;
    a.measure = m;
    a.measure_path = "MEASURE.json";
    a.backup = b;
    a.backup_path = "BACKUP.json";
    a.all = r.all;
    a.opt.wait_ms = 0;
    a.write = write;
    a.yaml_path = yaml;
    a.fallback_yaml_path = dir + "/fallback.yaml";
    return a;
  }
  int run(const ApplyArgs & a, std::string * text = nullptr, bool confirm = true)
  {
    std::ostringstream o;
    const int rc = run_apply(*r.bus, a, [confirm]() {return confirm;}, o);
    if (text) {*text = o.str();}
    return rc;
  }
  bool eeprom_is_new(const std::vector<int> & ids)
  {
    for (int id : ids) {
      const auto & j = m.joints[id - 1];
      uint16_t h = 0;
      so_arm101_hardware::encode_sign_magnitude(j.new_homing_offset, 11, &h);
      const auto lim = written_limits(j);  // 書く値は縮めた後（gripper は測った値のまま）
      if (r.servos.u16(id, 31) != h || r.servos.u16(id, 9) != lim.first || r.servos.u16(id, 11) != lim.second) {return false;}
    }
    return true;
  }
  bool eeprom_is_backup() {return r.equals(b);}
  std::string yaml_text() {std::ifstream f(yaml); std::stringstream s; s << f.rdbuf(); return s.str();}
};
}  // namespace

// ---------------------------------------------------------------- measure
TEST(Measure, MeasuresCenterAndRangeWithoutWritingAnything)
{
  Rig r;
  Measure ms(r);
  MeasureFile m;
  std::string text;
  ASSERT_EQ(ms.run(&m, &text), kExitOk) << text;
  EXPECT_EQ(m.tool, tool_id());
  ASSERT_EQ(m.joints.size(), 6u);
  for (int i = 0; i < 6; ++i) {
    const auto & j = m.joints[i];
    EXPECT_EQ(j.actual_center, kCenter[i]) << j.name;
    EXPECT_EQ(j.new_homing_offset, kCenter[i] - 2047) << j.name;
    EXPECT_EQ(j.new_min, 2047 + kLo[i]) << j.name;
    EXPECT_EQ(j.new_max, 2047 + kHi[i]) << j.name;
    EXPECT_EQ(j.actual_min, kCenter[i] + kLo[i]) << j.name;
    EXPECT_TRUE(j.valid) << j.problems;
    EXPECT_GT(j.samples, 0);
  }
  EXPECT_EQ(m.joints[4].measured_homing_offset, 1164);  // 測定時の Homing_Offset（wrist_roll は 0/4095 をまたぐ）
  EXPECT_EQ(m.joints[4].new_max - m.joints[4].new_min, 3801);
  // トルクは既に OFF: 何も書かない（EEPROM にも Lock にも触れない）
  EXPECT_TRUE(r.servos.writes().empty());
  EXPECT_EQ(ms.prompts.size(), 1u);  // 中央の Enter だけ（脱力の確認は無し）。記録の終了の Enter は should_stop
}

TEST(Measure, OnlyTorqueEnableZeroIsWrittenWhenTorqueIsOn)
{
  Rig r;
  r.servos.set_u8(2, 40, 1);
  r.servos.set_u8(5, 40, 1);
  Measure ms(r);
  MeasureFile m;
  std::string text;
  ASSERT_EQ(ms.run(&m, &text), kExitOk) << text;
  const auto w = r.servos.writes();
  ASSERT_EQ(w.size(), 2u);
  for (const auto & rec : w) {
    EXPECT_EQ(rec.addr, 40);
    EXPECT_EQ(rec.data[0], 0);
  }
  EXPECT_EQ(r.servos.u8(2, 40), 0);
  EXPECT_EQ(ms.prompts.size(), 2u);  // 脱力の確認が加わる（記録の終了の Enter は should_stop）
  EXPECT_EQ(count_writes(w, 1, 40), 0);  // トルクが入っていない関節には書かない
}

TEST(Measure, TorqueThatCannotBeTurnedOffStopsTheMeasurement)
{
  Rig r;
  r.servos.set_u8(2, 40, 1);
  r.servos.ignore_writes_to(2, 40);
  Measure ms(r);
  MeasureFile m;
  std::string text;
  EXPECT_EQ(ms.run(&m, &text), kExitPrecondition) << text;
  EXPECT_TRUE(m.joints.empty());
}

TEST(Measure, ARefusedPromptWritesNothing)
{
  Rig r;
  r.servos.set_u8(2, 40, 1);
  Measure ms(r);
  ms.io.wait_enter = [](const std::string &) {return false;};
  MeasureFile m;
  EXPECT_EQ(ms.run(&m), kExitInput);
  EXPECT_TRUE(r.servos.writes().empty());
}

TEST(Measure, MovingDuringTheCenterReadingIsRejected)
{
  Rig r;
  Measure ms(r);
  ms.io.on_center_sample = [&](int k) {
      for (int i = 0; i < 6; ++i) {set_actual(r, i + 1, kCenter[i] + (i == 3 ? k * 20 : 0));}
    };
  MeasureFile m;
  std::string text;
  EXPECT_EQ(ms.run(&m, &text), kExitInput) << text;
  EXPECT_NE(text.find("wrist_flex"), std::string::npos);
  EXPECT_TRUE(m.joints.empty());
}

TEST(Measure, AJointThatWasNotMovedFailsTheCheckButTheResultIsKept)
{
  Rig r;
  Measure ms(r);
  ms.moving_gripper = 0;
  MeasureFile m;
  std::string text;
  EXPECT_EQ(ms.run(&m, &text), kExitInput) << text;
  ASSERT_EQ(m.joints.size(), 6u);
  EXPECT_FALSE(m.joints[5].valid);
  // 幅の下限は無い。動かさなかった関節は min == max になり、条件 min < max で落ちる
  EXPECT_NE(m.joints[5].problems.find("min >= max"), std::string::npos) << m.joints[5].problems;
  EXPECT_EQ(m.joints[5].problems.find("下限"), std::string::npos) << m.joints[5].problems;
  EXPECT_TRUE(m.joints[0].valid);
}

TEST(Measure, CenterAt4095GivesAnUnencodableHomingOffsetAndTravelBeyondHalfTurnIsInvalid)
{
  MeasuredJoint j;
  j.id = 1;
  j.name = "x";
  j.actual_center = 4095;
  j.new_homing_offset = 4095 - 2047;  // 2048: bit11 では表せない
  j.new_min = 1500;
  j.new_max = 2500;
  check_measured_joint(&j);
  EXPECT_FALSE(j.valid);
  EXPECT_NE(j.problems.find("bit11"), std::string::npos) << j.problems;
  MeasuredJoint k;
  k.actual_center = 2000;
  k.new_homing_offset = -47;
  k.new_min = -1;  // 中央から −2048 まで動いた
  k.new_max = 3000;
  check_measured_joint(&k);
  EXPECT_FALSE(k.valid);
  MeasuredJoint ok;
  ok.actual_center = 2000;
  ok.new_homing_offset = -47;
  ok.new_min = 500;
  ok.new_max = 3500;
  check_measured_joint(&ok);
  EXPECT_TRUE(ok.valid) << ok.problems;
  MeasuredJoint narrow = ok;  // 幅の下限は無い（判定はしない）: 幅 100 tick でも valid
  narrow.new_min = 2000;
  narrow.new_max = 2100;
  check_measured_joint(&narrow);
  EXPECT_TRUE(narrow.valid) << narrow.problems;
  EXPECT_EQ(actual_from_present(4000, 1164), 1068);  // mod 4096
  EXPECT_EQ(unwrap_delta(100, 4000), 196);
  EXPECT_EQ(unwrap_delta(4000, 100), -196);
}

TEST(Measure, CommErrorsWhileRecordingAreTolerated)
{
  Rig r;
  Measure ms(r);
  r.servos.corrupt_read_replies(1, 56, 3);
  MeasureFile m;
  std::string text;
  EXPECT_EQ(ms.run(&m, &text), kExitOk) << text;
}

// 上の試験の決定的な版（9609c35:docs/design/bus_layer_fix_plan.md の 4 章の 5）。id 1 の応答を 3 回壊し、id 2〜6 の応答を
// 1.5 ms 遅らせる（失敗の「後」に着く）。pty のスケジューリングの偶然に頼らず、古い応答が必ず残る。
TEST(Measure, CommErrorsWhileRecordingAreToleratedWithDelayedReplies)
{
  Rig r;
  Measure ms(r);
  r.servos.corrupt_read_replies(1, 56, 3);
  for (uint8_t id = 2; id <= 6; ++id) {r.servos.set_reply_delay_us(id, 1500);}
  r.servos.set_frame_spacing_us(80);
  MeasureFile m;
  std::string text;
  EXPECT_EQ(ms.run(&m, &text), kExitOk) << text;
}

TEST(Measure, RecordLineShowsTheBusCounters)
{
  Rig r;
  Measure ms(r);
  MeasureFile m;
  std::string text;
  ASSERT_EQ(ms.run(&m, &text), kExitOk) << text;
  EXPECT_NE(text.find("bus: flushed_requests="), std::string::npos) << text;
  // 健全なバス（偽サーボ）では、捨てたバイト・ID 違いは 0
  EXPECT_NE(text.find("drained_bytes=0 id_mismatch=0 answered_first=0"), std::string::npos) << text;
}

TEST(Measure, RefusesWhenAServoDoesNotAnswerOrIsNotAnSts3215)
{
  Rig r;
  r.servos.set_u16(3, 3, 776);
  Measure ms(r);
  MeasureFile m;
  EXPECT_EQ(ms.run(&m), kExitPrecondition);
  EXPECT_TRUE(r.servos.writes().empty());
}

// ---------------------------------------------------------------- 2 回 Enter・記録中の表示
TEST(Measure, TwoEntersCenterThenRecordImmediately)
{
  Rig r;
  Measure ms(r);
  std::vector<std::string> ev;
  ms.io.wait_enter = [&](const std::string & p) {ev.push_back("enter"); ms.prompts.push_back(p); return true;};
  auto center = ms.io.on_center_sample;
  ms.io.on_center_sample = [&, center](int k) {ev.push_back("center"); center(k);};
  ms.io.on_recording_start = [&]() {ev.push_back("flush");};
  auto tick = ms.io.on_tick;
  ms.io.on_tick = [&, tick]() {ev.push_back("tick"); tick();};
  MeasureFile m;
  std::string text;
  ASSERT_EQ(ms.run(&m, &text), kExitOk) << text;
  // Enter は中央の 1 回だけ（トルク OFF）。記録の開始に Enter は要らない
  EXPECT_EQ(std::count(ev.begin(), ev.end(), "enter"), 1);
  EXPECT_EQ(ev.front(), "enter");
  // 中央の測定 → 入力を捨てる（1 回）→ 記録
  const auto flush = std::find(ev.begin(), ev.end(), "flush");
  ASSERT_NE(flush, ev.end());
  EXPECT_EQ(std::count(ev.begin(), ev.end(), "flush"), 1);
  EXPECT_EQ(std::count(ev.begin(), flush, "center"), 3);
  EXPECT_EQ(std::count(ev.begin(), flush, "tick"), 0);
  EXPECT_GT(std::count(flush, ev.end(), "tick"), 0);
  EXPECT_EQ(std::count(flush, ev.end(), "center"), 0);
  // 表示の順序: 「中央を測定中」→「中央の測定 OK、記録中」→ 記録の統計
  const auto p1 = text.find("中央を測定中"), p2 = text.find("中央の測定 OK、記録中"), p3 = text.find("記録: 読み取り");
  ASSERT_NE(p1, std::string::npos);
  ASSERT_NE(p2, std::string::npos);
  ASSERT_NE(p3, std::string::npos);
  EXPECT_LT(p1, p2);
  EXPECT_LT(p2, p3);
}

TEST(Measure, TwoEntersWhenTorqueIsOnTheSupportEnterComesFirst)
{
  Rig r;
  r.servos.set_u8(2, 40, 1);
  Measure ms(r);
  MeasureFile m;
  std::string text;
  ASSERT_EQ(ms.run(&m, &text), kExitOk) << text;
  ASSERT_EQ(ms.prompts.size(), 2u);
  EXPECT_NE(ms.prompts[0].find("支えて"), std::string::npos);
  EXPECT_NE(ms.prompts[1].find("中央"), std::string::npos);
}

TEST(Measure, ARejectedCenterNeverStartsRecording)
{
  Rig r;
  Measure ms(r);
  int starts = 0;
  ms.io.on_recording_start = [&]() {++starts;};
  int ticks = 0;
  ms.io.on_tick = [&]() {++ticks;};
  ms.io.on_center_sample = [&](int k) {
      for (int i = 0; i < 6; ++i) {set_actual(r, i + 1, kCenter[i] + (i == 0 ? k * 30 : 0));}
    };
  MeasureFile m;
  std::string text;
  EXPECT_EQ(ms.run(&m, &text), kExitInput) << text;
  EXPECT_EQ(starts, 0);
  EXPECT_EQ(ticks, 0);
  EXPECT_EQ(text.find("記録中"), std::string::npos);
  EXPECT_TRUE(m.joints.empty());
}

TEST(LiveDisplay, NothingIsPrintedToStdoutWhileRecordingAndTheFinalTableIsPrintedOnce)
{
  Rig r;
  Measure ms(r);
  ms.io.live_every_ticks = 2;
  ms.io.recent_ticks = 2;
  ms.io.should_stop = [&]() {return ms.tick >= 8;};
  int frames = 0, ends = 0;
  std::vector<bool> recent;
  std::string out_at_first_frame;
  std::ostringstream o;
  ms.io.on_live = [&](const std::vector<LiveJoint> & v) {
      ++frames;
      recent.push_back(v[0].min_recent);
      if (frames == 1) {out_at_first_frame = o.str();}
    };
  ms.io.on_live_end = [&]() {++ends; EXPECT_EQ(frames, 4);};
  MeasureFile m;
  std::vector<std::string> kinds(6, "angle");
  kinds[5] = "linear_percent";
  ASSERT_EQ(run_measure(*r.bus, r.all, kinds, Options(), ms.io, o, &m), kExitOk) << o.str();
  const std::string text = o.str();
  EXPECT_EQ(frames, 4);  // 8 tick / 2
  EXPECT_EQ(ends, 1);
  EXPECT_EQ(ms.io.stats.live_frames, 4);
  // 記録中（最初のフレームの時点）に、標準出力へ 1 秒ごとの行などは出ていない。出ているのは記録の前の案内だけ
  EXPECT_EQ(out_at_first_frame.find("[0 s]"), std::string::npos);
  EXPECT_EQ(out_at_first_frame.find("記録を終えた時点"), std::string::npos);
  EXPECT_EQ(text.find(" s] "), std::string::npos);
  // 終わったときに、最後の表が 1 回だけ（見出しも 1 回）、その後に「記録: 読み取り」、測定結果の順
  auto count = [&](const std::string & k) {
      size_t n = 0;
      for (size_t pos = text.find(k); pos != std::string::npos; pos = text.find(k, pos + 1)) {++n;}
      return n;
    };
  EXPECT_EQ(count("記録を終えた時点"), 1u);
  EXPECT_EQ(count("  幅"), 1u) << text;  // 表の見出しも 1 回
  EXPECT_EQ(count("記録: 読み取り"), 1u);
  const auto p_table = text.find("記録を終えた時点"), p_stats = text.find("記録: 読み取り"), p_result = text.find("== 測定結果");
  ASSERT_NE(p_result, std::string::npos);
  EXPECT_LT(p_table, p_stats);
  EXPECT_LT(p_stats, p_result);
  // 最後の表の行は 6 関節ぶんで、* は付かない
  const std::string final_part = text.substr(p_table, p_stats - p_table);
  EXPECT_EQ(final_part.find('*'), std::string::npos) << final_part;
  // min は tick 1 で更新（kLo）。recent_ticks=2 なので、最初の枠（tick 2）では * が付き、最後の枠（tick 8）では消えている
  ASSERT_EQ(recent.size(), 4u);
  EXPECT_TRUE(recent.front());
  EXPECT_FALSE(recent.back());
}

TEST(LiveDisplay, WithoutADisplayTheRecordingStillWorksAndTheFinalTableIsPrinted)
{
  // /dev/tty が開けないとき（on_live が無い）: 表示なしで記録だけ続け、最後の表と結果は出る
  Rig r;
  Measure ms(r);
  MeasureFile m;
  std::string text;
  ASSERT_EQ(ms.run(&m, &text), kExitOk) << text;
  EXPECT_NE(text.find("記録を終えた時点"), std::string::npos);
  EXPECT_NE(text.find("== 測定結果"), std::string::npos);
  EXPECT_EQ(ms.io.stats.live_frames, 0);
}

TEST(LiveDisplay, DisplayDoesNotChangeTheReadCadence)
{
  // 表示（整形・on_live・ログ行）を付けても、記録の読み取りの回数と間隔は付けないときと同じ。
  // 回数は決定的に等しい（1 周期に SYNC_READ を 1 回）。間隔は実時間なので、付けない場合との差を許容範囲で比べる。
  auto run_once = [](bool display, int * sync_reads, RecordStats * st) {
      Rig r;
      Measure ms(r);
      ms.io.tick_ms = 20;
      ms.io.center_samples = 3;
      ms.io.should_stop = [&]() {return ms.tick >= 60;};
      std::string sink;
      if (display) {
        ms.io.on_live = [&](const std::vector<LiveJoint> & v) {for (const auto & row : format_live_table(v)) {sink += row + "\n";}};
        ms.io.live_every_ticks = 10;
      }
      const auto before = r.servos.instruction_counts();
      MeasureFile m;
      std::string text;
      ASSERT_EQ(ms.run(&m, &text), kExitOk) << text;
      auto after = r.servos.instruction_counts();
      *sync_reads = static_cast<int>(after[0x82] - (before.count(0x82) ? before.at(0x82) : 0u));
      *st = ms.io.stats;
    };
  int reads_off = 0, reads_on = 0;
  RecordStats off, on;
  run_once(false, &reads_off, &off);
  run_once(true, &reads_on, &on);
  EXPECT_EQ(off.ticks, 60);
  EXPECT_EQ(on.ticks, 60);
  EXPECT_EQ(reads_off, 60 + 3);  // 記録 60 回 + 中央 3 回
  EXPECT_EQ(reads_on, reads_off);
  EXPECT_EQ(off.read_failures, 0);
  EXPECT_EQ(on.read_failures, 0);
  EXPECT_EQ(on.live_frames, 6);
  EXPECT_LT(on.mean_interval_ms, off.mean_interval_ms * 1.25 + 3.0)
    << "表示あり " << on.mean_interval_ms << " ms / なし " << off.mean_interval_ms << " ms";
  EXPECT_LT(on.live_max_ms, 5.0) << "表示 1 回の最大 " << on.live_max_ms << " ms";
}

TEST(MeasureFileIo, RoundTripAndCorruptionAreDetected)
{
  Rig r;
  Measure ms(r);
  MeasureFile m;
  ASSERT_EQ(ms.run(&m), kExitOk);
  const std::string path = std::string(::testing::TempDir()) + "measure_rt.json";
  std::string err;
  ASSERT_TRUE(save_measure_file(path, m, &err)) << err;
  MeasureFile back;
  ASSERT_TRUE(load_measure_file(path, &back, &err)) << err;
  EXPECT_EQ(measure_to_json(back), measure_to_json(m));
  std::remove(path.c_str());

  const std::string good = measure_to_json(m);
  MeasureFile out;
  EXPECT_FALSE(parse_measure(good.substr(0, good.size() / 2), &out, &err));
  EXPECT_FALSE(parse_measure("", &out, &err));
  auto replace = [&](const std::string & a, const std::string & b) {
      std::string t = good;
      const auto p = t.find(a);
      EXPECT_NE(p, std::string::npos) << a;
      t.replace(p, a.size(), b);
      return t;
    };
  EXPECT_FALSE(parse_measure(replace("\"new_min\": 747", "\"new_min\": 748"), &out, &err));  // 編集（new_center と矛盾）
  EXPECT_FALSE(err.empty());
  EXPECT_FALSE(parse_measure(replace("\"actual_min\": 700", "\"actual_min\": 701"), &out, &err));  // 他に冗長な項目が無い → チェックサム
  EXPECT_NE(err.find("checksum"), std::string::npos) << err;
  EXPECT_FALSE(parse_measure(replace("\"valid\": true", "\"valid\": false"), &out, &err));
  EXPECT_FALSE(parse_measure(replace("\"schema_version\": 2", "\"schema_version\": 3"), &out, &err));
  EXPECT_NE(err.find("unsupported schema_version"), std::string::npos) << err;
  EXPECT_FALSE(parse_measure(replace("\"schema_version\": 2", "\"schema_version\": 0"), &out, &err));
  // schema_version は 2 以上ならチェックサムに入る: 2 を 1 に書き換えると検出される
  EXPECT_FALSE(parse_measure(replace("\"schema_version\": 2", "\"schema_version\": 1"), &out, &err));
  EXPECT_NE(err.find("checksum"), std::string::npos) << err;
  // 旧形式（1）のファイルは読める。ただし 1 を 2 に書き換えて新形式に見せかけることはできない
  MeasureFile old = m;
  old.schema_version = 1;
  const std::string old_text = measure_to_json(old);
  MeasureFile old_back;
  ASSERT_TRUE(parse_measure(old_text, &old_back, &err)) << err;
  EXPECT_EQ(old_back.schema_version, 1);
  EXPECT_FALSE(measure_not_applicable_reason(old_back).empty());
  EXPECT_TRUE(measure_not_applicable_reason(m).empty());
  std::string forged = old_text;
  forged.replace(forged.find("\"schema_version\": 1"), 19, "\"schema_version\": 2");
  EXPECT_FALSE(parse_measure(forged, &out, &err));
  EXPECT_NE(err.find("checksum"), std::string::npos) << err;
}

TEST(Apply, TheBusCountersAreNotPrintedWhenEverythingSucceeds)
{
  ApplyRig t;
  std::string text;
  EXPECT_EQ(t.run(t.args(), &text), kExitOk) << text;
  EXPECT_EQ(text.find("bus: flushed_requests="), std::string::npos) << text;
}

TEST(Apply, DryRunAndRefusedConfirmationWriteNothing)
{
  ApplyRig t;
  std::string text;
  EXPECT_EQ(t.run(t.args(false), &text), kExitOk);
  EXPECT_TRUE(t.r.servos.writes().empty());
  EXPECT_NE(text.find("dry-run"), std::string::npos) << text;
  EXPECT_EQ(t.run(t.args(true), &text, false), kExitInput);
  EXPECT_TRUE(t.r.servos.writes().empty());
  EXPECT_TRUE(t.eeprom_is_backup());
}

TEST(Apply, AnOldFormatMeasureFileIsRefusedAndNothingIsWritten)
{
  ApplyRig x;
  x.m.schema_version = 1;
  std::string text;
  EXPECT_EQ(x.run(x.args(true), &text), kExitInput) << text;
  EXPECT_NE(text.find("旧形式"), std::string::npos) << text;
  EXPECT_TRUE(x.r.servos.writes().empty());
  EXPECT_TRUE(x.eeprom_is_backup());
  // dry-run でも同じ（旧形式は書く予定も出さない）
  EXPECT_EQ(x.run(x.args(false), &text), kExitInput) << text;
}

TEST(Apply, RefusesWhenTheEepromDiffersFromTheBackup)
{
  ApplyRig t;
  t.r.servos.set_eeprom(3, 9, 870, 2);  // バックアップの後で誰かが変えた
  std::string text;
  EXPECT_EQ(t.run(t.args(), &text), kExitPrecondition) << text;
  EXPECT_TRUE(t.r.servos.writes().empty());
  EXPECT_NE(text.find("バックアップと違う"), std::string::npos) << text;
}

TEST(Apply, RefusesWhenTheHomingOffsetAtMeasurementDiffersFromTheEeprom)
{
  ApplyRig t;
  t.m.joints[1].measured_homing_offset += 5;
  std::string text;
  EXPECT_EQ(t.run(t.args(), &text), kExitPrecondition) << text;
  EXPECT_TRUE(t.r.servos.writes().empty());
}

TEST(Apply, RefusesAnInvalidOrIncompleteMeasurementAndABackupThatCannotRestore)
{
  ApplyRig t;
  t.m.joints[2].new_min = t.m.joints[2].new_max;  // min >= max → 検査に落ちる
  EXPECT_EQ(t.run(t.args()), kExitInput);
  ApplyRig n;  // 縮めると min >= max になる（幅 40 tick）: 今の条件で拒否される。新しい検査は無い
  n.m.joints[0].new_min = 2000;
  n.m.joints[0].new_max = 2040;
  n.m.joints[0].new_center = 2020;
  n.m.joints[0].actual_min = 2000 - 2047 + n.m.joints[0].actual_center;
  n.m.joints[0].actual_max = n.m.joints[0].actual_min + 40;
  std::string n_text;
  EXPECT_EQ(n.run(n.args(), &n_text), kExitInput) << n_text;
  EXPECT_NE(n_text.find("min >= max"), std::string::npos) << n_text;
  ApplyRig u;
  u.m.joints.erase(u.m.joints.begin() + 4);
  EXPECT_EQ(u.run(u.args()), kExitInput);
  ApplyRig v;
  v.b.joints[0].model = 700;
  EXPECT_EQ(v.run(v.args()), kExitInput);
  ApplyRig w;
  w.b.joints.erase(w.b.joints.begin());
  EXPECT_EQ(w.run(w.args()), kExitInput);
  for (ApplyRig * x : {&t, &n, &u, &v, &w}) {EXPECT_TRUE(x->r.servos.writes().empty());}
}

TEST(Apply, WritesAllJointsInOrderThenUpdatesTheYamlOnce)
{
  ApplyRig t;
  const std::string before = t.yaml_text();
  std::string text;
  ASSERT_EQ(t.run(t.args(), &text), kExitOk) << text;
  EXPECT_TRUE(t.eeprom_is_new({1, 2, 3, 4, 5, 6}));
  const auto w = t.r.servos.writes();
  EXPECT_EQ(count_writes(w, 1, 40), 0);  // トルクには書かない
  for (int id = 1; id <= 6; ++id) {
    const int l0 = index_of(w, id, 55), h = index_of(w, id, 31), mn = index_of(w, id, 9), mx = index_of(w, id, 11);
    const int l1 = index_of(w, id, 55, l0 + 1);
    EXPECT_TRUE(l0 >= 0 && l0 < h && h < mn && mn < mx && mx < l1) << id;
    EXPECT_EQ(t.r.servos.u8(id, 55), 1);
  }
  EXPECT_EQ(w.size(), 6u * 5u);  // 書き込みは 1 回ずつ（巻き戻しなし）
  // yaml: 1 回だけ更新され、読み込めて、値が新しい
  EXPECT_NE(t.yaml_text(), before);
  const auto cal = so_arm101_hardware::load_calibration(t.yaml);
  ASSERT_EQ(cal.joints.size(), 6u);
  for (int i = 0; i < 6; ++i) {
    const auto & j = cal.joints[i];
    const auto lim = written_limits(t.m.joints[i]);
    EXPECT_EQ(j.raw_min, lim.first);
    EXPECT_EQ(j.raw_max, lim.second);
    EXPECT_EQ(j.eeprom.homing_offset, t.m.joints[i].new_homing_offset);
    EXPECT_EQ(j.eeprom.min_limit, lim.first);
    if (i < 5) {EXPECT_DOUBLE_EQ(j.center, t.m.joints[i].new_center);}
  }
  EXPECT_EQ(cal.angle_ticks, 4095);
  const YAML::Node y = YAML::LoadFile(t.yaml);
  EXPECT_EQ(y["source"]["kind"].as<std::string>(), "ros_calibrated");
  EXPECT_EQ(y["source"]["backup_file"].as<std::string>(), "BACKUP.json");
  EXPECT_FALSE(fs::exists(t.yaml + ".new"));
  // 書き込みモードの診断と同じ比較（EEPROM と yaml が一致）になる
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(t.r.servos.u16(i + 1, 9), cal.joints[i].eeprom.min_limit);
    EXPECT_EQ(t.r.servos.u16(i + 1, 11), cal.joints[i].eeprom.max_limit);
  }
}

TEST(Apply, FiveJointsAreWrittenInsetByTwentyTicksAndTheGripperAsMeasured)
{
  ApplyRig t;
  const MeasureFile measured = t.m;
  std::string dry;
  ASSERT_EQ(t.run(t.args(false), &dry), kExitOk) << dry;
  // dry-run の「書き込む値」の表に、縮めた後の値が出る（shoulder_pan: 測った min 747 → 767）
  EXPECT_NE(dry.find("shoulder_pan (id 1) Min_Position_Limit: "), std::string::npos) << dry;
  EXPECT_NE(dry.find("-> " + std::to_string(2047 + kLo[0] + kLimitInsetTicks) + "\n"), std::string::npos) << dry;
  EXPECT_NE(dry.find("tick 内側"), std::string::npos) << dry;
  ASSERT_EQ(t.run(t.args()), kExitOk);
  const auto cal = so_arm101_hardware::load_calibration(t.yaml);
  for (int i = 0; i < 6; ++i) {
    const bool inset = i != 5;
    const int want_min = 2047 + kLo[i] + (inset ? kLimitInsetTicks : 0);
    const int want_max = 2047 + kHi[i] - (inset ? kLimitInsetTicks : 0);
    // EEPROM・yaml の min/max・yaml の eeprom.* の 3 つがそろう
    EXPECT_EQ(t.r.servos.u16(i + 1, 9), want_min) << i;
    EXPECT_EQ(t.r.servos.u16(i + 1, 11), want_max) << i;
    EXPECT_EQ(cal.joints[i].raw_min, want_min) << i;
    EXPECT_EQ(cal.joints[i].raw_max, want_max) << i;
    EXPECT_EQ(cal.joints[i].eeprom.min_limit, want_min) << i;
    EXPECT_EQ(cal.joints[i].eeprom.max_limit, want_max) << i;
    // center と Homing_Offset は測った値のまま
    EXPECT_EQ(cal.joints[i].eeprom.homing_offset, measured.joints[i].new_homing_offset) << i;
    if (i < 5) {EXPECT_DOUBLE_EQ(cal.joints[i].center, measured.joints[i].new_center) << i;}
  }
  // 測定ファイルの値（apply に渡した MeasureFile）は変わらない
  EXPECT_EQ(measure_to_json(t.m), measure_to_json(measured));
}

TEST(Apply, TheYamlThroughASymlinkIsUpdatedAtItsTargetAndTheLinkStays)
{
  ApplyRig t;
  const std::string link = t.dir + "/link.yaml";
  fs::create_symlink(t.yaml, link);
  ApplyArgs a = t.args();
  a.yaml_path = link;
  ASSERT_EQ(t.run(a), kExitOk);
  EXPECT_TRUE(fs::is_symlink(link));
  EXPECT_EQ(so_arm101_hardware::load_calibration(t.yaml).joints[0].raw_min, t.m.joints[0].new_min + kLimitInsetTicks);
}

TEST(Apply, AGroupOfJointsIsWrittenWithoutTouchingTheYamlOrTheOthers)
{
  ApplyRig t;
  const std::string before = t.yaml_text();
  ApplyArgs a = t.args();
  a.selected = {6};
  std::string text;
  ASSERT_EQ(t.run(a, &text), kExitOk) << text;
  EXPECT_TRUE(t.eeprom_is_new({6}));
  EXPECT_EQ(t.r.servos.u16(1, 31), t.b.joints[0].raw(CalibReg::HomingOffset));
  EXPECT_EQ(t.yaml_text(), before);
  EXPECT_NE(text.find("yaml は更新していない"), std::string::npos) << text;
  for (const auto & w : t.r.servos.writes()) {EXPECT_EQ(w.id, 6);}
  // C2 のあと: その関節だけバックアップへ戻せる
  RestoreArgs ra;
  ra.backup = t.b;
  ra.backup_path = "BACKUP.json";
  ra.all = t.r.all;
  ra.selected = {6};
  ra.opt.wait_ms = 0;
  ra.write = true;
  std::ostringstream o;
  EXPECT_EQ(run_restore(*t.r.bus, ra, []() {return true;}, o), kExitOk) << o.str();
  EXPECT_TRUE(t.eeprom_is_backup());
}

TEST(Apply, AFailureHalfwayRollsBackEveryJointWrittenInThisRun)
{
  ApplyRig t;
  const std::string before = t.yaml_text();
  t.r.servos.ignore_writes_to(3, 11);  // elbow_flex の Max が反映されない → 読み戻し不一致
  std::string text;
  EXPECT_EQ(t.run(t.args(), &text), kExitFailedAllOld) << text;
  EXPECT_NE(text.find("bus: flushed_requests="), std::string::npos) << text;  // 失敗のときだけ、バス層のカウンタを出す
  EXPECT_TRUE(t.eeprom_is_backup());
  EXPECT_EQ(t.yaml_text(), before);
  for (int id = 1; id <= 6; ++id) {EXPECT_EQ(t.r.servos.u8(id, 55), 1) << id;}
  const auto w = t.r.servos.writes();
  EXPECT_GE(index_of(w, 1, 31), 0);   // 関節 1・2 は新しい値が書かれた後、戻された
  EXPECT_EQ(count_writes(w, 1, 31), 2);
  EXPECT_EQ(count_writes(w, 2, 31), 2);
  EXPECT_EQ(count_writes(w, 4, 31), 0);  // 失敗した関節より後ろには進まない
  EXPECT_NE(text.find("read-back mismatch"), std::string::npos) << text;
  EXPECT_NE(text.find("[旧]"), std::string::npos) << text;
}

TEST(Apply, WhenTheRollbackAlsoFailsTheStateTableShowsOldNewUnknownAndRestoreWorksAfterAPowerCycle)
{
  ApplyRig t;
  t.r.servos.cut_power_after_writes(9);  // 関節 1 を書き終え、関節 2 の途中で落ちる
  std::string text;
  EXPECT_EQ(t.run(t.args(), &text), kExitPartial) << text;
  EXPECT_NE(text.find("so_arm101_calib restore --backup BACKUP.json --write"), std::string::npos) << text;
  EXPECT_NE(text.find("不明"), std::string::npos) << text;
  EXPECT_NE(text.find("yaml は更新していない"), std::string::npos) << text;
  EXPECT_EQ(so_arm101_hardware::load_calibration(t.yaml).joints[0].raw_min, 743);  // yaml は古いまま
  t.r.servos.restore_power();
  t.r.servos.power_cycle();
  EXPECT_FALSE(t.eeprom_is_backup());
  RestoreArgs ra;
  ra.backup = t.b;
  ra.backup_path = "BACKUP.json";
  ra.all = t.r.all;
  ra.opt.wait_ms = 0;
  ra.write = true;
  std::ostringstream o;
  ASSERT_EQ(run_restore(*t.r.bus, ra, []() {return true;}, o), kExitOk) << o.str();
  EXPECT_TRUE(t.eeprom_is_backup());
}

TEST(Apply, LockOneNotConfirmedExitsPartialAndAsksForAPowerCycle)
{
  ApplyRig t;
  t.r.servos.ignore_lock_one(2);
  std::string text;
  EXPECT_EQ(t.run(t.args(), &text), kExitPartial) << text;
  EXPECT_TRUE(t.eeprom_is_backup());  // 値は戻る
  EXPECT_EQ(t.r.servos.u8(2, 55), 0);
  EXPECT_NE(text.find("shoulder_lift"), std::string::npos);
  EXPECT_NE(text.find("電源を入れ直す"), std::string::npos) << text;
}

TEST(Apply, AFailureToUpdateTheYamlLeavesTheEepromNewAndExitsPartial)
{
  ApplyRig t;
  ApplyArgs a = t.args();
  a.yaml_path = t.dir + "/does_not_exist.yaml";
  std::string text;
  EXPECT_EQ(t.run(a, &text), kExitPartial) << text;
  EXPECT_TRUE(t.eeprom_is_new({1, 2, 3, 4, 5, 6}));
  EXPECT_NE(text.find("yaml を更新できなかった"), std::string::npos) << text;
}

TEST(Apply, TheFirstSessionOfCommErrorsIsRetriedButAMismatchIsNot)
{
  ApplyRig t;
  t.r.servos.drop_write_replies(1, 31, 2);
  t.r.servos.corrupt_read_replies(2, 9, 1);
  std::string text;
  ASSERT_EQ(t.run(t.args(), &text), kExitOk) << text;
  EXPECT_TRUE(t.eeprom_is_new({1, 2, 3, 4, 5, 6}));
}

TEST(Apply, TheRenderedYamlLoadsAndItsSourceIsShownInTheStartupLog)
{
  // apply が書いた yaml の source（ros_calibrated）を、ドライバの読み込みが説明の文字列にする（`file=?` にならない）
  ApplyRig t;
  const std::string text = render_calibration_yaml(
    t.yaml, t.m, "calibration_records/x/B.json", "calibration_records/x/M.json", "2026-11-11T19:43:04");
  const std::string path = t.dir + "/rendered.yaml";
  {std::ofstream(path) << text;}
  const auto cal = so_arm101_hardware::load_calibration(path);
  EXPECT_EQ(
    cal.source,
    "ros_calibrated, measure_file=calibration_records/x/M.json, backup_file=calibration_records/x/B.json, "
    "applied_at=2026-11-11T19:43:04, applied_by=" + tool_id());
  EXPECT_EQ(cal.source.find('?'), std::string::npos) << cal.source;
}

TEST(Apply, TheRenderedYamlKeepsTheOldFormat)
{
  ApplyRig t;
  const std::string text = render_calibration_yaml(t.yaml, t.m, "B.json", "M.json", "2026-11-11T00:00:00");
  EXPECT_NE(text.find("shoulder_pan: {id: 1, kind: angle, direction: 1, center: "), std::string::npos) << text;
  EXPECT_NE(text.find("gripper: {id: 6, kind: linear_percent, direction: 1, min: "), std::string::npos) << text;
  EXPECT_EQ(text.find("gripper: {id: 6, kind: linear_percent, direction: 1, center"), std::string::npos);
  EXPECT_NE(text.find("conversion: {angle_ticks: 4095}"), std::string::npos);
  // 出所の版は、測定ファイル・バックアップと同じ 1 か所の定数
  EXPECT_NE(text.find("applied_by: " + tool_id() + "\n"), std::string::npos) << text;
  EXPECT_EQ(text.find("0.1.0"), std::string::npos) << text;
}

// ---------------------------------------------------------------- zero_offset_deg の持ち越し（J3）
namespace
{
/// ApplyRig の yaml の elbow_flex（center 1975）に zero_offset_deg を足し、gripper には 0 を足す
void add_offsets(ApplyRig & t, const std::string & elbow, const std::string & gripper = "")
{
  std::string text = t.yaml_text();
  const std::string e = "elbow_flex: {id: 3, kind: angle, direction: 1, center: 1975,";
  ASSERT_NE(text.find(e), std::string::npos);
  text.replace(text.find(e), e.size(), e + " zero_offset_deg: " + elbow + ",");
  if (!gripper.empty()) {
    const std::string g = "gripper: {id: 6, kind: linear_percent, direction: 1,";
    ASSERT_NE(text.find(g), std::string::npos);
    text.replace(text.find(g), g.size(), g + " zero_offset_deg: " + gripper + ",");
  }
  std::ofstream(t.yaml, std::ios::trunc) << text;
}
}  // namespace

TEST(ApplyZeroOffset, TheRenderedYamlHasTheDefaultOnElbowOnlyAndLoadsAsZeroElsewhere)
{
  ApplyRig t;
  add_offsets(t, "-6.30", "0");  // 古い yaml に補正値があっても持ち越さない。elbow_flex は既定値、ほかは書かない
  const std::string text = render_calibration_yaml(t.yaml, t.m, "B.json", "M.json", "2026-11-16T00:00:00");
  EXPECT_NE(text.find("elbow_flex: {id: 3, kind: angle, direction: 1, center: 2047, zero_offset_deg: -5.1, min: "),
    std::string::npos) << text;
  size_t keys = 0;
  for (size_t p = text.find("zero_offset_deg:"); p != std::string::npos; p = text.find("zero_offset_deg:", p + 1)) {++keys;}
  EXPECT_EQ(keys, 1u) << text;  // elbow_flex の 1 行だけ（ヘッダーのコメントは数えない）
  const std::string path = t.dir + "/rendered_zo.yaml";
  {std::ofstream(path) << text;}
  const auto cal = so_arm101_hardware::load_calibration(path);
  EXPECT_EQ(cal.find("elbow_flex")->zero_offset_deg, kDefaultZeroOffsetDeg);
  EXPECT_EQ(cal.find("gripper")->zero_offset_deg, 0.0);
  EXPECT_EQ(cal.find("shoulder_lift")->zero_offset_deg, 0.0);
}

TEST(ApplyZeroOffset, TheHeaderCommentNamesBothCalibrations)
{
  ApplyRig t;
  const std::string text = render_calibration_yaml(t.yaml, t.m, "B.json", "M.json", "2026-11-16T00:00:00");
  const std::string head = text.substr(0, text.find("schema_version:"));
  EXPECT_NE(head.find("# zero_offset_deg は オフセットキャリブ（zero-offset calibration。9609c35:docs/design/zero_offset_calib_plan.md）の値。\n"),
    std::string::npos) << head;
  EXPECT_NE(head.find("# center・min・max・eeprom などは センターキャリブ（so_arm101_calib measure・apply）の値。\n"),
    std::string::npos) << head;
}

TEST(ApplyZeroOffset, TheHeaderCommentChangesNothingButComments)
{
  ApplyRig t;
  add_offsets(t, "-6.30", "0");
  const std::string text = render_calibration_yaml(t.yaml, t.m, "B.json", "M.json", "2026-11-16T00:00:00");
  // コメント行を全部消した残りが、コメントの 2 行を足す前と同じ形（キーと順序）であること:
  // 先頭のコメントは 5 行（元の 3 行と足した 2 行）で、その後に schema_version が来る
  size_t comments = 0;
  size_t pos = 0;
  while (text.compare(pos, 1, "#") == 0) {pos = text.find('\n', pos) + 1; ++comments;}
  EXPECT_EQ(comments, 5u) << text;
  EXPECT_EQ(text.compare(pos, 15, "schema_version:"), 0) << text;
  // 読み込みの結果（値）: 古い補正値は持ち越さず、elbow_flex は既定値
  const std::string path = t.dir + "/rendered_hdr.yaml";
  {std::ofstream(path) << text;}
  const auto cal = so_arm101_hardware::load_calibration(path);
  EXPECT_EQ(cal.find("elbow_flex")->zero_offset_deg, kDefaultZeroOffsetDeg);
  EXPECT_EQ(cal.angle_ticks, 4095);
}

TEST(ApplyZeroOffset, ANonNumberInTheOldYamlIsNotReadAnyMore)
{
  ApplyRig t;
  add_offsets(t, "[1, 2]");  // 補正値は持ち越さないので、古い yaml の値は読まない
  std::string text;
  EXPECT_NO_THROW(text = render_calibration_yaml(t.yaml, t.m, "B.json", "M.json", "x"));
  EXPECT_NE(text.find("zero_offset_deg: -5.1,"), std::string::npos) << text;  // 既定値だけ。古い値 [1, 2] は出ない
  EXPECT_EQ(text.find("[1, 2]"), std::string::npos) << text;
}

TEST(ApplyZeroOffset, AFullApplyWritesTheDefaultOnElbowInTheYamlFile)
{
  ApplyRig t;
  add_offsets(t, "-6.3");
  std::string text;
  ASSERT_EQ(t.run(t.args(), &text), kExitOk) << text;
  EXPECT_NE(t.yaml_text().find("zero_offset_deg: -5.1,"), std::string::npos) << t.yaml_text();
  EXPECT_EQ(so_arm101_hardware::load_calibration(t.yaml).find("elbow_flex")->zero_offset_deg, kDefaultZeroOffsetDeg);
  EXPECT_NE(text.find("yaml を更新した"), std::string::npos) << text;
}

TEST(ApplyZeroOffset, AGroupApplyLeavesAYamlWithAnOffsetUnchanged)
{
  ApplyRig t;
  add_offsets(t, "-6.3");
  const std::string before = t.yaml_text();
  ApplyArgs a = t.args();
  a.selected = {3};
  std::string text;
  ASSERT_EQ(t.run(a, &text), kExitOk) << text;
  EXPECT_EQ(t.yaml_text(), before);
}

TEST(ApplyZeroOffset, TheReloadCheckRefusesATextThatKeepsAnOffset)
{
  ApplyRig t;
  add_offsets(t, "-6.3");
  const std::string before = t.yaml_text();
  std::string good = render_calibration_yaml(t.yaml, t.m, "B.json", "M.json", "2026-11-16T00:00:00");
  std::string err;
  // 補正値を持ち越した text（0 に戻す変更の前の出力のつもり）
  std::string kept = good;
  const std::string at = "elbow_flex: {id: 3, kind: angle, direction: 1, center: 2047,";
  kept.replace(kept.find(at), at.size(), at + " zero_offset_deg: -6.3,");
  EXPECT_FALSE(update_calibration_yaml(t.yaml, kept, &err));
  EXPECT_NE(err.find("zero_offset_deg"), std::string::npos) << err;
  EXPECT_EQ(t.yaml_text(), before);
  EXPECT_FALSE(fs::exists(t.yaml + ".new"));
  // 既定値に直した text は通る
  EXPECT_TRUE(update_calibration_yaml(t.yaml, good, &err)) << err;
}

TEST(ApplyZeroOffset, TheDryRunShowsTheDefaultOnElbowAndTheOffsetsOfAPartialApply)
{
  {
    ApplyRig t;
    add_offsets(t, "-6.3");
    std::string text;
    ASSERT_EQ(t.run(t.args(false), &text), kExitOk) << text;  // 全関節: elbow_flex は既定値
    EXPECT_NE(text.find("elbow_flex: zero_offset_deg -6.3 -> -5.1"), std::string::npos) << text;
    EXPECT_NE(text.find("elbow_flex は既定値を書き"), std::string::npos) << text;
    ApplyArgs a = t.args(false);
    a.selected = {3};  // 部分: yaml を更新しないので、そのまま
    ASSERT_EQ(t.run(a, &text), kExitOk) << text;
    EXPECT_NE(text.find("elbow_flex: zero_offset_deg -6.3（そのまま）"), std::string::npos) << text;
    EXPECT_EQ(text.find("-> -5.1"), std::string::npos) << text;
  }
  {
    ApplyRig t;  // 今の yaml に補正値が無くても、全関節の dry-run は elbow_flex の行を出す。ほかの関節は出さない
    std::string text;
    ASSERT_EQ(t.run(t.args(false), &text), kExitOk) << text;
    EXPECT_NE(text.find("elbow_flex: zero_offset_deg 0 -> -5.1"), std::string::npos) << text;
    EXPECT_EQ(text.find("shoulder_lift: zero_offset_deg"), std::string::npos) << text;
    EXPECT_EQ(text.find("gripper: zero_offset_deg"), std::string::npos) << text;
  }
}

TEST(ApplyZeroOffset, TheCenterWarningAppearsFromTenTicksOnAndOnlyForJointsWithAnOffset)
{
  const struct {double shift; bool warn;} cases[] = {{9.5, false}, {10.0, true}, {-10.0, true}, {19.5, true}};
  for (const auto & c : cases) {
    ApplyRig t;
    add_offsets(t, "-6.3");
    ApplyArgs a = t.args(false);
    a.selected = {2, 3};  // 部分 apply（全関節は 0 に戻すので警告しない）
    a.measure.joints[2].new_center = 1975 + c.shift;  // elbow（補正あり）
    a.measure.joints[1].new_center = 2029 + 80;        // shoulder_lift（補正なし）は大きく動いても出ない
    std::string text;
    ASSERT_EQ(t.run(a, &text), kExitOk) << text;
    EXPECT_EQ(text.find("WARN  elbow_flex: center が") != std::string::npos, c.warn) << c.shift << "\n" << text;
    EXPECT_EQ(text.find("WARN  shoulder_lift"), std::string::npos) << text;
  }
}

TEST(ApplyZeroOffset, TheCenterWarningHasTheValuesAndOnlyChecksTheSelectedJoints)
{
  ApplyRig t;
  add_offsets(t, "-6.3");
  ApplyArgs a = t.args(false);
  a.measure.joints[2].new_center = 1975 + 19.5;
  std::string text;
  ASSERT_EQ(t.run(a, &text), kExitOk) << text;
  EXPECT_EQ(text.find("WARN  elbow_flex"), std::string::npos) << text;  // 全関節 apply は 0 に戻すので出ない
  a.selected = {3};
  ASSERT_EQ(t.run(a, &text), kExitOk) << text;
  EXPECT_NE(text.find("center が 1975 -> 1994.5 に 19.5 tick（1.71°）動いた。zero_offset_deg -6.3 は古い center との組"),
    std::string::npos) << text;
  a.selected = {1};  // elbow を選ばない apply では出ない
  ASSERT_EQ(t.run(a, &text), kExitOk) << text;
  EXPECT_EQ(text.find("WARN  elbow_flex"), std::string::npos) << text;
}

// ---------------------------------------------------------------- 校正 yaml の決め方（引数 → 環境変数 → install 側）
TEST(CalibrationPath, TheArgumentWinsAndIsNotChecked)
{
  std::string path, err;
  ASSERT_TRUE(resolve_calibration_path(true, "A.yaml", "/no/such/file", "INSTALLED.yaml", &path, &err)) << err;
  EXPECT_EQ(path, "A.yaml");
}

TEST(CalibrationPath, TheEnvironmentIsUsedWhenThereIsNoArgument)
{
  ApplyRig t;  // t.yaml は存在するファイル
  std::string path, err;
  ASSERT_TRUE(resolve_calibration_path(false, "", t.yaml.c_str(), "INSTALLED.yaml", &path, &err)) << err;
  EXPECT_EQ(path, t.yaml);
}

TEST(CalibrationPath, ANullOrEmptyEnvironmentFallsBackToTheInstalledYaml)
{
  std::string path, err;
  ASSERT_TRUE(resolve_calibration_path(false, "", nullptr, "INSTALLED.yaml", &path, &err)) << err;
  EXPECT_EQ(path, "INSTALLED.yaml");
  ASSERT_TRUE(resolve_calibration_path(false, "", "", "INSTALLED.yaml", &path, &err)) << err;
  EXPECT_EQ(path, "INSTALLED.yaml");
}

TEST(CalibrationPath, DataDirIsUnderHomeAndFallsBackToTheCurrentDirectory)
{
  EXPECT_EQ(data_dir("/home/x"), "/home/x/ros2_so-arm101/data");
  EXPECT_EQ(data_dir(nullptr), "./ros2_so-arm101/data");
  EXPECT_EQ(data_dir(""), "./ros2_so-arm101/data");
}

TEST(CalibrationPath, AnEnvironmentThatIsNotAFileIsRefusedNotReplacedByTheInstalledYaml)
{
  std::string path = "unchanged", err;
  EXPECT_FALSE(resolve_calibration_path(false, "", "/no/such/file.yaml", "INSTALLED.yaml", &path, &err));
  EXPECT_NE(err.find("SO_ARM101_CALIBRATION_FILE=/no/such/file.yaml is not a file"), std::string::npos) << err;
  EXPECT_EQ(path, "unchanged");
}
