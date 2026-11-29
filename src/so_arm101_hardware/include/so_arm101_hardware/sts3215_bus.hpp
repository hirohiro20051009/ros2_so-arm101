// Copyright 2026 so_arm101 authors. MIT License.
//
// Feetech STS3215 (プロトコル 0) の読み取り専用バス。
//
// 書き込み系の命令（WRITE / REG_WRITE / ACTION / SYNC_WRITE）は意図的に実装していない。
// Instruction 型に存在しないので、このクラスからレジスタに書き込むことはコンパイル時にできない
// （トルクにも触れない）。書き込みは別クラス Sts3215WriteBus（sts3215_write_bus.hpp）。
// read_only:=true のドライバはこのクラスだけを生成する。
//
// パケット形式・命令コード・レジスタ表は LeRobot 0.4.2 (Apache-2.0, Copyright 2024 The
// HuggingFace Inc. team) が使う Feetech の仕様に基づく。出典は docs/reference/third_party.md。
//   lerobot/motors/feetech/tables.py        STS_SMS_SERIES_CONTROL_TABLE, STS_SMS_SERIES_ENCODINGS_TABLE
//   scservo_sdk/protocol_packet_handler.py  txPacket / rxPacket / syncReadTx
//   scservo_sdk/scservo_def.py              INST_*, BROADCAST_ID
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "so_arm101_hardware/serial_port.hpp"

namespace so_arm101_hardware
{

/// このバスが送れる命令。書き込み系は定義しない。
enum class Instruction : uint8_t
{
  Read = 0x02,      // INST_READ
  SyncRead = 0x82,  // INST_SYNC_READ
};

/// STS3215 のレジスタ（アドレス, バイト数）。tables.py:41-101。読み取りに使うものだけ。
struct Register
{
  uint8_t address;
  uint8_t length;
};
namespace reg
{
constexpr Register kModelNumber{3, 2};
constexpr Register kReturnDelayTime{7, 1};
constexpr Register kMinPositionLimit{9, 2};
constexpr Register kMaxPositionLimit{11, 2};
constexpr Register kHomingOffset{31, 2};     // 符号付き: sign-magnitude, bit11
constexpr Register kPresentPosition{56, 2};  // 符号付き: sign-magnitude, bit15

// 段階2b-3a: 起動時診断で「読む」だけのレジスタ（tables.py:41-101）。書き込みは 2b-3b で別クラスに追加する。
// アドレス 39 以下は EEPROM、40 以降は SRAM（tables.py の "# EPROM" / "# SRAM" の区分。推定。実機で未確認）。
constexpr Register kMaxTorqueLimit{16, 2};       // EEPROM（最大 1000）
constexpr Register kPCoefficient{21, 1};         // EEPROM
constexpr Register kDCoefficient{22, 1};         // EEPROM
constexpr Register kICoefficient{23, 1};         // EEPROM
constexpr Register kProtectionCurrent{28, 2};    // EEPROM（最大 500）
constexpr Register kOperatingMode{33, 1};        // EEPROM（0 = 位置制御）
constexpr Register kOverloadTorque{36, 1};       // EEPROM
constexpr Register kTorqueEnable{40, 1};         // SRAM
constexpr Register kTorqueEnableAcceleration{40, 2};  // 40 と 41 を 1 回で読む（1 Hz 監視用）
constexpr Register kGoalPosition{42, 2};         // SRAM, 符号付き: sign-magnitude, bit15
constexpr Register kAcceleration{41, 1};         // SRAM
constexpr Register kGoalVelocity{46, 2};         // SRAM, 符号付き: sign-magnitude, bit15
constexpr Register kTorqueLimit{48, 2};          // SRAM
constexpr Register kLock{55, 1};                 // SRAM
// tables.py:85-90。Present_Load（60）〜Present_Current（69-70）は連続していて、1 回の READ（60 から 11 バイト）で読める。
// 符号・単位は未確認（tables.py の符号付きの表に載っていない）。ドライバは換算しない。
constexpr Register kPresentLoad{60, 2};
constexpr Register kPresentVoltage{62, 1};       // 0.1 V
constexpr Register kPresentTemperature{63, 1};   // ℃
constexpr Register kStatus{65, 1};
constexpr Register kPresentCurrent{69, 2};
constexpr Register kPresentLoadToCurrent{60, 11};  // Present_Load .. Present_Current（60..70）を 1 回で
constexpr Register kMaximumAcceleration{85, 1};  // Factory 表（区分は不明）
}  // namespace reg
constexpr int kHomingOffsetSignBit = 11;
constexpr int kPositionSignBit = 15;
constexpr int kGoalVelocitySignBit = 15;
constexpr uint16_t kModelNumberSts3215 = 777;  // tables.py MODEL_NUMBER_TABLE["sts3215"]

enum class Status
{
  Ok,
  Timeout,      // 応答が時間内に揃わない
  BadChecksum,  // チェックサム不一致
  BadFrame,     // ヘッダ/長さが不正
  IdMismatch,   // 想定外の ID が返った
  ServoError,   // ステータスの ERR バイトが 0 でない
  PortError,    // 送信失敗/ポート未オープン
};
const char * to_string(Status s);

/// sign-magnitude を int に。bit が立っていれば負（encoding_utils.py decode_sign_magnitude）。
int decode_sign_magnitude(uint16_t encoded, int sign_bit);
/// decode の逆。|v| が sign_bit ビットに入らなければ false。
bool encode_sign_magnitude(int v, int sign_bit, uint16_t * encoded);

/// バス層の診断カウンタ（健全なバスでは drained_bytes・id_mismatch・answered_first は 0。修正の効果と、
/// `checksum mismatch` の切り分け（要求の前に古いバイトがあったか）をログで見るためのもの）。
struct BusCounters
{
  unsigned long flushed_requests{0};  // 要求の直前に、古いバイトがあって捨てた回数
  unsigned long flushed_bytes{0};     // その合計バイト数
  unsigned long drained_bytes{0};     // 失敗の後始末（残りの応答の読み捨て・静かになるまで待って捨てる・捨てるだけ）で捨てた合計バイト数
  unsigned long id_mismatch{0};       // 呼び出し側に IdMismatch を返した回数
  unsigned long answered_first{0};    // SYNC_READ で、後ろの ID が先に返ったので Timeout に読み替えた回数
  unsigned long timeouts{0};
  unsigned long bad_checksum{0};
  unsigned long tolerated_err{0};     // 許容した ERR（set_tolerated_error）を立てた応答を、失敗にせず受け取った回数
  /// "bus: flushed_requests=… flushed_bytes=… drained_bytes=… id_mismatch=… answered_first=… timeouts=…
  ///  bad_checksum=… tolerated_err=…"
  std::string to_string() const;
};

class Sts3215Bus
{
public:
  /// timeout は 1 つのステータスパケットを待つ時間。
  explicit Sts3215Bus(SerialPort & port, std::chrono::microseconds timeout = std::chrono::milliseconds(10))
  : port_(port), timeout_(timeout) {}
  virtual ~Sts3215Bus() = default;

  /// 1 台から読む。data に length バイト（リトルエンディアンの生バイト）。
  Status read(uint8_t id, Register r, std::vector<uint8_t> * data);

  /// 1 台から 2 バイトの符号なし値を読む。
  Status read_u16(uint8_t id, Register r, uint16_t * value);

  /// 複数台から同じレジスタを SYNC_READ で読む。out[i] は ids[i] の生バイト。
  /// 失敗した場合 failed_id にその ID（不明なら 0）を入れ、受信バッファを捨てる。
  Status sync_read(
    const std::vector<uint8_t> & ids, Register r, std::vector<std::vector<uint8_t>> * out,
    uint8_t * failed_id = nullptr);

  /// 通信エラーの後、バスが静かになるまで待ってから受信バッファを捨てる時間（0 で従来どおり「捨てるだけ」。
  /// SYNC_READ の残りの応答を読み切る処理も止める）。既定 2 ms。コードの既定値で持つ。
  void set_drain_quiet(std::chrono::microseconds quiet) {drain_quiet_ = quiet;}
  std::chrono::microseconds drain_quiet() const {return drain_quiet_;}

  const BusCounters & counters() const {return counters_;}

  /// 直近の失敗の説明（ログ用）。
  const std::string & last_error() const {return last_error_;}
  /// 直近の ServoError で受け取った ERR バイト（それ以外では 0）。
  uint8_t last_servo_error() const {return last_servo_error_;}

  /// この ID の応答の ERR バイトのうち、mask のビットだけは失敗にしない（応答のデータは使う）。mask 以外のビットが
  /// 1 つでも立てば、従来どおり ServoError。既定は全 ID で 0（何も許さない）。0 で解除。
  void set_tolerated_error(uint8_t id, uint8_t mask) {tolerated_[id] = mask;}
  uint8_t tolerated_error(uint8_t id) const {return tolerated_[id];}
  /// 直近に許容した ERR の値とサーボの ID（許容したことが無ければ 0）。last_servo_error() とは別。
  uint8_t last_tolerated_error() const {return last_tolerated_error_;}
  uint8_t last_tolerated_id() const {return last_tolerated_id_;}
  /// 直近の失敗が通信エラー（再送で直りうるもの: タイムアウト・フレーム不良・チェックサム不良）か。
  static bool is_comm_error(Status s)
  {
    return s == Status::Timeout || s == Status::BadFrame || s == Status::BadChecksum;
  }

  // --- テスト用に公開 ---
  static uint8_t checksum(const uint8_t * body, size_t len);  // ~sum(ID..PARAM) & 0xFF
  static std::vector<uint8_t> build_request(
    uint8_t id, Instruction inst, const std::vector<uint8_t> & params);

protected:
  /// 任意の命令コードのパケット組立（書き込み用の派生クラスが使う）。
  static std::vector<uint8_t> build_packet(
    uint8_t id, uint8_t inst, const std::vector<uint8_t> & params);
  Status receive_status(uint8_t expect_id, size_t data_len, std::vector<uint8_t> * data);
  Status fail(Status s, const std::string & msg);
  /// 要求の直前に受信バッファを捨てる。要求の控えと捨てたバイト数を診断用に残す。
  void begin_request(const std::vector<uint8_t> & req);
  /// 失敗の後始末: drain_quiet_ > 0 なら静かになるまで待って捨てる。0 なら捨てるだけ。
  void settle(std::chrono::microseconds quiet);
  /// 1 フレーム（FF FF ID LEN ...）を読み捨てる。timeout 内に 1 フレーム揃ったら true。
  bool discard_frame(std::chrono::microseconds timeout);

  SerialPort & port_;
  std::chrono::microseconds timeout_;
  std::chrono::microseconds drain_quiet_{2000};   // 失敗の後に「静か」と見なす時間
  std::chrono::microseconds drain_max_{10000};    // 失敗の後始末の全体の上限（1 つの応答のタイムアウトと同じ）
  BusCounters counters_;
  bool defer_settle_{false};  // SYNC_READ の途中: fail() は後始末をせず、sync_read が最後にまとめて行う
  std::string last_error_;
  int last_rx_id_{-1};  // 直近に受信したパケットの ID（IdMismatch の分類用）
  uint8_t last_servo_error_{0};
  std::array<uint8_t, 256> tolerated_{};  // ID ごとの、失敗にしない ERR のビット（既定 0）
  uint8_t last_tolerated_error_{0};
  uint8_t last_tolerated_id_{0};
  // 診断用（通信エラーのときに last_error() へ 16 進で添える）
  std::vector<uint8_t> last_request_;
  std::vector<uint8_t> rx_bytes_;       // 今回の応答で受信したバイト（ヘッダから）
  size_t flushed_before_request_{0};    // 要求の直前に捨てた（古い）バイト数
};

/// ERR バイトのビットの説明（STS3215 の保護: bit0 電圧、1 センサ、2 温度、3 電流、4 角度、5 過負荷）。
std::string describe_servo_error(uint8_t err);

}  // namespace so_arm101_hardware
