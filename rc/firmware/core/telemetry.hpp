// Binary telemetry + parameter protocol (docs/GROUNDSTATION.md "Wire protocol"). Transport-agnostic: the HAL
// feeds received bytes to rx() and writes whatever tx() returns (USB-CDC in the sketch, a WebSocket in the SIL
// bridge groundstation/bridge.py). Fixed size, no heap; one instance per link.
//
// Frame = COBS(payload || CRC-16/CCITT LE) || 0x00 (framing.hpp). Payload = header + body:
//   header: version u8 (params::kTlmProtocolVersion), message id u8, sequence u8 (per direction, wraps)
// Device -> host: HELLO, STATUS, IMU, POWER, THERMAL, CONTROL, FAULTS (streams), PARAM, ACK (responses), LOG.
// Host -> device: PING, PARAM_GET, PARAM_SET, PARAM_SAVE, PARAM_DEFAULTS, CLEAR_FAULTS.
// Every command is answered (ACK with a status, plus PARAM / HELLO where it applies), so the host can match
// replies by the echoed sequence number. A bad CRC, bad COBS, wrong version or wrong length is counted and
// dropped (wrong version and wrong length are also NACKed when the header is readable).
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "apex_io.h"

namespace apex {
namespace tlm {

enum MsgId : uint8_t {
  MSG_HELLO = 0x01,
  MSG_STATUS = 0x02,
  MSG_IMU = 0x03,
  MSG_POWER = 0x04,
  MSG_THERMAL = 0x05,
  MSG_CONTROL = 0x06,
  MSG_FAULTS = 0x07,
  MSG_PARAM = 0x10,
  MSG_ACK = 0x11,
  MSG_LOG = 0x20,
  CMD_PING = 0x80,
  CMD_PARAM_GET = 0x81,        // body: id u8 (0xFF = all)
  CMD_PARAM_SET = 0x82,        // body: id u8, value f32
  CMD_PARAM_SAVE = 0x83,       // HAL persists the tunables blob, then save_done(ok) sends the ACK
  CMD_PARAM_DEFAULTS = 0x84,   // all tunables back to the generated defaults (not saved until PARAM_SAVE)
  CMD_CLEAR_FAULTS = 0x85      // clears the latched-fault word of the FAULTS message
};

enum AckStatus : uint8_t {
  ACK_OK = 0,
  ACK_CLAMPED = 1,      // PARAM_SET applied, value clamped into the limits (PARAM reply has the value in force)
  ACK_BAD_ID = 2,
  ACK_BAD_VALUE = 3,    // not finite
  ACK_BAD_LENGTH = 4,
  ACK_UNKNOWN = 5,      // unknown command
  ACK_SAVE_FAILED = 6,
  ACK_BUSY = 7,         // reply queue full or a save already pending
  ACK_BAD_VERSION = 8
};

enum LogLevel : uint8_t { LOG_DEBUG = 0, LOG_INFO = 1, LOG_WARN = 2, LOG_ERROR = 3 };

constexpr size_t kHeader = 3;
constexpr size_t kCrcLen = 2;
constexpr size_t kMaxPayload = 64;                     // header + body, before the CRC
constexpr size_t kMaxFrame = kMaxPayload + kCrcLen + kMaxPayload / 254 + 2;  // COBS + delimiter
constexpr size_t kLogTextMax = 48;
constexpr size_t kReplyQueue = 12;                     // >= TUN_COUNT PARAM replies + ACK
constexpr size_t kLogQueue = 8;
constexpr size_t kParamNameLen = 16;
constexpr size_t kParamUnitLen = 8;
constexpr uint8_t kParamAll = 0xFF;
constexpr uint32_t kFwVersion = 1;                     // HELLO firmware version (bump with each released build)
// faults that are logged on their rising edge (status bits that toggle in normal driving are not)
constexpr uint32_t kLoggedFaults = APEX_F_LINK_LOST | APEX_F_IMU | APEX_F_ADC_VBATT | APEX_F_ADC_IMOTOR |
                                   APEX_F_ADC_NTC_MOSFET | APEX_F_ADC_NTC_MOTOR | APEX_F_MOSFET_DERATE |
                                   APEX_F_MOSFET_CUT | APEX_F_MOTOR_DERATE | APEX_F_MOTOR_CUT | APEX_F_BATT_DERATE |
                                   APEX_F_BATT_CUTOFF | APEX_F_DRIVER | APEX_F_I2T_SPENT;

struct LinkStats {
  uint32_t rx_frames, rx_crc_errors, rx_cobs_errors, rx_length_errors, rx_version_errors, rx_overflows;
  uint32_t tx_frames, log_dropped, replies_dropped;
};

class Link {
 public:
  void reset(uint32_t now_us);
  // bytes received from the host (any split; frames are handled as their delimiter arrives)
  void rx(const uint8_t* data, size_t n);
  // latest controller snapshot; call after each control step, or at the loop rate with the latest snapshot.
  // Integrates the charge estimate, tracks maxima, and logs state changes and fault rising edges.
  void observe(const apex_inputs& in, const apex_outputs& out);
  // fill buf (capacity cap) with due frames, whole frames only; returns the number of bytes written
  size_t tx(uint32_t now_us, uint8_t* buf, size_t cap);
  // queue a log line (truncated to kLogTextMax); the oldest is dropped when the queue is full
  void log(uint8_t level, const char* text, uint32_t now_us);
  // PARAM_SAVE handshake: the HAL polls save_requested(), writes tunables_serialize() to flash, calls save_done()
  bool save_requested() const { return save_pending_; }
  void save_done(bool ok);
  const LinkStats& stats() const { return st_; }
  float charge_mah() const { return charge_as_ / 3.6f; }

 private:
  struct Reply {
    uint8_t len;
    uint8_t data[kMaxPayload];
  };
  struct LogEntry {
    uint32_t t_us;
    uint8_t level;
    uint8_t len;
    char text[kLogTextMax];
  };
  void handle_frame(const uint8_t* p, size_t n);
  bool queue_reply(uint8_t id, const uint8_t* body, size_t n);
  void queue_ack(uint8_t cmd, uint8_t seq, uint8_t status, uint8_t arg);
  void queue_param(uint8_t id);
  void queue_hello();
  size_t frame(uint8_t id, const uint8_t* body, size_t n, uint8_t* out, size_t cap);
  size_t body_stream(uint8_t id, uint8_t* b) const;

  uint8_t rx_buf_[kMaxFrame];
  size_t rx_len_ = 0;
  bool rx_overflow_ = false;
  uint8_t tx_seq_ = 0;
  Reply replies_[kReplyQueue];
  size_t rq_head_ = 0, rq_count_ = 0;
  LogEntry logs_[kLogQueue];
  size_t lq_head_ = 0, lq_count_ = 0;
  bool save_pending_ = false;
  uint8_t save_seq_ = 0;
  // streams
  uint32_t next_fast_us_ = 0;
  uint32_t fast_count_ = 0;
  uint16_t pending_ = 0;  // bit per stream message still to send this period
  // snapshot
  apex_inputs in_{};
  apex_outputs out_{};
  bool have_snapshot_ = false;
  uint32_t last_obs_us_ = 0;
  uint32_t boot_us_ = 0;
  float charge_as_ = 0.0f;
  float t_fet_max_ = 0.0f, t_mot_max_ = 0.0f;
  uint32_t latched_ = 0;
  LinkStats st_{};
};

}  // namespace tlm
}  // namespace apex
