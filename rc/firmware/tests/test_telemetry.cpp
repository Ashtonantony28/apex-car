// Telemetry / parameter protocol tests: framing (COBS, CRC-16) against published vectors, runtime tunables and
// their flash blob, the protocol link (streams, every command and error path), and a seeded fuzz of the decoder.
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "../sil/apex_core_c.h"
#include "apex_core.hpp"
#include "framing.hpp"
#include "input_shaping.hpp"
#include "mtest.hpp"
#include "params.hpp"
#include "telemetry.hpp"
#include "test_util.hpp"
#include "traction.hpp"
#include "tunables.hpp"
#include "yaw_control.hpp"

using namespace apex;
namespace P = apex::params;
using Bytes = std::vector<uint8_t>;

namespace {
Bytes enc(const Bytes& in) {
  Bytes out(cobs_max_encoded(in.size()) + 4);
  const size_t m = cobs_encode(in.data(), in.size(), out.data(), out.size());
  out.resize(m);
  return out;
}
Bytes dec(const Bytes& in, bool* ok = nullptr) {
  Bytes out(in.size() + 4);
  const long m = cobs_decode(in.data(), in.size(), out.data(), out.size());
  if (ok) *ok = m >= 0;
  out.resize(m < 0 ? 0 : static_cast<size_t>(m));
  return out;
}

// host side of the protocol: build a command frame, parse device frames
Bytes cmd(uint8_t id, uint8_t seq, const Bytes& body = {}, uint8_t ver = P::kTlmProtocolVersion) {
  Bytes p = {ver, id, seq};
  p.insert(p.end(), body.begin(), body.end());
  const uint16_t c = crc16_ccitt(p.data(), p.size());
  p.push_back(static_cast<uint8_t>(c & 0xFF));
  p.push_back(static_cast<uint8_t>(c >> 8));
  Bytes f = enc(p);
  f.push_back(0);
  return f;
}
Bytes f32b(float v) {
  Bytes b(4);
  put_f32(b.data(), v);
  return b;
}
struct Msg {
  uint8_t ver, id, seq;
  Bytes body;
};
std::vector<Msg> parse(const uint8_t* buf, size_t n) {
  std::vector<Msg> out;
  size_t start = 0;
  for (size_t i = 0; i < n; ++i) {
    if (buf[i] != 0) continue;
    bool ok = false;
    Bytes d = dec(Bytes(buf + start, buf + i), &ok);
    start = i + 1;
    CHECK(ok && d.size() >= 5);
    if (!ok || d.size() < 5) continue;
    const size_t pl = d.size() - 2;
    CHECK_EQ(get_u16(d.data() + pl), crc16_ccitt(d.data(), pl));
    out.push_back(Msg{d[0], d[1], d[2], Bytes(d.begin() + 3, d.begin() + static_cast<long>(pl))});
  }
  CHECK_EQ(start, n);  // whole frames only
  return out;
}
struct LinkRig {
  tlm::Link link;
  uint32_t t = 1000000;
  uint8_t buf[2048];
  LinkRig() {
    tunables_reset();
    link.reset(t);
  }
  ~LinkRig() { tunables_reset(); }
  std::vector<Msg> send(const Bytes& frame) {
    link.rx(frame.data(), frame.size());
    return drain();
  }
  std::vector<Msg> drain() {
    const size_t n = link.tx(t, buf, sizeof(buf));
    return parse(buf, n);
  }
  void observe(const apex_outputs& o, const apex_inputs* pin = nullptr) {
    apex_inputs in = pin ? *pin : test::nominal(t);
    in.now_us = t;
    link.observe(in, o);
  }
};
int count_id(const std::vector<Msg>& v, uint8_t id) {
  int n = 0;
  for (const Msg& m : v) n += m.id == id;
  return n;
}
const Msg* find_id(const std::vector<Msg>& v, uint8_t id) {
  for (const Msg& m : v)
    if (m.id == id) return &m;
  return nullptr;
}
}  // namespace

// ===================================================================== framing
TEST(crc16_ccitt_false_check_value) {
  const char* s = "123456789";
  CHECK_EQ(crc16_ccitt(reinterpret_cast<const uint8_t*>(s), 9), 0x29B1);  // published check value
  CHECK_EQ(crc16_ccitt(nullptr, 0), 0xFFFF);
}

TEST(cobs_published_vectors) {
  // Cheshire & Baker / Wikipedia "Consistent Overhead Byte Stuffing" examples
  CHECK(enc({}) == Bytes({0x01}));
  CHECK(enc({0x00}) == Bytes({0x01, 0x01}));
  CHECK(enc({0x00, 0x00}) == Bytes({0x01, 0x01, 0x01}));
  CHECK(enc({0x00, 0x11, 0x00}) == Bytes({0x01, 0x02, 0x11, 0x01}));
  CHECK(enc({0x11, 0x22, 0x00, 0x33}) == Bytes({0x03, 0x11, 0x22, 0x02, 0x33}));
  CHECK(enc({0x11, 0x22, 0x33, 0x44}) == Bytes({0x05, 0x11, 0x22, 0x33, 0x44}));
  CHECK(enc({0x11, 0x00, 0x00, 0x00}) == Bytes({0x02, 0x11, 0x01, 0x01, 0x01}));
  Bytes a, b, c;
  for (int i = 1; i <= 254; ++i) a.push_back(static_cast<uint8_t>(i));  // 01..FE -> FF 01..FE
  Bytes ea = {0xFF};
  ea.insert(ea.end(), a.begin(), a.end());
  CHECK(enc(a) == ea);
  b.push_back(0x00);
  b.insert(b.end(), a.begin(), a.end());  // 00 01..FE -> 01 FF 01..FE
  Bytes eb = {0x01, 0xFF};
  eb.insert(eb.end(), a.begin(), a.end());
  CHECK(enc(b) == eb);
  c = a;
  c.push_back(0xFF);  // 01..FE FF -> FF 01..FE 02 FF
  Bytes ec = ea;
  ec.push_back(0x02);
  ec.push_back(0xFF);
  CHECK(enc(c) == ec);
  for (const Bytes* v : {&a, &b, &c}) CHECK(dec(enc(*v)) == *v);
  CHECK(dec({0x03, 0x11, 0x22, 0x02, 0x33}) == Bytes({0x11, 0x22, 0x00, 0x33}));
}

TEST(cobs_roundtrip_seeded_random) {
  test::Lcg rng(12345);
  for (int k = 0; k < 400; ++k) {
    const size_t n = rng.next() % 700;
    Bytes in(n);
    const uint32_t zero_odds = 1 + rng.next() % 40;
    for (auto& x : in) x = (rng.next() % zero_odds == 0) ? 0 : static_cast<uint8_t>(1 + rng.next() % 255);
    const Bytes e = enc(in);
    CHECK(e.size() <= cobs_max_encoded(n));
    bool nz = true;
    for (uint8_t x : e) nz = nz && x != 0;
    CHECK(nz);
    CHECK(dec(e) == in);
  }
}

TEST(cobs_rejects_bad_input_and_small_buffers) {
  bool ok = true;
  dec({0x05, 0x11}, &ok);  // block runs past the end
  CHECK(!ok);
  dec({0x03, 0x11, 0x00}, &ok);  // zero inside a block
  CHECK(!ok);
  dec({0x02, 0x11, 0x00, 0x01}, &ok);  // zero as a code
  CHECK(!ok);
  uint8_t out[8];
  const uint8_t in3[] = {0x03, 0x11, 0x22, 0x02, 0x33};
  CHECK_EQ(cobs_decode(in3, sizeof(in3), out, 1), -1);  // data does not fit
  CHECK_EQ(cobs_decode(in3, 3, out, 2), 2);              // exactly fits, ends on a block
  const uint8_t in4[] = {0x02, 0x11, 0x02, 0x22};
  CHECK_EQ(cobs_decode(in4, sizeof(in4), out, 1), -1);  // the implied zero does not fit
  const uint8_t raw[] = {0x11, 0x00, 0x22};
  CHECK_EQ(cobs_encode(raw, 3, out, 0), 0);
  CHECK_EQ(cobs_encode(raw, 3, out, 1), 0);
  CHECK_EQ(cobs_encode(raw, 3, out, 2), 0);
  CHECK_EQ(cobs_encode(raw, 3, out, 3), 0);
  CHECK_EQ(cobs_encode(raw, 3, out, 4), 4);
  uint8_t big[300], eb[300];
  for (int i = 0; i < 300; ++i) big[i] = static_cast<uint8_t>(1 + i % 200);
  CHECK_EQ(cobs_encode(big, 260, eb, 255), 0);  // fails while starting the second block
  CHECK_EQ(cobs_encode(big, 254, eb, 254), 0);  // final code position past the end
}

TEST(little_endian_helpers) {
  uint8_t b[4];
  put_u16(b, 0xBEEF);
  CHECK(b[0] == 0xEF && b[1] == 0xBE);
  CHECK_EQ(get_u16(b), 0xBEEF);
  put_u32(b, 0x12345678u);
  CHECK(b[0] == 0x78 && b[3] == 0x12);
  CHECK_EQ(get_u32(b), 0x12345678u);
  put_f32(b, -1.5f);
  CHECK_EQ(get_f32(b), -1.5f);
  CHECK_EQ(get_u32(b), 0xBFC00000u);  // IEEE-754 binary32 of -1.5
}

// ===================================================================== tunables
TEST(tunables_defaults_are_generated_params) {
  tunables_reset();
  CHECK_EQ(tun(TUN_STEERING_EXPO), P::kSteeringExpo);
  CHECK_EQ(tun(TUN_TC_SLIP_TARGET), P::kTractionSlipTarget);
  CHECK_EQ(tun(TUN_YAW_GAIN), P::kYawGain);
  CHECK_EQ(tun(TUN_CURRENT_CAP_A), P::kPeakCurrentA);
  CHECK_EQ(tun(TUN_THROTTLE_LIMIT), 1.0f);
  CHECK_EQ(tun(TUN_TELEMETRY_HZ), static_cast<float>(P::kTelemetryRateHz));
  CHECK(tunable_info(TUN_COUNT) == nullptr);
  for (uint8_t i = 0; i < TUN_COUNT; ++i) {
    const TunableInfo* in = tunable_info(i);
    CHECK(in != nullptr && in->min <= in->def && in->def <= in->max);
    CHECK(std::strlen(in->name) < tlm::kParamNameLen && std::strlen(in->unit) < tlm::kParamUnitLen);
  }
}

TEST(tunables_set_clamps_and_rejects) {
  tunables_reset();
  CHECK_EQ(tunable_set(TUN_YAW_GAIN, 0.8f), TUN_SET_OK);
  CHECK_EQ(tun(TUN_YAW_GAIN), 0.8f);
  CHECK_EQ(tunable_set(TUN_YAW_GAIN, 99.0f), TUN_SET_CLAMPED);
  CHECK_EQ(tun(TUN_YAW_GAIN), P::kTunYawGainMax);
  CHECK_EQ(tunable_set(TUN_TC_SLIP_TARGET, -1.0f), TUN_SET_CLAMPED);
  CHECK_EQ(tun(TUN_TC_SLIP_TARGET), P::kTunTcSlipTargetMin);
  CHECK_EQ(tunable_set(TUN_COUNT, 1.0f), TUN_SET_BAD_ID);
  CHECK_EQ(tunable_set(TUN_YAW_GAIN, std::numeric_limits<float>::quiet_NaN()), TUN_SET_BAD_VALUE);
  CHECK_EQ(tunable_set(TUN_YAW_GAIN, std::numeric_limits<float>::infinity()), TUN_SET_BAD_VALUE);
  CHECK_EQ(tun(TUN_YAW_GAIN), P::kTunYawGainMax);  // unchanged by rejected sets
  CHECK_EQ(tunable_set(TUN_TELEMETRY_HZ, 20.4f), TUN_SET_CLAMPED);  // integer: rounded
  CHECK_EQ(tun(TUN_TELEMETRY_HZ), 20.0f);
  CHECK_EQ(tunable_set(TUN_TELEMETRY_HZ, 25.0f), TUN_SET_OK);
  tunables_reset();
}

TEST(tunables_blob_roundtrip_and_rejection) {
  tunables_reset();
  tunable_set(TUN_STEERING_EXPO, 0.55f);
  tunable_set(TUN_CURRENT_CAP_A, 18.0f);
  uint8_t blob[kTunBlobSize + 8];
  CHECK_EQ(tunables_serialize(blob, kTunBlobSize - 1), 0);
  CHECK_EQ(tunables_serialize(blob, sizeof(blob)), kTunBlobSize);
  tunables_reset();
  CHECK(tunables_deserialize(blob, kTunBlobSize));
  CHECK_EQ(tun(TUN_STEERING_EXPO), 0.55f);
  CHECK_EQ(tun(TUN_CURRENT_CAP_A), 18.0f);
  // corrupt CRC, magic, version, truncated: rejected, values untouched
  for (size_t pos : {size_t(kTunBlobSize - 1), size_t(0), size_t(4), size_t(10)}) {
    uint8_t b2[kTunBlobSize];
    std::memcpy(b2, blob, sizeof(b2));
    b2[pos] ^= 0x5A;
    CHECK(!tunables_deserialize(b2, sizeof(b2)));
  }
  CHECK(!tunables_deserialize(blob, 5));
  CHECK(!tunables_deserialize(blob, kTunBlobSize - 1));
  CHECK_EQ(tun(TUN_STEERING_EXPO), 0.55f);
  // a blob from an older firmware with 2 tunables: the first two load, the rest are defaults
  uint8_t old[kTunBlobHeader + 8 + 2];
  put_u32(old, kTunBlobMagic);
  put_u16(old + 4, kTunBlobVersion);
  put_u16(old + 6, 2);
  put_f32(old + 8, 0.9f);
  put_f32(old + 12, 0.5f);  // above the slip-target max: clamped on load
  put_u16(old + 16, crc16_ccitt(old, 16));
  CHECK(tunables_deserialize(old, sizeof(old)));
  CHECK_EQ(tun(TUN_STEERING_EXPO), 0.9f);
  CHECK_EQ(tun(TUN_TC_SLIP_TARGET), P::kTunTcSlipTargetMax);
  CHECK_EQ(tun(TUN_CURRENT_CAP_A), P::kPeakCurrentA);
  // a newer firmware's blob with more tunables: the known ones load
  uint8_t nw[kTunBlobHeader + 4 * (TUN_COUNT + 2) + 2];
  put_u32(nw, kTunBlobMagic);
  put_u16(nw + 4, kTunBlobVersion);
  put_u16(nw + 6, TUN_COUNT + 2);
  for (int i = 0; i < TUN_COUNT + 2; ++i) put_f32(nw + 8 + 4 * i, i < TUN_COUNT ? tunable_info(static_cast<uint8_t>(i))->min : 7.0f);
  put_u16(nw + sizeof(nw) - 2, crc16_ccitt(nw, sizeof(nw) - 2));
  CHECK(tunables_deserialize(nw, sizeof(nw)));
  CHECK_EQ(tun(TUN_THROTTLE_LIMIT), P::kTunThrottleLimitMin);
  // a NaN inside a CRC-valid blob is rejected
  put_f32(nw + 8, std::numeric_limits<float>::quiet_NaN());
  put_u16(nw + sizeof(nw) - 2, crc16_ccitt(nw, sizeof(nw) - 2));
  CHECK(!tunables_deserialize(nw, sizeof(nw)));
  tunables_reset();
}

TEST(tunables_change_behaviour) {
  tunables_reset();
  // expo: stick 0.5 -> (1 - e) 0.5 + e 0.125 after the deadband rescale
  InputShaper sh;
  const float x = deadband(0.5f, P::kStickDeadband);
  tunable_set(TUN_STEERING_EXPO, 0.0f);
  sh.reset();
  ShapedInput s = sh.step(0.0f, 0.0f, 0.5f, 1.0f);
  CHECK_NEAR(s.steer, x, 1e-6);
  tunable_set(TUN_STEERING_EXPO, 1.0f);
  sh.reset();
  s = sh.step(0.0f, 0.0f, 0.5f, 1.0f);
  CHECK_NEAR(s.steer, x * x * x, 1e-6);
  // TC slip target: slip 0.15 is no error with a 0.2 target, an error with the default 0.1
  TractionControl tc;
  tc.reset();
  CHECK(tc.step(0.15f, true, false, true, P::kControlDtS) < 1.0f);
  tunable_set(TUN_TC_SLIP_TARGET, 0.2f);
  tc.reset();
  CHECK_EQ(tc.step(0.15f, true, false, true, P::kControlDtS), 1.0f);
  // yaw gain 0: excess detected but no counter-steer
  YawControl yc;
  yc.reset();
  tunable_set(TUN_YAW_GAIN, 0.0f);
  YawOut yo = yc.step(5.0f, 0.0f, 1.0f, true, P::kControlDtS);
  CHECK(yo.excess > 0.0f);
  CHECK_EQ(yo.steer_corr, 0.0f);
  tunable_set(TUN_YAW_GAIN, 1.0f);
  yo = yc.step(5.0f, 0.0f, 1.0f, true, P::kControlDtS);
  CHECK(yo.steer_corr < 0.0f);
  // current cap lowers the drive limit only
  CurrentLimiter cl;
  cl.reset();
  tunable_set(TUN_CURRENT_CAP_A, 12.0f);
  CurrentLimitOut co = cl.step(APEX_FWD, false, 1.0f, 0.0f, 0.0f, 8.0f, false, 0.0f, P::kControlDtS);
  CHECK_EQ(co.i_limit, 12.0f);
  CHECK_NEAR(co.duty, 12.0f * P::kDriveResistanceOhm / 8.0f, 1e-5);
  cl.reset();
  co = cl.step(APEX_BRAKE, false, 1.0f, 0.0f, 500.0f, 8.0f, false, 0.0f, P::kControlDtS);
  CHECK(co.i_limit > 12.0f);
  tunables_reset();
}

TEST(tunables_throttle_limit_caps_drive_duty) {
  tunables_reset();
  auto drive = [](float limit) {
    tunable_set(TUN_THROTTLE_LIMIT, limit);
    Controller c;
    test::MiniPlant plant;
    uint32_t t = 5000000;
    plant.t0_us = plant.last_edge_us = t;
    c.init(t, 0);
    apex_outputs out{};
    float duty_max = 0.0f;
    for (int i = 0; i < 1500; ++i) {
      t += 2000;
      apex_inputs in = test::nominal(t);
      in.throttle_trigger = i > 250 ? 1.0f : 0.0f;  // neutral for 0.5 s (arming), then full throttle
      plant.fill(in, out.bridge_mode, out.duty);
      c.step(in, out);
      plant.step(out.bridge_mode, out.duty, P::kControlDtS);
      if (out.bridge_mode == APEX_FWD) duty_max = std::fmax(duty_max, out.duty);
    }
    return duty_max;
  };
  CHECK(drive(1.0f) > 0.9f);
  CHECK(drive(0.3f) <= 0.3f + 1e-6f);
  tunables_reset();
}

// ===================================================================== link
TEST(link_hello_on_reset_and_ping) {
  LinkRig r;
  std::vector<Msg> m = r.drain();
  CHECK_EQ(m.size(), 1);
  CHECK_EQ(m[0].id, tlm::MSG_HELLO);
  CHECK_EQ(m[0].ver, P::kTlmProtocolVersion);
  CHECK_EQ(m[0].body[1], TUN_COUNT);
  CHECK_EQ(get_u16(m[0].body.data() + 2), P::kControlRateHz);
  CHECK_EQ(r.drain().size(), 0);  // no snapshot yet: no streams
  m = r.send(cmd(tlm::CMD_PING, 7));
  CHECK_EQ(count_id(m, tlm::MSG_HELLO), 1);
  const Msg* a = find_id(m, tlm::MSG_ACK);
  CHECK(a && a->body[0] == tlm::CMD_PING && a->body[1] == 7 && a->body[2] == tlm::ACK_OK);
  CHECK(m[1].seq == static_cast<uint8_t>(m[0].seq + 1));  // device sequence increments per frame
}

TEST(link_streams_rates_and_content) {
  LinkRig r;
  r.drain();
  apex_outputs o{};
  o.state = APEX_ARMED;
  o.v_est = 3.25f;
  o.vbatt = 7.9f;
  o.t_mosfet_c = 41.0f;
  o.faults = APEX_F_TC_ACTIVE;
  o.bridge_mode = APEX_FWD;
  o.duty = 0.5f;
  o.i_motor_est = 10.0f;
  apex_inputs in = test::nominal(r.t);
  in.ay = 4.5f;
  r.observe(o, &in);
  std::vector<Msg> m = r.drain();
  CHECK_EQ(m.size(), 6);  // first period: 4 fast + thermal + faults
  for (uint8_t id : {tlm::MSG_STATUS, tlm::MSG_IMU, tlm::MSG_POWER, tlm::MSG_CONTROL, tlm::MSG_THERMAL,
                     tlm::MSG_FAULTS})
    CHECK_EQ(count_id(m, id), 1);
  const Msg* st = find_id(m, tlm::MSG_STATUS);
  CHECK_EQ(st->body.size(), 41);
  CHECK_EQ(st->body[4], APEX_ARMED);
  CHECK_EQ(get_u32(st->body.data() + 8), APEX_F_TC_ACTIVE);
  CHECK_EQ(get_f32(st->body.data() + 12), 3.25f);
  CHECK_EQ(st->body[40], 1 | 2 | 4 | 8);
  CHECK_EQ(get_f32(find_id(m, tlm::MSG_IMU)->body.data() + 8), 4.5f);
  const Msg* pw = find_id(m, tlm::MSG_POWER);
  CHECK_EQ(get_f32(pw->body.data() + 4), 7.9f);
  CHECK_EQ(get_f32(pw->body.data() + 16), 5.0f);  // battery current = |i| x duty in drive
  CHECK_EQ(get_f32(find_id(m, tlm::MSG_THERMAL)->body.data() + 4), 41.0f);
  CHECK_EQ(r.drain().size(), 0);  // not due yet
  const uint32_t period = 1000000u / static_cast<uint32_t>(P::kTelemetryRateHz);
  for (int k = 1; k < P::kTlmSlowDivider; ++k) {
    r.t += period;
    CHECK_EQ(r.drain().size(), 4);
  }
  r.t += period;
  CHECK_EQ(r.drain().size(), 6);  // slow messages again
  // a long gap re-anchors the schedule instead of bursting
  r.t += 10 * period;
  CHECK_EQ(r.drain().size(), 4);
  r.t += period / 2;
  CHECK_EQ(r.drain().size(), 0);
  // telemetry_hz tunable: 10 Hz -> nothing after 50 ms, frames after 100 ms
  r.t += period;
  r.drain();
  tunable_set(TUN_TELEMETRY_HZ, 10.0f);
  r.t += period;
  r.drain();  // last 50 Hz deadline
  r.t += 50000;
  CHECK_EQ(r.drain().size(), 0);
  r.t += 50000;
  CHECK(r.drain().size() >= 4);
  // charge: 5 A of battery current for 1 s (observed every 10 ms) = 5 As = 1.389 mAh
  LinkRig c;
  c.observe(o);
  for (int k = 0; k < 100; ++k) {
    c.t += 10000;
    c.observe(o);
  }
  CHECK_NEAR(c.link.charge_mah(), 5.0 / 3.6, 1e-4);
}

TEST(link_param_commands) {
  LinkRig r;
  r.drain();
  // GET one
  std::vector<Msg> m = r.send(cmd(tlm::CMD_PARAM_GET, 1, {TUN_YAW_GAIN}));
  const Msg* pm = find_id(m, tlm::MSG_PARAM);
  CHECK(pm != nullptr && pm->body[0] == TUN_YAW_GAIN);
  CHECK_EQ(pm->body.size(), 2 + 16 + tlm::kParamNameLen + tlm::kParamUnitLen);
  CHECK_EQ(get_f32(pm->body.data() + 2), P::kYawGain);
  CHECK_EQ(get_f32(pm->body.data() + 10), P::kTunYawGainMax);
  CHECK(std::strcmp(reinterpret_cast<const char*>(pm->body.data() + 18), "yaw_gain") == 0);
  CHECK_EQ(find_id(m, tlm::MSG_ACK)->body[2], tlm::ACK_OK);
  // GET all
  m = r.send(cmd(tlm::CMD_PARAM_GET, 2, {tlm::kParamAll}));
  CHECK_EQ(count_id(m, tlm::MSG_PARAM), TUN_COUNT);
  CHECK_EQ(count_id(m, tlm::MSG_ACK), 1);
  // GET bad id, bad length
  m = r.send(cmd(tlm::CMD_PARAM_GET, 3, {TUN_COUNT}));
  CHECK_EQ(find_id(m, tlm::MSG_ACK)->body[2], tlm::ACK_BAD_ID);
  m = r.send(cmd(tlm::CMD_PARAM_GET, 4, {}));
  CHECK_EQ(find_id(m, tlm::MSG_ACK)->body[2], tlm::ACK_BAD_LENGTH);
  // SET ok / clamped / NaN / bad id / bad length
  Bytes b = {TUN_TC_SLIP_TARGET};
  Bytes v = f32b(0.12f);
  b.insert(b.end(), v.begin(), v.end());
  m = r.send(cmd(tlm::CMD_PARAM_SET, 5, b));
  CHECK_EQ(find_id(m, tlm::MSG_ACK)->body[2], tlm::ACK_OK);
  CHECK_EQ(get_f32(find_id(m, tlm::MSG_PARAM)->body.data() + 2), 0.12f);
  CHECK_EQ(find_id(m, tlm::MSG_PARAM)->body[1] & 2, 2);  // differs from the default
  CHECK_EQ(tun(TUN_TC_SLIP_TARGET), 0.12f);
  b = {TUN_TC_SLIP_TARGET};
  v = f32b(5.0f);
  b.insert(b.end(), v.begin(), v.end());
  m = r.send(cmd(tlm::CMD_PARAM_SET, 6, b));
  CHECK_EQ(find_id(m, tlm::MSG_ACK)->body[2], tlm::ACK_CLAMPED);
  CHECK_EQ(get_f32(find_id(m, tlm::MSG_PARAM)->body.data() + 2), P::kTunTcSlipTargetMax);
  b = {TUN_TC_SLIP_TARGET};
  v = f32b(std::numeric_limits<float>::quiet_NaN());
  b.insert(b.end(), v.begin(), v.end());
  m = r.send(cmd(tlm::CMD_PARAM_SET, 7, b));
  CHECK_EQ(find_id(m, tlm::MSG_ACK)->body[2], tlm::ACK_BAD_VALUE);
  CHECK(find_id(m, tlm::MSG_PARAM) == nullptr);
  b[0] = 0x40;
  m = r.send(cmd(tlm::CMD_PARAM_SET, 8, b));
  CHECK_EQ(find_id(m, tlm::MSG_ACK)->body[2], tlm::ACK_BAD_ID);
  m = r.send(cmd(tlm::CMD_PARAM_SET, 9, {1, 2}));
  CHECK_EQ(find_id(m, tlm::MSG_ACK)->body[2], tlm::ACK_BAD_LENGTH);
  // SAVE: no ACK until the HAL reports the flash write; a second SAVE meanwhile is BUSY
  m = r.send(cmd(tlm::CMD_PARAM_SAVE, 10));
  CHECK(find_id(m, tlm::MSG_ACK) == nullptr);
  CHECK(r.link.save_requested());
  m = r.send(cmd(tlm::CMD_PARAM_SAVE, 11));
  CHECK_EQ(find_id(m, tlm::MSG_ACK)->body[2], tlm::ACK_BUSY);
  r.link.save_done(true);
  m = r.drain();
  const Msg* a = find_id(m, tlm::MSG_ACK);
  CHECK(a && a->body[0] == tlm::CMD_PARAM_SAVE && a->body[1] == 10 && a->body[2] == tlm::ACK_OK);
  CHECK_EQ(count_id(m, tlm::MSG_LOG), 1);  // "parameters saved to flash"
  CHECK(!r.link.save_requested());
  r.link.save_done(true);  // nothing pending: ignored
  m = r.drain();
  CHECK_EQ(count_id(m, tlm::MSG_ACK), 0);
  CHECK_EQ(count_id(m, tlm::MSG_LOG), 0);
  r.send(cmd(tlm::CMD_PARAM_SAVE, 12));
  r.link.save_done(false);
  m = r.drain();
  CHECK_EQ(find_id(m, tlm::MSG_ACK)->body[2], tlm::ACK_SAVE_FAILED);
  // DEFAULTS
  m = r.send(cmd(tlm::CMD_PARAM_DEFAULTS, 13));
  CHECK_EQ(find_id(m, tlm::MSG_ACK)->body[2], tlm::ACK_OK);
  CHECK_EQ(tun(TUN_TC_SLIP_TARGET), P::kTractionSlipTarget);
  // unknown command, wrong protocol version
  m = r.send(cmd(0x9F, 14));
  CHECK_EQ(find_id(m, tlm::MSG_ACK)->body[2], tlm::ACK_UNKNOWN);
  m = r.send(cmd(tlm::CMD_PING, 15, {}, 99));
  CHECK_EQ(find_id(m, tlm::MSG_ACK)->body[2], tlm::ACK_BAD_VERSION);
  CHECK_EQ(r.link.stats().rx_version_errors, 1);
}

TEST(link_faults_logs_and_clear) {
  LinkRig r;
  r.drain();
  apex_outputs o{};
  o.state = APEX_DISARMED;
  r.observe(o);
  r.drain();
  o.state = APEX_ARMED;
  r.t += 2000;
  r.observe(o);
  o.faults = APEX_F_MOSFET_DERATE | APEX_F_TC_ACTIVE;
  r.t += 2000;
  r.observe(o);
  o.faults = APEX_F_MOSFET_DERATE | APEX_F_MOSFET_CUT;
  o.state = APEX_FAILSAFE;
  r.t += 2000;
  r.observe(o);
  std::vector<std::pair<uint8_t, std::string>> logs;
  for (int k = 0; k < 8; ++k) {
    r.t += 100000;
    for (const Msg& m : r.drain())
      if (m.id == tlm::MSG_LOG) logs.emplace_back(m.body[4], std::string(m.body.begin() + 5, m.body.end()));
  }
  CHECK_EQ(logs.size(), 4);  // armed, MOSFET derate, failsafe state, MOSFET cut (TC active is not logged)
  CHECK(logs[0].second == "state DISARMED -> ARMED" && logs[0].first == tlm::LOG_INFO);
  CHECK(logs[1].second == "MOSFET derate" && logs[1].first == tlm::LOG_WARN);
  CHECK(logs[2].second == "state ARMED -> FAILSAFE" && logs[2].first == tlm::LOG_WARN);
  CHECK(logs[3].second == "MOSFET over-temp cut" && logs[3].first == tlm::LOG_ERROR);
  // FAULTS message: latched word keeps the cut after it clears, CLEAR_FAULTS resets it to the active set
  o.faults = 0;
  o.state = 7;  // unknown state value prints "?"
  r.t += 2000;
  r.observe(o);
  std::vector<Msg> m;
  const Msg* f = nullptr;
  for (int k = 0; k < 2 * P::kTlmSlowDivider && f == nullptr; ++k) {  // the next slow period
    r.t += 1000000 / P::kTelemetryRateHz;
    m = r.drain();
    f = find_id(m, tlm::MSG_FAULTS);
  }
  CHECK(f != nullptr);
  if (f == nullptr) return;
  CHECK_EQ(get_u32(f->body.data() + 4), 0u);
  CHECK_EQ(get_u32(f->body.data() + 8), APEX_F_MOSFET_DERATE | APEX_F_MOSFET_CUT);
  m = r.send(cmd(tlm::CMD_CLEAR_FAULTS, 1));
  CHECK_EQ(find_id(m, tlm::MSG_ACK)->body[2], tlm::ACK_OK);
  f = nullptr;
  for (int k = 0; k < 2 * P::kTlmSlowDivider && f == nullptr; ++k) {
    r.t += 1000000 / P::kTelemetryRateHz;
    m = r.drain();
    f = find_id(m, tlm::MSG_FAULTS);
  }
  CHECK(f != nullptr && get_u32(f->body.data() + 8) == 0u);
  // the log queue drops the oldest and truncates long lines
  LinkRig q;
  q.drain();
  const std::string longtxt(100, 'x');
  for (int k = 0; k < static_cast<int>(tlm::kLogQueue) + 3; ++k) q.link.log(tlm::LOG_DEBUG, longtxt.c_str(), q.t);
  CHECK_EQ(q.link.stats().log_dropped, 3);
  m = q.drain();
  CHECK_EQ(find_id(m, tlm::MSG_LOG)->body.size(), 5 + tlm::kLogTextMax);
}

TEST(link_rx_errors_split_frames_and_queue_limits) {
  LinkRig r;
  r.drain();
  // byte-at-a-time delivery
  const Bytes ping = cmd(tlm::CMD_PING, 1);
  for (uint8_t b : ping) r.link.rx(&b, 1);
  CHECK_EQ(r.link.stats().rx_frames, 1);
  // empty frames (repeated delimiters) are ignored
  const uint8_t zeros[4] = {0, 0, 0, 0};
  r.link.rx(zeros, 4);
  // bad CRC
  Bytes bad = ping;
  bad[2] ^= 0x01;
  r.link.rx(bad.data(), bad.size());
  CHECK_EQ(r.link.stats().rx_crc_errors, 1);
  // invalid COBS (block past the end), too short after decoding
  const uint8_t badcobs[] = {0x07, 0x11, 0x22, 0x00};
  r.link.rx(badcobs, sizeof(badcobs));
  CHECK_EQ(r.link.stats().rx_cobs_errors, 1);
  const uint8_t shortf[] = {0x03, 0x01, 0x80, 0x00};
  r.link.rx(shortf, sizeof(shortf));
  CHECK_EQ(r.link.stats().rx_length_errors, 1);
  // over-long garbage is dropped up to the next delimiter, then frames decode again
  Bytes junk(300, 0x55);
  junk.push_back(0);
  r.link.rx(junk.data(), junk.size());
  CHECK_EQ(r.link.stats().rx_overflows, 1);
  r.link.rx(ping.data(), ping.size());
  CHECK_EQ(r.link.stats().rx_frames, 2);
  r.drain();
  // reply queue: GET-all needs TUN_COUNT + 1 free slots, else BUSY; a full queue drops and counts
  for (int k = 0; k < 6; ++k) r.link.rx(ping.data(), ping.size());  // 12 replies queued, not drained
  const Bytes getall = cmd(tlm::CMD_PARAM_GET, 2, {tlm::kParamAll});
  r.link.rx(getall.data(), getall.size());
  CHECK(r.link.stats().replies_dropped >= 1);
  std::vector<Msg> m = r.drain();
  CHECK_EQ(count_id(m, tlm::MSG_PARAM), 0);
  LinkRig r2;
  r2.drain();
  for (int k = 0; k < 3; ++k) r2.link.rx(ping.data(), ping.size());  // 6 of 12 slots used
  r2.link.rx(getall.data(), getall.size());
  m = r2.drain();
  CHECK_EQ(count_id(m, tlm::MSG_PARAM), 0);
  int busy = 0;
  for (const Msg& x : m) busy += x.id == tlm::MSG_ACK && x.body[2] == tlm::ACK_BUSY;
  CHECK_EQ(busy, 1);
  CHECK(r.link.stats().tx_frames > 0);
}

TEST(link_tx_whole_frames_into_small_buffers) {
  LinkRig r;
  apex_outputs o{};
  r.observe(o);
  r.link.log(tlm::LOG_INFO, "hello", r.t);
  uint8_t small[16];
  CHECK_EQ(r.link.tx(r.t, small, sizeof(small)), 0);  // HELLO does not fit: nothing written
  // drain with a buffer that fits about one frame at a time: everything arrives, whole frames only
  std::vector<Msg> all;
  for (int k = 0; k < 20; ++k) {
    uint8_t b[60];
    const size_t n = r.link.tx(r.t, b, sizeof(b));
    std::vector<Msg> m = parse(b, n);
    all.insert(all.end(), m.begin(), m.end());
  }
  CHECK_EQ(count_id(all, tlm::MSG_HELLO), 1);
  CHECK_EQ(count_id(all, tlm::MSG_STATUS), 1);
  CHECK_EQ(count_id(all, tlm::MSG_FAULTS), 1);
  CHECK_EQ(count_id(all, tlm::MSG_LOG), 1);
  // a log line that does not fit waits for the next call
  r.link.log(tlm::LOG_INFO, "a fairly long log line that needs a big frame", r.t);
  uint8_t b2[20];
  CHECK_EQ(r.link.tx(r.t, b2, sizeof(b2)), 0);
  uint8_t b3[128];
  CHECK_EQ(count_id(parse(b3, r.link.tx(r.t, b3, sizeof(b3))), tlm::MSG_LOG), 1);
}

TEST(link_fuzz_random_bytes_never_crash) {
  // seeded fuzz under ASan/UBSan: random bytes, random-length runs, and bit-flipped valid frames
  LinkRig r;
  test::Lcg rng(0xC0FFEE);
  Bytes buf;
  for (int k = 0; k < 200000; ++k) {
    const uint32_t x = rng.next();
    buf.push_back((x >> 24) % 7 == 0 ? 0 : static_cast<uint8_t>(x >> 16));
  }
  for (size_t i = 0; i < buf.size();) {
    const size_t n = 1 + rng.next() % 97;
    const size_t m = n < buf.size() - i ? n : buf.size() - i;
    r.link.rx(buf.data() + i, m);
    i += m;
    if (rng.next() % 5 == 0) r.drain();
  }
  const Bytes valid[] = {cmd(tlm::CMD_PING, 1), cmd(tlm::CMD_PARAM_GET, 2, {tlm::kParamAll}),
                         cmd(tlm::CMD_PARAM_DEFAULTS, 3), cmd(tlm::CMD_CLEAR_FAULTS, 4)};
  for (int k = 0; k < 20000; ++k) {
    Bytes f = valid[k % 4];
    const size_t flips = rng.next() % 3;
    for (size_t j = 0; j < flips; ++j) f[rng.next() % (f.size() - 1)] ^= static_cast<uint8_t>(1u << (rng.next() % 8));
    r.link.rx(f.data(), f.size());
    if (k % 3 == 0) r.drain();
  }
  const tlm::LinkStats& s = r.link.stats();
  CHECK(s.rx_frames > 0);
  CHECK(s.rx_crc_errors + s.rx_cobs_errors + s.rx_length_errors > 0);
  // no tunable can have left its limits whatever the fuzz SET
  for (uint8_t i = 0; i < TUN_COUNT; ++i)
    CHECK(tun(static_cast<TunableId>(i)) >= tunable_info(i)->min && tun(static_cast<TunableId>(i)) <= tunable_info(i)->max);
  tunables_reset();
}

TEST(c_api_telemetry_round_trip) {
  tunables_reset();
  apex_core_init(1000, 0);
  apex_core_tlm_reset(1000);
  apex_inputs in = test::nominal(3000);
  apex_outputs out{};
  apex_core_step(&in, &out);
  uint8_t buf[1024];
  std::vector<Msg> m = parse(buf, apex_core_tlm_tx(3000, buf, sizeof(buf)));
  CHECK_EQ(count_id(m, tlm::MSG_HELLO), 1);
  CHECK_EQ(count_id(m, tlm::MSG_STATUS), 1);
  Bytes b = {TUN_YAW_GAIN};
  Bytes v = f32b(0.7f);
  b.insert(b.end(), v.begin(), v.end());
  const Bytes set = cmd(tlm::CMD_PARAM_SET, 1, b);
  apex_core_tlm_rx(set.data(), set.size());
  CHECK_EQ(apex_core_param_get(TUN_YAW_GAIN), 0.7f);
  CHECK_EQ(apex_core_param_get(200), 0.0f);
  CHECK_EQ(apex_core_param_count(), TUN_COUNT);
  uint8_t blob[64];
  CHECK_EQ(apex_core_tlm_take_save(blob, sizeof(blob)), 0);
  const Bytes save = cmd(tlm::CMD_PARAM_SAVE, 2);
  apex_core_tlm_rx(save.data(), save.size());
  const size_t n = apex_core_tlm_take_save(blob, sizeof(blob));
  CHECK_EQ(n, kTunBlobSize);
  apex_core_tlm_save_done(1);
  apex_core_params_defaults();
  CHECK_EQ(apex_core_param_get(TUN_YAW_GAIN), P::kYawGain);
  CHECK_EQ(apex_core_params_load(blob, n), 1);
  CHECK_EQ(apex_core_param_get(TUN_YAW_GAIN), 0.7f);
  apex_core_tlm_log(tlm::LOG_INFO, "sil", 4000);
  m = parse(buf, apex_core_tlm_tx(4000, buf, sizeof(buf)));
  CHECK(find_id(m, tlm::MSG_ACK) != nullptr);
  tunables_reset();
}
