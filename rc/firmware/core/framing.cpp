#include "framing.hpp"

#include <string.h>

namespace apex {

namespace {
constexpr uint16_t kCrcPoly = 0x1021u;  // CRC-16/CCITT
constexpr uint8_t kCobsMaxCode = 0xFFu;
}  // namespace

uint16_t crc16_ccitt(const uint8_t* data, size_t n, uint16_t crc) {
  for (size_t i = 0; i < n; ++i) {
    crc = static_cast<uint16_t>(crc ^ (static_cast<uint16_t>(data[i]) << 8));
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x8000u) ? static_cast<uint16_t>((crc << 1) ^ kCrcPoly) : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

size_t cobs_encode(const uint8_t* in, size_t n, uint8_t* out, size_t cap) {
  if (cap == 0) return 0;
  size_t w = 1, code_at = 0;
  uint8_t code = 1;
  for (size_t r = 0; r < n; ++r) {
    if (w >= cap) return 0;
    if (in[r] == 0) {
      out[code_at] = code;
      code = 1;
      code_at = w++;
    } else {
      out[w++] = in[r];
      ++code;
      if (code == kCobsMaxCode && r + 1 < n) {  // full block: start a new one only if more input follows
        if (w >= cap) return 0;
        out[code_at] = code;
        code = 1;
        code_at = w++;
      }
    }
  }
  if (code_at >= cap) return 0;
  out[code_at] = code;
  return w;
}

long cobs_decode(const uint8_t* in, size_t n, uint8_t* out, size_t cap) {
  size_t r = 0, w = 0;
  while (r < n) {
    const uint8_t code = in[r++];
    if (code == 0) return -1;
    const size_t len = static_cast<size_t>(code) - 1u;
    if (r + len > n) return -1;
    if (w + len > cap) return -1;
    for (size_t i = 0; i < len; ++i) {
      if (in[r] == 0) return -1;
      out[w++] = in[r++];
    }
    if (code != kCobsMaxCode && r < n) {
      if (w >= cap) return -1;
      out[w++] = 0;
    }
  }
  return static_cast<long>(w);
}

void put_u16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFFu);
  p[1] = static_cast<uint8_t>(v >> 8);
}
void put_u32(uint8_t* p, uint32_t v) {
  for (int i = 0; i < 4; ++i) p[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFFu);
}
void put_f32(uint8_t* p, float v) {
  static_assert(sizeof(float) == 4, "IEEE-754 binary32 expected");
  uint32_t u;
  memcpy(&u, &v, sizeof(u));
  put_u32(p, u);
}
uint16_t get_u16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
uint32_t get_u32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}
float get_f32(const uint8_t* p) {
  const uint32_t u = get_u32(p);
  float v;
  memcpy(&v, &u, sizeof(v));
  return v;
}

}  // namespace apex
