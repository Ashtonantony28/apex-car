// Byte framing for the telemetry protocol (docs/GROUNDSTATION.md "Wire protocol"):
//   frame on the wire = COBS(payload || CRC-16 little-endian) || 0x00
// COBS: S. Cheshire and M. Baker, "Consistent Overhead Byte Stuffing", IEEE/ACM Trans. Networking 7(2), 1999.
// A block code 0xFF carries 254 data bytes and no implied zero; the encoder starts no new block at the end of the
// input, so 254 non-zero bytes encode to 0xFF + the 254 bytes (the Wikipedia reference examples).
// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR (check value 0x29B1 for "123456789").
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace apex {

uint16_t crc16_ccitt(const uint8_t* data, size_t n, uint16_t crc = 0xFFFFu);

// worst-case encoded size (no delimiter) for n input bytes
constexpr size_t cobs_max_encoded(size_t n) { return n + n / 254u + 1u; }

// Encode n bytes into out (capacity cap). Returns the encoded length, or 0 if it does not fit.
size_t cobs_encode(const uint8_t* in, size_t n, uint8_t* out, size_t cap);
// Decode n bytes (no delimiter) into out (capacity cap). Returns the decoded length, or -1 if the input is not
// valid COBS (a zero byte, a block running past the end) or does not fit.
long cobs_decode(const uint8_t* in, size_t n, uint8_t* out, size_t cap);

// little-endian field helpers (the ESP32-S3 and x86 hosts are both little-endian; these keep it explicit)
void put_u16(uint8_t* p, uint16_t v);
void put_u32(uint8_t* p, uint32_t v);
void put_f32(uint8_t* p, float v);
uint16_t get_u16(const uint8_t* p);
uint32_t get_u32(const uint8_t* p);
float get_f32(const uint8_t* p);

}  // namespace apex
