// Apex RC telemetry / parameter protocol, browser + Node ES module (no dependencies).
// Mirrors rc/firmware/core/framing.hpp and telemetry.hpp; docs/GROUNDSTATION.md "Wire protocol".
//   frame = COBS(payload || CRC-16/CCITT-FALSE little-endian) || 0x00
//   payload = version u8, message id u8, sequence u8, body (little-endian fields)

export const PROTOCOL_VERSION = 1;
export const MSG = Object.freeze({
  HELLO: 0x01, STATUS: 0x02, IMU: 0x03, POWER: 0x04, THERMAL: 0x05, CONTROL: 0x06, FAULTS: 0x07,
  PARAM: 0x10, ACK: 0x11, LOG: 0x20,
  PING: 0x80, PARAM_GET: 0x81, PARAM_SET: 0x82, PARAM_SAVE: 0x83, PARAM_DEFAULTS: 0x84, CLEAR_FAULTS: 0x85,
});
export const ACK = Object.freeze({
  OK: 0, CLAMPED: 1, BAD_ID: 2, BAD_VALUE: 3, BAD_LENGTH: 4, UNKNOWN: 5, SAVE_FAILED: 6, BUSY: 7, BAD_VERSION: 8,
});
export const ACK_NAMES = Object.fromEntries(Object.entries(ACK).map(([k, v]) => [v, k]));
export const PARAM_ALL = 0xff;
export const STATE_NAMES = ['DISARMED', 'ARMED', 'FAILSAFE', 'CUTOFF'];
export const ESC_NAMES = ['NEUTRAL', 'DRIVE_FWD', 'BRAKING', 'DRIVE_REV', 'FORCED_BRAKE', 'ACTIVE_BRAKE', 'CUT'];
export const MODE_NAMES = ['COAST', 'FWD', 'REV', 'BRAKE'];
export const LOG_LEVELS = ['debug', 'info', 'warn', 'error'];
// apex_fault_bits (rc/firmware/core/apex_io.h), in bit order
export const FAULT_BITS = [
  'LINK_LOST', 'ARM_BLOCKED', 'IMU', 'ADC_VBATT', 'ADC_IMOTOR', 'ADC_NTC_MOSFET', 'ADC_NTC_MOTOR',
  'MOSFET_DERATE', 'MOSFET_CUT', 'MOTOR_DERATE', 'MOTOR_CUT', 'BATT_DERATE', 'BATT_CUTOFF', 'DRIVER',
  'CURRENT_LIMIT', 'HW_CHOP', 'TC_ACTIVE', 'YAW_ACTIVE', 'I2T_SPENT',
];
export const MAX_PAYLOAD = 64;

// ------------------------------------------------------------------------------------------- framing
export function crc16(bytes, crc = 0xffff) {
  for (let i = 0; i < bytes.length; i++) {
    crc ^= bytes[i] << 8;
    for (let b = 0; b < 8; b++) crc = crc & 0x8000 ? ((crc << 1) ^ 0x1021) & 0xffff : (crc << 1) & 0xffff;
  }
  return crc;
}

export function cobsEncode(input) {
  const out = new Uint8Array(input.length + Math.floor(input.length / 254) + 1);
  let w = 1, codeAt = 0, code = 1;
  for (let r = 0; r < input.length; r++) {
    if (input[r] === 0) {
      out[codeAt] = code; code = 1; codeAt = w++;
    } else {
      out[w++] = input[r]; code++;
      if (code === 0xff && r + 1 < input.length) { out[codeAt] = code; code = 1; codeAt = w++; }
    }
  }
  out[codeAt] = code;
  return out.slice(0, w);
}

// returns a Uint8Array, or null if the input is not valid COBS
export function cobsDecode(input) {
  const out = new Uint8Array(input.length);
  let r = 0, w = 0;
  while (r < input.length) {
    const code = input[r++];
    if (code === 0) return null;
    const len = code - 1;
    if (r + len > input.length) return null;
    for (let i = 0; i < len; i++) {
      if (input[r] === 0) return null;
      out[w++] = input[r++];
    }
    if (code !== 0xff && r < input.length) out[w++] = 0;
  }
  return out.slice(0, w);
}

export function encodeFrame(id, seq, body = new Uint8Array(0), version = PROTOCOL_VERSION) {
  const p = new Uint8Array(3 + body.length + 2);
  p[0] = version; p[1] = id; p[2] = seq & 0xff;
  p.set(body, 3);
  const c = crc16(p.subarray(0, 3 + body.length));
  p[3 + body.length] = c & 0xff;
  p[4 + body.length] = c >> 8;
  const e = cobsEncode(p);
  const f = new Uint8Array(e.length + 1);
  f.set(e, 0);
  return f;
}

// ------------------------------------------------------------------------------------------- messages
const td = new TextDecoder();
function cstr(u8) {
  const z = u8.indexOf(0);
  return td.decode(z >= 0 ? u8.subarray(0, z) : u8);
}

// decode one payload (header + body) into an object; unknown or short messages give {type:'unknown'}
export function decodePayload(p) {
  const dv = new DataView(p.buffer, p.byteOffset, p.byteLength);
  const id = p[1], seq = p[2], n = p.length - 3;
  const f = (o) => dv.getFloat32(3 + o, true);
  const u32 = (o) => dv.getUint32(3 + o, true);
  const base = { id, seq, version: p[0] };
  const need = (len) => n >= len;
  switch (id) {
    case MSG.HELLO:
      if (!need(20)) break;
      return { ...base, type: 'hello', protocol: p[3], paramCount: p[4], controlHz: dv.getUint16(5, true),
        telemetryHz: dv.getUint16(7, true), fwVersion: u32(6), uptimeS: u32(10) / 1e6, rxFrames: u32(14),
        rxErrors: dv.getUint16(21, true) };
    case MSG.STATUS:
      if (!need(41)) break;
      return { ...base, type: 'status', tUs: u32(0), state: p[7], esc: p[8], mode: p[9], lights: p[10],
        faults: u32(8), vEst: f(12), vWheel: f(16), throttle: f(20), steer: f(24), roadWheel: f(28), duty: f(32),
        derate: f(36), tcEnable: !!(p[43] & 1), yawEnable: !!(p[43] & 2), linkConnected: !!(p[43] & 4),
        imuOk: !!(p[43] & 8) };
    case MSG.IMU:
      if (!need(28)) break;
      return { ...base, type: 'imu', tUs: u32(0), ax: f(4), ay: f(8), az: f(12), gz: f(16), yawRef: f(20),
        yawExcess: f(24) };
    case MSG.POWER:
      if (!need(32)) break;
      return { ...base, type: 'power', tUs: u32(0), vbatt: f(4), vbattFilt: f(8), iMotor: f(12), iBatt: f(16),
        iLimit: f(20), i2t: f(24), chargeMah: f(28) };
    case MSG.CONTROL:
      if (!need(32)) break;
      return { ...base, type: 'control', tUs: u32(0), slip: f(4), accelBias: f(8), tcScale: f(12), yawScale: f(16),
        servoRad: f(20), servoUs: f(24), tailDuty: f(28) };
    case MSG.THERMAL:
      if (!need(20)) break;
      return { ...base, type: 'thermal', tUs: u32(0), tMosfet: f(4), tMotor: f(8), tMosfetMax: f(12),
        tMotorMax: f(16) };
    case MSG.FAULTS:
      if (!need(13)) break;
      return { ...base, type: 'faults', tUs: u32(0), faults: u32(4), latched: u32(8), state: p[15] };
    case MSG.PARAM:
      if (!need(42)) break;
      return { ...base, type: 'param', pid: p[3], integer: !!(p[4] & 1), modified: !!(p[4] & 2), value: f(2),
        min: f(6), max: f(10), def: f(14), name: cstr(p.subarray(21, 37)), unit: cstr(p.subarray(37, 45)) };
    case MSG.ACK:
      if (!need(4)) break;
      return { ...base, type: 'ack', cmd: p[3], cmdSeq: p[4], status: p[5], arg: p[6],
        statusName: ACK_NAMES[p[5]] ?? `?${p[5]}` };
    case MSG.LOG:
      if (!need(5)) break;
      return { ...base, type: 'log', tUs: u32(0), level: p[7], text: td.decode(p.subarray(8)) };
    default:
      break;
  }
  return { ...base, type: 'unknown' };
}

// ------------------------------------------------------------------------------------------- stream decoder
// Feed arbitrary byte chunks; complete, CRC-valid frames are passed to onMessage. Never throws on bad input.
export class StreamDecoder {
  constructor(onMessage, maxFrame = MAX_PAYLOAD + 2 + 2 + 2) {
    this.onMessage = onMessage;
    this.max = maxFrame;
    this.buf = new Uint8Array(maxFrame);
    this.len = 0;
    this.overflow = false;
    this.stats = { frames: 0, crcErrors: 0, cobsErrors: 0, lengthErrors: 0, overflows: 0, versionErrors: 0 };
  }
  push(chunk) {
    for (let i = 0; i < chunk.length; i++) {
      const b = chunk[i];
      if (b === 0) {
        if (this.overflow) this.stats.overflows++;
        else if (this.len > 0) this._frame(this.buf.subarray(0, this.len));
        this.len = 0;
        this.overflow = false;
      } else if (this.len < this.max) {
        this.buf[this.len++] = b;
      } else {
        this.overflow = true;
      }
    }
  }
  _frame(enc) {
    const d = cobsDecode(enc);
    if (d === null) { this.stats.cobsErrors++; return; }
    if (d.length < 5) { this.stats.lengthErrors++; return; }
    const pl = d.length - 2;
    if ((d[pl] | (d[pl + 1] << 8)) !== crc16(d.subarray(0, pl))) { this.stats.crcErrors++; return; }
    if (d[0] !== PROTOCOL_VERSION) { this.stats.versionErrors++; return; }
    this.stats.frames++;
    this.onMessage(decodePayload(d.slice(0, pl)));
  }
}

// ------------------------------------------------------------------------------------------- commands
export class CommandEncoder {
  constructor() { this.seq = 0; }
  _next() { const s = this.seq; this.seq = (this.seq + 1) & 0xff; return s; }
  ping() { const s = this._next(); return { seq: s, frame: encodeFrame(MSG.PING, s) }; }
  paramGet(id = PARAM_ALL) { const s = this._next(); return { seq: s, frame: encodeFrame(MSG.PARAM_GET, s, Uint8Array.of(id)) }; }
  paramSet(id, value) {
    const b = new Uint8Array(5);
    b[0] = id;
    new DataView(b.buffer).setFloat32(1, value, true);
    const s = this._next();
    return { seq: s, frame: encodeFrame(MSG.PARAM_SET, s, b) };
  }
  paramSave() { const s = this._next(); return { seq: s, frame: encodeFrame(MSG.PARAM_SAVE, s) }; }
  paramDefaults() { const s = this._next(); return { seq: s, frame: encodeFrame(MSG.PARAM_DEFAULTS, s) }; }
  clearFaults() { const s = this._next(); return { seq: s, frame: encodeFrame(MSG.CLEAR_FAULTS, s) }; }
}

export function faultNames(word) {
  const out = [];
  for (let i = 0; i < FAULT_BITS.length; i++) if (word & (1 << i)) out.push(FAULT_BITS[i]);
  return out;
}
