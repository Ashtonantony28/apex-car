// Seeded fuzz / property tests of the JS protocol module (driven by tests/test_gs_protocol.py).
//   node groundstation/tests/fuzz.mjs [seed] [n]      -> one JSON summary line; exit 1 on a failed property
import {
  crc16, cobsEncode, cobsDecode, encodeFrame, decodePayload, StreamDecoder, CommandEncoder, MSG, PROTOCOL_VERSION,
} from '../js/protocol.js';

const seed = Number(process.argv[2] ?? 1);
const N = Number(process.argv[3] ?? 20000);
function mulberry32(a) {
  return () => {
    a |= 0; a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
const rnd = mulberry32(seed);
const ri = (n) => Math.floor(rnd() * n);
const bytes = (n, zeroBias = 0.1) => Uint8Array.from({ length: n }, () => (rnd() < zeroBias ? 0 : ri(256)));
const eq = (a, b) => a.length === b.length && a.every((v, i) => v === b[i]);
const res = { seed, n: N, fail: [] };
const ok = (name, cond, info) => { if (!cond) res.fail.push({ name, info }); };

// known answers
ok('crc_check', crc16(new TextEncoder().encode('123456789')) === 0x29b1);
const V = [[[0x00], [0x01, 0x01]], [[0x00, 0x00], [0x01, 0x01, 0x01]], [[0x11, 0x22, 0x00, 0x33], [0x03, 0x11, 0x22, 0x02, 0x33]],
  [[0x11, 0x00, 0x00, 0x00], [0x02, 0x11, 0x01, 0x01, 0x01]]];
const r254 = Array.from({ length: 254 }, (_, i) => i + 1);
V.push([r254, [0xff, ...r254]]);
V.push([[0, ...r254.slice(0, 254)], [0x01, 0xff, ...r254]]);
V.push([[...r254, 0xff], [0xff, ...r254, 0x02, 0xff]]);
for (const [a, b] of V) {
  ok('cobs_vector_enc', eq(cobsEncode(Uint8Array.from(a)), Uint8Array.from(b)), a.slice(0, 4));
  ok('cobs_vector_dec', eq(cobsDecode(Uint8Array.from(b)), Uint8Array.from(a)), a.slice(0, 4));
}

// 1. COBS round trip, never a zero in the encoding
let cobsRt = 0;
for (let i = 0; i < N; i++) {
  const d = bytes(ri(600), rnd() * 0.5);
  const e = cobsEncode(d);
  if (e.includes(0)) { ok('cobs_no_zero', false, i); break; }
  if (eq(cobsDecode(e), d)) cobsRt++;
}
ok('cobs_roundtrip', cobsRt === N, cobsRt);

// 2. frame stream: random messages, random chunking -> every one decoded, in order, payload-identical
const ids = Object.values(MSG);
const sent = [];
const parts = [];
for (let i = 0; i < N; i++) {
  const id = ids[ri(ids.length)], body = bytes(ri(62), 0.2);
  sent.push({ id, seq: i & 0xff, body });
  parts.push(encodeFrame(id, i & 0xff, body));
}
const stream = new Uint8Array(parts.reduce((s, p) => s + p.length, 0));
let off = 0;
for (const p of parts) { stream.set(p, off); off += p.length; }
const got = [];
const dec = new StreamDecoder((m) => got.push(m));
for (let o = 0; o < stream.length;) { const n = 1 + ri(97); dec.push(stream.subarray(o, o + n)); o += n; }
let same = got.length === sent.length;
for (let i = 0; same && i < sent.length; i++) {
  const ref = decodePayload(Uint8Array.from([PROTOCOL_VERSION, sent[i].id, sent[i].seq, ...sent[i].body]));
  same = got[i].id === sent[i].id && got[i].seq === sent[i].seq && JSON.stringify(got[i]) === JSON.stringify(ref);
}
ok('stream_roundtrip', same && dec.stats.frames === N, { got: got.length, stats: dec.stats });
res.stream_bytes = stream.length;

// 3. single bit flips in an encoded frame are never accepted as a valid (different) message
let flips = 0, undetected = 0;
for (let i = 0; i < N; i++) {
  const f = parts[i].slice();
  const k = ri(f.length - 1);                       // not the delimiter
  f[k] ^= 1 << ri(8);
  const out = [];
  const d2 = new StreamDecoder((m) => out.push(m));
  d2.push(f);
  flips++;
  if (out.length) undetected++;
}
ok('bitflip_detected', undetected === 0, { flips, undetected });

// 4. garbage never throws; anything accepted is well formed
const g = new StreamDecoder((m) => { if (typeof m.type !== 'string') throw new Error('bad'); });
let threw = false;
try { for (let i = 0; i < 64; i++) g.push(bytes(16384, 0.05)); } catch (e) { threw = true; }
ok('garbage_no_throw', !threw);
res.garbage_bytes = 64 * 16384;
res.garbage_stats = g.stats;
ok('garbage_rejected', g.stats.frames <= 2, g.stats);   // ~2^-24 per candidate frame

// 5. decodePayload on truncated / random payloads never throws
let dpThrow = 0;
for (let i = 0; i < N; i++) {
  const p = bytes(3 + ri(64), 0.2);
  p[1] = ids[ri(ids.length)];
  try { decodePayload(p); } catch (e) { dpThrow++; }
}
ok('decode_payload_total', dpThrow === 0, dpThrow);

// 6. oversize frames are dropped and the decoder resynchronises at the next delimiter
const big = new StreamDecoder(() => {});
big.push(bytes(500, 0)); big.push(Uint8Array.of(0)); big.push(encodeFrame(MSG.PING, 1));
ok('overflow_resync', big.stats.overflows === 1 && big.stats.frames === 1, big.stats);

// 7. command encoder: sequence wraps, frames decode to the right command
const ce = new CommandEncoder();
let seqOk = true;
for (let i = 0; i < 300; i++) { const c = ce.ping(); if (c.seq !== (i & 0xff)) seqOk = false; }
const cmds = [];
const d3 = new StreamDecoder((m) => cmds.push(m));
d3.push(ce.paramSet(3, 12.5).frame); d3.push(ce.paramGet().frame); d3.push(ce.paramSave().frame);
ok('cmd_encoder', seqOk && cmds.map((m) => m.id).join() === [MSG.PARAM_SET, MSG.PARAM_GET, MSG.PARAM_SAVE].join(), cmds);

res.ok = res.fail.length === 0;
console.log(JSON.stringify(res));
process.exit(res.ok ? 0 : 1);
