// Decode a raw protocol byte capture with the JS decoder (cross-check against the C core, tests/test_gs_protocol.py).
//   node groundstation/tests/decode.mjs capture.bin   -> JSON {messages: [...], stats}
import fs from 'node:fs';
import { StreamDecoder } from '../js/protocol.js';

const out = [];
const dec = new StreamDecoder((m) => out.push(m));
dec.push(new Uint8Array(fs.readFileSync(process.argv[2])));
console.log(JSON.stringify({ messages: out, stats: dec.stats }));
