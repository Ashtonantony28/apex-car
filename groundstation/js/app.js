// Apex RC ground station: single page, no build step. Talks the firmware protocol (protocol.js) over Web Serial
// (USB-CDC, the real car) or a WebSocket (the SIL bridge, python -m groundstation.bridge). docs/GROUNDSTATION.md
import {
  PROTOCOL_VERSION, StreamDecoder, CommandEncoder, FAULT_BITS, STATE_NAMES, ESC_NAMES, MODE_NAMES, LOG_LEVELS,
  ACK, MSG,
} from './protocol.js';
import { SerialTransport, WsTransport } from './transport.js';

// display ranges only (the car's limits live in spec/rc.yaml and arrive as PARAM / HELLO data)
const GAUGE = {
  speed: { min: 0, max: 60, unit: 'km/h' },
  vbatt: { min: 6.0, max: 8.6, unit: 'V', lowWarn: 7.0, lowBad: 6.8 },
  current: { min: 0, max: 80, unit: 'A' },
  temp: { min: 20, max: 120, unit: '°C', hiWarn: 80, hiBad: 100 },
};
const G0 = 9.80665;
const HIST_S = 60;
const GG_S = 10;
const LOG_MAX = 200;
const INFO_FAULTS = new Set(['TC_ACTIVE', 'YAW_ACTIVE', 'CURRENT_LIMIT', 'HW_CHOP']);
const TRACES = [
  { key: 'speed', label: 'speed km/h', color: '--accent', on: true },
  { key: 'thr', label: 'throttle %', color: '--trace3', on: true },
  { key: 'duty', label: 'duty %', color: '--trace4', on: false },
  { key: 'imotor', label: 'motor A', color: '--trace5', on: true },
  { key: 'slip', label: 'slip %', color: '--trace2', on: false },
];
const CSV_FIELDS = [
  'tUs', 'state', 'esc', 'mode', 'lights', 'faults', 'vEst', 'vWheel', 'throttle', 'steer', 'roadWheel', 'duty',
  'derate', 'tcEnable', 'yawEnable', 'linkConnected', 'imuOk', 'ax', 'ay', 'az', 'gz', 'yawRef', 'yawExcess',
  'vbatt', 'vbattFilt', 'iMotor', 'iBatt', 'iLimit', 'i2t', 'chargeMah', 'slip', 'accelBias', 'tcScale', 'yawScale',
  'servoRad', 'servoUs', 'tailDuty', 'tMosfet', 'tMotor', 'tMosfetMax', 'tMotorMax', 'latched', 'protocol',
  'paramCount', 'controlHz', 'telemetryHz', 'fwVersion', 'uptimeS', 'rxFrames', 'rxErrors', 'pid', 'integer',
  'modified', 'value', 'min', 'max', 'def', 'name', 'unit', 'cmd', 'cmdSeq', 'status', 'arg', 'statusName',
  'level', 'text',
];

const $ = (id) => document.getElementById(id);
const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim() || '#888';

// ------------------------------------------------------------------------------------------- state
const S = {
  transport: null, replay: null, recording: null,
  hello: null, status: null, imu: null, power: null, thermal: null, control: null, faults: null,
  params: new Map(), pending: new Map(), sil: null, silTrack: null,
  hist: [], gg: [], tWrap: 0, tLast: null, counts: {}, dirty: true,
};
const enc = new CommandEncoder();
const decoder = new StreamDecoder((m) => { if (!S.replay) handle(m); });
window.__gs = { S, decoder, handle, csvParse, csvLine, connectWs, sendParam };

function unwrapT(tUs) {
  if (S.tLast !== null && tUs < S.tLast && S.tLast - tUs > 0x80000000) S.tWrap += 0x100000000;
  S.tLast = tUs;
  return (S.tWrap + tUs) / 1e6;
}

// ------------------------------------------------------------------------------------------- messages
function handle(m) {
  S.counts[m.type] = (S.counts[m.type] || 0) + 1;
  if (S.recording && m.type !== 'unknown') S.recording.push(csvLine(m));
  switch (m.type) {
    case 'hello': S.hello = m; break;
    case 'status': {
      S.status = m;
      const t = unwrapT(m.tUs);
      S.hist.push({ t, speed: m.vEst * 3.6, thr: m.throttle * 100, duty: m.duty * 100,
        imotor: S.power ? S.power.iMotor : 0, slip: S.control ? S.control.slip * 100 : 0 });
      while (S.hist.length && S.hist[0].t < t - HIST_S) S.hist.shift();
      break;
    }
    case 'imu': {
      S.imu = m;
      const t = (S.tWrap + m.tUs) / 1e6;
      S.gg.push({ t, ax: m.ax / G0, ay: m.ay / G0 });
      while (S.gg.length && S.gg[0].t < t - GG_S) S.gg.shift();
      break;
    }
    case 'power': S.power = m; break;
    case 'thermal': S.thermal = m; break;
    case 'control': S.control = m; break;
    case 'faults': S.faults = m; break;
    case 'param': onParam(m); break;
    case 'ack': onAck(m); break;
    case 'log': addLog(`${(m.tUs / 1e6).toFixed(3)}  ${m.text}`, LOG_LEVELS[m.level] || 'info'); break;
    default: break;
  }
  S.dirty = true;
}

function onParam(p) {
  S.params.set(p.pid, p);
  renderParamRow(p);
}

function onAck(a) {
  const req = S.pending.get(a.cmdSeq);
  S.pending.delete(a.cmdSeq);
  const ok = a.status === ACK.OK || a.status === ACK.CLAMPED;
  let what = req ? req.what : `cmd 0x${a.cmd.toString(16)}`;
  if (a.cmd === MSG.PARAM_SET && S.params.has(a.arg)) what = `set ${S.params.get(a.arg).name}`;
  const msg = `${what}: ${a.statusName}`;
  $('param-status').textContent = msg;
  $('param-status').dataset.last = a.statusName;
  if (a.cmd === MSG.PARAM_SET) {
    const row = document.querySelector(`tr[data-pid="${a.arg}"]`);
    row?.classList.remove('pending');
  }
  if (!ok || a.cmd !== MSG.PING) addLog(msg, ok ? 'host' : 'warn');
}

function addLog(text, cls = 'info') {
  const li = document.createElement('li');
  li.textContent = text;
  li.className = cls;
  const ol = $('log');
  ol.appendChild(li);
  while (ol.children.length > LOG_MAX) ol.removeChild(ol.firstChild);
  ol.scrollTop = ol.scrollHeight;
}

// ------------------------------------------------------------------------------------------- commands
function send(cmd, what) {
  if (!S.transport) { addLog('not connected', 'warn'); return null; }
  S.pending.set(cmd.seq, { what });
  S.transport.send(cmd.frame);
  return cmd.seq;
}
function sendParam(pid, value) {
  const p = S.params.get(pid);
  document.querySelector(`tr[data-pid="${pid}"]`)?.classList.add('pending');
  return send(enc.paramSet(pid, value), `set ${p ? p.name : pid} = ${value}`);
}

// ------------------------------------------------------------------------------------------- params table
function fmt(v, integer) {
  if (!Number.isFinite(v)) return String(v);
  return integer ? String(Math.round(v)) : String(+v.toPrecision(5));
}

function renderParamRow(p) {
  const body = $('param-body');
  if (body.querySelector('td[colspan]')) body.innerHTML = '';
  let tr = body.querySelector(`tr[data-pid="${p.pid}"]`);
  if (!tr) {
    tr = document.createElement('tr');
    tr.dataset.pid = p.pid;
    tr.innerHTML = '<td class="pname"></td><td><input type="number" class="pval"></td><td class="punit"></td>'
      + '<td class="prange"></td><td class="pdef"></td><td><button class="small pwrite">Write</button></td>';
    const input = tr.querySelector('input');
    const write = () => {
      const v = parseFloat(input.value);
      if (Number.isFinite(v)) { input.dataset.dirty = ''; sendParam(p.pid, v); }
    };
    tr.querySelector('button').addEventListener('click', write);
    input.addEventListener('keydown', (e) => { if (e.key === 'Enter') write(); });
    input.addEventListener('input', () => { input.dataset.dirty = '1'; });
    const rows = [...body.querySelectorAll('tr')];
    const after = rows.find((r) => +r.dataset.pid > p.pid);
    body.insertBefore(tr, after || null);
  }
  tr.querySelector('.pname').textContent = p.name;
  const input = tr.querySelector('input');
  input.step = p.integer ? '1' : 'any';
  input.min = p.min; input.max = p.max;
  if (!input.dataset.dirty) input.value = fmt(p.value, p.integer);
  tr.querySelector('.punit').textContent = p.unit;
  tr.querySelector('.prange').textContent = `${fmt(p.min, p.integer)} … ${fmt(p.max, p.integer)}`;
  tr.querySelector('.pdef').textContent = fmt(p.def, p.integer);
  tr.classList.toggle('modified', p.modified);
  tr.dataset.value = p.value;
}

// ------------------------------------------------------------------------------------------- drawing
function setText(id, v) { const e = $(id); if (e.textContent !== v) e.textContent = v; }

function gauge(canvas, value, cfg, label, colorFn) {
  const ctx = canvas.getContext('2d');
  const w = canvas.width, h = canvas.height, cx = w / 2, cy = h * 0.62, r = Math.min(w / 2, h) * 0.62;
  ctx.clearRect(0, 0, w, h);
  const a0 = Math.PI * 0.85, a1 = Math.PI * 2.15;
  ctx.lineWidth = 12; ctx.lineCap = 'round';
  ctx.strokeStyle = css('--line');
  ctx.beginPath(); ctx.arc(cx, cy, r, a0, a1); ctx.stroke();
  if (Number.isFinite(value)) {
    const f = Math.max(0, Math.min(1, (value - cfg.min) / (cfg.max - cfg.min)));
    ctx.strokeStyle = colorFn ? colorFn(value) : css('--accent');
    ctx.beginPath(); ctx.arc(cx, cy, r, a0, a0 + (a1 - a0) * f); ctx.stroke();
  }
  ctx.fillStyle = css('--text');
  ctx.font = '600 26px system-ui, sans-serif'; ctx.textAlign = 'center';
  ctx.fillText(label, cx, cy + 9);
  ctx.fillStyle = css('--muted'); ctx.font = '11px system-ui, sans-serif';
  ctx.fillText(`${cfg.min}`, cx - r * 0.75, cy + r * 0.85); ctx.fillText(`${cfg.max} ${cfg.unit}`, cx + r * 0.75, cy + r * 0.85);
}

function drawStrip() {
  const c = $('strip'), ctx = c.getContext('2d');
  const dpr = window.devicePixelRatio || 1;
  const W = Math.max(300, Math.round(c.clientWidth * dpr)), H = Math.round(220 * dpr);
  if (c.width !== W || c.height !== H) { c.width = W; c.height = H; }
  ctx.clearRect(0, 0, W, H);
  const win = +$('strip-window').value;
  const pad = 30 * dpr;
  ctx.strokeStyle = css('--line'); ctx.lineWidth = 1;
  for (let i = 0; i <= 4; i++) { const y = pad / 2 + (H - pad) * i / 4; ctx.beginPath(); ctx.moveTo(pad, y); ctx.lineTo(W, y); ctx.stroke(); }
  if (!S.hist.length) return;
  const tEnd = S.hist[S.hist.length - 1].t, t0 = tEnd - win;
  const pts = S.hist.filter((p) => p.t >= t0);
  ctx.fillStyle = css('--muted'); ctx.font = `${10 * dpr}px system-ui`;
  ctx.fillText(`-${win} s`, pad, H - 4 * dpr); ctx.fillText('now', W - 24 * dpr, H - 4 * dpr);
  const legend = [];
  for (const tr of TRACES) {
    if (!tr.on) continue;
    let mx = 1;
    for (const p of pts) mx = Math.max(mx, Math.abs(p[tr.key]));
    mx = niceMax(mx);
    tr.scale = mx;
    ctx.strokeStyle = css(tr.color); ctx.lineWidth = 1.5 * dpr; ctx.beginPath();
    pts.forEach((p, i) => {
      const x = pad + (W - pad) * (p.t - t0) / win;
      const y = pad / 2 + (H - pad) * (1 - Math.max(0, p[tr.key]) / mx);
      if (i) ctx.lineTo(x, y); else ctx.moveTo(x, y);
    });
    ctx.stroke();
    legend.push(tr);
  }
  const lg = $('strip-legend');
  TRACES.forEach((tr, i) => {
    const el = lg.children[i];
    const txt = tr.on && tr.scale ? `${tr.label} (0–${tr.scale})` : tr.label;
    if (el && el.lastChild.textContent !== txt) el.lastChild.textContent = txt;
  });
}
function niceMax(v) {
  const e = 10 ** Math.floor(Math.log10(v));
  for (const m of [1, 2, 2.5, 5, 10]) if (v <= m * e) return m * e;
  return 10 * e;
}

function drawGG() {
  const c = $('gg'), ctx = c.getContext('2d'), W = c.width, H = c.height, cx = W / 2, cy = H / 2;
  const lim = 1.5, sc = (W / 2 - 16) / lim;
  ctx.clearRect(0, 0, W, H);
  ctx.strokeStyle = css('--line'); ctx.lineWidth = 1;
  for (const g of [0.5, 1.0, 1.5]) { ctx.beginPath(); ctx.arc(cx, cy, g * sc, 0, 2 * Math.PI); ctx.stroke(); }
  ctx.beginPath(); ctx.moveTo(cx, 8); ctx.lineTo(cx, H - 8); ctx.moveTo(8, cy); ctx.lineTo(W - 8, cy); ctx.stroke();
  ctx.fillStyle = css('--muted'); ctx.font = '10px system-ui';
  ctx.fillText('1 g', cx + sc + 2, cy - 2); ctx.fillText('ay →', W - 34, cy + 12); ctx.fillText('ax ↑', cx + 4, 14);
  const n = S.gg.length;
  S.gg.forEach((p, i) => {
    ctx.globalAlpha = 0.15 + 0.85 * (i / Math.max(1, n - 1));
    ctx.fillStyle = i === n - 1 ? css('--bad') : css('--accent');
    ctx.beginPath(); ctx.arc(cx + p.ay * sc, cy - p.ax * sc, i === n - 1 ? 4 : 1.6, 0, 2 * Math.PI); ctx.fill();
  });
  ctx.globalAlpha = 1;
}

function drawTrack() {
  const tr = S.silTrack;
  if (!tr) return;
  const c = $('track'), ctx = c.getContext('2d'), W = c.width, H = c.height;
  const xs = tr.x, ys = tr.y, w = (tr.w_left + tr.w_right) / 2;
  const minx = Math.min(...xs) - w, maxx = Math.max(...xs) + w, miny = Math.min(...ys) - w, maxy = Math.max(...ys) + w;
  const sc = Math.min((W - 10) / (maxx - minx), (H - 10) / (maxy - miny));
  const ox = (W - (maxx - minx) * sc) / 2, oy = (H - (maxy - miny) * sc) / 2;
  const X = (x) => ox + (x - minx) * sc, Y = (y) => H - oy - (y - miny) * sc;
  ctx.clearRect(0, 0, W, H);
  ctx.strokeStyle = css('--line'); ctx.lineWidth = Math.max(2, 2 * w * sc); ctx.lineJoin = 'round';
  ctx.beginPath(); xs.forEach((x, i) => (i ? ctx.lineTo(X(x), Y(ys[i])) : ctx.moveTo(X(x), Y(ys[i])))); ctx.closePath(); ctx.stroke();
  ctx.strokeStyle = css('--muted'); ctx.lineWidth = 1; ctx.setLineDash([3, 4]); ctx.stroke(); ctx.setLineDash([]);
  if (S.sil) {
    const { x, y, psi } = S.sil;
    ctx.save(); ctx.translate(X(x), Y(y)); ctx.rotate(-psi);
    ctx.fillStyle = css('--bad'); ctx.beginPath(); ctx.moveTo(8, 0); ctx.lineTo(-5, 4); ctx.lineTo(-5, -4); ctx.closePath(); ctx.fill();
    ctx.restore();
  }
}

function tempColor(v) { return v >= GAUGE.temp.hiBad ? css('--bad') : v >= GAUGE.temp.hiWarn ? css('--warn') : css('--ok'); }
function battColor(v) { return v <= GAUGE.vbatt.lowBad ? css('--bad') : v <= GAUGE.vbatt.lowWarn ? css('--warn') : css('--ok'); }

function render() {
  if (!S.dirty) return;
  S.dirty = false;
  const st = S.status, pw = S.power, th = S.thermal, ct = S.control;
  const kmh = st ? st.vEst * 3.6 : NaN;
  gauge($('gauge-speed'), kmh, GAUGE.speed, st ? kmh.toFixed(1) : '--');
  setText('val-speed', st ? kmh.toFixed(1) : '--');
  const vb = pw ? pw.vbattFilt : NaN;
  gauge($('gauge-vbatt'), vb, GAUGE.vbatt, pw ? vb.toFixed(2) : '--', battColor);
  setText('val-vbatt', pw ? vb.toFixed(2) : '--');
  gauge($('gauge-current'), pw ? Math.abs(pw.iMotor) : NaN, GAUGE.current, pw ? Math.abs(pw.iMotor).toFixed(1) : '--');
  setText('val-imotor', pw ? pw.iMotor.toFixed(1) : '--');
  setText('val-ibatt', pw ? pw.iBatt.toFixed(1) : '--');
  const tmax = th ? Math.max(th.tMosfet, th.tMotor) : NaN;
  gauge($('gauge-temp'), tmax, GAUGE.temp, th ? tmax.toFixed(0) : '--', tempColor);
  setText('val-tfet', th ? th.tMosfet.toFixed(1) : '--');
  setText('val-tmot', th ? th.tMotor.toFixed(1) : '--');
  if (st) {
    setText('val-state', STATE_NAMES[st.state] ?? String(st.state));
    setText('val-esc', ESC_NAMES[st.esc] ?? String(st.esc));
    setText('val-mode', MODE_NAMES[st.mode] ?? String(st.mode));
    setText('val-thr', `${(st.throttle * 100).toFixed(0)} / ${(st.duty * 100).toFixed(0)} %`);
    setText('val-steer', `${st.steer.toFixed(2)} · ${(st.roadWheel * 180 / Math.PI).toFixed(1)}°`);
    setText('val-derate', `${(st.derate * 100).toFixed(0)} %`);
    setText('val-assist', `${st.tcEnable ? 'TC' : '--'} ${st.yawEnable ? 'YAW' : '--'} ${st.linkConnected ? '' : 'NO LINK'}`.trim());
  }
  if (pw) {
    setText('val-ilim', `${pw.iLimit.toFixed(1)} A · i²t ${(pw.i2t * 100).toFixed(0)} %`);
    setText('val-mah', `${pw.chargeMah.toFixed(1)} mAh`);
  }
  if (ct) setText('val-slip', `${(ct.slip * 100).toFixed(1)} % · ${(ct.tcScale * 100).toFixed(0)} %`);
  if (S.hello) {
    const h = S.hello;
    setText('hello-info', `fw ${h.fwVersion} · protocol ${h.protocol} · ctrl ${h.controlHz} Hz · tlm ${h.telemetryHz} Hz · ${h.paramCount} params`);
  }
  renderFaults();
  drawStrip();
  drawGG();
  drawTrack();
  const ds = decoder.stats;
  setText('rx-stats', `${ds.frames} frames · ${ds.crcErrors + ds.cobsErrors + ds.lengthErrors + ds.overflows + ds.versionErrors} errors`);
}

function renderFaults() {
  const ul = $('fault-list');
  if (!ul.children.length) {
    for (const name of FAULT_BITS) {
      const li = document.createElement('li');
      li.textContent = name; li.dataset.fault = name;
      if (INFO_FAULTS.has(name)) li.classList.add('info-bit');
      ul.appendChild(li);
    }
  }
  const act = S.status ? S.status.faults : 0, lat = S.faults ? S.faults.latched : 0;
  FAULT_BITS.forEach((name, i) => {
    const li = ul.children[i];
    const a = !!(act & (1 << i)), l = !!(lat & (1 << i));
    li.classList.toggle('active', a);
    li.classList.toggle('info', a && INFO_FAULTS.has(name));
    li.classList.toggle('latched', l && !a);
  });
}

// ------------------------------------------------------------------------------------------- CSV record / replay
function csvCell(v) {
  if (v === undefined || v === null) return '';
  const s = String(v);
  return /[",\n]/.test(s) ? `"${s.replace(/"/g, '""')}"` : s;
}
function csvLine(m) {
  const t = (performance.now() / 1000).toFixed(4);
  return [t, m.type, ...CSV_FIELDS.map((k) => csvCell(m[k]))].join(',');
}
function csvSplit(line) {
  const out = []; let cur = '', q = false;
  for (let i = 0; i < line.length; i++) {
    const ch = line[i];
    if (q) {
      if (ch === '"' && line[i + 1] === '"') { cur += '"'; i++; } else if (ch === '"') q = false; else cur += ch;
    } else if (ch === '"') q = true;
    else if (ch === ',') { out.push(cur); cur = ''; } else cur += ch;
  }
  out.push(cur);
  return out;
}
function csvParse(text) {
  const lines = text.split(/\r?\n/).filter((l) => l.length && !l.startsWith('#'));
  const head = csvSplit(lines[0]);
  if (head[0] !== 't_host_s' || head[1] !== 'type') throw new Error('not an Apex telemetry CSV');
  const strFields = new Set(['name', 'unit', 'text', 'statusName']);
  return lines.slice(1).map((l) => {
    const c = csvSplit(l);
    const m = { t: parseFloat(c[0]), type: c[1] };
    head.slice(2).forEach((k, i) => {
      const v = c[i + 2];
      if (v === undefined || v === '') return;
      if (strFields.has(k)) m[k] = v;
      else if (v === 'true' || v === 'false') m[k] = v === 'true';
      else m[k] = Number(v);
    });
    return m;
  });
}
function startRecording() {
  S.recording = [];
  $('btn-rec').textContent = 'Stop + save CSV';
  setText('rec-status', 'recording…');
}
function stopRecording() {
  const rows = S.recording;
  S.recording = null;
  $('btn-rec').textContent = 'Record';
  const head = ['t_host_s', 'type', ...CSV_FIELDS].join(',');
  const csv = `# Apex RC telemetry, protocol v${PROTOCOL_VERSION}. MODELLED if recorded from the SIL bridge.\n${head}\n${rows.join('\n')}\n`;
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([csv], { type: 'text/csv' }));
  a.download = `apex_tlm_${new Date().toISOString().replace(/[:.]/g, '-')}.csv`;
  document.body.appendChild(a); a.click(); a.remove();
  setText('rec-status', `saved ${rows.length} messages`);
}
function startReplay(msgs) {
  stopReplay();
  resetView();
  const t0 = msgs.length ? msgs[0].t : 0;
  const wall0 = performance.now() / 1000;
  let i = 0;
  S.replay = { msgs, timer: null };
  $('btn-replay-stop').disabled = false;
  $('conn-status').className = 'pill replay'; $('conn-status').textContent = 'replay';
  const tick = () => {
    const now = performance.now() / 1000 - wall0;
    while (i < msgs.length && msgs[i].t - t0 <= now) handle(msgs[i++]);
    setText('rec-status', `replay ${i}/${msgs.length}`);
    if (i < msgs.length && S.replay) S.replay.timer = setTimeout(tick, 20);
    else if (S.replay) { S.replay.done = true; setText('rec-status', `replay done (${msgs.length} messages)`); }
  };
  tick();
}
function stopReplay() {
  if (!S.replay) return;
  clearTimeout(S.replay.timer);
  S.replay = null;
  $('btn-replay-stop').disabled = true;
  setConnStatus();
}
function resetView() {
  Object.assign(S, { hello: null, status: null, imu: null, power: null, thermal: null, control: null, faults: null,
    hist: [], gg: [], tWrap: 0, tLast: null, dirty: true });
}

// ------------------------------------------------------------------------------------------- connection
function setConnStatus() {
  const el = $('conn-status');
  if (S.transport) { el.className = 'pill on'; el.textContent = S.transport.kind === 'sil' ? 'SIL (modelled)' : 'USB'; }
  else { el.className = 'pill off'; el.textContent = 'offline'; }
  $('btn-disconnect').disabled = !S.transport;
  $('btn-ws').disabled = $('btn-serial').disabled = !!S.transport;
}
async function connect(t) {
  try {
    await t.open();
  } catch (e) {
    addLog(String(e.message || e), 'warn');
    return false;
  }
  S.transport = t;
  resetView();
  setConnStatus();
  addLog(`connected (${t.kind})`, 'host');
  send(enc.ping(), 'ping');
  send(enc.paramGet(), 'read all');
  return true;
}
function onClose() {
  if (!S.transport) return;
  S.transport = null;
  $('card-sil').hidden = true;
  addLog('disconnected', 'host');
  setConnStatus();
}
function connectWs(url) {
  return connect(new WsTransport({
    url, onBytes: (b) => decoder.push(b), onClose,
    onText: (m) => {
      if (m.sil === 'hello') { S.silTrack = m.track; $('card-sil').hidden = false; }
      else if (m.sil === 'status') {
        S.sil = m;
        setText('sil-rt', `t ${m.t.toFixed(1)} s · ${m.rt.toFixed(2)}x real time`);
      }
      S.dirty = true;
    },
  }));
}

// ------------------------------------------------------------------------------------------- wiring
function init() {
  setText('proto-v', String(PROTOCOL_VERSION));
  const qs = new URLSearchParams(location.search);
  const defWs = location.protocol.startsWith('http') ? `ws://${location.host}/ws` : 'ws://127.0.0.1:8765/ws';
  $('ws-url').value = qs.get('ws') || defWs;
  if (!SerialTransport.supported()) { $('btn-serial').disabled = true; $('btn-serial').title = 'Web Serial needs Chrome or Edge'; }
  $('btn-serial').addEventListener('click', () => connect(new SerialTransport({ onBytes: (b) => decoder.push(b), onClose })));
  $('btn-ws').addEventListener('click', () => connectWs($('ws-url').value));
  $('btn-disconnect').addEventListener('click', async () => { const t = S.transport; onClose(); await t?.close(); });
  $('btn-param-read').addEventListener('click', () => send(enc.paramGet(), 'read all'));
  $('btn-param-save').addEventListener('click', () => send(enc.paramSave(), 'save to flash'));
  $('btn-param-defaults').addEventListener('click', () => {
    send(enc.paramDefaults(), 'defaults');
    document.querySelectorAll('.pval').forEach((i) => { i.dataset.dirty = ''; });
    send(enc.paramGet(), 'read all');
  });
  $('btn-clear-faults').addEventListener('click', () => send(enc.clearFaults(), 'clear latched faults'));
  $('btn-rec').addEventListener('click', () => (S.recording ? stopRecording() : startRecording()));
  $('replay-file').addEventListener('change', async (e) => {
    const f = e.target.files[0];
    if (!f) return;
    try { startReplay(csvParse(await f.text())); } catch (err) { addLog(String(err.message || err), 'warn'); }
    e.target.value = '';
  });
  $('btn-replay-stop').addEventListener('click', stopReplay);
  // SIL side channel
  const sil = (o) => S.transport?.sendText(o);
  $('sil-autopilot').addEventListener('change', (e) => sil({ sil: 'autopilot', on: e.target.checked }));
  $('sil-speed').addEventListener('input', (e) => { setText('sil-speed-v', (+e.target.value).toFixed(1)); sil({ sil: 'speed', value: +e.target.value }); });
  $('sil-mu').addEventListener('input', (e) => { setText('sil-mu-v', (+e.target.value).toFixed(2)); sil({ sil: 'mu', value: +e.target.value }); });
  $('sil-link-drop').addEventListener('click', () => sil({ sil: 'link_drop', s: 2 }));
  $('sil-reset').addEventListener('click', () => { resetView(); sil({ sil: 'reset' }); });
  // strip legend toggles
  const lg = $('strip-legend');
  for (const tr of TRACES) {
    const lab = document.createElement('label');
    lab.innerHTML = `<input type="checkbox" ${tr.on ? 'checked' : ''}><i style="background:var(${tr.color})"></i><span>${tr.label}</span>`;
    lab.querySelector('input').addEventListener('change', (e) => { tr.on = e.target.checked; S.dirty = true; });
    lg.appendChild(lab);
  }
  $('strip-window').addEventListener('change', () => { S.dirty = true; });
  setConnStatus();
  S.dirty = true;
  const loop = () => { render(); requestAnimationFrame(loop); };
  requestAnimationFrame(loop);
  setInterval(render, 100);   // keeps drawing when rAF is throttled (background tab, headless)
  if (qs.get('autoconnect') === '1') connectWs($('ws-url').value);
}
init();
