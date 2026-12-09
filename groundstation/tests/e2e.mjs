// End-to-end check of the ground-station page against a running SIL bridge (driven by tests/test_gs_e2e.py).
//   node groundstation/tests/e2e.mjs <page-url> <ws-url> <out-dir> [screenshot.png]
// Prints one JSON object with the measurements; exits 1 on a failed check. Needs NODE_PATH with playwright.
import { createRequire } from 'node:module';
import fs from 'node:fs';
import path from 'node:path';

const require = createRequire(import.meta.url);
const { chromium } = require('playwright');

const [pageUrl, wsUrl, outDir, shot] = process.argv.slice(2);
const res = { checks: {}, errors: [] };
const check = (name, ok, info) => { res.checks[name] = { ok: !!ok, info }; if (!ok) res.failed = true; };
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

async function waitFor(page, fn, arg, timeout = 20000) {
  return page.waitForFunction(fn, arg, { timeout, polling: 100 });
}

const browser = await chromium.launch();
try {
  const ctx = await browser.newContext({ viewport: { width: 1440, height: 1000 }, acceptDownloads: true, colorScheme: "dark" });
  const page = await ctx.newPage();
  page.on('console', (m) => { if (m.type() === 'error') res.errors.push(m.text()); });
  page.on('pageerror', (e) => res.errors.push(String(e)));
  await page.goto(`${pageUrl}?ws=${encodeURIComponent(wsUrl)}&autoconnect=1`);

  // 1. gauges update from the live stream
  await waitFor(page, () => document.getElementById('val-speed').textContent !== '--');
  await waitFor(page, () => parseFloat(document.getElementById('val-speed').textContent) > 1.0, null, 30000);
  const s1 = await page.evaluate(() => ({ speed: document.getElementById('val-speed').textContent,
    vbatt: document.getElementById('val-vbatt').textContent, tfet: document.getElementById('val-tfet').textContent,
    n: window.__gs.S.counts.status || 0, state: document.getElementById('val-state').textContent }));
  await sleep(1500);
  const s2 = await page.evaluate(() => ({ speed: document.getElementById('val-speed').textContent,
    n: window.__gs.S.counts.status || 0, imotor: document.getElementById('val-imotor').textContent }));
  check('gauges_update', s2.n > s1.n + 20 && s1.vbatt !== '--' && s1.tfet !== '--' && s1.state === 'ARMED',
    { s1, s2, status_rate_hz: (s2.n - s1.n) / 1.5 });
  check('hello_shown', await page.evaluate(() => /protocol 1/.test(document.getElementById('hello-info').textContent)));
  check('sil_panel', await page.isVisible('#card-sil'));

  // 2. parameter round trip: write, read back, clamp, save to flash
  await waitFor(page, () => document.querySelectorAll('#param-body tr[data-pid]').length >= 6);
  const nParams = await page.locator('#param-body tr[data-pid]').count();
  const row = (name) => page.locator('#param-body tr', { has: page.locator('td.pname', { hasText: new RegExp(`^${name}$`) }) });
  async function writeParam(name, v) {
    const r = row(name);
    await r.locator('input').fill(String(v));
    await r.locator('button').click();
    await waitFor(page, (n) => document.getElementById('param-status').textContent.startsWith(`set ${n}:`), name);
    return page.evaluate(() => document.getElementById('param-status').dataset.last);
  }
  const ack1 = await writeParam('throttle_limit', 0.75);
  await page.click('#btn-param-read');
  await sleep(500);
  const v1 = parseFloat(await row('throttle_limit').getAttribute('data-value'));
  const mod1 = await row('throttle_limit').evaluate((e) => e.classList.contains('modified'));
  check('param_roundtrip', ack1 === 'OK' && Math.abs(v1 - 0.75) < 1e-6 && mod1, { ack1, v1, mod1, nParams });
  const ack2 = await writeParam('yaw_gain', 5);
  await sleep(300);
  const v2 = parseFloat(await row('yaw_gain').getAttribute('data-value'));
  const max2 = await row('yaw_gain').locator('.prange').textContent();
  check('param_clamped', ack2 === 'CLAMPED' && max2.endsWith(String(v2)), { ack2, v2, max2 });
  await page.click('#btn-param-save');
  await waitFor(page, () => document.getElementById('param-status').textContent.startsWith('save to flash:'));
  check('param_save', (await page.evaluate(() => document.getElementById('param-status').dataset.last)) === 'OK');

  // 3. SIL radio drop: failsafe, fault panel, re-arm
  await page.click('#sil-link-drop');
  await waitFor(page, () => document.getElementById('val-state').textContent === 'FAILSAFE', null, 5000);
  const linkLost = await page.evaluate(() => document.querySelector('[data-fault="LINK_LOST"]').classList.contains('active'));
  await waitFor(page, () => document.getElementById('val-state').textContent === 'ARMED', null, 15000);
  check('failsafe_and_rearm', linkLost, { linkLost });

  // 4. record CSV, then replay it
  await page.click('#btn-rec');
  await sleep(2500);
  const dlP = page.waitForEvent('download');
  await page.click('#btn-rec');
  const dl = await dlP;
  const csvPath = path.join(outDir, 'gs_record.csv');
  await dl.saveAs(csvPath);
  const csv = fs.readFileSync(csvPath, 'utf8').trim().split('\n');
  check('record_csv', csv.length > 100 && csv[1].startsWith('t_host_s,type,'), { rows: csv.length - 2 });

  // screenshot while live (before the replay takes over the view)
  await sleep(1500);
  if (shot) await page.screenshot({ path: shot, fullPage: true });

  await page.setInputFiles('#replay-file', csvPath);
  await waitFor(page, () => window.__gs.S.replay && window.__gs.S.replay.done, null, 15000);
  const rp = await page.evaluate(() => ({ status: document.getElementById('conn-status').textContent,
    speed: document.getElementById('val-speed').textContent, hist: window.__gs.S.hist.length }));
  check('replay', rp.status === 'replay' && rp.speed !== '--' && rp.hist > 50, rp);
  await page.click('#btn-replay-stop');

  // 5. defaults restore (and the defaults are what a fresh boot loads only after a save)
  await page.click('#btn-param-defaults');
  await sleep(800);
  const v3 = parseFloat(await row('throttle_limit').getAttribute('data-value'));
  const def3 = parseFloat(await row('throttle_limit').locator('.pdef').textContent());
  check('param_defaults', Math.abs(v3 - def3) < 1e-6, { v3, def3 });

  check('no_console_errors', res.errors.length === 0, res.errors);
  res.decoder = await page.evaluate(() => window.__gs.decoder.stats);
  check('no_rx_errors', res.decoder.crcErrors + res.decoder.cobsErrors + res.decoder.overflows === 0, res.decoder);
} catch (e) {
  res.failed = true;
  res.exception = String(e && e.stack ? e.stack : e);
} finally {
  await browser.close();
}
console.log(JSON.stringify(res));
process.exit(res.failed ? 1 : 0);
