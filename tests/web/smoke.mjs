#!/usr/bin/env node
// nullCAT web UI smoke test (CI, Linux runner).
//
// Boots the REAL headless binary in simulation mode (no hardware, no root),
// points a REAL headless Chrome at it, and asserts the page actually RUNS:
// the connection badge reaches Connected (which proves app.js parsed AND the
// poll loop is applying /api/status), the link-lost banner is hidden, and
// the console carries zero errors. The apostrophe bug (issue #1) walked
// straight through every earlier gate because the page RENDERED while no
// script ran; this is the gate for that whole class.
//
// Usage: node tests/web/smoke.mjs <nullcat-binary> <chrome-binary>
// Needs puppeteer-core installed (npm install --no-save puppeteer-core).

import { spawn } from 'node:child_process';
import { writeFileSync, mkdirSync, existsSync } from 'node:fs';
import { dirname, resolve } from 'node:path';

const die = (msg) => { console.error('SMOKE FAIL: ' + msg); process.exit(1); };

const bin    = resolve(process.argv[2] || '');
const chrome = process.argv[3] || '/usr/bin/google-chrome';
if (!existsSync(bin))    die('binary not found: ' + bin);
if (!existsSync(chrome)) die('chrome not found: ' + chrome);

// host.json beside the binary is authoritative (over config.json) and read
// once at startup. Simulation mode: full web server, no NIC, no drives.
const dir  = dirname(bin);
const PORT = 18080;
writeFileSync(dir + '/host.json', JSON.stringify({
  configVersion: 2, simulationMode: true, webPort: PORT,
  gpioMode: 'off', gpioEnabled: false, logToConsole: true,
  webShowDevices: true,   // the Devices section renders (the Haptics strip needs no flag)
  // Shakers on the null backend (no card): the haptics idle clock then
  // steps the layer and publishes the mute state without the control
  // loop, so the mute clicks below read back through /api/status.
  shakersEnabled: true, audioDevice: 'null', audioChannels: 2,
}));
// A rig with one position axis and one belt (torque) axis: the strip only
// renders when a torque-capable axis exists to route to.
const axis = (name, slaveIndex, mode, axisType) => ({
  slaveIndex, name, mode, axisType, invertDir: false, strokeMm: 100, ballscrewPitch: 10,
  encoderCountsPerRev: 131072, reductionRatio: '1:1', homeDirection: 'negative', parkMode: 'endstop',
  homingBackoffMm: 1.5, homingSpeed: 250, homingTorquePct: 25, maxVelocityMmS: 200,
  maxAccelerationMmS2: 10000, maxJerkMmS3: 60000, followingErrorWindowMm: 100, trackingWnHz: 30,
  unparkTimeSec: 3, parkTimeSec: 3, onlineHoldTimeoutSec: 15, spikeFilterEnabled: false, spikeMaxMm: 5,
  torqueMinPct: 5, torqueMaxPct: 50, beltSlewPctPerSec: 3000, beltOverspeedRpm: 600, beltOverspeedMs: 200,
  beltMaxTravelRevs: 3, beltMaxRpm: 800, beltRelaxerSec: 0, beltRelaxerPct: 80 });
writeFileSync(dir + '/rig.json', JSON.stringify({
  configVersion: 2, numDrives: 2,
  global: { conditioningMode: 'bypass', blendTimeSec: 2, blendMaxVelocityMmS: 20, requireUserFaultReset: false },
  axes: [axis('Seat', 1, 'csp', 'linear_vertical'), axis('Belt', 2, 'torque', 'belt')],
}));
mkdirSync(dir + '/logs', { recursive: true });

const child = spawn(bin, [], { cwd: dir, stdio: ['ignore', 'pipe', 'pipe'] });
let childOut = '';
child.stdout.on('data', d => { childOut += d; });
child.stderr.on('data', d => { childOut += d; });
let exited = false;
child.on('exit', () => { exited = true; });

const sleep = (ms) => new Promise(r => setTimeout(r, ms));

// Wait for the server (the binary writes/normalizes its config first).
let up = false;
for (let i = 0; i < 100 && !exited; i++) {
  try { const r = await fetch(`http://127.0.0.1:${PORT}/api/status`); if (r.ok) { up = true; break; } } catch {}
  await sleep(200);
}
if (!up) {
  console.error(childOut.slice(-3000));
  die('server never answered /api/status (binary ' + (exited ? 'exited' : 'silent') + ')');
}

const { default: puppeteer } = await import('puppeteer-core');
const browser = await puppeteer.launch({
  executablePath: chrome, headless: true,
  args: ['--no-sandbox', '--disable-dev-shm-usage'],
});
const pageErrors = [], consoleErrors = [], posts = [];
try {
  const page = await browser.newPage();
  page.on('pageerror', e => pageErrors.push(String(e)));
  page.on('console', m => {
    // favicon 404 is browser noise, not an app error.
    if (m.type() === 'error' && !m.text().includes('favicon')) consoleErrors.push(m.text());
  });
  // Every POST the page makes, body and headers: the interaction checks
  // below assert what the clicks actually sent.
  page.on('request', r => { if (r.method() === 'POST') posts.push({ url: r.url(), body: r.postData() || '', headers: r.headers() }); });
  // networkidle never settles here (the app polls every 500 ms by design),
  // so wait for DOM, then give the poll and badge timers a few cycles.
  await page.goto(`http://127.0.0.1:${PORT}/`, { waitUntil: 'domcontentloaded', timeout: 30000 });
  await sleep(3500);

  const st = await page.evaluate(() => ({
    badge:        (document.getElementById('conn-status') || {}).textContent || '(no badge)',
    bannerHidden: (document.getElementById('linkBanner') || { hidden: true }).hidden,
    buttons:      document.querySelectorAll('button').length,
    // Haptics strip: built from /api/haptics/schema, one tile per effect
    // plus the Master tile, each effect tile with a Test button.
    hapTiles:     document.querySelectorAll('#hapStrip .hap-tile').length,
    hapTests:     document.querySelectorAll('#hapStrip [data-test]').length,
    hapHidden:    (document.getElementById('hapPanel') || { hidden: true }).hidden,
    // Sim channels bindings editor (Setup): one row per default binding,
    // its token list from the schema registry. This is the surface that
    // referenced an undefined token table after the 0.9.7 refactor.
    ncxRows:      document.querySelectorAll('#ncxRows .frow').length,
    ncxTokenOpts: (document.querySelector('#ncxRows select') || { options: [] }).options.length,
    // Sim dots: one per effect tile, all grey with no sim; the Master
    // tile's game selector exists.
    simDots:      document.querySelectorAll('#hapStrip .hap-tile [data-sdot]').length,
    simDotsGrey:  document.querySelectorAll('#hapStrip .hap-tile [data-sdot].d0').length,
    gameSel:      !!document.getElementById('hapGameSel'),
    shakerFields: !!document.getElementById('cf-shakers') && !!document.getElementById('cf-audiodev2') && !!document.getElementById('hapAxisDelay'),
    // Readouts: the two slip tiles, Road and Kerb carry a per-wheel now/peak
    // line, every other continuous tile an input now/peak line, every
    // wave a source tag slot, and the magnitude-fed tiles a peak % trim.
    wheelLines:   document.querySelectorAll('#hapStrip .hap-tile [data-wheels]').length,
    surfLines:    document.querySelectorAll('#hapStrip .hap-tile [data-surf]').length,
    inLines:      document.querySelectorAll('#hapStrip .hap-tile [data-in]').length,
    waveTags:     document.querySelectorAll('#hapStrip .hap-tile [data-wtag]').length,
    peakTrims:    document.querySelectorAll('#hapStrip .hap-tile input[data-k="peakPct"]').length,
    wheelText:    (document.querySelector('#hapStrip .hap-tile[data-fx="slipLat"] [data-wheels]') || {}).textContent || '',
    // Car table: the Master tile's car line with its actions and the
    // follow switch, the preset search box over the whole table, and the
    // Engine tile's folded notes block (hidden with no car named).
    carRow:       !!document.getElementById('hapCarNow') && !!document.getElementById('hapCarPull')
                  && !!document.getElementById('hapCarSave') && !!document.getElementById('hapCarForget')
                  && !!document.getElementById('hapFollowCar') && !!document.getElementById('hapCarApply'),
    carNow:       (document.getElementById('hapCarNow') || {}).textContent || '',
    carFollow:    !!(document.getElementById('hapFollowCar') || {}).checked,
    // The preset search: nullCAT's own list over the whole table (app.js
    // hapCarSuggest); typing a make shows matching rows with their game.
    carOpts:      (typeof hapCarItems !== 'undefined') ? hapCarItems.length : -1,
    carSug:       (() => {
      const i = document.getElementById('hapCarPick'), b = document.getElementById('hapCarSug');
      if (!i || !b) return { rows: -1, shown: false, game: '' };
      i.value = 'bmw m3'; i.dispatchEvent(new Event('input'));
      const r = { rows: b.querySelectorAll('.car-sug-i').length, shown: !b.hidden,
                  game: (b.querySelector('.car-sug-g') || {}).textContent || '' };
      i.value = ''; i.dispatchEvent(new Event('input'));
      return r;
    })(),
    // Starting points: the type selector with the shipped types (plus its
    // prompt) and its apply button.
    presetRow:    !!document.getElementById('hapPresetSel') && !!document.getElementById('hapPresetApply'),
    presetOpts:   (document.getElementById('hapPresetSel') || { options: [] }).options.length,
    // Tile states: every effect row has a state line (from the status) and
    // a level bar; the groups follow what sets them (the car table, the type
    // of car, the rest), Engine first and the detent click last; the type
    // and car table rows sit up in the session block; its glass has a Now
    // row.
    stateLines:   [...document.querySelectorAll('#hapStrip .hap-tile[data-fx] [data-st]')].filter(e => e.textContent.trim()).length,
    levelBars:    document.querySelectorAll('#hapStrip .hap-tile[data-fx] .mxlv').length,
    // the rules between the groups (no headings): each with the tile that
    // starts its group, and any text it carries
    groups:       [...document.querySelectorAll('#hapStrip .mxg')].map(e => e.dataset.group + ':' + ((e.nextElementSibling && e.nextElementSibling.dataset.fx) || '') + (e.textContent.trim() ? ':text' : '')).join('|'),
    firstLast:    (() => { const t = [...document.querySelectorAll('#hapStrip .hap-tile[data-fx]')]; return t.length ? t[0].dataset.fx + '|' + t[t.length - 1].dataset.fx : ''; })(),
    sesRows:      !!document.querySelector('#hapSesType #hapPresetSel') && !!document.querySelector('#hapSesCarRow #hapCarPull'),
    sesNow:       (document.getElementById('hapSesNow') || {}).textContent || '',
    carNotes:     !!document.querySelector('#hapStrip .hap-tile[data-fx="rpmVibe"] [data-car]'),
    carNotesHidden: (document.querySelector('#hapStrip .hap-tile[data-fx="rpmVibe"] [data-car]') || { hidden: true }).hidden,
  }));
  const carsApi = await (await fetch(`http://127.0.0.1:${PORT}/api/cars/list`)).json();
  const nCars = (carsApi.cars || []).length;
  // Open the Lateral slip effect's editor from its mixer row: the tile moves
  // into the editor pane with the route drawer under it as the routing
  // section, and a per-wheel effect lists a part selector beside every axis
  // gain. Closing the editor puts the tile back in its row.
  const drawer = await page.evaluate(() => {
    const name = document.querySelector('#hapStrip .hap-tile[data-fx="slipLat"] .dh .nm');
    if (!name) return { chip: false };
    name.click();
    const dr = document.getElementById('hapDrawer'), edb = document.getElementById('hapEdBody');
    const r = { chip: true, hidden: !dr || dr.hidden,
             inEditor: !!edb && !!dr && dr.parentElement === edb && !!edb.querySelector('.hap-tile[data-fx="slipLat"]'),
             layout: (document.getElementById('ws') || { dataset: {} }).dataset.hp,
             gains: dr ? dr.querySelectorAll('input[data-axis]').length : 0,
             parts: dr ? dr.querySelectorAll('select[data-part]').length : 0,
             partOpts: dr && dr.querySelector('select[data-part]') ? dr.querySelector('select[data-part]').options.length : 0 };
    document.getElementById('hapEdClose').click();
    r.back = !!document.querySelector('#hapStrip .hap-tile[data-fx="slipLat"]') && !document.querySelector('#hapStrip [data-ph]');
    return r;
  });
  const schema = await (await fetch(`http://127.0.0.1:${PORT}/api/haptics/schema`)).json();
  const nEffects = (schema.effects || []).length;
  const nTokens  = (schema.tokens  || []).length;

  // ---- interactions: the clicks send what they should, and the page
  // shows what came back ----
  // A tile's M posts that tile's mute; after a poll the tile carries the
  // muted class (the idle clock publishes hapMute[]). The master MUTE
  // posts {"on":true}; after a poll every tile is muted and the Master
  // tile says MUTED. Then both back off.
  const clickMute = async (sel) => { await page.evaluate((s) => { document.querySelector(s).click(); }, sel); await sleep(1200); };
  posts.length = 0;
  await clickMute('#hapStrip .hap-tile[data-fx="driveline"] [data-mute]');
  const mute1 = await page.evaluate(() => ({
    tileMuted: document.querySelector('#hapStrip .hap-tile[data-fx="driveline"]').classList.contains('muted'),
    otherMuted: document.querySelector('#hapStrip .hap-tile[data-fx="abs"]').classList.contains('muted'),
    master: (document.getElementById('hapMuteState') || {}).textContent || '' }));
  await clickMute('#hapMuteBtn');
  const mute2 = await page.evaluate(() => ({
    allMuted: Array.from(document.querySelectorAll('#hapStrip .hap-tile[data-fx]')).every(t => t.classList.contains('muted')),
    master: (document.getElementById('hapMuteState') || {}).textContent || '',
    btn: (document.getElementById('hapMuteBtn') || {}).textContent || '' }));
  await clickMute('#hapMuteBtn');
  const mute3 = await page.evaluate(() => ({
    anyMuted: Array.from(document.querySelectorAll('#hapStrip .hap-tile[data-fx]')).some(t => t.classList.contains('muted')),
    master: (document.getElementById('hapMuteState') || {}).textContent || '' }));
  const mutePosts = posts.filter(p => p.url.endsWith('/api/haptics/mute')).map(p => p.body);
  // Untick follow car and Save: the strip's Save posts the whole rig with
  // followCar false and the apply generation the copy was loaded at; the
  // page reports the save and the file carries it.
  posts.length = 0;
  const genBefore = (await fetch(`http://127.0.0.1:${PORT}/api/rig`)).headers.get('x-nullcat-gen');
  await page.evaluate(() => { const fc = document.getElementById('hapFollowCar'); fc.click(); });
  await sleep(200);
  const saveBarShown = await page.evaluate(() => !(document.getElementById('hapSaveBar') || { hidden: true }).hidden);
  await page.evaluate(() => { document.getElementById('hapSave').click(); });
  await sleep(1500);
  const saveStatus = await page.evaluate(() => (document.getElementById('cfgStatus') || {}).textContent || '');
  const rigPost = posts.find(p => p.url.endsWith('/api/rig'));
  let rigPostFollow = null, rigPostGen = null;
  if (rigPost) {
    try { rigPostFollow = JSON.parse(rigPost.body).global.haptics.followCar; } catch {}
    rigPostGen = rigPost.headers['x-nullcat-gen'];
  }
  const rigAfterResp = await fetch(`http://127.0.0.1:${PORT}/api/rig`);
  const genAfter = rigAfterResp.headers.get('x-nullcat-gen');
  const rigAfter = await rigAfterResp.json();
  const followAfter = ((rigAfter.global || {}).haptics || {}).followCar;
  const pageGen = await page.evaluate(() => cfgGenLoaded);
  // The shaker status line names each card's own error when none is open
  // (the status carries per-device errors, never one for the sink).
  const shakerLine = await page.evaluate(() => {
    shakerStatus({ shakers: { enabled: true, open: false, channels: 0,
      devices: [{ name: 'USB Audio', open: false, error: 'card gone', first: 0, channels: 2 }] } });
    return (document.getElementById('shakerStatus') || {}).textContent || '';
  });
  // A card that is down shows reopen; one that came back as a stereo card
  // asked for four reads "2 of 4" with the reopen hidden and the line
  // redrawn (it used to stay blank after a card dropped out and came back).
  const shakerBack = await page.evaluate(() => {
    const vis = id => { const e = document.getElementById(id); return !!e && !e.hidden; };
    shakerStatus({ shakers: { enabled: true, open: true, channels: 4,
      devices: [{ name: 'USB Audio', open: true, error: '', first: 0, channels: 4, channelsWanted: 4, rate: 48000, latencyMs: 20, bufferMs: 15, underruns: 0, levels: [0, 0, 0, 0] }] } });
    shakerStatus({ shakers: { enabled: true, open: false, channels: 4,
      devices: [{ name: 'USB Audio', open: false, error: 'card gone', first: 0, channels: 4, channelsWanted: 4 }] } });
    const downReopen = vis('shakerReopen');
    document.getElementById('shakerReopen').click();
    shakerStatus({ shakers: { enabled: true, open: true, channels: 4,
      devices: [{ name: 'USB Audio', open: true, error: '', first: 0, channels: 2, channelsWanted: 4, rate: 48000, latencyMs: 20, bufferMs: 15, underruns: 0, levels: [0, 0, 0, 0] }] } });
    return { downReopen, upReopen: vis('shakerReopen'), tests: vis('shakerTests'),
             line: (document.getElementById('shakerLine') || {}).textContent || '' };
  });
  // Haptics do not hang on the force devices' tickbox: with it off (and
  // the strip built again) the Haptics panel stays and only the Devices
  // section goes. Until 0.9.11 the panel went too, and a Windows page has
  // no such tickbox: a fresh install there had no Haptics at all.
  const noFlag = await page.evaluate(() => {
    const cb = document.getElementById('cf-showdev'), vis = id => { const e = document.getElementById(id); return !!e && !e.hidden; };
    const set = on => { cb.checked = on; cb.dispatchEvent(new Event('change', { bubbles: true })); };
    set(false); hapInit();
    const r = { hap: vis('hapPanel'), tiles: document.querySelectorAll('#hapStrip .hap-tile').length, dev: vis('devBlock') };
    set(true); hapInit();
    return r;
  });
  // The shaker page says why nothing will play, the first that applies,
  // judged on what is SAVED (routing and amplitude reach the controller on
  // Save): no effect routed to a shaker (warn lamp), or routed on the page
  // but not saved; the routed ones all at amplitude 0, or turned up but not
  // saved; haptics muted; no game sending (plain); nothing once it will
  // play, and nothing beside a card that is not open (its own line says).
  // A strip no saved effect is routed to is tagged. Every shaker route is
  // taken off for the check and put back (the same arrays).
  const why = await page.evaluate(() => {
    const st = (ncxRx, extra) => Object.assign({ ncxRx, shakers: { enabled: true, open: true, channels: 2,
      devices: [{ name: 'null', open: true, error: '', first: 0, channels: 2, channelsWanted: 2, rate: 48000, latencyMs: 20, bufferMs: 15, underruns: 0, levels: [0, 0] }] } }, extra || {});
    const read = () => { const w = document.getElementById('shakerWhy');
      return { shown: !!w && !w.hidden, text: w ? w.textContent : '', warn: !!w && !!w.querySelector('.lamp.warn'),
               tags: [...document.querySelectorAll('#shakerTests [data-sktag]')].map(t => t.textContent) }; };
    const hp = cfgObj.haptics, keep = {}, fx = hp.rpmVibe, amp0 = fx.ampPct, base0 = cfgBaseline.haptics, out = {};
    const save = () => { cfgBaseline.haptics = JSON.stringify(cfgObj.haptics); };   // what a Save leaves as saved
    for (const k in hp) if (hp[k] && Array.isArray(hp[k].routes)) { keep[k] = hp[k].routes; hp[k].routes = hp[k].routes.filter(r => !(r && r.shaker >= 0)); }
    save(); shakerStatus(st(false)); out.none = read();
    fx.routes = fx.routes.concat([{ shaker: 0, gain: 1 }]); fx.ampPct = 30; shakerStatus(st(false)); out.unsaved = read();
    fx.ampPct = 0; save(); shakerStatus(st(false)); out.off = read();
    fx.ampPct = 30; shakerStatus(st(false)); out.ampUnsaved = read();
    save(); shakerStatus(st(false)); out.nogame = read();
    shakerStatus(st(true, { hapMuted: true })); out.muted = read();
    shakerStatus(st(true)); out.ok = read();
    const down = st(false); down.shakers.open = false; down.shakers.devices[0].open = false; down.shakers.devices[0].error = 'card gone';
    fx.routes = fx.routes.filter(r => !(r && r.shaker >= 0)); save(); shakerStatus(down); out.cardDown = read();
    for (const k in keep) hp[k].routes = keep[k];
    fx.ampPct = amp0; cfgBaseline.haptics = base0;
    return out;
  });
  // The sound card fields: the browser's own typed history is off on both
  // (it showed up as if it were a sound card), "no hardware" is offered for
  // card 1 alone (on card 2 it took shaker numbers and played nothing), and
  // a card open on the system default (a Pi's shared stereo route) is said
  // on its line with a warn lamp.
  const cards = await page.evaluate(() => {
    const a = document.getElementById('cf-audiodev'), b = document.getElementById('cf-audiodev2');
    const opts = id => [...document.querySelectorAll('#' + id + ' option')].map(o => o.value);
    shakerStatus({ ncxRx: true, shakers: { enabled: true, open: true, channels: 2,
      devices: [{ name: 'Default Audio Device [system default]', open: true, error: '', first: 0, channels: 2, channelsWanted: 2, rate: 48000, latencyMs: 118, bufferMs: 64, underruns: 0, systemDefault: true, levels: [0, 0] }] } });
    const line = (document.getElementById('shakerLine') || {}).textContent || '', warn = !!document.querySelector('#shakerLine .sk-dv .lamp.warn');
    shakerStatus({ ncxRx: true, shakers: { enabled: true, open: true, channels: 2,
      devices: [{ name: 'USB Audio [direct]', open: true, error: '', first: 0, channels: 2, channelsWanted: 2, rate: 48000, latencyMs: 20, bufferMs: 15, underruns: 0, systemDefault: false, levels: [0, 0] }] } });
    const plain = (document.getElementById('shakerLine') || {}).textContent || '', plainWarn = !!document.querySelector('#shakerLine .sk-dv .lamp.warn');
    // Clearing Card 2 is no second card (kept with an empty name it was
    // the system default opened a second time, taking shaker numbers), and
    // "no hardware" there (a file from before) says what it does.
    const v1 = a.value, v2 = b.value;
    a.value = 'USB Audio'; b.value = ''; const one = shakerDeviceList().length;
    b.value = 'Second card'; const two = shakerDeviceList().length;
    b.value = 'null'; shkMapSync();
    const m1 = document.getElementById('shkMap1'), nullNote = m1 ? m1.textContent : '', nullWarn = !!m1 && m1.classList.contains('warn');
    a.value = v1; b.value = v2; shkMapSync();
    return { ac1: a.getAttribute('autocomplete'), ac2: b.getAttribute('autocomplete'), list1: a.getAttribute('list'), list2: b.getAttribute('list'),
             o1: opts('audioDevList'), o2: opts('audioDevList2'), line, warn, plain, plainWarn, one, two, nullNote, nullWarn };
  });
  // A second card with no name already in the file (this page wrote one,
  // before 0.9.11, whenever Card 2 was cleared): it reads as a change to
  // save, Card 2's row says so, and the list posted has one card. Not on a
  // host the desktop app owns, nor for a named second card.
  const stale = await page.evaluate(() => {
    const owner = meta.hostOwner, was = !!cfgBaseline.staleCard2;
    const a = [{ device: 'USB Audio', channels: 6 }, { device: '', channels: 2 }];
    const found = shkStaleCard2(a), named = shkStaleCard2([a[0], { device: 'Other', channels: 2 }]), single = shkStaleCard2([a[0]]);
    meta.hostOwner = 'native'; const native = shkStaleCard2(a); meta.hostOwner = owner;
    const clean = dirtyState().host;
    cfgBaseline.staleCard2 = true; shkMapSync();
    const m1 = document.getElementById('shkMap1');
    const r = { found, named, single, native, clean, dirty: dirtyState().host, note: m1 ? m1.textContent : '', warn: !!m1 && m1.classList.contains('warn'), posts: shakerDeviceList().length };
    cfgBaseline.staleCard2 = was; shkMapSync();
    r.after = dirtyState().host;
    return r;
  });
  // A level per sound card: the field loads the file's level (full for a
  // file with none), a changed level is a host change to save, the list
  // posted carries it, an emptied field keeps the file's level (read as
  // full it would turn the card up by itself), and a level saved alone is
  // taken by the open card at once, with no restart owed.
  const cardLevel = await page.evaluate(async () => {
    const f = document.getElementById('cf-audiolvl'), f2 = document.getElementById('cf-audiolvl2');
    if (!f || !f2) return { fields: false };
    const r = { fields: true, loaded: f.value, clean: dirtyState().host };
    // A card turned down says so on its status line; one at full does not.
    const dev = cardLevel => ({ name: 'USB Audio', open: true, error: '', first: 0, channels: 2, channelsWanted: 2, rate: 48000, latencyMs: 20, bufferMs: 15, underruns: 0, systemDefault: false, cardLevel, levels: [0, 0] });
    const lineFor = lv => { shakerStatus({ ncxRx: true, shakers: { enabled: true, open: true, channels: 2, devices: [dev(lv)] } }); return (document.getElementById('shakerLine') || {}).textContent || ''; };
    r.lineDown = lineFor(0.3); r.lineFull = lineFor(1); r.lineOld = lineFor(undefined);
    r.fromFile = [shakerCardLevel({ level: 0.3 }), shakerCardLevel({}), shakerCardLevel(undefined), shakerCardLevel({ level: 7 }), shakerCardLevel({ level: '0.3' })];
    r.simple = shakerCardLevel(shakerCards({ audioDevice: 'A', audioChannels: 4, audioLevel: 0.6 })[0]);
    const was = f.value;
    f.value = '0.4'; r.dirty = dirtyState().host; r.posted = shakerDeviceList()[0].level;
    // An emptied field keeps the level it had (the baseline: as loaded, or
    // as last saved), and a save shows it in the field again.
    { const base = cfgBaseline.fields['cf-audiolvl'];
      cfgBaseline.fields['cf-audiolvl'] = '0.25';
      f.value = ''; r.emptyKeeps = shakerDeviceList()[0].level;
      shakerLevelFieldsSettle(); r.emptyShows = f.value;
      cfgBaseline.fields['cf-audiolvl'] = base; }
    f.value = '3'; shakerLevelFieldsSettle(); r.overShows = f.value;
    f.value = '3'; r.over = shakerDeviceList()[0].level;
    f.value = was;
    const save = async level => (await fetch(API + '/api/host', { method: 'POST',
      body: JSON.stringify({ configVersion: 2, audioLevel: level, audioDevices: [{ device: 'null', channels: 2, level }] }) })).json();
    const live = async () => { const s = await (await fetch(API + '/api/status')).json(); return ((s.shakers || {}).devices || [{}])[0].cardLevel; };
    r.before = await live();
    r.post = await save(0.4); r.live = await live();
    r.pending = (await (await fetch(API + '/api/meta')).json()).hostPendingRestart;
    r.back = await save(1); r.liveBack = await live();   // as it was, for the checks after this one
    return r;
  });
  // The ABS tile's own line says "waiting for the sim's flag" only in a
  // game that sends one: with none the wheels are trusted from the start
  // (it read "waiting" for ever in rFactor 2).
  const absWait = await page.evaluate(() => {
    const t = hapTiles.abs, amp0 = t.dv.ampPct, fw0 = t.dv.fromWheels;
    t.dv.ampPct = 40; t.dv.fromWheels = 1;
    const have = NCX_TOKENS.map(() => false), abs = { seen: false, flag: false, wheels: false, hz: 0 };
    const line = () => (t.tile.querySelector('[data-abssrc]') || {}).textContent || '';
    hapLive(Object.assign({}, lastStatus, { ncxHave: have, hapAbs: abs })); const noFlag = line();
    have[NCX_TOKENS.indexOf('absActive')] = true;
    hapLive(Object.assign({}, lastStatus, { ncxHave: have, hapAbs: abs })); const withFlag = line();
    t.dv.ampPct = amp0; t.dv.fromWheels = fw0;
    return { noFlag, withFlag };
  });
  // Two programs sending motion: the banner shows while the status says
  // so, names them (the server's text as text, never as markup), and goes
  // when it stops.
  const mix = await page.evaluate(() => {
    const b = document.getElementById('motionMixBanner'), was = !!b && b.hidden;
    applyState(Object.assign({}, lastStatus, { motionMixed: true, motionMixedSenders: '127.0.0.1:5001 and 127.0.0.1:<b>x</b>' }));
    const r = { was, shown: !!b && !b.hidden, text: b ? b.textContent : '', bold: b ? b.querySelectorAll('b').length : 0 };
    applyState(Object.assign({}, lastStatus, { motionMixed: false, motionMixedSenders: '' }));
    r.after = !!b && b.hidden;
    return r;
  });

  // Every text field takes the page's field style: one written without a
  // type fell through to the browser's white box with the page's light
  // text on it (the System page's NIC, bind and log file fields read
  // blank).
  const whiteFields = await page.evaluate(() => [...document.querySelectorAll('input')]
    .filter(e => !['checkbox', 'radio', 'range', 'hidden', 'button', 'submit', 'file', 'color'].includes((e.getAttribute('type') || 'text').toLowerCase()))
    .filter(e => getComputedStyle(e).backgroundColor === 'rgb(255, 255, 255)')
    .map(e => e.id || e.outerHTML.slice(0, 60)));
  const fails = [];
  if (whiteFields.length) fails.push('text fields drawn as the browser\'s white box (their text unreadable): ' + JSON.stringify(whiteFields));
  if (!(noFlag.hap && noFlag.tiles > 0)) fails.push('force devices tickbox off: the Haptics panel went with it ' + JSON.stringify(noFlag));
  if (noFlag.dev)               fails.push('force devices tickbox off: the Devices section is still shown');
  if (!(why.none.shown && why.none.warn && /No effect is routed to a shaker yet/.test(why.none.text)))
    fails.push('shaker page, nothing routed: it does not say so ' + JSON.stringify(why.none));
  if (!(why.none.tags.length === 2 && why.none.tags.every(t => t === 'no effect')))
    fails.push('shaker page, nothing routed: the strips are not tagged ' + JSON.stringify(why.none.tags));
  if (!(why.unsaved.shown && why.unsaved.warn && /routed to a shaker on this page but not saved yet/.test(why.unsaved.text) && why.unsaved.tags.every(t => t === 'no effect')))
    fails.push('shaker page, a route on the page not saved yet: expected the Save note and both strips still tagged (the controller has no route) ' + JSON.stringify(why.unsaved));
  if (!(why.off.shown && why.off.warn && /amplitude 0/.test(why.off.text) && why.off.tags[0] === '' && why.off.tags[1] === 'no effect'))
    fails.push('shaker page, an effect saved to shaker 1 at amplitude 0: expected the amplitude note and only shaker 2 tagged ' + JSON.stringify(why.off));
  if (!(why.ampUnsaved.shown && why.ampUnsaved.warn && /turned up on this page but not saved yet/.test(why.ampUnsaved.text)))
    fails.push('shaker page, the effect turned up on the page but not saved: expected the Save note ' + JSON.stringify(why.ampUnsaved));
  if (!(why.nogame.shown && !why.nogame.warn && /No game is sending/.test(why.nogame.text)))
    fails.push('shaker page, saved, turned up, no game: expected the plain no-game note ' + JSON.stringify(why.nogame));
  if (!(why.muted.shown && why.muted.warn && /muted/.test(why.muted.text)))
    fails.push('shaker page, haptics muted: it does not say so ' + JSON.stringify(why.muted));
  if (why.ok.shown)             fails.push('shaker page, routed, turned up, a game sending: a note is still shown ' + JSON.stringify(why.ok));
  if (why.cardDown.shown)       fails.push('shaker page, the card not open: a routing note is shown beside the card\'s own error ' + JSON.stringify(why.cardDown));
  if (!(cards.ac1 === 'off' && cards.ac2 === 'off')) fails.push('sound card fields: the browser\'s typed history is not switched off on both ' + JSON.stringify([cards.ac1, cards.ac2]));
  if (!(cards.list1 === 'audioDevList' && cards.list2 === 'audioDevList2')) fails.push('sound card fields: card 2 does not have a list of its own ' + JSON.stringify([cards.list1, cards.list2]));
  if (!(cards.o1.includes('null') && !cards.o2.includes('null') && cards.o2.length === cards.o1.length - 1))
    fails.push('sound card lists: expected "no hardware" on card 1 only, the cards the same on both ' + JSON.stringify({ o1: cards.o1, o2: cards.o2 }));
  if (!(cards.one === 1 && cards.two === 2)) fails.push(`sound card fields: an empty Card 2 gives ${cards.one} device(s) and a named one ${cards.two}, expected 1 and 2`);
  if (!(cards.nullWarn && /no hardware: takes shaker numbers and plays nothing/.test(cards.nullNote)))
    fails.push(`sound card fields: Card 2 set to no hardware reads "${cards.nullNote}", expected the note in the warn colour`);
  if (!(cards.warn && /the system default, not the card itself/.test(cards.line)))
    fails.push(`shaker line reads "${cards.line}" for a card open on the system default, expected the note and a warn lamp`);
  if (cards.plainWarn || /system default/.test(cards.plain))
    fails.push(`shaker line reads "${cards.plain}" for a card open directly, expected no system default note`);
  if (!(stale.found && !stale.named && !stale.single && !stale.native))
    fails.push('sound cards, a second card with no name in the file: not found, or found where it is not ' + JSON.stringify(stale));
  if (!(!stale.clean && stale.dirty && stale.warn && /second card with no name/.test(stale.note) && stale.posts === 1 && !stale.after))
    fails.push('sound cards, a second card with no name in the file: expected a change to save, the note on Card 2 and one card posted ' + JSON.stringify(stale));
  if (!(cardLevel.fields && +cardLevel.loaded === 1 && !cardLevel.clean && cardLevel.dirty))
    fails.push('sound card level: expected a field per card, loaded at 1 from a file with no level, and a changed level to be a change to save ' + JSON.stringify(cardLevel));
  if (!(/level\s*0\.30/i.test(cardLevel.lineDown) && !/level/i.test(cardLevel.lineFull) && !/level/i.test(cardLevel.lineOld)))
    fails.push('sound card level: a card turned down should say "level 0.30" on its status line, and one at full (or a server that sends none) nothing ' + JSON.stringify([cardLevel.lineDown, cardLevel.lineFull, cardLevel.lineOld]));
  if (!(JSON.stringify(cardLevel.fromFile) === '[0.3,1,1,1,1]' && cardLevel.simple === 0.6))
    fails.push('sound card level: read from a file entry, expected [0.3, full with none, full with no card, 1 at most, full for a level written as text (the controller runs that at full)] and 0.6 from the single-card form ' + JSON.stringify(cardLevel));
  if (!(cardLevel.posted === 0.4 && cardLevel.emptyKeeps === 0.25 && cardLevel.emptyShows === '0.25' && cardLevel.over === 1 && cardLevel.overShows === '1'))
    fails.push('sound card level: expected 0.4 posted as typed, an emptied field to keep the level it had (0.25) and show it at a save, and 3 to post and show as 1 ' + JSON.stringify(cardLevel));
  if (!(cardLevel.before === 1 && cardLevel.post && cardLevel.post.ok && cardLevel.post.changed && cardLevel.post.needsRestart === false
        && Math.abs(cardLevel.live - 0.4) < 1e-3 && cardLevel.pending === false && Math.abs(cardLevel.liveBack - 1) < 1e-3))
    fails.push('sound card level: a level saved alone should be taken by the open card at once (status cardLevel 1, then 0.4, then 1 again) with no restart owed ' + JSON.stringify(cardLevel));
  if (!(/idle/.test(absWait.noFlag) && !/waiting/.test(absWait.noFlag) && /waiting for the sim/.test(absWait.withFlag)))
    fails.push('ABS tile line: expected "waiting for the sim\'s flag" only when the game sends the flag ' + JSON.stringify(absWait));
  if (!mix.was)                 fails.push('motion senders: the banner shows with nothing reported');
  if (!(mix.shown && /Two programs are sending motion/.test(mix.text) && mix.text.includes('127.0.0.1:5001')))
    fails.push('motion senders: two reported, the banner does not say so or name them ' + JSON.stringify(mix));
  if (mix.bold !== 1)           fails.push(`motion senders: the senders' text reached the page as markup (${mix.bold} bold elements, expected the banner's own 1)`);
  if (!mix.after)               fails.push('motion senders: the banner stayed after the report ended');
  if (!mute1.tileMuted)         fails.push('tile mute click: the driveline tile did not read back muted after a poll');
  if (mute1.otherMuted)         fails.push('tile mute click: another tile read back muted');
  if (mute1.master !== '')      fails.push(`tile mute click: the master reads "${mute1.master}", expected nothing`);
  if (!mute2.allMuted)          fails.push('master mute click: not every tile read back muted');
  if (mute2.master !== 'MUTED') fails.push(`master mute click: the master reads "${mute2.master}", expected MUTED`);
  if (mute2.btn !== 'UNMUTE')   fails.push(`master mute click: the button reads "${mute2.btn}", expected UNMUTE`);
  if (mute3.anyMuted || mute3.master !== '') fails.push('master unmute click: a tile or the master still reads muted');
  if (JSON.stringify(mutePosts) !== JSON.stringify(['{"effect":"driveline","on":true}', '{"on":true}', '{"on":false}']))
    fails.push('mute clicks posted ' + JSON.stringify(mutePosts) + ', expected the tile mute, the master mute, the master unmute');
  if (!saveBarShown)            fails.push('unticking follow car did not show the strip\'s Save bar');
  if (!rigPost)                 fails.push('Save did not POST /api/rig');
  if (rigPostFollow !== false)  fails.push(`Save posted followCar ${JSON.stringify(rigPostFollow)}, expected false`);
  if (!genBefore || rigPostGen !== genBefore)
    fails.push(`Save sent X-Nullcat-Gen ${JSON.stringify(rigPostGen)}, expected ${JSON.stringify(genBefore)} (the generation the page loaded)`);
  if (!genBefore || genAfter !== String(Number(genBefore) + 1))
    fails.push(`after the save /api/rig hands out generation ${JSON.stringify(genAfter)}, expected one past ${JSON.stringify(genBefore)} (a save that changed the file moves it)`);
  if (pageGen !== Number(genAfter))
    fails.push(`the page holds generation ${JSON.stringify(pageGen)} after its save, expected ${JSON.stringify(genAfter)} (taken from the reply)`);
  if (!/^Saved/.test(saveStatus)) fails.push(`Save status reads "${saveStatus}", expected Saved`);
  if (followAfter !== false)    fails.push(`/api/rig carries followCar ${JSON.stringify(followAfter)} after the save, expected false`);
  if (!shakerLine.includes('card gone') || !shakerLine.includes('USB Audio'))
    fails.push(`shaker line reads "${shakerLine}" for a card that failed to open, expected the card and its error`);
  if (!shakerBack.downReopen)   fails.push('shaker card down: the reopen button is not shown');
  await sleep(300);
  if (!posts.some(p => p.url.endsWith('/api/shakers/reopen'))) fails.push('shaker card down: Reopen did not ask the controller to open the cards again');
  if (shakerBack.upReopen)      fails.push('shaker card back: the reopen button is still shown');
  if (!shakerBack.tests)        fails.push('shaker card back: the test buttons are hidden');
  if (!shakerBack.line.includes('2 of 4 channels') || !shakerBack.line.includes('shakers 3-4 silent'))
    fails.push(`shaker line reads "${shakerBack.line}" for a stereo card asked for four, expected "2 of 4 channels" and "shakers 3-4 silent"`);
  if (pageErrors.length)        fails.push('page errors: ' + pageErrors.join(' | '));
  if (consoleErrors.length)     fails.push('console errors: ' + consoleErrors.join(' | '));
  if (st.badge !== 'Connected') fails.push(`badge is "${st.badge}" (poll loop never applied a status)`);
  if (!st.bannerHidden)         fails.push('link-lost banner is showing');
  if (st.buttons < 5)           fails.push(`page rendered only ${st.buttons} buttons`);
  if (nEffects < 10)            fails.push(`schema lists ${nEffects} effects`);
  if (st.hapHidden)             fails.push('haptics strip is hidden (a belt axis and shakers are set)');
  if (st.hapTiles !== nEffects + 1) fails.push(`strip has ${st.hapTiles} tiles, expected ${nEffects} effects + Master`);
  if (st.hapTests !== nEffects) fails.push(`strip has ${st.hapTests} Test buttons, expected ${nEffects}`);
  if (nTokens < 36)             fails.push(`schema lists ${nTokens} channel tokens`);
  if (st.ncxRows !== nTokens)   fails.push(`bindings editor has ${st.ncxRows} rows, expected one per token (${nTokens})`);
  if (st.ncxTokenOpts !== nTokens) fails.push(`bindings token list has ${st.ncxTokenOpts} options, expected ${nTokens}`);
  if (st.simDots !== nEffects)  fails.push(`${st.simDots} sim dots, expected one per effect (${nEffects})`);
  if (st.simDotsGrey !== nEffects) fails.push(`${st.simDotsGrey} grey sim dots with no sim, expected ${nEffects}`);
  if (!st.gameSel)              fails.push('no game selector on the Master tile');
  if (!st.shakerFields)         fails.push('shaker host fields or the axis delay field are missing');
  if (st.wheelLines !== 6)      fails.push(`${st.wheelLines} per-wheel readout lines, expected 6 (Lateral, Longitudinal, Road, Kerb, Wheels, Impacts)`);
  if (st.surfLines !== 1)       fails.push(`${st.surfLines} Surface per-wheel lines, expected 1`);
  if (st.inLines < 5)           fails.push(`${st.inLines} input readout lines, expected one per other continuous tile`);
  if (st.waveTags !== nEffects) fails.push(`${st.waveTags} wave source tags, expected one per effect tile (${nEffects})`);
  if (st.peakTrims !== 4)       fails.push(`${st.peakTrims} peak % trims, expected 4 (two slip tiles, Kerb, Road)`);
  if (!/FL 0\.00\/0\.00/.test(st.wheelText)) fails.push(`Lateral slip per-wheel line reads "${st.wheelText}", expected now/peak per corner from the status`);
  if (!st.carRow)               fails.push('car table rows are incomplete (car line, re-apply, save, forget, follow, another car\'s apply)');
  if (st.carNow !== '(none)')   fails.push(`car line reads "${st.carNow}" with no sim, expected (none)`);
  if (!st.carFollow)            fails.push('follow car is not ticked by default');
  if (nCars < 450)              fails.push(`/api/cars/list carries ${nCars} entries, expected the shipped table (450+)`);
  if (st.carOpts !== nCars)     fails.push(`preset search holds ${st.carOpts} cars, expected ${nCars} from /api/cars/list`);
  if (!(st.carSug.rows > 0 && st.carSug.shown && st.carSug.game))
    fails.push(`preset search: typing "bmw m3" shows ${st.carSug.rows} rows (shown ${st.carSug.shown}, game "${st.carSug.game}"), expected matching cars with their game`);
  if (!st.presetRow)            fails.push('no starting point row (type selector and apply) at the top of the Haptics panel');
  if (st.presetOpts !== 11)     fails.push(`starting point selector has ${st.presetOpts} options, expected the 10 shipped starting points and the prompt`);
  if (st.stateLines !== nEffects || st.levelBars !== nEffects)
    fails.push(`tile states: ${st.stateLines} state lines and ${st.levelBars} level bars, expected one each per effect (${nEffects})`);
  if (st.groups !== 'Type of car:slipLon|Other:gearShift' || st.firstLast !== 'rpmVibe|detentClick')
    fails.push(`mixer groups "${st.groups}", first|last "${st.firstLast}": expected Type of car:slipLon|Other:gearShift (rules, no headings), rpmVibe|detentClick`);
  if (!st.sesRows)              fails.push('the type of car and car table rows are not up in the session block');
  if (!st.sesNow || st.sesNow === '-') fails.push(`the session glass's Now row reads "${st.sesNow}" after a status`);
  if (!st.carNotes)             fails.push('no car notes block on the Engine tile');
  if (!st.carNotesHidden)       fails.push('car notes block is showing with no car named');
  if (!drawer.chip)             fails.push('no name key on the Lateral slip mixer row');
  else {
    if (drawer.hidden)          fails.push('route drawer did not open with the editor');
    if (!drawer.inEditor)       fails.push('the Lateral slip tile and its route drawer did not move into the editor pane');
    if (drawer.layout !== 'ed') fails.push(`opening an effect left the Haptics panel in layout "${drawer.layout}", expected ed`);
    if (!drawer.back)           fails.push('closing the editor did not put the Lateral slip tile back in its mixer row');
    if (drawer.gains !== 2)     fails.push(`route drawer lists ${drawer.gains} axes, expected 2 (Seat + Belt)`);
    if (drawer.parts !== 2)     fails.push(`route drawer has ${drawer.parts} part selectors, expected one per axis`);
    if (drawer.partOpts !== 7)  fails.push(`part selector has ${drawer.partOpts} options, expected 7 (all, front, rear, 4 corners)`);
  }

  // Shaker shaping: clicking a shaker's strip opens its editor; the
  // strip's EQ and CMP keys put that one in or out; an edit plays at once
  // (the band tone reads back from the card at the band's frequency),
  // lights the strip's EQ key and marks the page unsaved; Save writes it
  // to rig.json; a copy picked on the strips copies the whole shaping; an
  // edit left unsaved goes back when the settings are read again. The null
  // card is real here: the tone is the controller's.
  {
    const before = pageErrors.length;
    await page.evaluate(() => { setView('setup'); setupPage('shk'); });
    await sleep(1200);   // a status poll builds the strips
    const keys = await page.evaluate(() => {
      const k = document.querySelector('[data-shcmp="1"]'); k.click();
      const inOut = { on: SHK.shapes[1].comp.on === true && k.classList.contains('on'), closed: document.getElementById('shkEd').hidden, dirty: dirtyState().shk };
      k.click();
      return Object.assign(inOut, { off: SHK.shapes[1].comp.on === false && !k.classList.contains('on'), clean: !dirtyState().shk });
    });
    const opened = await page.evaluate(() => {
      const st = document.querySelector('[data-skst="0"]'); if (st) st.click();
      const ed = document.getElementById('shkEd');
      return { strips: document.querySelectorAll('[data-skst]').length, open: !!ed && !ed.hidden && SHK.sel === 0,
               rows: document.querySelectorAll('#shkEqBands [data-bk="hz"]').length,
               points: document.querySelectorAll('#shkEqSvg .hd').length };
    });
    await page.evaluate(() => {
      const g = document.querySelector('#shkEqBands [data-bk="db"][data-b="1"]'); if (!g) return; g.value = '-9'; g.dispatchEvent(new Event('input', { bubbles: true }));
      document.getElementById('shkEdOnKey').click();
      document.querySelector('[data-shkt="tone"]').click();
    });
    await sleep(1500);
    const st1 = await (await fetch(`http://127.0.0.1:${PORT}/api/status`)).json();
    const toneHz = (((st1.shakers || {}).devices || [])[0] || {}).testHz || [];
    const unsaved = await page.evaluate(() => ({ dirty: dirtyState().shk, save: !document.getElementById('shkEdSave').disabled,
      lit: document.querySelector('[data-sheq="0"]').classList.contains('on') }));
    await page.evaluate(() => { document.querySelector('[data-shkt="stop"]').click(); return saveConfig(); });
    await sleep(800);
    const saved = ((await (await fetch(`http://127.0.0.1:${PORT}/api/rig`)).json()).global || {}).shakerShaping || [];
    const afterSave = await page.evaluate(() => ({ dirty: dirtyState().shk, previewed: SHK.previewed }));
    const copied = await page.evaluate(() => {
      document.getElementById('shkEdCopy').click();
      document.querySelector('[data-skst="1"]').click();
      const picked = SHK.sel === 0 && SHK.copy.has(1);
      document.getElementById('shkEdCopyGo').click();
      return { picked, same: JSON.stringify(SHK.shapes[1]) === JSON.stringify(SHK.shapes[0]), dirty: dirtyState().shk };
    });
    await page.evaluate(async () => { const g = document.querySelector('#shkEqBands [data-bk="db"][data-b="1"]'); if (g) { g.value = '3'; g.dispatchEvent(new Event('input', { bubbles: true })); } await loadConfig(); });
    const reread = await page.evaluate(() => ({ previewed: SHK.previewed, db: SHK.shapes[0].eq.bands[1].db, dirty: dirtyState().shk,
      second: JSON.stringify(SHK.shapes[1]) === JSON.stringify(SHK.schema.default) }));
    if (pageErrors.length > before) fails.push('shaker shaping: page errors ' + pageErrors.slice(before).join(' | '));
    if (!(keys.on && keys.closed && keys.dirty && keys.off && keys.clean)) fails.push('shaker shaping: a strip\'s CMP key did not put the compressor in and out ' + JSON.stringify(keys));
    if (!(opened.strips === 2 && opened.open && opened.rows === 5 && opened.points === 5)) fails.push('shaker shaping: clicking the strip did not open the editor ' + JSON.stringify(opened));
    if (!(Math.abs((toneHz[0] || 0) - 30) < 1)) fails.push(`shaker shaping: the band tone reads ${JSON.stringify(toneHz)} Hz on the card, expected band 2's 30 Hz on shaker 1`);
    if (!(unsaved.dirty && unsaved.save && unsaved.lit)) fails.push('shaker shaping: an edit did not mark the page unsaved or light the strip\'s EQ key ' + JSON.stringify(unsaved));
    const s1 = saved.find(e => e.shaker === 1);
    if (!(s1 && s1.eq && s1.eq.on === true && s1.eq.bands[1].db === -9)) fails.push('shaker shaping: Save did not write shaker 1 EQ to rig.json ' + JSON.stringify(saved));
    if (afterSave.dirty || afterSave.previewed) fails.push('shaker shaping: still unsaved after Save ' + JSON.stringify(afterSave));
    if (!(copied.picked && copied.same && copied.dirty)) fails.push('shaker shaping: a copy picked on the strips did not copy shaker 1 to 2 ' + JSON.stringify(copied));
    if (reread.previewed || reread.db !== -9 || reread.dirty || !reread.second) fails.push('shaker shaping: an unsaved edit was not put back when the settings were read again ' + JSON.stringify(reread));
  }

  // The axis editor on the belt axis, three columns wide (at two the
  // pairs happened to line up): every description sits under its own
  // field (each used to take a grid cell of its own and land beside or
  // under another field), one per field that has one plus the type of
  // car's note; the cue-from-g fields show only with the cue from g and
  // come with it when it is picked; no drive object numbers in the text;
  // a value between off and a setting's floor takes the floor (the
  // controller refuses it otherwise).
  {
    const before = pageErrors.length;
    const vp = page.viewport() || { width: 800, height: 600 };
    await page.setViewport({ width: 1280, height: 900 });
    await page.evaluate(() => { setView('setup'); setupPage('axes'); });
    await sleep(500);
    const ax = await page.evaluate(() => {
      const r = {};
      const drives = cfgObj.drives, belt = drives.findIndex(d => d.axisType === 'belt'), d = drives[belt];
      document.getElementById('axisSel').value = String(belt);
      const gKeys = AXIS_SPEC.filter(f => /^beltG/.test(f.k)).map(f => f.k);
      const shown = () => gKeys.filter(k => document.querySelector(`#axisFields [data-k="${k}"]`)).length;
      d.beltSource = 'motion'; renderAxisFields(belt);
      r.gKeys = gKeys.length; r.gWithMotion = shown();
      const src = document.querySelector('#axisFields [data-k="beltSource"]');
      src.value = 'g'; src.dispatchEvent(new Event('change'));
      r.gWithG = shown();
      cfgObj.haptics = Object.assign(cfgObj.haptics || {}, { beltFullG: 2 });
      renderAxisFields(belt);
      const host = document.getElementById('axisFields');
      const rows = [...host.querySelectorAll('.frow')], tips = [...host.querySelectorAll('.fldtip')];
      // Columns as laid out (a panel not laid out measures 0 wide and
      // every box at 0, which would pass the placement check unseen).
      r.width = host.getBoundingClientRect().width;
      r.cols = new Set(rows.map(x => Math.round(x.getBoundingClientRect().left))).size;
      r.tips = tips.length;
      r.tipsWanted = AXIS_SPEC.filter(f => f.tip && axisApplicable(f, d)).length + 1;   // + the type of car's note under g at max
      r.misplaced = [];
      for (const t of tips) {
        let row = null; for (const x of rows) if (x.compareDocumentPosition(t) & Node.DOCUMENT_POSITION_FOLLOWING) row = x;
        const a = row ? row.getBoundingClientRect() : null, b = t.getBoundingClientRect();
        if (!a || Math.abs(a.left - b.left) > 6 || b.top < a.bottom - 6 || b.top - a.bottom > 200)
          r.misplaced.push((row ? row.textContent.trim() : '?').slice(0, 24));
      }
      r.devWords = tips.map(t => t.textContent).concat([...host.querySelectorAll('.cfg-note')].map(n => n.textContent))
                       .filter(s => /0x[0-9A-Fa-f]{4}|\bCST\b/.test(s)).length;
      const fold = document.querySelector('#axisFields [data-k="beltMaxRpm"]');
      r.foldFloor = AXIS_SPEC.find(f => f.k === 'beltMaxRpm').offMin;
      const was = d.beltMaxRpm;
      fold.value = String(r.foldFloor / 2); fold.dispatchEvent(new Event('change'));
      r.foldSaved = d.beltMaxRpm; r.foldShown = fold.value;
      fold.value = String(was); fold.dispatchEvent(new Event('change'));
      fold.value = '-50'; fold.dispatchEvent(new Event('change'));
      r.negKept = d.beltMaxRpm === was && fold.value === String(was);
      return r;
    });
    // The floors the page holds are the controller's: just under one is
    // refused on save, the floor itself is taken (each setting in turn on
    // the belt axis, the rest as loaded).
    const par = await page.evaluate(async () => {
      await loadConfig();
      const belt = cfgObj.drives.findIndex(d => d.axisType === 'belt'), out = [];
      for (const f of AXIS_SPEC.filter(x => x.offMin != null)) {
        cfgObj.drives[belt][f.k] = +(f.offMin * 0.9).toFixed(3); await saveConfig();
        const refused = (document.getElementById('cfgStatus').textContent || '').startsWith('✗ rig');
        await loadConfig();
        cfgObj.drives[belt][f.k] = f.offMin; await saveConfig();
        const st = document.getElementById('cfgStatus').textContent || '';
        const onFile = (((await (await fetch('/api/rig')).json()).axes || [])[belt] || {})[f.k];
        out.push({ k: f.k, floor: f.offMin, refused, taken: onFile === f.offMin, st: st.slice(0, 90) });
        await loadConfig();
      }
      return out;
    });
    await page.evaluate(() => loadConfig());   // put the edits back
    await page.setViewport(vp);
    if (pageErrors.length > before) fails.push('axis editor: page errors ' + pageErrors.slice(before).join(' | '));
    if (!(ax.width > 0 && ax.cols >= 3)) fails.push(`axis editor: ${ax.cols} columns ${Math.round(ax.width)} px wide at a 1280 px window, the placement check needs 3 or more`);
    if (!(ax.gKeys >= 10 && ax.gWithMotion === 0 && ax.gWithG === ax.gKeys))
      fails.push(`axis editor: ${ax.gWithMotion} of ${ax.gKeys} cue-from-g fields show with the cue from motion and ${ax.gWithG} once g is picked, expected none, then all`);
    if (ax.tips !== ax.tipsWanted) fails.push(`axis editor: ${ax.tips} descriptions, expected ${ax.tipsWanted} (one per field that has one, and the type of car's note)`);
    if (ax.misplaced.length) fails.push(`axis editor: ${ax.misplaced.length} descriptions are not under their own field (after ${ax.misplaced.join(', ')})`);
    if (ax.devWords) fails.push(`axis editor: ${ax.devWords} descriptions or notes name drive objects (0x... or CST)`);
    if (!(ax.foldSaved === ax.foldFloor && ax.foldShown === String(ax.foldFloor)))
      fails.push(`axis editor: Speed fold ${ax.foldFloor / 2} reads ${ax.foldSaved} (field ${ax.foldShown}), expected the floor ${ax.foldFloor}`);
    if (!ax.negKept) fails.push('axis editor: Speed fold -50 was taken (a save would turn the guard off), expected the value before');
    if (par.length < 3) fails.push(`axis editor: ${par.length} off-or-floor settings in the editor, expected 3 (Travel cap, Speed fold, Relaxer)`);
    for (const p of par)
      if (!(p.refused && p.taken)) fails.push(`axis editor: ${p.k} floor ${p.floor} is not the controller's (just under it refused: ${p.refused}; the floor saved: ${p.taken}; "${p.st}")`);
  }

  // A page left on the tests page, with an effect's editor open and Motion
  // on the rail loads again: each stored choice used to stop the script at
  // load (state read before it was declared), leaving "Disconnected" for good.
  {
    await page.evaluate(() => { localStorage.setItem('nullcat.ui.layout', JSON.stringify({ mo: 'rail', hp: 'ed' })); localStorage.setItem('nullcat.ui.sel', 'slipLat'); localStorage.setItem('nullcat.ui.setup', 'test'); });
    const before = pageErrors.length;
    await page.reload({ waitUntil: 'domcontentloaded', timeout: 30000 });
    await sleep(3500);
    const back = await page.evaluate(() => ({
      booted: !!window.__nullcatBooted,
      badge: (document.getElementById('conn-status') || {}).textContent || '',
      hp: (document.getElementById('ws') || { dataset: {} }).dataset.hp,
      mo: (document.getElementById('ws') || { dataset: {} }).dataset.mo,
      ed: !!document.querySelector('#hapEdBody .hap-tile[data-fx="slipLat"]'),
      setup: (document.querySelector('#su .supg.on') || { dataset: {} }).dataset.pg,
      testList: document.querySelectorAll('#testAxes > *').length }));
    if (pageErrors.length > before)  fails.push('reload with a stored editor-open layout: page errors ' + pageErrors.slice(before).join(' | '));
    if (!back.booted)                fails.push('reload with a stored editor-open layout: the script did not finish its start');
    if (!/Connected/.test(back.badge)) fails.push(`reload with a stored editor-open layout: badge "${back.badge}", expected Connected`);
    if (!(back.hp === 'ed' && back.mo === 'rail' && back.ed)) fails.push(`reload with a stored editor-open layout: layout ${back.mo}/${back.hp}, editor ${back.ed}, expected rail/ed with Lateral slip open`);
    if (!(back.setup === 'test' && back.testList > 0)) fails.push(`reload with a stored tests page: page ${back.setup}, ${back.testList} test rows, expected the tests page built`);
    await page.evaluate(() => { localStorage.removeItem('nullcat.ui.layout'); localStorage.removeItem('nullcat.ui.sel'); localStorage.removeItem('nullcat.ui.setup'); });
  }

  if (fails.length) { console.error(childOut.slice(-2000)); die('\n  ' + fails.join('\n  ')); }
  console.log(`SMOKE OK: badge Connected, ${st.buttons} buttons, haptics strip ${st.hapTiles} tiles from a ${nEffects}-effect schema, ${st.ncxRows} binding rows, part selectors in the drawer, 0 page/console errors.`);
} finally {
  await browser.close().catch(() => {});
  child.kill('SIGTERM');
}
