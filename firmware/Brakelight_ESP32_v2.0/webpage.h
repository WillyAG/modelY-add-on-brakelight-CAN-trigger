// Phone web page for Brakelight ESP32 (served at http://192.168.4.1 or http://brakelight.local)
#pragma once

const char INDEX_HTML[] = R"rawliteral(<!DOCTYPE html>
<html lang="en"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Brakelight</title>
<style>
  :root { --bg:#111418; --card:#1c2128; --line:#2d343d; --text:#e8eaed; --dim:#9aa3ad; --red:#e53935; --green:#2e9e4f; --blue:#3d8bfd; }
  * { box-sizing:border-box; }
  body { margin:0; font-family:-apple-system,Segoe UI,Roboto,sans-serif; background:var(--bg); color:var(--text); }
  header { display:flex; justify-content:space-between; align-items:center; padding:10px 14px; border-bottom:1px solid var(--line); }
  header b { font-size:18px; }
  #conn { width:10px; height:10px; border-radius:50%; background:var(--dim); display:inline-block; margin-right:6px; }
  #conn.ok { background:var(--green); } #conn.bad { background:var(--red); }
  main { padding:12px; max-width:560px; margin:auto; }
  .card { background:var(--card); border:1px solid var(--line); border-radius:12px; padding:12px; margin-bottom:12px; }
  h2 { font-size:14px; text-transform:uppercase; letter-spacing:.06em; color:var(--dim); margin:0 0 10px; }
  .readings { display:grid; grid-template-columns:1fr 1fr; gap:8px; text-align:center; }
  .big { font-size:44px; font-weight:700; line-height:1.1; font-variant-numeric:tabular-nums; }
  .unit { color:var(--dim); font-size:13px; }
  .boxes { display:grid; grid-template-columns:1fr 1fr; gap:10px; margin-top:12px; }
  .box { border-radius:12px; padding:22px 8px; text-align:center; font-size:20px; font-weight:700; color:#fff; transition:background .1s; }
  .box.on { background:var(--red); } .box.off { background:var(--green); }
  .box small { display:block; font-size:12px; font-weight:400; opacity:.85; margin-top:4px; }
  .stats { display:flex; flex-wrap:wrap; gap:6px 16px; margin-top:10px; font-size:13px; color:var(--dim); }
  .stats span b { color:var(--text); font-weight:600; }
  .btns { display:grid; grid-template-columns:1fr 1fr; gap:8px; }
  button { font-size:15px; padding:12px; border-radius:10px; border:1px solid var(--line); background:#2a313a; color:var(--text); }
  button:active { filter:brightness(1.3); }
  button.primary { background:var(--blue); border-color:var(--blue); }
  button.toggle.on { background:#7a5c00; border-color:#b38600; }
  .row { display:flex; justify-content:space-between; align-items:center; gap:10px; padding:7px 0; border-bottom:1px solid var(--line); }
  .row:last-of-type { border-bottom:none; }
  .row label { flex:1; }
  .row label small { display:block; color:var(--dim); font-size:12px; }
  input[type=number], input[type=password], select { width:110px; font-size:16px; padding:8px; border-radius:8px; border:1px solid var(--line); background:#0d1014; color:var(--text); text-align:right; }
  select, input[type=password] { width:100%; text-align:left; }
  input[type=checkbox] { width:24px; height:24px; }
  .changed { border-color:#b38600 !important; }
  .msg { min-height:20px; font-size:14px; margin-top:8px; }
  .msg.ok { color:#5ccf7e; } .msg.err { color:#ff6b6b; }
  table { width:100%; border-collapse:collapse; font-size:13px; font-variant-numeric:tabular-nums; }
  th, td { padding:5px 4px; text-align:left; border-bottom:1px solid var(--line); }
  th { color:var(--dim); font-weight:600; }
  td.mono { font-family:ui-monospace,Menlo,Consolas,monospace; font-size:12px; }
  .hidden { display:none; }
  #netpanel { margin-top:10px; padding-top:10px; border-top:1px solid var(--line); }
</style>
</head><body>
<header><b>Brakelight</b><span><i id="conn"></i><span id="ver" class="unit"></span></span></header>
<main>

<!-- Live readings -->
<div class="card">
  <div class="readings">
    <div><div class="big" id="mph">--</div><div class="unit">mph</div></div>
    <div><div class="big" id="acc">--</div><div class="unit">m/s&sup2;</div></div>
  </div>
  <div class="boxes">
    <div class="box off" id="real">BRAKE<small>car brake light</small></div>
    <div class="box off" id="bar">BAR<small>brake bar</small></div>
  </div>
  <div class="stats">
    <span>Speed msgs: <b id="rx">0</b></span>
    <span>Last: <b id="age">never</b></span>
    <span>Peak decel: <b id="peak">0.00</b></span>
    <span>CAN: <b id="can">-</b></span>
  </div>
</div>

<!-- Controls -->
<div class="card">
  <h2>Controls</h2>
  <div class="btns">
    <button onclick="post('/test/bar')">Flash bar</button>
    <button onclick="post('/test/beep')">Beep</button>
    <button onclick="post('/peak/reset')">Reset peak</button>
    <button id="monbtn" class="toggle" onclick="toggleMon()">CAN monitor: OFF</button>
  </div>
</div>

<!-- Settings -->
<div class="card">
  <h2>Settings</h2>
  <form id="sform" onsubmit="saveSettings(event)">
    <div class="row"><label>Bar ON at<small>deceleration, m/s&sup2; (default <span id="d_thr"></span>)</small></label>
      <input type="number" id="thr" step="0.05" min="-5" max="-0.05" required></div>
    <div class="row"><label>Bar OFF above<small>m/s&sup2; (default <span id="d_upper"></span>)</small></label>
      <input type="number" id="upper" step="0.05" min="-5" max="0" required></div>
    <div class="row"><label>Loop time<small>ms (default <span id="d_loop"></span>)</small></label>
      <input type="number" id="loop" step="10" min="20" max="500" required></div>
    <div class="row"><label>Brake input level<small>mV at GP7 counted as ON (default <span id="d_mv"></span>)</small></label>
      <input type="number" id="mv" step="50" min="300" max="3000" required></div>
    <div class="row"><label>Beeper<small>beep when the bar comes on from slowing</small></label>
      <input type="checkbox" id="beep"></div>
    <div class="btns" style="margin-top:10px">
      <button type="submit" class="primary">Save</button>
      <button type="button" onclick="restoreDefaults()">Restore defaults</button>
    </div>
    <div class="msg" id="smsg"></div>
  </form>
</div>

<!-- Network -->
<div class="card">
  <h2>Network</h2>
  <div class="stats" style="margin-top:0">
    <span>Hotspot: <b>Brakelight</b> (<b id="apn">0</b> connected)</span>
    <span>Home Wi-Fi: <b id="sta">not set</b></span>
  </div>
  <div class="btns" style="margin-top:10px">
    <button onclick="openNet()">Change network</button>
    <button onclick="forgetNet()">Forget network</button>
  </div>
  <div id="netpanel" class="hidden">
    <div class="row"><label>Network</label></div>
    <select id="ssid"><option>Scanning...</option></select>
    <div class="row"><label>Password</label></div>
    <input type="password" id="pass" autocomplete="off">
    <div class="btns" style="margin-top:10px">
      <button class="primary" onclick="joinNet()">Join</button>
      <button onclick="closeNet()">Cancel</button>
    </div>
    <div class="msg" id="nmsg"></div>
  </div>
</div>

<!-- Braking events -->
<div class="card">
  <h2>Recent braking events</h2>
  <table><thead><tr><th>When</th><th>Cause</th><th>mph</th><th>Peak</th><th>Length</th></tr></thead>
  <tbody id="evbody"><tr><td colspan="5" class="unit">None yet</td></tr></tbody></table>
</div>

<!-- CAN monitor -->
<div class="card" id="cancard">
  <h2>CAN monitor</h2>
  <div id="canoff" class="unit">Off. Turn on with the CAN monitor button above.</div>
  <div id="canon" class="hidden">
    <div class="stats" style="margin-top:0;margin-bottom:8px"><span>IDs seen: <b id="ncan">0</b></span><span>Total frames: <b id="frames">0</b></span><span id="canfull" class="hidden"><b>table full (128)</b></span></div>
    <table><thead><tr><th>ID</th><th>Rate/s</th><th>Count</th><th>Data</th></tr></thead><tbody id="canbody"></tbody></table>
  </div>
</div>

</main>
<script>
const $ = id => document.getElementById(id);
let mon = false, defaults = {}, saved = {}, canPrev = {}, canPrevT = 0;

async function post(url, data) {
  const opt = { method: 'POST' };
  if (data) opt.body = new URLSearchParams(data);
  const r = await fetch(url, opt);
  return r.json();
}
function box(id, on) { $(id).className = 'box ' + (on ? 'on' : 'off'); }
function sgn(v, d) { return (v >= 0 ? '+' : '') + v.toFixed(d); }
function ago(ms) {
  const s = Math.round(ms / 1000);
  if (s < 60) return s + ' s ago';
  if (s < 3600) return Math.floor(s / 60) + ' min ago';
  return Math.floor(s / 3600) + ' h ago';
}

// ---------- live readings (about 4 times a second) ----------
async function live() {
  try {
    const j = await (await fetch('/live')).json();
    $('mph').textContent = j.mph.toFixed(1);
    $('acc').textContent = sgn(j.acc, 2);
    box('real', j.real); box('bar', j.bar);
    $('rx').textContent = j.rx;
    $('age').textContent = j.age < 0 ? 'never' : (j.age < 1000 ? j.age + ' ms' : (j.age / 1000).toFixed(1) + ' s');
    $('peak').textContent = j.peak.toFixed(2);
    $('can').textContent = j.can ? 'OK' : 'FAILED';
    $('apn').textContent = j.apn;
    $('sta').textContent = j.ssid ? (j.sta ? j.ssid + ' (' + j.ip + ')' : j.ssid + ' (not in range)') : 'not set';
    $('ver').textContent = 'v' + j.ver;
    $('frames').textContent = j.frames;
    if (j.mon !== mon) { mon = j.mon; showMon(); }
    $('conn').className = 'ok';
  } catch (e) { $('conn').className = 'bad'; }
  setTimeout(live, 250);
}

// ---------- settings ----------
const fields = ['thr', 'upper', 'loop', 'mv'];
async function loadSettings() {
  const j = await (await fetch('/settings')).json();
  defaults = j.def; saved = j;
  fields.forEach(f => { $(f).value = j[f]; $('d_' + f).textContent = j.def[f]; });
  $('beep').checked = j.beep;
  markChanged();
}
function markChanged() {
  fields.forEach(f => $(f).classList.toggle('changed', parseFloat($(f).value) != defaults[f]));
  $('beep').classList.toggle('changed', $('beep').checked != defaults.beep);
}
fields.forEach(f => $(f).addEventListener('input', markChanged));
$('beep').addEventListener('change', markChanged);

function msg(id, text, ok) { $(id).textContent = text; $(id).className = 'msg ' + (ok ? 'ok' : 'err'); }
async function saveSettings(e) {
  e.preventDefault();
  const data = {}; fields.forEach(f => data[f] = $(f).value); data.beep = $('beep').checked ? 1 : 0;
  try {
    const j = await post('/settings', data);
    if (j.ok) { msg('smsg', 'Saved', true); loadSettings(); } else msg('smsg', j.err, false);
  } catch (e) { msg('smsg', 'Could not reach the Brakelight', false); }
}
async function restoreDefaults() {
  if (!confirm('Restore all settings to the defaults?')) return;
  await post('/defaults'); msg('smsg', 'Defaults restored', true); loadSettings();
}

// ---------- network ----------
let scanTimer = null;
function openNet() { $('netpanel').classList.remove('hidden'); $('nmsg').textContent = ''; $('ssid').innerHTML = '<option>Scanning...</option>'; scan(); }
function closeNet() { $('netpanel').classList.add('hidden'); clearTimeout(scanTimer); }
async function scan() {
  try {
    const j = await (await fetch('/scan')).json();
    if (j.status !== 'done') { scanTimer = setTimeout(scan, 1000); return; }
    j.nets.sort((a, b) => b.rssi - a.rssi);
    $('ssid').innerHTML = j.nets.length ? j.nets.map(n => {
      const o = document.createElement('option'); o.value = n.ssid; o.textContent = n.ssid + '  (' + n.rssi + ' dBm)'; return o.outerHTML;
    }).join('') : '<option value="">No networks found</option>';
  } catch (e) { scanTimer = setTimeout(scan, 1500); }
}
async function joinNet() {
  const ssid = $('ssid').value;
  if (!ssid) { msg('nmsg', 'Choose a network', false); return; }
  const j = await post('/wifi', { ssid: ssid, pass: $('pass').value });
  if (j.ok) { msg('nmsg', 'Saved. Joining ' + ssid + '... (shown above when connected)', true); $('pass').value = ''; setTimeout(closeNet, 3000); }
  else msg('nmsg', j.err, false);
}
async function forgetNet() {
  if (!confirm('Forget the home Wi-Fi network?')) return;
  await post('/wifi/forget');
}

// ---------- braking events (every 2 s) ----------
async function events() {
  try {
    const j = await (await fetch('/events')).json();
    $('evbody').innerHTML = j.ev.length ? j.ev.map(e =>
      '<tr><td>' + ago(j.now - e.t) + '</td><td>' + e.src + '</td><td>' + e.mph.toFixed(1) + '</td><td>' + e.pk.toFixed(2) +
      '</td><td>' + (e.open ? 'on now' : (e.dur / 1000).toFixed(1) + ' s') + '</td></tr>').join('')
      : '<tr><td colspan="5" class="unit">None yet</td></tr>';
  } catch (e) {}
  setTimeout(events, 2000);
}

// ---------- CAN monitor (every 1 s while on) ----------
function showMon() {
  $('monbtn').textContent = 'CAN monitor: ' + (mon ? 'ON' : 'OFF');
  $('monbtn').classList.toggle('on', mon);
  $('canoff').classList.toggle('hidden', mon);
  $('canon').classList.toggle('hidden', !mon);
  if (mon) { canPrev = {}; canPrevT = 0; }
}
async function toggleMon() { const j = await post('/canmon', { on: mon ? 0 : 1 }); mon = j.on; showMon(); }
async function can() {
  if (mon) {
    try {
      const j = await (await fetch('/can')).json();
      const dt = canPrevT ? (j.now - canPrevT) / 1000 : 0;
      j.ids.sort((a, b) => parseInt(a.id, 16) - parseInt(b.id, 16));
      $('canbody').innerHTML = j.ids.map(e => {
        const p = canPrev[e.id]; const rate = (p !== undefined && dt > 0) ? ((e.n - p) / dt).toFixed(0) : '';
        const stale = e.age > 2000 ? ' style="opacity:.45"' : '';
        return '<tr' + stale + '><td class="mono">' + e.id + '</td><td>' + rate + '</td><td>' + e.n + '</td><td class="mono">' + e.d + '</td></tr>';
      }).join('');
      canPrev = {}; j.ids.forEach(e => canPrev[e.id] = e.n); canPrevT = j.now;
      $('ncan').textContent = j.ids.length;
      $('canfull').classList.toggle('hidden', !j.full);
    } catch (e) {}
  }
  setTimeout(can, 1000);
}

loadSettings(); live(); events(); can();
</script>
</body></html>
)rawliteral";
