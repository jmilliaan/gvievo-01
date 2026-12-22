// Shared helpers: JSON requests, a log line, the 2 Hz state poll every page uses,
// the telemetry rail, tile rendering, and the asynchronous-operation helper
// (unified plan §6.2: accepted != completed).
const $ = id => document.getElementById(id);  // the one copy: page scripts load after this file
// "42 s", "3 min", "1.5 h"; with a suffix, "42 s ago"
function ago(s, suffix = '') {
  const t = s < 60 ? `${Math.round(s)} s` : s < 3600 ? `${Math.round(s / 60)} min` : `${(s / 3600).toFixed(1)} h`;
  return suffix ? `${t} ${suffix}` : t;
}
// Run fn now, then again `ms` after each run settles. A throw or a rejected request never
// stops the loop (one dropped request used to end some pages' polling for good).
// visibleOnly: skip runs while the tab is hidden. onError(e): show the failure.
function every(ms, fn, { visibleOnly = false, onError = null } = {}) {
  async function tick() {
    try {
      if (!(visibleOnly && document.hidden)) await fn();
    } catch (e) {
      if (onError) { try { onError(e); } catch (_) { /* a broken handler must not stop the loop */ } }
    }
    setTimeout(tick, ms);
  }
  tick();
}
const REQUEST_TIMEOUT_MS = 8000;  // a hung request must not hang a page (Q11); it rejects like a network error
async function request(path, method, body) {
  const ctl = typeof AbortController === 'function' ? new AbortController() : null;
  const timer = ctl ? setTimeout(() => ctl.abort(), REQUEST_TIMEOUT_MS) : null;
  let r;
  try {
    r = await fetch(path, { method, headers: { 'Content-Type': 'application/json' },
                            body: body === undefined ? undefined : JSON.stringify(body), signal: ctl ? ctl.signal : undefined });
  } finally { if (timer) clearTimeout(timer); }
  let data = null;
  try { data = await r.json(); } catch (e) { data = { ok: false, message: r.statusText }; }
  if (!r.ok && data && data.message) log(data.message, 'bad');
  return { status: r.status, data };
}
// Every value from the robot, a saved file or an operator note goes into innerHTML only
// through esc(): map ids, survey notes and event text are data, not markup (R30).
const esc = v => String(v ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const api = (path, body) => request(path, 'POST', body || {});
const apiGet = (path) => request(path, 'GET');
function log(msg, cls) {
  const el = document.getElementById('log');
  const t = new Date().toLocaleTimeString();
  el.textContent = `${t}  ${msg}\n` + el.textContent.split('\n').slice(0, 60).join('\n');
}
// POST and report the server's answer: to the log (after `prefix`) and, given `msgEl`, in that
// element, marked bad unless the server said ok (data.ok when it says, else HTTP 200).
// Returns {status, data}, or null when nothing answered (`noResponse` says what that means).
// 202 operations go through operation() instead.
async function act(path, body, { msgEl = null, noResponse = 'no response', prefix = '' } = {}) {
  const el = typeof msgEl === 'string' ? document.getElementById(msgEl) : msgEl;
  let r;
  try { r = await api(path, body); } catch (e) {
    if (el) { el.textContent = noResponse; el.classList.add('bad'); } else log(noResponse, 'bad');
    return null;
  }
  const ok = r.data.ok ?? r.status === 200;
  if (el) { el.textContent = r.data.message || ''; el.classList.toggle('bad', !ok); }
  log(prefix + (r.data.message || `refused (${r.status})`), ok ? '' : 'bad');
  return r;
}
// Number formatting: fixed decimals, tabular in CSS; "–" for anything missing or nonfinite.
const num = (v, dp) => (typeof v === 'number' && isFinite(v)) ? v.toFixed(dp) : '–';
const yesno = v => v === undefined || v === null ? '–' : (v ? 'YES' : 'NO');

function pill(id, text, cls) { const e = document.getElementById(id); if (!e) return; e.textContent = text; e.className = 'pill ' + (cls || ''); }
// One telemetry tile: <div class="tel"><span>label</span><b>value</b><i>note</i></div>.
function tile(id, value, note, level, stale) {
  const e = typeof id === 'string' ? document.getElementById(id) : id; if (!e) return;
  e.querySelector('b').textContent = value;
  e.querySelector('i').textContent = note || '—';
  e.classList.toggle('warn', level === 'warn');
  e.classList.toggle('bad', level === 'bad');
  e.classList.toggle('stale', !!stale);
}
// A row of tiles into a container: rows = [[label, value, unit, level, extraClass], ...].
function tiles(container, rows) {
  const e = typeof container === 'string' ? document.getElementById(container) : container; if (!e) return;
  e.innerHTML = rows.map(([label, value, unit, level, extra]) =>
    `<div class="tel ${level || ''} ${extra || ''}"><span>${esc(label)}</span><b>${esc(value)}</b><i>${esc(unit || '—')}</i></div>`).join('');
}

const stateListeners = [];
function onState(fn) { stateListeners.push(fn); }
let lastState = null;
const MODE_LEVEL = { STARTING: 'warn', TRANSITIONING: 'warn', FAULT: 'bad', STOPPING: 'bad' };
const LOC_LEVEL = { CHECKING: 'warn', LOST: 'bad' };
const LINE_LEVEL = { IDLE: '', ARMED: 'warn', RUNNING: 'ok', HOLD: 'warn', DONE: '', FAULT: 'bad' };
// Panel / drives / mux samples older than this are not current: alarms.FRESH_S, rendered by base.html.
const FRESH_S = Number(document.documentElement.dataset.freshS) || 0.5;
// The selector as the panel image says it: '–' none, STALE, INVALID, else AUTO / MANUAL.
function panelVerdict(p) {
  if (!p) return '–';
  if (p.age_s > FRESH_S) return 'STALE';
  if (!p.valid) return 'INVALID';
  return p.mode_auto ? 'AUTO' : 'MANUAL';
}
// [value, note, level] of the command-source tile, from the mux state.
const sourceTile = mx => [mx ? mx.source : '–', mx ? (mx.inhibited ? 'inhibited' : '—') : 'no mux state', mx && mx.inhibited ? 'warn' : ''];

function rail(st) {
  const m = st.mode;
  tile('tel-mode', m ? m.mode_name : '–', m ? (m.phase || '—') : 'no supervisor', m ? MODE_LEVEL[m.mode_name] : 'bad');
  const p = st.panel, pv = panelVerdict(p);
  if (!p) tile('tel-selector', pv, 'no panel image', 'bad');
  else if (pv === 'STALE') tile('tel-selector', pv, `${num(p.age_s, 1)} s old`, 'bad');
  else tile('tel-selector', pv, `${num(p.age_s, 2)} s`, pv === 'INVALID' ? 'bad' : undefined);
  const d = st.drives;
  if (!d) tile('tel-drives', '–', 'no drive status', 'bad');
  else if (d.age_s > FRESH_S) tile('tel-drives', 'STALE', `${num(d.age_s, 1)} s old`, 'bad');
  // both drives in the same state is the normal case: say it once, the rail row is one line
  // off in standby is normal (powered on demand, 2026-10-08): say why instead of the statuswords
  else tile('tel-drives', d.operational ? 'ARMED' : 'OFF', (!d.operational && d.link === 'standby' && d.power_reason) ? d.power_reason : (d.left === d.right ? (d.left || '?') : `${d.left || '?'} · ${d.right || '?'}`), d.operational ? '' : 'warn');
  const mx = st.mux, mxStale = !mx || mx.age_s > FRESH_S;
  tile('tel-source', ...sourceTile(mx), mxStale);
  // Scanner fields as the mux applies them: protective stops AUTO, warning 1 x0.5, warning 2 a deceleration stop (factor 0).
  if (!mx) tile('tel-field', '–', 'no mux state', 'bad');
  else if (!mx.field_fresh) tile('tel-field', 'NO DATA', 'auto held at zero', 'bad', mxStale);
  else if (!mx.protective_clear) tile('tel-field', 'PROTECT', 'protective field: auto stopped', 'bad', mxStale);
  else if (mx.warning_level === 3) tile('tel-field', 'REAR', 'rear lidar: auto stopped', 'warn', mxStale);
  else if (mx.warning_active) tile('tel-field', `WARNING ${mx.warning_level || ''}`.trim(), (mx.speed_scale < 0.01 ? 'auto stopped' : `auto speed x${num(mx.speed_scale, 2)}`), 'warn', mxStale);
  else tile('tel-field', 'CLEAR', 'fields clear', '', mxStale);
  tile('tel-wheels', mx ? `${num(mx.left_mps, 2)} / ${num(mx.right_mps, 2)}` : '–', 'm/s · L / R', '', mxStale);
  const l = st.localization;
  tile('tel-loc', l ? l.state_name : '–', st.localization_stale ? 'stale (replaced layer)' : (l ? '—' : 'no layer'),
       l ? LOC_LEVEL[l.state_name] : '', st.localization_stale);
  // The tape follower's run (2026-10-29; was the trackless executor, which the web no longer starts).
  const ln = st.line;
  tile('tel-run', ln ? (ln.state_name || '–') : '–', ln ? (ln.hold_cause || ln.mission || '—') : 'no tape layer',
       ln ? (LINE_LEVEL[ln.state_name] || '') : '');
  tile('tel-gen', m ? String(m.generation) : '–', st.lease ? 'lease' : 'no lease', st.lease ? '' : 'warn');
}
// Header chips beside NET: drive supply voltage and IPC CPU temperature (both <10 s old).
// The temperature chip also counts thermal throttling (WP-P11): "· N/min" while the package
// throttled since the last 5 s read. Report only: the throttle count never colours the chip.
function throttleText(th) {
  return th && typeof th.per_min === 'number' && th.per_min >= 0.5 ? ` · ${num(th.per_min, 0)}/min` : '';
}
function throttleTitle(th) {
  if (!th) return '';
  const rate = typeof th.per_min === 'number' ? `${num(th.per_min, 0)}/min now` : 'rate after the next read';
  const ms = typeof th.total_ms === 'number' ? `, ${num(th.total_ms / 1000, 1)} s in all` : '';
  const clamp = th.clamp ? ` · idle injection ${th.clamp} %` : '';
  return `\nThrottled ${th.count} times since boot${ms} (${rate})${clamp}`;
}
// Supply chip class (WP-P7, 2026-11-16): bad at or below trip_low (new runs refused), warn at or
// below warn_low or at or above warn_high. The limits come with drive_supply; without them, no class.
function supplyLevel(s, vals) {
  if (!vals.length) return '';
  const lo = Math.min(...vals), hi = Math.max(...vals), n = k => typeof s[k] === 'number';
  if (n('trip_low') && lo <= s.trip_low) return ' bad';
  if ((n('warn_low') && lo <= s.warn_low) || (n('warn_high') && hi >= s.warn_high)) return ' warn';
  return '';
}
function headerChips(st) {
  const sv = document.getElementById('supply'), tc = document.getElementById('ipc-temp');
  const s = st.drive_supply;
  if (sv) {
    const vals = s ? ['left', 'right'].map(k => s[k]).filter(v => typeof v === 'number') : [];
    const stale = !s || s.age_s > 10;
    sv.textContent = vals.length && !stale ? `${num(Math.min(...vals), 1)} V` : '– V';
    sv.title = s ? `Drive main supply: left ${num(s.left, 1)} V · right ${num(s.right, 1)} V (${num(s.age_s, 0)} s ago)` : 'Drive main supply: no report';
    if (s && typeof s.trip_low === 'number') sv.title += `\nNew runs are refused at ${num(s.trip_low, 1)} V or below`;
    sv.className = 'chip' + (stale ? ' stale' : supplyLevel(s, vals));
  }
  if (tc) {
    const t = st.ipc_temp;
    const th = st.ipc_throttle;
    tc.textContent = (t ? `${num(t.package_c, 0)} °C` : '– °C') + throttleText(th);
    tc.title = (t ? `IPC CPU: package ${num(t.package_c, 0)} °C, hottest core ${num(t.core_max_c, 0)} °C`
      : 'IPC CPU temperature unavailable') + throttleTitle(th);
    tc.className = 'chip' + (t && t.package_c >= 85 ? ' bad' : t && t.package_c >= 75 ? ' warn' : '');
  }
}
function railStale(on) { const e = document.getElementById('telemetry'); if (e) e.classList.toggle('stale', on); }

// One alarms poll for every page (amr_web/alarms.py decides; nothing is re-derived
// client-side). Pages register with onAlarms(); the rail always shows the top row.
// Alarm level -> row class, and one standing-alarm row (Home and Alarms render the same).
const LV = { info: 'lv-info', warn: 'lv-warn', error: 'lv-error' };
function alarmRow(a, detailHtml) {
  return `<div class="al-row standing ${LV[a.level]}"><span class="al-lv">${esc(a.level)}</span>` +
    `<span class="al-msg"><span class="al-what">${esc(a.title)}</span>${esc(a.action)}` +
    `<i class="al-detail">${detailHtml}</i></span></div>`;
}
const alarmListeners = [];
function onAlarms(fn) { alarmListeners.push(fn); }
async function pollAlarms() {
  try {
    const { status, data } = await apiGet('/api/alarms');
    if (status === 200) {
      const top = (data.alarms || [])[0];
      const el = document.getElementById('rail-alarm');
      if (el) {
        el.hidden = !top;
        if (top) {
          el.className = 'rail-alarm ' + (top.level === 'error' ? 'bad' : top.level === 'warn' ? 'warn' : '');
          el.innerHTML = `<b>${esc(top.title)}</b><i>${esc(top.action)}</i>`;
        }
      }
      alarmListeners.forEach(fn => fn(data));
    }
  } catch (e) { /* the state poll already reports the disconnection */ }
}
every(1000, pollAlarms);

// Emergency banner (base.html, emergency-suite plan Part B E6): /api/state carries it already
// decided (alarms.banner); this only draws it. The pages read the same object for their own
// greyed controls (lastState.banner). --emg-h is the banner's height, taken off the Manual
// pad's square so the pad stays above the fold at 1280x720 (amr.css .manual .pad). Home has no
// banner element: its status tile shows the same (alarms.home_tile kind emergency).
const mmss = s => { const t = Math.max(0, Math.floor(+s || 0)); return `${String(Math.floor(t / 60)).padStart(2, '0')}:${String(t % 60).padStart(2, '0')}`; };
function emgLayout() {
  const el = document.getElementById('emg-banner'), on = !!el && !el.hidden;
  document.documentElement.classList.toggle('emg', on);
  document.documentElement.style.setProperty('--emg-h', on ? `${el.offsetHeight}px` : '0px');
}
function emgBanner(b) {
  const el = document.getElementById('emg-banner');
  if (!el) return;
  el.hidden = !b;
  if (b) {
    el.classList.toggle('failed', !!b.failed);
    document.getElementById('emg-title').textContent = b.title;
    document.getElementById('emg-since').textContent = mmss(b.since_s);
    document.getElementById('emg-note').textContent = b.note || '';
    document.getElementById('emg-steps').innerHTML = (b.steps || []).map(s =>
      `<li class="${s.done ? 'done' : ''}${s.now ? ' now' : ''}">${esc(s.text)}</li>`).join('');
    const f = document.getElementById('emg-fail');
    f.hidden = !b.failed; f.textContent = b.failed_text || '';
  }
  emgLayout();
}
emgLayout();
window.addEventListener('resize', emgLayout);

async function poll() {
  try {
    const { status, data } = await apiGet('/api/state');
    if (status === 200) {
      lastState = data;
      emgBanner(data.banner || null);
      pill('pill-link', 'connected', 'ok');
      railStale(false);
      rail(data);
      headerChips(data);
      stateListeners.forEach(fn => fn(data));
    } else { pill('pill-link', 'error ' + status, 'bad'); railStale(true); }
  } catch (e) { pill('pill-link', 'disconnected', 'bad'); railStale(true); }
}
every(500, poll);

// Wi-Fi header readout: a comfort indicator for whoever holds the tablet, not an authority.
async function pollWifi(el, txt) {
  let w = null;
  try { const { status, data } = await apiGet('/api/wifi'); if (status === 200) w = data; } catch (e) { /* offline */ }
  const bars = w ? w.bars : 0;
  el.querySelectorAll('.bars b').forEach((b, i) => b.classList.toggle('on', i < bars));
  el.className = 'wifi ' + (!w || !w.connected ? 'bad' : bars >= 3 ? 'ok' : bars >= 2 ? '' : 'warn');
  txt.textContent = !w ? '–' : !w.connected ? `${w.iface} no link` : `${w.ssid || w.iface} ${Math.round(w.dbm)} dBm`;
}
{
  const el = document.getElementById('wifi'), txt = document.getElementById('wifi-text');
  if (el) every(2000, () => pollWifi(el, txt));
}

// Internet as the ROBOT sees it (the server probes; the tablet's own link says nothing about
// it). 0.25 Hz: the server caches its probe for 4 s anyway. Informational only.
async function pollNet(el) {
  let n = null;
  try { const { status, data } = await apiGet('/api/internet'); if (status === 200) n = data; } catch (e) { /* offline */ }
  el.className = 'net ' + (!n || n.online == null ? '' : n.online ? 'ok' : 'bad');
  el.title = !n ? 'Internet: robot not reachable'
    : n.online == null ? 'Internet: checking…'
    : n.online ? `Internet: online (${n.via}, ${n.rtt_ms} ms) - rechecked every 4 s` : 'Internet: offline - rechecked every 4 s';
}
{
  const el = document.getElementById('net');
  if (el) every(4000, () => pollNet(el));
}

// Submit an asynchronous supervisor operation and follow it to a terminal status.
// A refresh/reconnect recovers progress through /api/operations/<id>; nothing is resubmitted.
// onDone is called EXACTLY once on every path - success, refusal, network failure, timeout -
// so a page's busy state always unwinds (review Q11). A request that never got a response
// may still have executed on the robot; it is not resubmitted, the outcome is "unknown".
async function operation(path, body, onDone) {
  const rid = (crypto.randomUUID ? crypto.randomUUID() : String(Date.now()));
  let status, data;
  try { ({ status, data } = await api(path, Object.assign({ request_id: rid }, body || {}))); }
  catch (e) { log(`${path}: no response (outcome unknown; check the state before retrying)`, 'bad'); if (onDone) onDone(null); return null; }
  if (status !== 202) { log(data.message || `refused (${status})`, 'bad'); if (onDone) onDone(null); return null; }
  log(`accepted: ${data.message} (operation ${data.operation_id})`);
  return followOperation(data.operation_id, onDone);
}
async function followOperation(id, onDone) {
  const deadline = Date.now() + 300000;
  let gap = 500;
  while (Date.now() < deadline) {
    await new Promise(r => setTimeout(r, gap));
    let status, data;
    try { ({ status, data } = await apiGet(`/api/operations/${id}`)); }
    catch (e) { gap = Math.min(gap * 2, 4000); continue; }  // offline: back off, keep following the same id
    gap = 500;
    if (status !== 200) continue;
    if (data.status_name !== 'PENDING') {
      log(`operation ${id}: ${data.status_name}${data.message ? ' — ' + data.message : ''}`, data.status_name === 'SUCCEEDED' ? '' : 'bad');
      if (onDone) onDone(data);
      return data;
    }
    if (data.phase) tile('tel-mode', '…', data.phase, 'warn');
  }
  log(`operation ${id}: still pending after 5 min (outcome unknown)`, 'bad');
  if (onDone) onDone(null);
  return null;
}

// Page error boundary (plan phase 3.4): a bug in a page script used to leave buttons
// silently dead. Now it says so, keeps the rail polling, and gives the operator a
// reference to read out. Reported to the server so it lands in the event log too.
(function () {
  let reported = false;
  function show(what) {
    const el = document.getElementById('page-error');
    if (!el) return;
    el.hidden = false;
    el.textContent = `Page error — reload this page. (${what})`;
    if (!reported) {
      reported = true;  // one report per page load: a loop of errors must not flood the log
      try { api('/api/page-error', { where: location.pathname, what: String(what).slice(0, 300) }); } catch (e) { /* offline */ }
    }
  }
  window.addEventListener('error', e => show(e.message || 'script error'));
  window.addEventListener('unhandledrejection', e => show((e.reason && e.reason.message) || 'request failed'));
})();

// Role switch (amr_web/role.py): operator <-> engineer. The PIN is typed here and
// checked on the server; it is a mistake guard, not security.
(function () {
  const btn = document.getElementById('role-btn');
  if (!btn) return;
  btn.onclick = async () => {
    if (btn.dataset.role === 'engineer') {
      await api('/api/role', { role: 'operator' });
      location.href = '/home';
      return;
    }
    openPinPad();
  };

  // On-page keypad, not a browser prompt: the kiosk has no on-screen keyboard.
  const pad = document.getElementById('pin-pad');
  const dots = document.getElementById('pin-dots');
  const msg = document.getElementById('pin-msg');
  const MAX = 8;
  let pin = '';
  let busy = false;
  const draw = () => { dots.textContent = pin ? '●'.repeat(pin.length) : '–'; };
  function openPinPad() {
    pin = ''; msg.textContent = ''; draw();
    pad.showModal();
  }
  async function submit() {
    if (!pin || busy) return;
    busy = true;
    const { status, data } = await api('/api/role', { role: 'engineer', pin });
    busy = false;
    if (status === 200) { pad.close(); location.href = '/home'; return; }
    pin = ''; draw();
    msg.textContent = (data && data.message) || 'wrong PIN';
  }
  function key(k) {
    if (k === 'cancel') { pad.close(); return; }
    if (k === 'ok') { submit(); return; }
    if (k === 'back') pin = pin.slice(0, -1);
    else if (/^[0-9]$/.test(k) && pin.length < MAX) pin += k;
    msg.textContent = ''; draw();
  }
  pad.addEventListener('click', e => {
    const b = e.target.closest('button[data-k]');
    if (b) key(b.dataset.k);
  });
  pad.addEventListener('keydown', e => {
    if (/^[0-9]$/.test(e.key)) key(e.key);
    else if (e.key === 'Backspace') key('back');
    else if (e.key === 'Enter') key('ok');
    else return;                       // Escape: the dialog's own cancel
    e.preventDefault();
  });
})();

// Display size knob (amr.css "one layout, three sizes"): s -> m -> l -> s. Stored per
// device; base.html applies the stored value before first paint. The canvases size
// themselves from their box, so a resize event makes them follow the new scale.
(function () {
  const btn = document.getElementById('ui-size');
  if (!btn) return;
  const NEXT = { s: 'm', m: 'l', l: 's' };
  const show = () => { btn.textContent = { s: 'Aa', m: 'Aa+', l: 'Aa++' }[document.documentElement.dataset.ui] || 'Aa'; };
  btn.onclick = () => {
    const u = NEXT[document.documentElement.dataset.ui] || 's';
    document.documentElement.dataset.ui = u;
    try { localStorage.setItem('amr.ui', u); } catch (e) { /* storage blocked: this page only */ }
    show();
    window.dispatchEvent(new Event('resize'));
  };
  show();
})();

// Reload (↻): the touch panel has no keyboard and no browser toolbar. Like Ctrl+Shift+R:
// re-download this page's CSS and JS into the cache first, so a software update shows.
(function () {
  const btn = document.getElementById('reload-btn');
  if (!btn) return;
  btn.onclick = async () => {
    btn.disabled = true;
    const urls = [...document.querySelectorAll('link[rel="stylesheet"][href], script[src]')].map(e => e.href || e.src);
    await Promise.allSettled(urls.map(u => fetch(u, { cache: 'reload' })));
    location.reload();
  };
})();

// In-page tabs: <div class="tabs" id=X><button class="tab" data-tab="a">…</button></div>
// followed by sibling <div class="tabpane" data-tab="a"> panes. Presentation only.
function tabs(id) {
  const bar = document.getElementById(id); if (!bar) return;
  const panes = [...bar.parentElement.querySelectorAll('.tabpane')];
  const pick = name => {
    bar.querySelectorAll('.tab').forEach(b => b.classList.toggle('on', b.dataset.tab === name));
    panes.forEach(p => { p.hidden = p.dataset.tab !== name; });
  };
  bar.querySelectorAll('.tab').forEach(b => { b.onclick = () => pick(b.dataset.tab); });
  const on = bar.querySelector('.tab.on') || bar.querySelector('.tab');
  if (on) pick(on.dataset.tab);
}
