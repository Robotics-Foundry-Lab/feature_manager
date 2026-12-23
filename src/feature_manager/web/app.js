'use strict';

// Exit codes of a regular `docker stop` (SIGTERM / SIGKILL after timeout) are not failures
const CLEAN_EXIT = new Set([0, 130, 137, 143]);
const MAX_LOG_LINES = 2000;

const state = {
  features: [],          // config from /api/features, in display order
  byId: {},
  status: {},            // feature id -> live status
  clockOffset: 0,        // server time - browser time, seconds
  drafts: {},            // feature id -> {option key: value} edited but not applied
  cards: {},             // feature id -> card elements
  logs: {},              // feature id -> {source, startedAt}
  viewerConfig: {},      // `viewer` section of features.yml
  navigation: null,      // goal state from the feature manager, null without ROS
  terminal: false,       // the server offers shells (Terminal tab)
  cameraTilt: null,      // status of the camera_tilt node, null before its first message
  tiltError: '',         // why the last press of its button was refused
  reconstruction: false, // the server has the 3D scan folders (3D Scans tab)
  filter: 'all',         // feature filter: all | running | stopped | issues
  search: '',
};

let viewer = null;       // MapViewer, loaded on first visit of the 3D tab
let detection = null;    // DetectionView, loaded on first visit of the Detection tab
let terminal = null;     // TerminalView, loaded on first visit of the Terminal tab
let scans = null;        // ScansView, loaded on first visit of the 3D Scans tab
let terminalTarget = null; // feature to open a shell in, from a card's Shell button
const DETECTION_FEATURE = 'object_detection';
const TILT_FEATURE = 'transformations'; // its card has the camera tilt with the IMU button
const TABS = ['features', 'map', 'scans', 'detection', 'terminal'];

const $ = (root, sel) => root.querySelector(sel);

// ---------------------------------------------------------------- formatting

function formatDuration(seconds) {
  if (seconds == null || seconds < 0) return '–';
  const d = Math.floor(seconds / 86400);
  const h = Math.floor((seconds % 86400) / 3600);
  const m = Math.floor((seconds % 3600) / 60);
  const s = Math.floor(seconds % 60);
  if (d) return `${d}d ${h}h`;
  if (h) return `${h}h ${m}m`;
  if (m) return `${m}m ${s}s`;
  return `${s}s`;
}

function formatBytes(bytes) {
  if (bytes == null) return '–';
  const units = ['B', 'KB', 'MB', 'GB'];
  let i = 0;
  while (bytes >= 1024 && i < units.length - 1) { bytes /= 1024; i++; }
  return `${bytes.toFixed(bytes < 10 && i ? 1 : 0)} ${units[i]}`;
}

function nowServer() { return Date.now() / 1000 + state.clockOffset; }

// ---------------------------------------------------------------- state helpers

// The values the controls show when the user hasn't edited them: what the container actually
// runs with (also kept by a stopped container), otherwise the configured defaults.
function baseline(feature) {
  const active = (state.status[feature.id] || {}).active_options || {};
  const out = {};
  for (const opt of feature.options) out[opt.key] = opt.key in active ? active[opt.key] : opt.default;
  return out;
}

function currentOptions(feature) {
  return { ...baseline(feature), ...(state.drafts[feature.id] || {}) };
}

// visible_if in features.yml: e.g. the YOLOv8 model only while Detector is yolov8
function optionVisible(opt, options) {
  return Object.entries(opt.visible_if || {}).every(([key, values]) => values.includes(options[key]));
}

function dirtyKeys(feature) {
  const base = baseline(feature);
  const draft = state.drafts[feature.id] || {};
  return Object.keys(draft).filter((k) => draft[k] !== base[k]);
}

function describeState(st) {
  if (!st) return { text: '–', tone: 'idle' };
  if (st.pending) return { text: `${st.pending}…`, tone: 'warn' };
  if (st.state === 'running') {
    if (st.health === 'unhealthy') return { text: 'unhealthy', tone: 'bad' };
    if (st.health === 'starting') return { text: 'starting…', tone: 'warn' };
    return { text: 'running', tone: 'ok' };
  }
  if (st.state === 'restarting') return { text: 'restarting…', tone: 'warn' };
  if (st.state === 'exited' && st.exit_code != null && !CLEAN_EXIT.has(st.exit_code)) {
    return { text: `crashed (exit ${st.exit_code})`, tone: 'bad' };
  }
  if (st.state === 'not created') return { text: 'not created', tone: 'idle' };
  if (st.state === 'unknown') return { text: 'docker unreachable', tone: 'bad' };
  return { text: 'stopped', tone: 'idle' };
}

// ---------------------------------------------------------------- rendering

function buildOption(feature, opt, card) {
  const wrap = document.createElement('div');
  wrap.className = 'option';
  wrap.dataset.key = opt.key;

  const row = document.createElement('div');
  row.className = 'option-row';
  const label = document.createElement('label');
  label.className = 'option-label';
  label.textContent = opt.label;
  const inputId = `opt-${feature.id}-${opt.key}`;
  label.htmlFor = inputId;
  row.append(label);

  const desc = document.createElement('p');
  desc.className = 'option-desc';

  let input;
  if (opt.type === 'bool') {
    const sw = document.createElement('span');
    sw.className = 'switch';
    input = document.createElement('input');
    input.type = 'checkbox';
    input.setAttribute('role', 'switch');
    const track = document.createElement('span');
    track.className = 'track';
    sw.append(input, track);
    row.append(sw);
    desc.textContent = opt.description;
    input.addEventListener('change', () => setDraft(feature, opt.key, input.checked));
  } else {
    input = document.createElement('select');
    for (const choice of opt.choices) {
      const o = document.createElement('option');
      o.value = choice.value;
      o.textContent = choice.value;
      input.append(o);
    }
    row.append(input);
    input.addEventListener('change', () => setDraft(feature, opt.key, input.value));
  }
  input.id = inputId;
  // Long descriptions are clamped to two lines; a click shows all of it
  desc.title = 'Click to show more';
  desc.addEventListener('click', () => {
    wrap.dataset.expanded = String(wrap.dataset.expanded !== 'true');
    desc.title = wrap.dataset.expanded === 'true' ? '' : 'Click to show more';
  });
  wrap.append(row, desc);
  card.optionInputs[opt.key] = { opt, input, wrap, desc };
  return wrap;
}

function buildCard(feature) {
  const node = document.getElementById('card-template').content.firstElementChild.cloneNode(true);
  node.dataset.feature = feature.id;
  const card = { node, optionInputs: {} };
  $(node, '.name').textContent = feature.display_name;
  $(node, '.description').textContent = feature.description;

  if (feature.options.length) {
    $(node, '.options').hidden = false;
    const list = $(node, '.option-list');
    for (const opt of feature.options) list.append(buildOption(feature, opt, card));
    $(node, '.reset').addEventListener('click', () => {
      delete state.drafts[feature.id];
      updateCard(feature);
    });
  }

  for (const btn of node.querySelectorAll('[data-action]')) {
    btn.addEventListener('click', () => runAction(feature, btn.dataset.action));
  }

  $(node, '.description').title = feature.description;
  $(node, '.detail-desc').textContent = feature.description;
  const hasTilt = feature.id === TILT_FEATURE;
  $(node, '.no-options').hidden = feature.options.length > 0 || hasTilt;
  $(node, '.tilt').hidden = !hasTilt;
  $(node, '.tilt-measure').addEventListener('click', measureTilt);

  // The logs stream while the row is open
  const logs = $(node, '.logs');
  logs.open = false;
  logs.addEventListener('toggle', () => (logs.open ? openLogs(feature) : closeLogs(feature)));
  const toggle = $(node, '.ft-toggle');
  const setExpanded = (open) => {
    node.dataset.expanded = String(open);
    toggle.setAttribute('aria-expanded', String(open));
    logs.open = open;
  };
  toggle.addEventListener('click', () => setExpanded(node.dataset.expanded !== 'true'));
  // A click anywhere on the row opens it too, except on its buttons and links
  $(node, '.ft-row').addEventListener('click', (ev) => {
    if (ev.target.closest('button, a, input, select')) return;
    setExpanded(node.dataset.expanded !== 'true');
  });

  card.pill = $(node, '.pill');
  card.uptime = $(node, '.m-uptime');
  card.since = $(node, '.status-since');
  card.cpu = $(node, '.m-cpu');
  card.mem = $(node, '.m-mem');
  card.restarts = $(node, '.m-restarts');
  card.hints = $(node, '.hints');
  card.error = $(node, '.error');
  card.logView = $(node, '.log-view');
  card.logState = $(node, '.log-state');
  card.logs = logs;
  card.buttons = Object.fromEntries(
    [...node.querySelectorAll('[data-action]')].map((b) => [b.dataset.action, b]));
  card.mapLink = $(node, '.map-link');
  card.shellLink = $(node, '.shell-link');
  card.shellLink.addEventListener('click', () => { terminalTarget = feature.id; });
  state.cards[feature.id] = card;
  return node;
}

function updateTilt() {
  const card = state.cards[TILT_FEATURE];
  if (!card) return;
  const running = Boolean((state.status[TILT_FEATURE] || {}).running);
  const cameraOn = Boolean((state.status[mapFeature()] || {}).running);
  const tilt = running ? state.cameraTilt : null;
  const measuring = Boolean(tilt) && tilt.state === 'measuring';
  const button = $(card.node, '.tilt-measure');
  button.disabled = !running || !cameraOn || measuring;
  button.textContent = measuring ? 'Measuring…' : 'Set from camera IMU';
  $(card.node, '.tilt-value').textContent = tilt
    ? `${Math.abs(tilt.tilt_deg).toFixed(1)}° ${tilt.tilt_deg < 0 ? 'down' : 'up'}` : '–';

  let text;
  let bad = false;
  if (!running) text = 'Robot Model is not running.';
  else if (state.tiltError) { text = state.tiltError; bad = true; }
  else if (!tilt) text = 'No answer from the camera tilt node yet.';
  else if (measuring) text = 'Keep the robot still.';
  else if (tilt.state === 'failed') { text = `Not changed: ${tilt.message}`; bad = true; }
  else if (tilt.source === 'imu') {
    const time = new Date(tilt.measured_at * 1000).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' });
    text = `Measured with the camera IMU at ${time}.`;
  } else text = 'Default value. It is measured once the camera runs and the robot stands still.';
  if (running && !cameraOn) text += ' The button needs Navigation, which runs the camera.';
  else if (running && !measuring && !bad) text += ' Measure only while the robot stands still on level ground.';
  const note = $(card.node, '.tilt-note');
  note.textContent = text;
  note.dataset.tone = bad ? 'bad' : '';
}

async function measureTilt() {
  state.tiltError = '';
  try {
    const res = await fetch('api/camera_tilt/measure', { method: 'POST' });
    if (!res.ok) throw new Error((await res.json().catch(() => ({}))).detail || res.statusText);
  } catch (err) {
    state.tiltError = String(err.message || err);
  }
  updateTilt();
}

function hintsFor(feature, options) {
  const hints = [];
  const isRunning = (id) => (state.status[id] || {}).running;
  const name = (id) => (state.byId[id] || { display_name: id }).display_name;

  const missing = feature.requires.filter((id) => !isRunning(id));
  if (missing.length) hints.push(`Needs ${missing.map(name).join(', ')} — not running.`);

  for (const opt of feature.options) {
    if (opt.type !== 'choice') continue;
    const choice = opt.choices.find((c) => c.value === options[opt.key]);
    const conflicts = (choice && choice.warn_if_running || []).filter(isRunning);
    if (conflicts.length) {
      hints.push(`${opt.label} "${choice.value}" while ${conflicts.map(name).join(', ')} is running.`);
    }
  }
  return hints;
}

function updateCard(feature) {
  const card = state.cards[feature.id];
  const st = state.status[feature.id] || {};
  const { text, tone } = describeState(st);
  card.pill.textContent = text;
  card.pill.dataset.tone = tone;
  card.node.dataset.tone = tone;
  card.node.dataset.running = String(Boolean(st.running));

  card.cpu.textContent = st.cpu_percent != null ? `${st.cpu_percent.toFixed(1)} %` : '–';
  card.mem.textContent = formatBytes(st.mem_bytes);
  card.restarts.textContent = st.restart_count != null ? st.restart_count : '–';
  updateUptime(feature);

  // Options: show the active/default value unless the user edited the control
  const options = currentOptions(feature);
  const dirty = new Set(dirtyKeys(feature));
  for (const { opt, input, wrap, desc } of Object.values(card.optionInputs)) {
    const value = options[opt.key];
    if (opt.type === 'bool') input.checked = !!value;
    else {
      input.value = value;
      const choice = opt.choices.find((c) => c.value === value);
      desc.textContent = [opt.description, choice && choice.description].filter(Boolean).join(' ');
    }
    input.disabled = !!st.pending;
    wrap.dataset.dirty = dirty.has(opt.key);
    wrap.hidden = !optionVisible(opt, options);
  }
  if (feature.options.length) $(card.node, '.reset').hidden = dirty.size === 0;
  card.node.dataset.edited = String(dirty.size > 0);

  const hints = hintsFor(feature, options);
  card.hints.replaceChildren(...hints.map((h) => {
    const p = document.createElement('p');
    p.className = 'hint';
    p.textContent = h;
    return p;
  }));

  card.node.dataset.attention = String(hints.length > 0 || Boolean(st.last_error));
  card.error.hidden = !st.last_error;
  $(card.error, 'pre').textContent = st.last_error || '';

  const running = st.state === 'running' || st.state === 'restarting';
  const busy = !!st.pending;
  const b = card.buttons;
  b.start.hidden = running;
  b.stop.hidden = !running;
  b.restart.hidden = !running;
  b.apply.hidden = !(running && dirty.size);
  card.shellLink.hidden = !(state.terminal && st.running);
  card.mapLink.hidden = !(feature.id === mapFeature() && tabAvailable('map'));
  for (const btn of Object.values(b)) btn.disabled = busy || st.state === 'unknown';

  // Reconnect an open log view when the container (re)started
  const log = state.logs[feature.id];
  if (card.logs.open && st.running && document.body.dataset.tab === 'features'
      && (!log || log.startedAt !== st.started_at)) openLogs(feature);
}

function updateUptime(feature) {
  const st = state.status[feature.id] || {};
  const card = state.cards[feature.id];
  const running = st.running && st.started_at;
  card.uptime.textContent = running ? formatDuration(nowServer() - st.started_at) : '–';
  // When it stopped goes under the status badge, the Uptime column stays uptime only
  card.since.textContent = !running && st.finished_at
    ? `${formatDuration(nowServer() - st.finished_at)} ago` : '';
}

function hasIssue(feature) {
  return describeState(state.status[feature.id]).tone === 'bad';
}

function matchesFilter(feature) {
  const st = state.status[feature.id] || {};
  const byState = {
    all: true,
    running: Boolean(st.running),
    stopped: !st.running,
    issues: hasIssue(feature),
  }[state.filter];
  if (!byState) return false;
  const q = state.search.trim().toLowerCase();
  return !q || [feature.id, feature.display_name, feature.description]
    .some((text) => (text || '').toLowerCase().includes(q));
}

function applyFilter() {
  let shown = 0;
  for (const f of state.features) {
    const visible = matchesFilter(f);
    state.cards[f.id].node.hidden = !visible;
    if (visible) shown++;
  }
  document.querySelector('.grid-empty').hidden = shown > 0 || !state.features.length;
}

function updateSummary() {
  const total = state.features.length;
  const statuses = state.features.map((f) => state.status[f.id] || {});
  const running = statuses.filter((st) => st.running).length;
  const pending = statuses.filter((st) => st.pending).length;
  const issues = state.features.filter(hasIssue);
  const cpu = statuses.reduce((sum, st) => sum + (st.running && st.cpu_percent || 0), 0);
  const mem = statuses.reduce((sum, st) => sum + (st.running && st.mem_bytes || 0), 0);

  document.getElementById('summary').textContent =
    `${running} of ${total} running${pending ? ` · ${pending} busy` : ''}`;
  document.getElementById('ov-running').textContent = `${running} / ${total}`;
  document.getElementById('ov-running-bar').style.width = `${total ? (100 * running) / total : 0}%`;
  document.getElementById('ov-issues').textContent = String(issues.length);
  document.getElementById('ov-issues-tile').dataset.tone = issues.length ? 'bad' : 'ok';
  document.getElementById('ov-issues-note').textContent = issues.length
    ? issues.map((f) => f.display_name).join(', ') : 'all healthy';
  document.getElementById('ov-cpu').textContent = running ? `${cpu.toFixed(1)} %` : '–';
  document.getElementById('ov-mem').textContent = running ? formatBytes(mem) : '–';
  document.getElementById('ov-mem-note').textContent = running ? `in ${running} containers` : '\u00a0';

  const counts = { all: total, running, stopped: total - running, issues: issues.length };
  for (const el of document.querySelectorAll('[data-count]')) el.textContent = counts[el.dataset.count];
  applyFilter();
}

function setupToolbar() {
  for (const btn of document.querySelectorAll('[data-filter]')) {
    btn.addEventListener('click', () => {
      state.filter = btn.dataset.filter;
      for (const b of document.querySelectorAll('[data-filter]')) {
        b.setAttribute('aria-pressed', String(b === btn));
      }
      applyFilter();
    });
  }
  document.getElementById('feature-search').addEventListener('input', (ev) => {
    state.search = ev.target.value;
    applyFilter();
  });
}

// ---------------------------------------------------------------- tabs of features

// The 3D Map and Detection tabs show only while their feature's container runs. They stay
// during a restart or an option change, so the tab does not vanish for a few seconds.
function mapFeature() { return state.viewerConfig.feature || 'navigation'; }

function featureUp(id) {
  const st = state.status[id] || {};
  return Boolean(st.running || st.pending || st.state === 'restarting');
}

function tabAvailable(tab) {
  if (tab === 'map') return featureUp(mapFeature());
  if (tab === 'detection') return featureUp(DETECTION_FEATURE);
  if (tab === 'terminal') return state.terminal;
  if (tab === 'scans') return state.reconstruction;
  return true;
}

function updateTabs() {
  for (const link of document.querySelectorAll('.tabs [data-tab]')) {
    link.hidden = !tabAvailable(link.dataset.tab);
  }
  // The feature of the open tab stopped: back to the overview
  const tab = document.body.dataset.tab;
  if (tab && !tabAvailable(tab)) window.location.hash = '#features';
}

function applySnapshot(snapshot) {
  state.status = snapshot.features || {};
  if (snapshot.timestamp) state.clockOffset = snapshot.timestamp - Date.now() / 1000;
  for (const f of state.features) updateCard(f);
  updateTilt();
  updateSummary();
  if (viewer && viewer.running) viewer.updateOverlay();
  if (detection) detection.update();
  if (terminal) terminal.statusChanged();
  updateTabs();
}

// ---------------------------------------------------------------- actions

function setDraft(feature, key, value) {
  state.drafts[feature.id] = { ...(state.drafts[feature.id] || {}), [key]: value };
  updateCard(feature);
}

async function runAction(feature, action) {
  const st = state.status[feature.id] || {};
  const body = {};
  let endpoint = action;
  if (action === 'start' || action === 'apply') {
    endpoint = 'start';
    body.options = currentOptions(feature);
  }
  if (action === 'stop' && !confirm(`Stop ${feature.display_name}?`)) return;

  // Optimistic pending state until the next status event arrives
  state.status[feature.id] = { ...st, pending: { start: 'starting', apply: 'restarting',
    stop: 'stopping', restart: 'restarting' }[action], last_error: null };
  updateCard(feature);
  try {
    const res = await fetch(`api/features/${encodeURIComponent(feature.id)}/${endpoint}`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body),
    });
    if (!res.ok) {
      const detail = (await res.json().catch(() => ({}))).detail || res.statusText;
      throw new Error(detail);
    }
    if (endpoint === 'start') delete state.drafts[feature.id];
  } catch (err) {
    state.status[feature.id] = { ...st, pending: null, last_error: String(err.message || err) };
    updateCard(feature);
  }
}

// ---------------------------------------------------------------- logs

function lineClass(line) {
  if (/\b(ERROR|FATAL|Traceback)\b|\[ERROR\]/.test(line)) return 'l-err';
  if (/\bWARN(ING)?\b|\[WARN\]/.test(line)) return 'l-warn';
  return '';
}

function appendLogLines(view, lines) {
  const atBottom = view.scrollHeight - view.scrollTop - view.clientHeight < 40;
  const frag = document.createDocumentFragment();
  for (const line of lines) {
    const span = document.createElement('span');
    const cls = lineClass(line);
    if (cls) span.className = cls;
    span.textContent = line + '\n';
    frag.append(span);
  }
  view.append(frag);
  while (view.childNodes.length > MAX_LOG_LINES) view.firstChild.remove();
  if (atBottom) view.scrollTop = view.scrollHeight;
}

function openLogs(feature) {
  closeLogs(feature);
  const card = state.cards[feature.id];
  const st = state.status[feature.id] || {};
  const source = new EventSource(`api/features/${encodeURIComponent(feature.id)}/logs/stream?tail=300`);
  state.logs[feature.id] = { source, startedAt: st.started_at };
  card.logState.textContent = 'connecting…';

  source.addEventListener('meta', (ev) => {
    const meta = JSON.parse(ev.data);
    if (meta.reset) {
      card.logView.replaceChildren();
      card.logState.textContent = meta.exists ? '● live' : '';
      if (!meta.exists) card.logView.textContent = 'No container yet — start the feature first.';
    }
    if (meta.ended) {
      // Container stopped: keep the last lines; updateCard reconnects once it runs again
      source.close();
      card.logState.textContent = '(container stopped)';
    }
  });
  source.addEventListener('lines', (ev) => appendLogLines(card.logView, JSON.parse(ev.data)));
  source.onerror = () => { card.logState.textContent = 'reconnecting…'; };
}

function closeLogs(feature) {
  const log = state.logs[feature.id];
  if (log) log.source.close();
  delete state.logs[feature.id];
  state.cards[feature.id].logState.textContent = '';
}

// ---------------------------------------------------------------- power off

let powerPhase = 'idle';   // idle | ask | sending | stopping (accepted) | gone (connection lost)

function setPowerPhase(phase, error = '') {
  powerPhase = phase;
  const el = (id) => document.getElementById(id);
  const asking = phase === 'ask' || phase === 'sending';
  el('power-title').textContent = asking ? 'Switch off the Jetson?' : 'Switching off…';
  el('power-text').textContent = {
    stopping: 'The Jetson is shutting down.',
    gone: 'Connection lost. Wait until the Jetson\'s power LED is off before you cut the power.',
  }[phase] || 'The robot stops and all features shut down. To use it again, you have to switch '
    + 'it on at the robot.';
  el('power-error').textContent = error;
  el('power-error').hidden = !error;
  el('power-confirm').hidden = !asking;
  el('power-confirm').disabled = phase === 'sending';
  el('power-confirm').textContent = phase === 'sending' ? 'Switching off…' : 'Switch off';
  el('power-cancel').disabled = phase === 'sending';
  el('power-cancel').textContent = asking ? 'Cancel' : 'Close';
}

async function powerOff() {
  if (powerPhase !== 'ask') return;
  setPowerPhase('sending');
  try {
    const res = await fetch('api/power/off', {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{}' });
    if (!res.ok) {
      throw new Error((await res.json().catch(() => ({}))).detail || res.statusText);
    }
    setPowerPhase('stopping');
  } catch (err) {
    setPowerPhase('ask', String(err.message || err));
  }
}

function setupPower() {
  const dialog = document.getElementById('power-dialog');
  document.getElementById('power-button').addEventListener('click', () => {
    if (powerPhase === 'idle' || powerPhase === 'ask') setPowerPhase('ask');
    if (!dialog.open) dialog.showModal();
  });
  document.getElementById('power-cancel').addEventListener('click', () => dialog.close());
  document.getElementById('power-confirm').addEventListener('click', powerOff);
  // Escape / the back gesture must not hide a request that is on its way
  dialog.addEventListener('cancel', (ev) => { if (powerPhase === 'sending') ev.preventDefault(); });
}

function powerConnectionChanged(mode) {
  if (mode === 'offline' && powerPhase === 'stopping') setPowerPhase('gone');
  if (mode === 'online' && powerPhase === 'gone') {   // the Jetson was switched on again
    powerPhase = 'idle';
    document.getElementById('power-dialog').close();
  }
}

// ---------------------------------------------------------------- startup

function setConnection(mode) {
  const el = document.getElementById('connection');
  el.dataset.state = mode;
  $(el, '.label').textContent = { online: 'live', offline: 'offline – retrying', connecting: 'connecting' }[mode];
  powerConnectionChanged(mode);
}

function connectEvents() {
  const source = new EventSource('api/events');
  source.addEventListener('status', (ev) => {
    setConnection('online');
    applySnapshot(JSON.parse(ev.data));
  });
  source.addEventListener('navigation', (ev) => {
    state.navigation = JSON.parse(ev.data);
    if (viewer) viewer.setNavigation(state.navigation);
  });
  source.addEventListener('camera_tilt', (ev) => {
    state.cameraTilt = JSON.parse(ev.data);
    state.tiltError = '';
    updateTilt();
  });
  source.onopen = () => setConnection('online');
  source.onerror = () => setConnection('offline');
}

// ---------------------------------------------------------------- tabs

async function routeDetection(tab) {
  const view = document.getElementById('view-detection');
  view.hidden = tab !== 'detection';
  if (tab !== 'detection') {
    if (detection) detection.stop();
    return;
  }
  if (!detection) {
    const { DetectionView } = await import('./detection.js');
    detection = new DetectionView(view, {
      featureId: DETECTION_FEATURE,
      feature: () => state.byId[DETECTION_FEATURE],
      status: () => state.status[DETECTION_FEATURE],
    });
  }
  if (window.location.hash === '#detection') detection.start();
}

async function routeScans(tab) {
  const view = document.getElementById('view-scans');
  view.hidden = tab !== 'scans';
  if (tab !== 'scans') {
    if (scans) scans.stop();
    return;
  }
  try {
    if (!scans) {
      const { ScansView } = await import('./scans/scans.js');
      scans = new ScansView(view);
    }
    if (window.location.hash === '#scans') scans.start();
  } catch (err) {
    console.error(err);
    const overlay = $(view, '.scans-overlay');
    overlay.hidden = false;
    $(overlay, 'strong').textContent = 'The 3D view could not start';
    $(overlay, 'p').textContent = String(err.message || err);
    $(overlay, '.webgl-help').hidden = err.code !== 'webgl';
  }
}

async function routeTerminal(tab) {
  const view = document.getElementById('view-terminal');
  view.hidden = tab !== 'terminal';
  if (tab !== 'terminal') {
    if (terminal) terminal.stop();
    return;
  }
  if (!terminal) {
    const { TerminalView } = await import('./terminal.js');
    terminal = new TerminalView(view);
  }
  const target = terminalTarget;
  terminalTarget = null;
  if (window.location.hash === '#terminal') terminal.start(target);
}

async function route() {
  const hashTab = window.location.hash.slice(1);
  let tab = TABS.includes(hashTab) ? hashTab : 'features';
  if (!tabAvailable(tab)) {
    // e.g. a bookmarked #map while Navigation is off
    tab = 'features';
    if (window.location.hash !== '#features') {
      window.history.replaceState(null, '', '#features');
    }
  }
  document.body.dataset.tab = tab;
  document.getElementById('features').hidden = tab !== 'features';
  const mapView = document.getElementById('view-map');
  mapView.hidden = tab !== 'map';
  for (const link of document.querySelectorAll('.tabs [data-tab]')) {
    link.setAttribute('aria-selected', String(link.dataset.tab === tab));
  }
  // Browsers keep at most 6 connections per host and every open log view holds one: pause
  // them on the other tabs, so the terminal's keystrokes never wait for a free connection
  for (const f of state.features) {
    const card = state.cards[f.id];
    if (!card.logs.open) continue;
    if (tab !== 'features') closeLogs(f);
    else if (!state.logs[f.id]) openLogs(f);
  }
  routeDetection(tab).catch((err) => console.error(err));
  routeScans(tab);
  routeTerminal(tab).catch((err) => {
    console.error(err);
    const empty = $(document.getElementById('view-terminal'), '.term-empty');
    empty.hidden = false;
    $(empty, 'strong').textContent = 'The terminal could not start';
    $(empty, 'p').textContent = String(err.message || err);
  });
  if (tab !== 'map') {
    if (viewer) viewer.stop();
    return;
  }
  try {
    if (!viewer) {
      const { MapViewer } = await import('./viewer/viewer.js');
      const cfg = state.viewerConfig;
      viewer = new MapViewer(mapView, {
        bridgeUrl: cfg.bridge_url,
        fixedFrame: cfg.fixed_frame,
        robotFrame: cfg.robot_frame,
        navigationRunning: () => Boolean((state.status[cfg.feature || 'navigation'] || {}).running),
        navigation: () => state.navigation,
      });
    }
    if (window.location.hash === '#map') viewer.start();
  } catch (err) {
    console.error(err);
    const overlay = $(mapView, '.map-overlay');
    overlay.hidden = false;
    $(mapView, '.map-panel').hidden = true;
    $(overlay, 'strong').textContent = 'The 3D view could not start';
    $(overlay, 'p').textContent = String(err.message || err);
    $(overlay, '.webgl-help').hidden = err.code !== 'webgl';
  }
}

function trackTopbarHeight() {
  const bar = document.querySelector('.topbar');
  const update = () => document.documentElement.style.setProperty('--topbar-h', `${bar.offsetHeight}px`);
  new ResizeObserver(update).observe(bar);
  update();
}

async function init() {
  try {
    const res = await fetch('api/features');
    const data = await res.json();
    state.features = data.features;
    state.byId = Object.fromEntries(data.features.map((f) => [f.id, f]));
    state.viewerConfig = data.viewer || {};
    state.navigation = data.navigation;
    state.cameraTilt = data.camera_tilt;
    state.terminal = Boolean(data.terminal);
    state.reconstruction = Boolean(data.reconstruction);
    document.getElementById('power-button').hidden = !data.power;
    const grid = document.getElementById('feature-grid');
    grid.replaceChildren(...data.features.map(buildCard));
    applySnapshot(data.status);
    connectEvents();
    setInterval(() => state.features.forEach(updateUptime), 1000);
    window.addEventListener('hashchange', route);
    route();
  } catch (err) {
    setConnection('offline');
    document.getElementById('summary').textContent = `Could not load features: ${err.message}`;
    setTimeout(init, 3000);
  }
}

document.getElementById('host').textContent = window.location.hostname || 'localhost';
trackTopbarHeight();
setupToolbar();
setupPower();
init();
