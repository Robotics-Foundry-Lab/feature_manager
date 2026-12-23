// 3D Scans tab: lists the recordings of Environment Reconstruction and the models built from
// them on a PC (env_reconstruction/host), and shows a model to orbit around or fly through.
// Models are point clouds (NVBLOX dots, cloud.ply, see points.js); older ones are Gaussian splats
// drawn by Spark (sparkjs.dev), loaded only for those. Both run on three.js r180, scoped to this
// folder in the import map of index.html; the 3D Map tab keeps its own three.js.
//
// Models are in the robot's map frame (x forward, y left, z up, metres), like the 3D Map tab.

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { EdlPass, PointCloud, parsePly, shuffle } from './points.js';

const SETTINGS_KEY = 'feature-manager.scans';
const POLL_MS = 5000;
// m/s when flying (W A S D, Shift: 4x) and replaying the camera path: slider range, logarithmic
const SPEEDS = [0.05, 5];
const TIMELINE_STEPS = 1000;
const LOOK_SPEED = 0.0035;  // rad per pixel
const UP = new THREE.Vector3(0, 0, 1);
const BACKGROUND = 0x0d1014;
const MEASURE_COLOR = 0xffc94d;
const CLICK_PX = 5;         // a press that moves less than this is a click, not a drag
const DEFAULTS = {
  mode: 'orbit', cut: null, below: null, path: true, dock: true, color: 'photo', size: 1.5, shading: 1, detail: 1, speed: 0.5,
};

let sparkLib = null; // Spark, imported when the first splat model is shown
async function spark() {
  if (!sparkLib) sparkLib = await import('../vendor/spark/spark.module.min.js');
  return sparkLib;
}

function loadSettings() {
  try { return JSON.parse(localStorage.getItem(SETTINGS_KEY)) || {}; } catch { return {}; }
}

function formatBytes(n) {
  if (n == null) return '–';
  if (n >= 1e9) return `${(n / 1e9).toFixed(1)} GB`;
  if (n >= 1e6) return `${(n / 1e6).toFixed(n >= 1e8 ? 0 : 1)} MB`;
  return `${Math.max(1, Math.round(n / 1e3))} kB`;
}

function formatDuration(s) {
  if (s == null) return '';
  const m = Math.floor(s / 60);
  return m ? `${m} min ${Math.round(s % 60)} s` : `${Math.round(s)} s`;
}

function formatDate(value) {
  if (!value) return '';
  const d = typeof value === 'number' ? new Date(value * 1000) : new Date(value);
  return Number.isNaN(d.getTime()) ? String(value) : d.toLocaleString([], { dateStyle: 'medium', timeStyle: 'short' });
}

function formatMetres(m) {
  return Math.abs(m) < 1 ? `${Math.round(m * 100)} cm` : `${m.toFixed(2)} m`;
}

function el(tag, cls, text) {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text != null) e.textContent = text;
  return e;
}

async function api(path, init) {
  const res = await fetch(path, init);
  if (!res.ok) {
    let detail = res.statusText;
    try { detail = (await res.json()).detail || detail; } catch { /* not JSON */ }
    throw new Error(detail);
  }
  return res;
}

// Some browsers/drivers only give a context with conservative settings. Spark wants no MSAA.
function createRenderer() {
  for (const options of [{ antialias: false }, { antialias: false, powerPreference: 'low-power' }]) {
    try {
      return new THREE.WebGLRenderer(options);
    } catch (err) {
      console.warn('WebGL context failed with', options, err);
    }
  }
  const error = new Error('This browser does not allow WebGL (3D graphics).');
  error.code = 'webgl';
  throw error;
}

// ------------------------------------------------------------------------------ fly controls

// First-person flying with z up: drag to look, WASD / arrows to move, Q/E (or C/Space) down/up,
// Shift for 4x speed, wheel changes the speed. Touch: one finger looks, two fingers move
// (drag up/down = forward/back, left/right = sideways, pinch = up/down).
class FlyControls {
  constructor(camera, dom) {
    this.camera = camera;
    this.dom = dom;
    this.enabled = false;
    this.speed = 0.8; // m/s
    this.keys = new Set();
    this.pointers = new Map();
    this.yaw = 0;
    this.pitch = 0;
    this.onUserInput = null;
    this.moveTouch = new THREE.Vector3(); // from two-finger gestures, consumed per frame

    this.onKeyDown = (e) => {
      if (!this.enabled || e.target.closest('input, textarea, select')) return;
      const k = e.code;
      if (['KeyW', 'KeyA', 'KeyS', 'KeyD', 'KeyQ', 'KeyE', 'KeyC', 'Space', 'ArrowUp', 'ArrowDown',
        'ArrowLeft', 'ArrowRight', 'ShiftLeft', 'ShiftRight', 'PageUp', 'PageDown'].includes(k)) {
        this.keys.add(k);
        e.preventDefault();
        this.userInput();
      }
    };
    this.onKeyUp = (e) => this.keys.delete(e.code);
    this.onBlur = () => this.keys.clear();
    this.onPointerDown = (e) => {
      if (!this.enabled) return;
      this.dom.setPointerCapture(e.pointerId);
      this.pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
      this.userInput();
    };
    this.onPointerMove = (e) => {
      if (!this.enabled || !this.pointers.has(e.pointerId)) return;
      const prev = this.pointers.get(e.pointerId);
      const dx = e.clientX - prev.x;
      const dy = e.clientY - prev.y;
      if (this.pointers.size === 1) {
        this.yaw -= dx * LOOK_SPEED;
        this.pitch = THREE.MathUtils.clamp(this.pitch - dy * LOOK_SPEED, -1.5, 1.5);
      } else if (this.pointers.size === 2) {
        const [a, b] = [...this.pointers.values()];
        const before = Math.hypot(a.x - b.x, a.y - b.y);
        prev.x = e.clientX; prev.y = e.clientY;
        const [c, d] = [...this.pointers.values()];
        const after = Math.hypot(c.x - d.x, c.y - d.y);
        // half per finger: both fingers report the same drag
        this.moveTouch.x += -dy * 0.004 * this.speed;
        this.moveTouch.y += -dx * 0.004 * this.speed;
        this.moveTouch.z += (after - before) * 0.003 * this.speed;
        return;
      }
      prev.x = e.clientX; prev.y = e.clientY;
    };
    this.onPointerUp = (e) => this.pointers.delete(e.pointerId);
    this.onWheel = (e) => {
      if (!this.enabled) return;
      e.preventDefault();
      this.speed = THREE.MathUtils.clamp(this.speed * (e.deltaY > 0 ? 0.85 : 1.18), ...SPEEDS);
      this.onSpeed?.(this.speed);
    };
    window.addEventListener('keydown', this.onKeyDown);
    window.addEventListener('keyup', this.onKeyUp);
    window.addEventListener('blur', this.onBlur);
    dom.addEventListener('pointerdown', this.onPointerDown);
    dom.addEventListener('pointermove', this.onPointerMove);
    dom.addEventListener('pointerup', this.onPointerUp);
    dom.addEventListener('pointercancel', this.onPointerUp);
    dom.addEventListener('wheel', this.onWheel, { passive: false });
  }

  userInput() { this.onUserInput?.(); }

  // Take over the camera's current view direction
  syncFromCamera() {
    const dir = new THREE.Vector3();
    this.camera.getWorldDirection(dir);
    this.yaw = Math.atan2(dir.y, dir.x);
    this.pitch = Math.asin(THREE.MathUtils.clamp(dir.z, -1, 1));
  }

  direction(out = new THREE.Vector3()) {
    return out.set(Math.cos(this.pitch) * Math.cos(this.yaw), Math.cos(this.pitch) * Math.sin(this.yaw), Math.sin(this.pitch));
  }

  update(dt) {
    if (!this.enabled) return;
    const k = this.keys;
    const fwd = this.direction();
    const flat = new THREE.Vector3(Math.cos(this.yaw), Math.sin(this.yaw), 0);
    const left = new THREE.Vector3(-flat.y, flat.x, 0);
    const v = new THREE.Vector3();
    if (k.has('KeyW') || k.has('ArrowUp')) v.add(fwd);
    if (k.has('KeyS') || k.has('ArrowDown')) v.sub(fwd);
    if (k.has('KeyA') || k.has('ArrowLeft')) v.add(left);
    if (k.has('KeyD') || k.has('ArrowRight')) v.sub(left);
    if (k.has('KeyE') || k.has('Space') || k.has('PageUp')) v.z += 1;
    if (k.has('KeyQ') || k.has('KeyC') || k.has('PageDown')) v.z -= 1;
    const boost = k.has('ShiftLeft') || k.has('ShiftRight') ? 4 : 1;
    if (v.lengthSq() > 0) v.normalize().multiplyScalar(this.speed * boost * dt);
    // two-finger gestures
    v.addScaledVector(flat, this.moveTouch.x).addScaledVector(left, this.moveTouch.y);
    v.z += this.moveTouch.z;
    this.moveTouch.set(0, 0, 0);
    this.camera.position.add(v);
    this.camera.lookAt(this.camera.position.clone().add(fwd));
  }
}

// ------------------------------------------------------------------------------ view

export class ScansView {
  constructor(root) {
    this.root = root;
    this.settings = { ...DEFAULTS, ...loadSettings() };
    this.data = { recordings: [], models: [] };
    this.running = false;
    this.model = null;      // {name, kind, meta, info, object, cloud (points) or mesh (splats)}
    this.loading = null;    // name being loaded
    this.tour = null;
    this.measure = null;    // {points: [Vector3]} while measuring
  }

  saveSettings() {
    localStorage.setItem(SETTINGS_KEY, JSON.stringify(this.settings));
  }

  init() {
    const $ = (sel) => this.root.querySelector(sel);
    this.el = {
      canvas: $('.scans-canvas'), overlay: $('.scans-overlay'), overlayTitle: $('.scans-overlay strong'),
      overlayText: $('.scans-overlay p'), panel: $('.scans-panel'), panelToggle: $('.scans-panel .panel-toggle'),
      models: $('.scans-models'), recordings: $('.scans-recordings'), recState: $('.scans-rec-state'),
      message: $('.scans-message'), progress: $('.scans-progress'), progressText: $('.scans-progress span'),
      progressBar: $('.scans-progress i'), modes: this.root.querySelectorAll('.scans-mode button'),
      play: $('.scans-play'), timeline: $('.scans-timeline'), time: $('.scans-time'),
      timeValue: $('.scans-time-value'), reset: $('.scans-reset'), hint: $('.scans-hint'), cut: $('.scans-cut'),
      cutValue: $('.scans-cut-value'), showPath: $('.scans-show-path'), help: $('.scans-help'),
      title: $('.scans-title'), below: $('.scans-below'), belowValue: $('.scans-below-value'),
      size: $('.scans-size'), sizeValue: $('.scans-size-value'), shading: $('.scans-shading'),
      shadingValue: $('.scans-shading-value'), detail: $('.scans-detail'), detailValue: $('.scans-detail-value'),
      colors: this.root.querySelectorAll('.scans-color button'), info: $('.scans-info'),
      top: $('.scans-top'), measure: $('.scans-measure'), shot: $('.scans-shot'),
      label: $('.scans-measure-label'), legend: $('.scans-legend'),
      speed: $('.scans-speed-input'), speedValue: $('.scans-speed-value'),
      dock: $('.scans-dock'), dockToggle: $('.scans-dock-toggle'),
    };

    this.renderer = createRenderer();
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.el.canvas.append(this.renderer.domElement);
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(BACKGROUND);
    // drawn on top, without depth test: camera path, measurements
    this.overlay = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(65, 1, 0.02, 500);
    this.camera.up.copy(UP);
    this.camera.position.set(-4, -4, 3);
    this.edl = new EdlPass(this.renderer);
    this.edl.background = BACKGROUND;
    this.spark = null;

    this.grid = new THREE.GridHelper(40, 40, 0x3a414c, 0x22272f);
    this.grid.rotation.x = Math.PI / 2;
    this.grid.material.transparent = true;
    this.grid.material.opacity = 0.5;
    this.scene.add(this.grid);
    this.pathLine = null;
    this.cutEdit = null; // splats: Spark edit that fades out everything above the cut height

    this.measureGroup = new THREE.Group();
    this.overlay.add(this.measureGroup);

    this.orbit = new OrbitControls(this.camera, this.renderer.domElement);
    this.orbit.enableDamping = true;
    this.orbit.screenSpacePanning = false;
    this.orbit.maxDistance = 200;
    this.orbit.addEventListener('start', () => this.stopTour());
    this.fly = new FlyControls(this.camera, this.renderer.domElement);
    this.fly.onUserInput = () => this.stopTour();
    this.fly.onSpeed = (speed) => this.setSpeed(speed);

    for (const btn of this.el.modes) btn.addEventListener('click', () => this.setMode(btn.dataset.mode));
    // Camera path replay: play / pause, and a timeline to move along the path by hand
    this.tourS = 0; // position on the path in m, kept when the replay is left
    this.el.play.addEventListener('click', () => (this.tour?.playing ? this.pauseTour() : this.playTour()));
    Object.assign(this.el.time, { min: 0, max: TIMELINE_STEPS, step: 1, value: 0 });
    this.el.time.addEventListener('input', () => this.seekTour(Number(this.el.time.value) / TIMELINE_STEPS * this.pathLength));
    // One speed for flying and replaying: slider 0..100 maps logarithmically onto SPEEDS
    if (this.settings.tourSpeed && !loadSettings().speed) this.settings.speed = this.settings.tourSpeed;
    delete this.settings.tourSpeed;
    Object.assign(this.el.speed, { min: 0, max: 100, step: 1 });
    this.el.speed.addEventListener('input', () => this.setSpeed(this.sliderToSpeed(Number(this.el.speed.value))));
    this.setSpeed(this.settings.speed);
    // During the replay the wheel sets the speed instead of zooming (which would leave the
    // replay). Caught on the way down, before the controls on the canvas see it.
    this.el.canvas.addEventListener('wheel', (e) => {
      if (!this.tour) return;
      e.preventDefault();
      e.stopPropagation();
      this.setSpeed(this.settings.speed * (e.deltaY > 0 ? 0.85 : 1.18));
    }, { capture: true, passive: false });
    this.el.reset.addEventListener('click', () => this.resetView());
    this.el.panelToggle.addEventListener('click', () => this.setPanelOpen(this.el.panel.dataset.open !== 'true'));
    this.setPanelOpen(!window.matchMedia('(max-width: 640px)').matches);

    this.el.showPath.checked = this.settings.path;
    this.el.showPath.addEventListener('change', () => {
      this.settings.path = this.el.showPath.checked;
      this.saveSettings();
      if (this.pathLine) this.pathLine.visible = this.settings.path;
    });
    this.el.cut.addEventListener('input', () => this.applyCut());
    this.el.below.addEventListener('input', () => this.applyCut());
    for (const input of [this.el.cut, this.el.below, this.el.size, this.el.shading, this.el.detail]) {
      input.addEventListener('change', () => this.saveSettings());
    }
    Object.assign(this.el.size, { min: 0.5, max: 4, step: 0.1, value: this.settings.size });
    Object.assign(this.el.shading, { min: 0, max: 2, step: 0.1, value: this.settings.shading });
    Object.assign(this.el.detail, { min: 0.05, max: 1, step: 0.05, value: this.settings.detail });
    this.el.size.addEventListener('input', () => this.applyLook());
    this.el.shading.addEventListener('input', () => this.applyLook());
    this.el.detail.addEventListener('input', () => this.applyLook());
    for (const btn of this.el.colors) {
      btn.addEventListener('click', () => {
        this.settings.color = btn.dataset.color;
        this.saveSettings();
        this.applyLook();
      });
    }
    if (!['photo', 'height'].includes(this.settings.color)) this.settings.color = 'photo';
    this.el.dockToggle.addEventListener('click', () => {
      this.settings.dock = !this.settings.dock;
      this.saveSettings();
      this.setDockOpen(this.settings.dock);
    });
    this.setDockOpen(this.settings.dock);
    this.el.top.addEventListener('click', () => this.topView());
    this.el.measure.addEventListener('click', () => (this.measure ? this.stopMeasure() : this.startMeasure()));
    this.el.shot.addEventListener('click', () => { this.wantShot = true; });
    this.listenForClicks();

    const host = window.location.host || 'ROBOT:8080';
    for (const code of this.el.help.querySelectorAll('code[data-template]')) {
      code.textContent = code.dataset.template.replaceAll('{robot}', host);
    }

    this.setMode(this.settings.mode);
    this.applyLook();
    this.setKind(null);
    new ResizeObserver(() => this.resize()).observe(this.el.canvas);
    this.resize();
  }

  // Clicks (not drags) on the model: measure; double-click: look at / orbit around that point
  listenForClicks() {
    const dom = this.renderer.domElement;
    let down = null;
    dom.addEventListener('pointerdown', (e) => {
      down = e.isPrimary ? { x: e.clientX, y: e.clientY } : null;
    });
    dom.addEventListener('pointerup', (e) => {
      if (!down || !e.isPrimary) return;
      const moved = Math.hypot(e.clientX - down.x, e.clientY - down.y);
      down = null;
      if (moved < CLICK_PX && this.measure) this.addMeasurePoint(this.pickAt(e));
    });
    dom.addEventListener('dblclick', (e) => {
      if (this.measure) return;
      const p = this.pickAt(e);
      if (p) this.focusOn(p);
    });
    window.addEventListener('keydown', (e) => {
      if (e.key === 'Escape' && this.measure && this.running) this.stopMeasure();
    });
  }

  // Shows the settings that apply to the model: point clouds have more than splats
  setKind(kind) {
    this.root.dataset.kind = kind || '';
    this.el.measure.disabled = kind !== 'points';
    if (kind !== 'points') this.stopMeasure();
  }

  // The floating controls at the bottom fold into one small button
  setDockOpen(open) {
    this.el.dock.dataset.open = String(open);
    this.el.dockToggle.setAttribute('aria-expanded', String(open));
    this.el.dockToggle.textContent = open ? 'Hide' : 'Controls';
    this.el.dockToggle.title = open ? 'Hide the controls' : 'Show the controls';
  }

  setPanelOpen(open) {
    this.el.panel.dataset.open = String(open);
    this.el.panelToggle.textContent = open ? 'Hide' : 'Show';
  }

  // ------------------------------------------------------------ lists

  async refresh() {
    try {
      const res = await api('api/reconstruction');
      this.data = await res.json();
      this.renderLists();
      this.pickInitialModel();
    } catch (err) {
      this.message(`Could not read the scans: ${err.message}`, 'bad');
    }
  }

  message(text, tone) {
    this.el.message.textContent = text || '';
    this.el.message.dataset.tone = tone || '';
  }

  renderLists() {
    const { models, recordings } = this.data;
    const items = models.map((m) => {
      const li = el('li', 'maps-item scans-item');
      li.dataset.active = String(this.model?.name === m.name || this.loading === m.name);
      const thumb = el(m.preview ? 'img' : 'div', 'maps-thumb scans-thumb');
      if (m.preview) {
        thumb.src = `api/reconstruction/models/${encodeURIComponent(m.name)}/preview.jpg?${Math.round(m.modified)}`;
        thumb.alt = '';
      }
      const text = el('div', 'maps-text');
      text.append(el('strong', '', m.name));
      const count = m.points ?? m.splats;
      const unit = m.kind === 'splats' ? 'splats' : 'points';
      const facts = [count ? `${(count / 1e6).toFixed(2)} M ${unit}` : null, formatBytes(m.size)];
      text.append(el('span', '', facts.filter(Boolean).join(' · ')));
      text.append(el('span', '', [m.recording ? `from ${m.recording}` : '', formatDate(m.created || m.modified)].filter(Boolean).join(' · ')));
      const actions = el('div', 'maps-actions');
      const show = el('button', 'btn primary', this.model?.name === m.name ? 'Shown' : 'Show');
      show.type = 'button';
      show.disabled = this.model?.name === m.name || this.loading === m.name;
      show.addEventListener('click', () => this.loadModel(m.name));
      const del = el('button', 'btn danger', 'Delete');
      del.type = 'button';
      del.addEventListener('click', () => this.deleteModel(m.name));
      actions.append(show);
      if (m.kind === 'points') {
        // the cloud as it is, for CloudCompare, MeshLab or Open3D
        const get = el('a', 'btn', 'Download');
        get.href = `api/reconstruction/models/${encodeURIComponent(m.name)}/${m.file}?download=1`;
        get.download = `${m.name}.ply`;
        get.title = 'The point cloud as PLY, e.g. for CloudCompare or MeshLab';
        actions.append(get);
      }
      actions.append(del);
      li.append(thumb, text, actions);
      return li;
    });
    if (!items.length) {
      items.push(el('li', 'maps-empty', 'No models yet. Record a scan with Environment Reconstruction, then build it on a PC with an NVIDIA GPU (below).'));
    }
    this.el.models.replaceChildren(...items);

    this.el.recState.textContent = this.data.recording
      ? 'Environment Reconstruction is recording.'
      : `Start Environment Reconstruction on the Features tab to record.${this.data.disk_free != null ? ` ${formatBytes(this.data.disk_free)} free on the robot.` : ''}`;
    this.el.recState.dataset.tone = this.data.recording ? 'active' : '';
    const recs = recordings.map((r) => {
      const li = el('li', 'scans-rec');
      const head = el('div', 'scans-rec-head');
      head.append(el('strong', '', r.id));
      const badge = el('span', 'scans-badge', { recording: 'recording', complete: '', incomplete: 'not closed' }[r.state]);
      badge.dataset.state = r.state;
      if (badge.textContent) head.append(badge);
      li.append(head);
      const color = r.messages?.['/camera0/color/image_raw/compressed'];
      const facts = [formatDuration(r.duration), formatBytes(r.size), color != null ? `${color} images` : null,
        r.color_profile ? r.color_profile.replace(/x(\d+)$/, ' @ $1 fps') : null];
      li.append(el('span', 'scans-rec-facts', facts.filter(Boolean).join(' · ')));
      if (r.models?.length) li.append(el('span', 'scans-rec-facts', `Models: ${r.models.join(', ')}`));
      const row = el('div', 'maps-actions');
      const copy = el('button', 'btn', 'Copy build command');
      copy.type = 'button';
      copy.disabled = r.state === 'recording';
      copy.addEventListener('click', () => this.copyCommand(r.id, copy));
      const del = el('button', 'btn danger', 'Delete');
      del.type = 'button';
      del.disabled = r.state === 'recording';
      del.addEventListener('click', () => this.deleteRecording(r.id));
      row.append(copy, del);
      li.append(row);
      return li;
    });
    if (!recs.length) recs.push(el('li', 'maps-empty', 'No recordings yet.'));
    this.el.recordings.replaceChildren(...recs);
  }

  buildCommand(recId) {
    return `./envrec.sh build --robot ${window.location.host} --recording ${recId}`;
  }

  async copyCommand(recId, button) {
    const text = this.buildCommand(recId);
    try {
      await navigator.clipboard.writeText(text);
      button.textContent = 'Copied';
    } catch {
      // http pages may not use the clipboard API: show it to copy by hand
      window.prompt('Run this on the PC in env_reconstruction_host:', text);
    }
    setTimeout(() => { button.textContent = 'Copy build command'; }, 1500);
  }

  async deleteRecording(id) {
    if (!window.confirm(`Delete the recording ${id}? The models built from it stay.`)) return;
    try {
      await api(`api/reconstruction/recordings/${encodeURIComponent(id)}`, { method: 'DELETE' });
      this.message(`Recording ${id} deleted.`, 'ok');
    } catch (err) {
      this.message(err.message, 'bad');
    }
    this.refresh();
  }

  async deleteModel(name) {
    if (!window.confirm(`Delete the model "${name}"?`)) return;
    try {
      await api(`api/reconstruction/models/${encodeURIComponent(name)}`, { method: 'DELETE' });
      if (this.model?.name === name) this.unloadModel();
      this.message(`Model ${name} deleted.`, 'ok');
    } catch (err) {
      this.message(err.message, 'bad');
    }
    this.refresh();
  }

  pickInitialModel() {
    if (this.model || this.loading || this.triedInitial) return;
    const { models } = this.data;
    if (!models.length) {
      this.showOverlay('No 3D model yet', 'Record a scan with Environment Reconstruction and build it on a PC, see the panel.');
      return;
    }
    this.triedInitial = true;
    const wanted = models.find((m) => m.name === this.settings.model) || models[0];
    this.loadModel(wanted.name);
  }

  showOverlay(title, text) {
    this.el.overlay.hidden = !title;
    this.el.overlayTitle.textContent = title || '';
    this.el.overlayText.textContent = text || '';
  }

  // ------------------------------------------------------------ model

  unloadModel() {
    this.stopTour();
    this.stopMeasure();
    if (this.model) {
      this.scene.remove(this.model.object);
      (this.model.cloud || this.model.mesh).dispose();
    }
    if (this.cutEdit?.parent) this.scene.remove(this.cutEdit);
    if (this.spark?.parent) this.scene.remove(this.spark);
    if (this.pathLine) {
      this.overlay.remove(this.pathLine);
      this.pathLine.geometry.dispose();
      this.pathLine = null;
    }
    this.model = null;
    this.curve = null;
    this.pathLength = 0;
    this.updateTimeline();
    this.grid.visible = true;
    this.el.title.textContent = '';
    this.el.info.textContent = '';
    this.setKind(null);
  }

  // Point cloud from the PLY file
  async makePoints(bytes) {
    const data = parsePly(bytes);
    if (!data.count) throw new Error('The point cloud is empty');
    shuffle(data);
    const cloud = new PointCloud(data);
    return { cloud, object: cloud.object };
  }

  // Splats (older models), drawn by Spark
  async makeSplats(bytes, file) {
    const lib = await spark();
    if (!this.spark) {
      this.spark = new lib.SparkRenderer({ renderer: this.renderer });
      this.cutEdit = new lib.SplatEdit({ rgbaBlendMode: lib.SplatEditRgbaBlendMode.MULTIPLY, softEdge: 0.02 });
      this.cutSdf = new lib.SplatEditSdf({ type: lib.SplatEditSdfType.PLANE, opacity: 0 });
      this.cutEdit.addSdf(this.cutSdf);
    }
    const types = { 'scene.sog': lib.SplatFileType.PCSOGSZIP, 'scene.spz': lib.SplatFileType.SPZ, 'scene.ply': lib.SplatFileType.PLY };
    const mesh = new lib.SplatMesh({ fileBytes: bytes, fileType: types[file], fileName: file });
    await mesh.initialized;
    return { mesh, object: mesh };
  }

  async loadModel(name) {
    const info = this.data.models.find((m) => m.name === name);
    if (!info || this.loading) return;
    this.loading = name;
    this.renderLists();
    this.showOverlay();
    const base = `api/reconstruction/models/${encodeURIComponent(name)}`;
    const kind = info.kind === 'splats' ? 'splats' : 'points';
    try {
      const meta = await (await api(`${base}/meta.json`)).json();
      const bytes = await this.download(`${base}/${info.file}`, info.size, name);
      this.progress(`Preparing ${name}…`, 1);
      // let the progress bar paint before the parsing blocks for a moment
      await new Promise((resolve) => { setTimeout(resolve, 30); });
      const made = kind === 'points' ? await this.makePoints(bytes) : await this.makeSplats(bytes, info.file);
      this.unloadModel();
      if (kind === 'splats') this.scene.add(this.spark);
      this.scene.add(made.object);
      // splats write no depth, so the grid would show through them; the dots cover the floor
      this.grid.visible = false;
      this.model = { name, kind, meta, info, ...made };
      this.settings.model = name;
      this.saveSettings();
      this.setKind(kind);
      this.el.title.textContent = name;
      this.el.info.textContent = this.describe();
      this.buildPath(meta);
      this.setupCut(meta);
      this.applyLook();
      this.resetView();
      this.message('');
    } catch (err) {
      console.error(err);
      this.message(`Could not load ${name}: ${err.message}`, 'bad');
    } finally {
      this.loading = null;
      this.progress(null);
      this.renderLists();
    }
  }

  // fetch with a progress bar: models are tens of MB over the robot's Wi-Fi
  async download(url, size, name) {
    const res = await api(url);
    const total = Number(res.headers.get('Content-Length')) || size || 0;
    if (!res.body || !total) return new Uint8Array(await res.arrayBuffer());
    const reader = res.body.getReader();
    const out = new Uint8Array(total);
    let got = 0;
    for (;;) {
      const { done, value } = await reader.read();
      if (done) break;
      if (got + value.length > out.length) throw new Error('The file is larger than announced');
      out.set(value, got);
      got += value.length;
      this.progress(`Loading ${name}: ${formatBytes(got)} of ${formatBytes(total)}`, got / total);
    }
    return got === total ? out : out.subarray(0, got);
  }

  progress(text, fraction) {
    this.el.progress.hidden = !text;
    if (!text) return;
    this.el.progressText.textContent = text;
    this.el.progressBar.style.width = `${Math.round((fraction || 0) * 100)}%`;
  }

  // The camera path of the recording, as line and for the tour
  buildPath(meta) {
    const path = (meta.path || []).filter((p) => p.length >= 6);
    this.path = path.map((p) => ({ pos: new THREE.Vector3(p[0], p[1], p[2]), dir: new THREE.Vector3(p[3], p[4], p[5]).normalize() }));
    this.tourS = 0;
    if (this.path.length < 2) {
      this.curve = null;
      this.pathLength = 0;
      this.updateTimeline();
      return;
    }
    this.curve = new THREE.CatmullRomCurve3(this.path.map((p) => p.pos), false, 'centripetal');
    this.pathLength = this.curve.getLength();
    this.updateTimeline();
    const geometry = new THREE.BufferGeometry().setFromPoints(this.curve.getSpacedPoints(Math.min(2000, this.path.length * 8)));
    this.pathLine = new THREE.Line(geometry, new THREE.LineBasicMaterial({ color: 0x4d8bf5, transparent: true, opacity: 0.8, depthTest: false }));
    this.pathLine.renderOrder = 10;
    this.pathLine.visible = this.settings.path;
    this.overlay.add(this.pathLine);
  }

  // One line about the shown model: size, spacing of the dots, poses
  describe() {
    const { meta, cloud } = this.model;
    const size = this.bounds().getSize(new THREE.Vector3());
    const facts = [`${size.x.toFixed(1)} × ${size.y.toFixed(1)} × ${size.z.toFixed(1)} m`];
    if (cloud) facts.unshift(`${(cloud.count / 1e6).toFixed(2)} M points`);
    if (meta.voxel) facts.push(`${formatMetres(meta.voxel)} apart`);
    if (meta.poses) facts.push(meta.poses);
    return facts.join(' · ');
  }

  bounds() {
    const b = this.model?.meta?.bounds;
    if (b && b.min && b.max) return new THREE.Box3(new THREE.Vector3(...b.min), new THREE.Vector3(...b.max));
    if (this.model?.cloud) return this.model.cloud.box.clone();
    return new THREE.Box3(new THREE.Vector3(-2, -2, 0), new THREE.Vector3(2, 2, 2));
  }

  // Height sliders: "hide above" (to look into rooms from above) and, for point clouds, "hide
  // below" (to lift furniture off the floor). Their ends mean off.
  setupCut(meta) {
    const box = this.bounds();
    const floor = meta.floor_z ?? 0;
    const lo = Math.min(box.min.z, floor);
    this.cutRange = { min: floor + 0.1, max: Math.max(box.max.z, floor + 0.5) };
    this.belowRange = { min: lo, max: this.cutRange.max - 0.1 };
    this.ramp = { min: floor, max: Math.max(box.max.z, floor + 0.5) };
    Object.assign(this.el.cut, { min: this.cutRange.min, max: this.cutRange.max, step: 0.05 });
    Object.assign(this.el.below, { min: this.belowRange.min, max: this.belowRange.max, step: 0.05 });
    const clamp = (v, r, off) => (v == null ? off : THREE.MathUtils.clamp(v, r.min, r.max));
    this.el.cut.value = clamp(this.settings.cut, this.cutRange, this.cutRange.max);
    this.el.below.value = clamp(this.settings.below, this.belowRange, this.belowRange.min);
    this.applyCut();
  }

  applyCut() {
    const value = Number(this.el.cut.value);
    const off = !this.cutRange || value >= this.cutRange.max - 1e-6;
    this.settings.cut = off ? null : value;
    this.el.cutValue.textContent = off ? 'Off' : `${value.toFixed(2)} m`;
    const below = Number(this.el.below.value);
    const belowOff = !this.belowRange || below <= this.belowRange.min + 1e-6;
    this.settings.below = belowOff ? null : below;
    this.el.belowValue.textContent = belowOff ? 'Off' : `${below.toFixed(2)} m`;
    if (this.model?.cloud) {
      this.model.cloud.setClip(belowOff ? -1e9 : below, off ? 1e9 : value);
      return;
    }
    if (!this.cutEdit) return;
    if (off) {
      if (this.cutEdit.parent) this.scene.remove(this.cutEdit);
      return;
    }
    // Spark's plane SDF is negative (= edited) on the side opposite its local +z: with local +z
    // turned down, everything above the plane fades out
    this.cutSdf.position.set(0, 0, value);
    this.cutSdf.rotation.set(Math.PI, 0, 0);
    if (!this.cutEdit.parent) this.scene.add(this.cutEdit);
  }

  // Colour, dot size, shading and the share of points drawn (point clouds only)
  applyLook() {
    const s = this.settings;
    s.size = Number(this.el.size.value);
    s.shading = Number(this.el.shading.value);
    s.detail = Number(this.el.detail.value);
    for (const btn of this.el.colors) btn.setAttribute('aria-pressed', String(btn.dataset.color === s.color));
    const voxel = this.model?.meta?.voxel || 0.02;
    this.el.sizeValue.textContent = formatMetres(voxel * s.size);
    this.el.shadingValue.textContent = s.shading ? `${s.shading.toFixed(1)}×` : 'Off';
    this.el.detailValue.textContent = `${Math.round(s.detail * 100)} %`;
    this.edl.strength = s.shading;
    const cloud = this.model?.cloud;
    if (cloud) {
      cloud.size = voxel * s.size;
      cloud.mode = s.color;
      cloud.setShown(s.detail);
      if (this.ramp) cloud.setRamp(this.ramp.min, this.ramp.max);
      this.el.detailValue.textContent += ` · ${(cloud.shown / 1e6).toFixed(2)} M`;
    }
    // colour scale for "Height"
    const legend = s.color === 'height' && cloud && this.ramp;
    this.el.legend.hidden = !legend;
    if (legend) {
      const [lo, hi] = this.el.legend.querySelectorAll('span');
      lo.textContent = `${this.ramp.min.toFixed(1)} m`;
      hi.textContent = `${this.ramp.max.toFixed(1)} m`;
    }
  }

  // The model point under a mouse event, or null
  pickAt(e) {
    const cloud = this.model?.cloud;
    if (!cloud) return null;
    const rect = this.renderer.domElement.getBoundingClientRect();
    return cloud.pick(this.camera, e.clientX - rect.left, e.clientY - rect.top, rect.width, rect.height);
  }

  // Double-click: orbit around the point, or in fly mode turn towards it
  focusOn(p) {
    this.stopTour();
    if (this.settings.mode === 'fly') {
      this.camera.lookAt(p);
      this.fly.syncFromCamera();
    } else {
      this.orbit.target.copy(p);
      this.orbit.update();
    }
  }

  startMeasure() {
    if (!this.model?.cloud) return;
    this.stopTour();
    this.measure = { points: [] };
    this.el.measure.setAttribute('aria-pressed', 'true');
    this.el.canvas.dataset.measure = 'true';
    this.updateMeasure();
  }

  stopMeasure() {
    if (!this.measure) return;
    this.measure = null;
    this.el.measure.setAttribute('aria-pressed', 'false');
    delete this.el.canvas.dataset.measure;
    this.updateMeasure();
  }

  // Two clicks give a distance; a third starts a new one
  addMeasurePoint(p) {
    if (!this.measure) return;
    if (!p) {
      this.el.hint.textContent = 'No point there: click on the model.';
      return;
    }
    if (this.measure.points.length >= 2) this.measure.points = [];
    this.measure.points.push(p);
    this.updateMeasure();
  }

  updateMeasure() {
    const group = this.measureGroup;
    for (const child of [...group.children]) {
      group.remove(child);
      child.geometry.dispose();
    }
    const points = this.measure?.points || [];
    const material = this.measureMaterial ||= new THREE.MeshBasicMaterial({ color: MEASURE_COLOR, depthTest: false, transparent: true });
    for (const p of points) {
      const dot = new THREE.Mesh(new THREE.SphereGeometry(1, 16, 10), material);
      dot.position.copy(p);
      dot.renderOrder = 20;
      group.add(dot);
    }
    if (points.length === 2) {
      const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points),
        this.measureLine ||= new THREE.LineBasicMaterial({ color: MEASURE_COLOR, depthTest: false, transparent: true }));
      line.renderOrder = 20;
      group.add(line);
    }
    this.el.label.hidden = points.length !== 2;
    if (!this.measure) {
      this.updateHint();
      return;
    }
    const xyz = (p) => `${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${p.z.toFixed(2)}`;
    if (points.length === 2) {
      const [a, b] = points;
      const d = a.distanceTo(b);
      this.el.label.textContent = formatMetres(d);
      this.el.hint.textContent = `${formatMetres(d)} · horizontal ${formatMetres(Math.hypot(b.x - a.x, b.y - a.y))}`
        + ` · height ${b.z >= a.z ? '+' : '−'}${formatMetres(Math.abs(b.z - a.z))} · click again for a new one, Esc to stop`;
    } else if (points.length === 1) {
      this.el.hint.textContent = `From (${xyz(points[0])}) m: click the second point`;
    } else {
      this.el.hint.textContent = 'Measure: click two points of the model · Esc to stop';
    }
  }

  // per frame: dots of constant size on screen, label at the middle of the line
  placeMeasure() {
    const points = this.measure?.points;
    if (!points?.length) return;
    const h = this.el.canvas.clientHeight || 1;
    const perPx = 2 * Math.tan(THREE.MathUtils.degToRad(this.camera.fov) / 2) / h;
    for (const dot of this.measureGroup.children) {
      if (dot.isMesh) dot.scale.setScalar(4 * perPx * Math.max(0.05, dot.position.distanceTo(this.camera.position)));
    }
    if (points.length === 2) {
      const mid = points[0].clone().add(points[1]).multiplyScalar(0.5).project(this.camera);
      const visible = mid.z < 1 && Math.abs(mid.x) < 1.2 && Math.abs(mid.y) < 1.2;
      this.el.label.hidden = !visible;
      if (visible) {
        this.el.label.style.left = `${(mid.x * 0.5 + 0.5) * this.el.canvas.clientWidth}px`;
        this.el.label.style.top = `${(0.5 - mid.y * 0.5) * h}px`;
      }
    }
  }

  // ------------------------------------------------------------ camera

  setMode(mode) {
    this.settings.mode = mode === 'fly' ? 'fly' : 'orbit';
    this.saveSettings();
    for (const btn of this.el.modes) btn.setAttribute('aria-pressed', String(btn.dataset.mode === this.settings.mode));
    const flying = this.settings.mode === 'fly';
    if (flying) {
      this.fly.syncFromCamera();
    } else {
      // orbit around the point the camera looked at, 2 m ahead
      const dir = new THREE.Vector3();
      this.camera.getWorldDirection(dir);
      this.orbit.target.copy(this.camera.position).addScaledVector(dir, 2);
    }
    this.orbit.enabled = !flying;
    this.fly.enabled = flying;
    this.el.canvas.dataset.mode = this.settings.mode;
    this.updateHint();
  }

  updateHint() {
    this.el.hint.textContent = this.settings.mode === 'fly'
      ? `Drag to look · W A S D to move · Q / E down / up · Shift 4× faster · wheel or slider: speed ${this.settings.speed.toFixed(2)} m/s`
      : 'Drag to rotate · right-drag to pan · wheel to zoom · double-click a point to orbit around it';
    if (this.measure) this.updateMeasure();
  }

  // Straight down onto the whole model, x to the right (like the map)
  topView() {
    this.stopTour();
    if (this.settings.mode === 'fly') this.setMode('orbit');
    const box = this.bounds();
    const center = box.getCenter(new THREE.Vector3());
    const size = box.getSize(new THREE.Vector3());
    const tan = Math.tan(THREE.MathUtils.degToRad(this.camera.fov) / 2);
    const height = 0.7 * Math.max(size.y, size.x / this.camera.aspect, 2) / tan;
    center.z = Math.min(box.min.z, 0);
    // a hair south of the centre: exactly overhead, "up" would be undefined
    this.camera.position.set(center.x, center.y - 1e-3 * height, box.max.z + height);
    this.orbit.target.copy(center);
    this.camera.lookAt(center);
  }

  // Overview from a corner above the model; in fly mode at the start of the camera path
  resetView() {
    this.stopTour();
    const box = this.bounds();
    const center = box.getCenter(new THREE.Vector3());
    const size = box.getSize(new THREE.Vector3());
    if (this.settings.mode === 'fly' && this.path?.length) {
      const start = this.path[0];
      this.camera.position.copy(start.pos);
      this.camera.lookAt(start.pos.clone().add(start.dir));
      this.fly.syncFromCamera();
      return;
    }
    const r = Math.max(size.x, size.y, 2);
    this.camera.position.set(center.x - 0.55 * r, center.y - 0.55 * r, box.max.z + 0.5 * r);
    this.camera.lookAt(center);
    this.orbit.target.copy(center);
    if (this.settings.mode === 'fly') this.fly.syncFromCamera();
  }

  sliderToSpeed(v) {
    const [lo, hi] = SPEEDS;
    return lo * (hi / lo) ** (v / 100);
  }

  speedToSlider(speed) {
    const [lo, hi] = SPEEDS;
    return Math.round(100 * Math.log(speed / lo) / Math.log(hi / lo));
  }

  // The one speed of flying (W A S D) and of the replay, from the slider or the wheel
  setSpeed(speed) {
    this.settings.speed = THREE.MathUtils.clamp(speed, ...SPEEDS);
    this.fly.speed = this.settings.speed;
    this.el.speed.value = this.speedToSlider(this.settings.speed);
    this.el.speedValue.textContent = `${this.settings.speed.toFixed(2)} m/s`;
    clearTimeout(this.speedSave);
    this.speedSave = setTimeout(() => this.saveSettings(), 500);
    if (this.tour) this.updateTimeline();
    else if (this.settings.mode === 'fly' && !this.measure) this.updateHint();
  }

  // Puts the camera on the path (paused at the current position) if it is not there yet
  enterTour() {
    if (!this.curve) {
      this.message('This model has no camera path.', 'bad');
      return false;
    }
    if (!this.tour) {
      this.stopMeasure();
      this.tour = { playing: false, shown: 0 };
      this.tourDir = null;
    }
    return true;
  }

  playTour() {
    if (!this.enterTour()) return;
    if (this.tourS >= this.pathLength - 1e-3) this.tourS = 0; // at the end: from the start
    this.tour.playing = true;
    this.updateTimeline();
  }

  pauseTour() {
    if (!this.tour) return;
    this.tour.playing = false;
    this.updateTimeline();
  }

  // Timeline: jump to s metres along the path; the replay keeps playing if it was
  seekTour(s) {
    if (!this.enterTour()) return;
    this.tourS = THREE.MathUtils.clamp(s, 0, this.pathLength);
    this.tourDir = null; // look straight in the recorded direction, no smoothing lag
    this.updateTimeline();
  }

  // Leaves the replay: the camera stays where it is, free to move again
  stopTour() {
    if (!this.tour) return;
    this.tour = null;
    if (this.settings.mode === 'fly') this.fly.syncFromCamera();
    else this.setMode('orbit');
    this.updateTimeline();
    this.updateHint();
  }

  updateTimeline() {
    const len = this.pathLength || 0;
    this.el.timeline.hidden = !this.curve;
    if (!this.curve) return;
    const playing = Boolean(this.tour?.playing);
    this.el.play.textContent = playing ? '❚❚ Pause' : '▶ Play path';
    this.el.play.setAttribute('aria-pressed', String(Boolean(this.tour)));
    if (document.activeElement !== this.el.time || playing) {
      this.el.time.value = Math.round(TIMELINE_STEPS * this.tourS / Math.max(len, 1e-6));
    }
    this.el.timeValue.textContent = `${this.tourS.toFixed(1)} / ${len.toFixed(1)} m`;
    if (this.tour) {
      const left = (len - this.tourS) / this.settings.speed;
      this.el.hint.textContent = `Camera path · ${playing ? `${formatDuration(left)} left at ` : 'paused · '}`
        + `${this.settings.speed.toFixed(2)} m/s · timeline: move along the path · wheel or slider: speed`
        + ' · drag the view to leave the path';
    }
  }

  updateTour(dt) {
    const t = this.tour;
    if (t.playing) {
      this.tourS += this.settings.speed * dt;
      if (this.tourS >= this.pathLength) {
        this.tourS = this.pathLength; // stays at the end: the timeline can take it back
        t.playing = false;
        this.updateTimeline();
      }
      t.shown += dt;
      if (t.shown > 0.1) {
        t.shown = 0;
        this.updateTimeline();
      }
    }
    const u = this.pathLength ? this.tourS / this.pathLength : 0;
    const pos = this.curve.getPointAt(u);
    // view direction: the recorded camera directions, blended between the two nearest keyframes
    const f = u * (this.path.length - 1);
    const i = Math.min(Math.floor(f), this.path.length - 2);
    const dir = this.path[i].dir.clone().lerp(this.path[i + 1].dir, f - i).normalize();
    // smoothed while playing, the robot turned in jerks
    this.tourDir = this.tourDir && t.playing ? this.tourDir.lerp(dir, Math.min(1, dt * 3)).normalize() : dir;
    this.camera.position.copy(pos);
    this.camera.lookAt(pos.clone().add(this.tourDir));
  }

  resize() {
    const { clientWidth: w, clientHeight: h } = this.el.canvas;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  frame = (now) => {
    if (!this.running) return;
    this.raf = requestAnimationFrame(this.frame);
    const dt = Math.min(0.1, (now - (this.lastFrame || now)) / 1000);
    this.lastFrame = now;
    if (this.tour) this.updateTour(dt);
    else if (this.settings.mode === 'fly') this.fly.update(dt);
    else this.orbit.update();
    this.render();
    if (this.wantShot) {
      this.wantShot = false;
      this.screenshot(); // right after drawing: the canvas is cleared once the frame is shown
    }
  };

  render() {
    const r = this.renderer;
    const cloud = this.model?.cloud;
    if (cloud) {
      const size = r.getDrawingBufferSize(new THREE.Vector2());
      cloud.updateScale(this.camera, size.y, r.getPixelRatio());
      this.edl.dotSize = cloud.size;
      this.edl.render(this.scene, this.camera);
    } else {
      r.render(this.scene, this.camera);
    }
    this.placeMeasure();
    r.autoClear = false;
    r.render(this.overlay, this.camera);
    r.autoClear = true;
  }

  screenshot() {
    const name = (this.model?.name || '3D scan').replace(/[^\w .()-]+/g, '_');
    this.renderer.domElement.toBlob((blob) => {
      if (!blob) {
        this.message('The browser gave no picture of the view.', 'bad');
        return;
      }
      const a = el('a');
      a.href = URL.createObjectURL(blob);
      a.download = `${name}.png`;
      document.body.append(a);
      a.click();
      a.remove();
      setTimeout(() => URL.revokeObjectURL(a.href), 5000);
    }, 'image/png');
  }

  // ------------------------------------------------------------ lifecycle

  start() {
    if (!this.renderer) this.init();
    if (this.running) return;
    this.running = true;
    this.lastFrame = 0;
    this.resize();
    this.refresh();
    this.poll = setInterval(() => this.refresh(), POLL_MS);
    this.raf = requestAnimationFrame(this.frame);
  }

  stop() {
    this.running = false;
    cancelAnimationFrame(this.raf);
    clearInterval(this.poll);
    this.stopTour();
    this.stopMeasure();
    if (this.fly) this.fly.keys.clear();
  }
}
