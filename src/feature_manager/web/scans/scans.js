// 3D Scans tab: lists the recordings of Environment Reconstruction and the Gaussian splat
// models built from them on a PC (env_reconstruction/host), and shows a model to orbit around
// or fly through. Rendering is Spark (sparkjs.dev) on three.js r180; both are scoped to this
// folder in the import map of index.html, the 3D Map tab keeps its own three.js.
//
// Models are in the robot's map frame (x forward, y left, z up, metres), like the 3D Map tab.

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import {
  SparkRenderer, SplatMesh, SplatFileType, SplatEdit, SplatEditSdf, SplatEditSdfType,
  SplatEditRgbaBlendMode,
} from '../vendor/spark/spark.module.min.js';

const SETTINGS_KEY = 'feature-manager.scans';
const POLL_MS = 5000;
const FILE_TYPES = { 'scene.sog': SplatFileType.PCSOGSZIP, 'scene.spz': SplatFileType.SPZ, 'scene.ply': SplatFileType.PLY };
const TOUR_SPEED = 0.35;    // m/s along the camera path
const LOOK_SPEED = 0.0035;  // rad per pixel
const UP = new THREE.Vector3(0, 0, 1);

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
      this.speed = THREE.MathUtils.clamp(this.speed * (e.deltaY > 0 ? 0.85 : 1.18), 0.05, 20);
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
    this.settings = { mode: 'orbit', cut: null, path: true, ...loadSettings() };
    this.data = { recordings: [], models: [] };
    this.running = false;
    this.model = null;      // {name, meta, mesh}
    this.loading = null;    // name being loaded
    this.tour = null;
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
      tour: $('.scans-tour'), reset: $('.scans-reset'), hint: $('.scans-hint'), cut: $('.scans-cut'),
      cutValue: $('.scans-cut-value'), showPath: $('.scans-show-path'), help: $('.scans-help'),
      title: $('.scans-title'),
    };

    this.renderer = createRenderer();
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.el.canvas.append(this.renderer.domElement);
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x0d1014);
    this.camera = new THREE.PerspectiveCamera(65, 1, 0.02, 500);
    this.camera.up.copy(UP);
    this.camera.position.set(-4, -4, 3);
    this.spark = new SparkRenderer({ renderer: this.renderer });
    this.scene.add(this.spark);

    this.grid = new THREE.GridHelper(40, 40, 0x3a414c, 0x22272f);
    this.grid.rotation.x = Math.PI / 2;
    this.grid.material.transparent = true;
    this.grid.material.opacity = 0.5;
    this.scene.add(this.grid);
    this.pathLine = null;

    // Everything above the cut height fades out (to look into rooms from above)
    this.cutEdit = new SplatEdit({ rgbaBlendMode: SplatEditRgbaBlendMode.MULTIPLY, softEdge: 0.02 });
    this.cutSdf = new SplatEditSdf({ type: SplatEditSdfType.PLANE, opacity: 0 });
    this.cutEdit.addSdf(this.cutSdf);

    this.orbit = new OrbitControls(this.camera, this.renderer.domElement);
    this.orbit.enableDamping = true;
    this.orbit.screenSpacePanning = false;
    this.orbit.maxDistance = 200;
    this.orbit.addEventListener('start', () => this.stopTour());
    this.fly = new FlyControls(this.camera, this.renderer.domElement);
    this.fly.onUserInput = () => this.stopTour();
    this.fly.onSpeed = () => this.updateHint();

    for (const btn of this.el.modes) btn.addEventListener('click', () => this.setMode(btn.dataset.mode));
    this.el.tour.addEventListener('click', () => (this.tour ? this.stopTour() : this.startTour()));
    this.el.reset.addEventListener('click', () => this.resetView());
    this.el.panelToggle.addEventListener('click', () => this.setPanelOpen(this.el.panel.dataset.open !== 'true'));
    this.setPanelOpen(!window.matchMedia('(max-width: 640px)').matches);

    this.el.showPath.checked = this.settings.path;
    this.el.showPath.addEventListener('change', () => {
      this.settings.path = this.el.showPath.checked;
      this.saveSettings();
      if (this.pathLine) this.pathLine.visible = this.settings.path;
    });
    this.el.cut.addEventListener('input', () => this.applyCut(Number(this.el.cut.value)));
    this.el.cut.addEventListener('change', () => this.saveSettings());

    const host = window.location.host || 'ROBOT:8080';
    for (const code of this.el.help.querySelectorAll('code[data-template]')) {
      code.textContent = code.dataset.template.replaceAll('{robot}', host);
    }

    this.setMode(this.settings.mode);
    new ResizeObserver(() => this.resize()).observe(this.el.canvas);
    this.resize();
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
      const facts = [m.splats ? `${(m.splats / 1e6).toFixed(2)} M splats` : null, formatBytes(m.size)];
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
      actions.append(show, del);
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
    if (this.model) {
      this.scene.remove(this.model.mesh);
      this.model.mesh.dispose();
    }
    if (this.pathLine) {
      this.scene.remove(this.pathLine);
      this.pathLine.geometry.dispose();
      this.pathLine = null;
    }
    this.model = null;
    this.grid.visible = true;
    this.el.title.textContent = '';
  }

  async loadModel(name) {
    const info = this.data.models.find((m) => m.name === name);
    if (!info || this.loading) return;
    this.loading = name;
    this.renderLists();
    this.showOverlay();
    const base = `api/reconstruction/models/${encodeURIComponent(name)}`;
    try {
      const meta = await (await api(`${base}/meta.json`)).json();
      const bytes = await this.download(`${base}/${info.splat}`, info.size, name);
      this.progress(`Preparing ${name}…`, 1);
      const mesh = new SplatMesh({ fileBytes: bytes, fileType: FILE_TYPES[info.splat], fileName: info.splat });
      await mesh.initialized;
      this.unloadModel();
      this.scene.add(mesh);
      this.grid.visible = false; // splats write no depth: the grid would show through them
      this.model = { name, meta, mesh, info };
      this.settings.model = name;
      this.saveSettings();
      this.el.title.textContent = name;
      this.buildPath(meta);
      this.setupCut(meta);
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
    if (this.path.length < 2) {
      this.curve = null;
      return;
    }
    this.curve = new THREE.CatmullRomCurve3(this.path.map((p) => p.pos), false, 'centripetal');
    const geometry = new THREE.BufferGeometry().setFromPoints(this.curve.getSpacedPoints(Math.min(2000, this.path.length * 8)));
    this.pathLine = new THREE.Line(geometry, new THREE.LineBasicMaterial({ color: 0x4d8bf5, transparent: true, opacity: 0.8, depthTest: false }));
    this.pathLine.renderOrder = 10;
    this.pathLine.visible = this.settings.path;
    this.scene.add(this.pathLine);
  }

  bounds() {
    const b = this.model?.meta?.bounds;
    if (b && b.min && b.max) return new THREE.Box3(new THREE.Vector3(...b.min), new THREE.Vector3(...b.max));
    return new THREE.Box3(new THREE.Vector3(-2, -2, 0), new THREE.Vector3(2, 2, 2));
  }

  setupCut(meta) {
    const box = this.bounds();
    const floor = meta.floor_z ?? 0;
    this.cutRange = { min: floor + 0.1, max: Math.max(box.max.z, floor + 0.5) };
    Object.assign(this.el.cut, { min: this.cutRange.min, max: this.cutRange.max, step: 0.05 });
    const value = this.settings.cut == null ? this.cutRange.max : THREE.MathUtils.clamp(this.settings.cut, this.cutRange.min, this.cutRange.max);
    this.el.cut.value = value;
    this.applyCut(value);
  }

  applyCut(value) {
    const off = !this.cutRange || value >= this.cutRange.max - 1e-6;
    this.settings.cut = off ? null : value;
    this.el.cutValue.textContent = off ? 'Off' : `${value.toFixed(2)} m`;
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
      ? `Drag to look · W A S D to move · Q / E down / up · Shift faster · wheel: speed ${this.fly.speed.toFixed(2)} m/s`
      : 'Drag to rotate · right-drag to pan · wheel to zoom';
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

  startTour() {
    if (!this.curve) {
      this.message('This model has no camera path.', 'bad');
      return;
    }
    this.tour = { s: 0, length: this.curve.getLength() };
    this.el.tour.setAttribute('aria-pressed', 'true');
    this.el.tour.textContent = 'Stop camera path';
  }

  stopTour() {
    if (!this.tour) return;
    this.tour = null;
    this.el.tour.setAttribute('aria-pressed', 'false');
    this.el.tour.textContent = 'Fly camera path';
    if (this.settings.mode === 'fly') this.fly.syncFromCamera();
    else this.setMode('orbit');
  }

  updateTour(dt) {
    const t = this.tour;
    t.s += TOUR_SPEED * dt;
    if (t.s >= t.length) {
      this.stopTour();
      return;
    }
    const u = t.s / t.length;
    const pos = this.curve.getPointAt(u);
    // view direction: the recorded camera directions, blended between the two nearest keyframes
    const f = u * (this.path.length - 1);
    const i = Math.min(Math.floor(f), this.path.length - 2);
    const dir = this.path[i].dir.clone().lerp(this.path[i + 1].dir, f - i).normalize();
    // smooth it, the robot turned in jerks
    this.tourDir = this.tourDir ? this.tourDir.lerp(dir, Math.min(1, dt * 3)).normalize() : dir;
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
    this.renderer.render(this.scene, this.camera);
  };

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
    if (this.fly) this.fly.keys.clear();
  }
}
