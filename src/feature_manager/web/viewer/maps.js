// Stored 2D maps in the 3D Map tab. "Maps" opens the panel: save the current map under a name,
// load a stored one, delete one. Loading finds the robot on the stored map with the lidar
// (localize.py). When that is not certain, nothing is loaded yet: the map's picture opens with the
// best guess, and the user confirms it or places the robot (press where it stands, drag towards
// where it faces). Maps are slam_toolbox pose graphs, stored on the robot (see maps.py).

import { post, request } from './goal.js';

const DRAG_PX = 10;

function formatDate(seconds) {
  if (!seconds) return '';
  return new Date(seconds * 1000).toLocaleString(undefined, {
    day: 'numeric', month: 'short', hour: '2-digit', minute: '2-digit' });
}

const imageUrl = (map) => `api/maps/${encodeURIComponent(map.name)}/image?v=${map.saved_at || 0}`;

export class MapsPanel {
  constructor(viewer) {
    this.viewer = viewer;
    const $ = (sel) => viewer.root.querySelector(sel);
    this.el = {
      open: $('.maps-open'), panel: $('.maps-panel'), close: $('.maps-close'), name: $('.maps-name'),
      save: $('.maps-save'), message: $('.maps-message'), list: $('.maps-list'),
    };
    if (!this.el.panel || !this.el.open) throw new Error('index.html has no maps panel');
    this.dialog = new PlaceDialog(document.getElementById('place-dialog'));
    this.maps = [];
    this.loaded = null;
    this.busy = false;
    this.editing = false;

    this.el.open.addEventListener('click', () => (this.editing ? this.close() : this.open()));
    this.el.close.addEventListener('click', () => this.close());
    this.el.save.addEventListener('click', () => this.save());
    this.el.name.addEventListener('keydown', (e) => { if (e.key === 'Enter') this.save(); });
    this.render();
  }

  open() {
    if (this.viewer.goal) this.viewer.goal.setMode('idle');
    if (this.viewer.trajectory) this.viewer.trajectory.close();
    this.editing = true;
    this.render();
    this.refresh();
  }

  close() {
    this.editing = false;
    this.render();
  }

  say(text, tone = '') {
    this.el.message.textContent = text;
    this.el.message.dataset.tone = tone;
  }

  async refresh() {
    try {
      const data = await request('GET', 'api/maps');
      this.maps = data.maps;
      this.loaded = data.loaded;
    } catch (err) {
      this.say(`Could not list the maps: ${err.message}`, 'bad');
    }
    this.renderList();
  }

  setBusy(busy) {
    this.busy = busy;
    this.render();
    this.renderList();
  }

  async save(overwrite = false) {
    const name = this.el.name.value.trim();
    if (!name) {
      this.say('Enter a name for the map.', 'bad');
      this.el.name.focus();
      return;
    }
    this.setBusy(true);
    this.say('Saving…');
    let retry = false;
    try {
      await post('api/maps', { name, overwrite });
      this.say(`Saved “${name}”.`, 'ok');
      this.el.name.value = '';
    } catch (err) {
      retry = !overwrite && /exists already/.test(err.message)
        && confirm(`Replace the stored map “${name}” with the current map?`);
      if (!retry) this.say(`Not saved: ${err.message}`, 'bad');
    } finally {
      this.setBusy(false);
    }
    if (retry) await this.save(true);
    else this.refresh();
  }

  async load(map) {
    const ok = confirm(`Load the map “${map.name}”?\n\nIt replaces the current map; save that `
      + 'first if you still need it. A running navigation goal is stopped.');
    if (!ok) return;
    this.setBusy(true);
    this.say('Finding the robot on the map…');
    let res;
    try {
      res = await post(`api/maps/${encodeURIComponent(map.name)}/load`, {});
    } catch (err) {
      this.say(`Not loaded: ${err.message}`, 'bad');
      this.setBusy(false);
      return;
    }
    this.setBusy(false);
    if (res.loaded) {
      this.done(res);
      this.refresh();
      return;
    }
    // Not certain: the user confirms the best guess or places the robot
    const m = res.match;
    this.say('');
    const text = m.ok
      ? `${m.message} Press where the robot stands and drag towards where it faces to change it.`
      : `${m.message} Place the robot by hand: press where it stands and drag towards where it faces.`;
    await this.place(map, m.score > 0 ? m : null, text);
  }

  // Ask for the robot's pose on the map, then load the map with it
  async place(map, pose, text) {
    const chosen = await this.dialog.ask(map, pose, text);
    if (!chosen) {
      this.say('Not loaded. The current map stays.');
      return;
    }
    this.setBusy(true);
    this.say('Loading…');
    try {
      this.done(await post(`api/maps/${encodeURIComponent(map.name)}/load`, { pose: chosen }));
    } catch (err) {
      this.say(`Not loaded: ${err.message}`, 'bad');
    } finally {
      this.setBusy(false);
      this.refresh();
    }
  }

  done(res) {
    this.loaded = res;
    const how = res.match ? res.match.message : 'Robot placed by hand.';
    this.say(`Loaded “${res.name}”. ${how} The map appears in a few seconds.`, 'ok');
  }

  async remove(map) {
    if (!confirm(`Delete the stored map “${map.name}”?`)) return;
    try {
      await request('DELETE', `api/maps/${encodeURIComponent(map.name)}`);
      this.say(`Deleted “${map.name}”.`);
    } catch (err) {
      this.say(`Not deleted: ${err.message}`, 'bad');
    }
    this.refresh();
  }

  render() {
    const { open, panel, save, name } = this.el;
    open.setAttribute('aria-pressed', String(this.editing));
    panel.hidden = !this.editing;
    save.disabled = this.busy;
    name.disabled = this.busy;
  }

  renderList() {
    const list = this.el.list;
    if (!this.maps.length) {
      const empty = document.createElement('li');
      empty.className = 'maps-empty';
      empty.textContent = 'No stored maps yet.';
      list.replaceChildren(empty);
      return;
    }
    list.replaceChildren(...this.maps.map((map) => {
      const item = document.createElement('li');
      item.className = 'maps-item';
      const thumb = document.createElement('img');
      thumb.className = 'maps-thumb';
      thumb.alt = '';
      if (map.preview) thumb.src = imageUrl(map);
      const text = document.createElement('div');
      text.className = 'maps-text';
      const title = document.createElement('strong');
      title.textContent = map.name;
      const meta = document.createElement('span');
      const size = map.width_m ? `${map.width_m} × ${map.height_m} m` : '';
      meta.textContent = [formatDate(map.saved_at), size].filter(Boolean).join(' · ');
      text.append(title, meta);
      const loaded = this.loaded && this.loaded.name === map.name && this.loaded.pose;
      if (loaded) {
        const badge = document.createElement('span');
        badge.className = 'maps-badge';
        badge.textContent = 'loaded';
        text.append(badge);
      }
      const actions = document.createElement('div');
      actions.className = 'maps-actions';
      const button = (label, cls, fn) => {
        const b = document.createElement('button');
        b.type = 'button';
        b.className = `btn ${cls}`;
        b.textContent = label;
        b.disabled = this.busy;
        b.addEventListener('click', fn);
        actions.append(b);
      };
      button('Load', 'primary', () => this.load(map));
      if (loaded) {
        button('Move robot', '', () => this.place(map, this.loaded.pose,
          'Press where the robot stands and drag towards where it faces. The map is loaded again '
          + 'with the robot there.'));
      }
      button('Delete', 'danger', () => this.remove(map));
      item.append(thumb, text, actions);
      return item;
    }));
  }
}

// The stored map's picture; the robot is placed like a goal: press, drag towards the heading
class PlaceDialog {
  constructor(dialog) {
    this.dialog = dialog;
    const $ = (sel) => dialog.querySelector(sel);
    this.el = {
      title: $('.place-title'), text: $('.place-text'), stage: $('.place-stage'),
      canvas: $('canvas'), ok: $('.place-ok'), cancel: $('.place-cancel'),
    };
    this.image = new Image();
    this.image.addEventListener('load', () => this.draw());
    this.pose = null;
    this.drag = null;
    const c = this.el.canvas;
    c.addEventListener('pointerdown', (e) => this.down(e));
    c.addEventListener('pointermove', (e) => this.move(e));
    c.addEventListener('pointerup', (e) => this.up(e));
    c.addEventListener('pointercancel', (e) => this.up(e));
    this.el.ok.addEventListener('click', () => this.finish(this.pose));
    this.el.cancel.addEventListener('click', () => this.finish(null));
    dialog.addEventListener('cancel', (e) => { e.preventDefault(); this.finish(null); });
    new ResizeObserver(() => this.draw()).observe(this.el.stage);
  }

  // Resolves with {x, y, yaw} in the map's frame, or null when canceled
  ask(map, pose, text) {
    this.map = map;
    this.pose = pose ? { x: pose.x, y: pose.y, yaw: pose.yaw } : null;
    this.el.title.textContent = `Where is the robot on “${map.name}”?`;
    this.el.text.textContent = text;
    this.image.src = imageUrl(map);
    this.dialog.showModal();
    this.render();
    return new Promise((resolve) => { this.resolve = resolve; });
  }

  finish(pose) {
    if (!this.resolve) return;
    this.dialog.close();
    const resolve = this.resolve;
    this.resolve = null;
    resolve(pose);
  }

  render() {
    this.el.ok.disabled = !this.pose;
    this.draw();
  }

  // Where the image is in the canvas (CSS pixels)
  layout() {
    const w = this.el.stage.clientWidth;
    const h = this.el.stage.clientHeight;
    const iw = this.image.naturalWidth || this.map.width || 1;
    const ih = this.image.naturalHeight || this.map.height || 1;
    const scale = Math.min(w / iw, h / ih);
    return { w, h, iw, ih, scale, left: (w - iw * scale) / 2, top: (h - ih * scale) / 2 };
  }

  toMap(e) {
    const l = this.layout();
    const r = this.el.canvas.getBoundingClientRect();
    const col = (e.clientX - r.left - l.left) / l.scale;
    const row = (e.clientY - r.top - l.top) / l.scale;
    const res = this.map.resolution;
    return { x: this.map.origin[0] + col * res, y: this.map.origin[1] + (l.ih - row) * res };
  }

  toCanvas(x, y) {
    const l = this.layout();
    const res = this.map.resolution;
    return [l.left + ((x - this.map.origin[0]) / res) * l.scale,
      l.top + (l.ih - (y - this.map.origin[1]) / res) * l.scale];
  }

  down(e) {
    if (e.pointerType === 'mouse' && e.button !== 0) return;
    e.preventDefault();
    this.el.canvas.setPointerCapture(e.pointerId);
    const p = this.toMap(e);
    this.drag = { id: e.pointerId, x0: e.clientX, y0: e.clientY, at: p };
    this.pose = { x: p.x, y: p.y, yaw: this.pose ? this.pose.yaw : 0 };
    this.render();
  }

  move(e) {
    const d = this.drag;
    if (!d || e.pointerId !== d.id) return;
    if (Math.hypot(e.clientX - d.x0, e.clientY - d.y0) < DRAG_PX) return;
    const p = this.toMap(e);
    this.pose = { ...this.pose, yaw: Math.atan2(p.y - d.at.y, p.x - d.at.x) };
    this.render();
  }

  up(e) {
    if (this.drag && e.pointerId === this.drag.id) this.drag = null;
  }

  draw() {
    if (!this.map) return;
    const c = this.el.canvas;
    const l = this.layout();
    const ratio = window.devicePixelRatio || 1;
    c.width = Math.round(l.w * ratio);
    c.height = Math.round(l.h * ratio);
    const ctx = c.getContext('2d');
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, l.w, l.h);
    ctx.imageSmoothingEnabled = false;
    if (this.image.complete && this.image.naturalWidth) {
      ctx.drawImage(this.image, l.left, l.top, l.iw * l.scale, l.ih * l.scale);
    }
    if (!this.pose) return;
    // The robot: a circle of its size (at least 10 px) and an arrow for the heading
    const [x, y] = this.toCanvas(this.pose.x, this.pose.y);
    const radius = Math.max(10, (0.2 / this.map.resolution) * l.scale);
    const yaw = -this.pose.yaw; // the canvas' y axis points down
    const at = (d, a = yaw) => [x + Math.cos(a) * d, y + Math.sin(a) * d];
    ctx.fillStyle = 'rgb(37 99 235 / 30%)';
    ctx.strokeStyle = '#2563eb';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.arc(x, y, radius, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    const tip = radius * 2.2;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(...at(tip));
    ctx.stroke();
    const [tx, ty] = at(tip);
    ctx.fillStyle = '#2563eb';
    ctx.beginPath();
    ctx.moveTo(...at(tip + 8));
    ctx.lineTo(tx + Math.cos(yaw + 2.5) * 9, ty + Math.sin(yaw + 2.5) * 9);
    ctx.lineTo(tx + Math.cos(yaw - 2.5) * 9, ty + Math.sin(yaw - 2.5) * 9);
    ctx.fill();
  }
}
