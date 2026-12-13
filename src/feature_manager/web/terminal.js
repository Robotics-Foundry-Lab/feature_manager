// Terminal tab: shells on the robot, drawn by xterm.js.
// Output streams over SSE (base64 bytes with a stream offset), keystrokes go out as POSTs.
// Each shell keeps its own xterm, so switching between them keeps the screen; only the visible
// one streams. A shell lives on the server until it exits or is ended here.

import { Terminal } from './vendor/xterm.module.js';
import { FitAddon } from './vendor/xterm-addon-fit.module.js';

const $ = (root, sel) => root.querySelector(sel);

const THEME = {
  background: '#0b0f14',
  foreground: '#d6dde6',
  cursor: '#7aa7ff',
  cursorAccent: '#0b0f14',
  selectionBackground: '#2b4a7a',
  black: '#1c2128', red: '#ff6b66', green: '#3ccf86', yellow: '#f0b350',
  blue: '#5b9bff', magenta: '#c591ff', cyan: '#4fd1d9', white: '#d6dde6',
  brightBlack: '#5c6773', brightRed: '#ff8a85', brightGreen: '#6ee7a8', brightYellow: '#f5c26b',
  brightBlue: '#8ab8ff', brightMagenta: '#d7b3ff', brightCyan: '#7fe3e9', brightWhite: '#ffffff',
};

const KEYS = {
  esc: '\x1b', tab: '\t', 'ctrl-c': '\x03', 'ctrl-d': '\x04',
  up: '\x1b[A', down: '\x1b[B', right: '\x1b[C', left: '\x1b[D', pipe: '|', tilde: '~',
};

function base64Bytes(text) {
  const raw = atob(text);
  const bytes = new Uint8Array(raw.length);
  for (let i = 0; i < raw.length; i++) bytes[i] = raw.charCodeAt(i);
  return bytes;
}

async function api(path, options = {}) {
  const res = await fetch(path, {
    ...options,
    headers: options.body ? { 'Content-Type': 'application/json' } : undefined,
  });
  const data = await res.json().catch(() => ({}));
  if (!res.ok) {
    const err = new Error(data.detail || res.statusText);
    err.status = res.status;
    throw err;
  }
  return data;
}

function copyText(text) {
  if (navigator.clipboard && window.isSecureContext) return navigator.clipboard.writeText(text);
  // Plain http on the robot's address is no secure context: use the old way
  const area = document.createElement('textarea');
  area.value = text;
  area.style.position = 'fixed';
  area.style.opacity = '0';
  document.body.append(area);
  area.select();
  document.execCommand('copy');
  area.remove();
  return Promise.resolve();
}

class Shell {
  constructor(view, info) {
    this.view = view;
    this.info = info;
    this.offset = 0;
    this.source = null;
    this.retry = null;
    this.pending = '';
    this.sending = false;

    this.el = document.createElement('div');
    this.el.className = 'term-screen';
    this.el.hidden = true;
    view.screens.append(this.el);

    this.term = new Terminal({
      fontFamily: '"JetBrains Mono", ui-monospace, "SFMono-Regular", Menlo, Consolas, monospace',
      fontSize: window.matchMedia('(max-width: 640px)').matches ? 12 : 13.5,
      lineHeight: 1.15,
      cursorBlink: true,
      scrollback: 5000,
      theme: THEME,
      allowProposedApi: false,
    });
    this.fit = new FitAddon();
    this.term.loadAddon(this.fit);
    this.term.open(this.el);
    this.term.onData((data) => this.send(data));
    this.term.onResize(({ cols, rows }) => this.sendSize(cols, rows));
    this.term.attachCustomKeyEventHandler((ev) => {
      if (ev.type !== 'keydown' || !ev.ctrlKey || !ev.shiftKey) return true;
      if (ev.code === 'KeyC') {
        if (this.term.hasSelection()) copyText(this.term.getSelection());
        return false;
      }
      if (ev.code === 'KeyV') return false; // the browser pastes into xterm itself
      return true;
    });
  }

  // ------------------------------------------------------------ input

  send(data) {
    if (this.info.exited) return;
    if (this.view.ctrlLatched && data.length === 1) {
      // Extra-key Ctrl from the phone key bar: turn the next letter into its control code
      const code = data.toUpperCase().charCodeAt(0);
      if (code >= 64 && code <= 95) data = String.fromCharCode(code - 64);
      this.view.setCtrl(false);
    }
    this.pending += data;
    this.flush();
  }

  // One request at a time keeps the order; keys typed meanwhile go out together
  async flush() {
    if (this.sending || !this.pending) return;
    this.sending = true;
    const data = this.pending;
    this.pending = '';
    try {
      await api(`api/terminal/${this.info.id}/input`, {
        method: 'POST', body: JSON.stringify({ data }),
      });
    } catch (err) {
      if (err.status === 404) this.gone();
      else this.view.setState(`input failed: ${err.message}`, 'bad');
    } finally {
      this.sending = false;
      if (this.pending) this.flush();
    }
  }

  sendSize(cols, rows) {
    clearTimeout(this.sizeTimer);
    this.sizeTimer = setTimeout(() => {
      if (this.info.exited) return;
      api(`api/terminal/${this.info.id}/resize`, {
        method: 'POST', body: JSON.stringify({ cols, rows }),
      }).catch(() => {});
    }, 120);
  }

  // ------------------------------------------------------------ output

  connect() {
    this.disconnect();
    if (this.info.exited) return;
    const source = new EventSource(`api/terminal/${this.info.id}/stream?offset=${this.offset}`);
    this.source = source;
    source.addEventListener('open', () => this.view.renderToolbar());
    source.addEventListener('data', (ev) => {
      const msg = JSON.parse(ev.data);
      this.term.write(base64Bytes(msg.data));
      this.offset = msg.offset;
    });
    source.addEventListener('exit', (ev) => {
      const { exit_code: code } = JSON.parse(ev.data);
      this.disconnect();
      this.markExited(code);
    });
    source.onerror = () => {
      // EventSource would reconnect with the old offset and repeat output: reconnect ourselves
      this.disconnect();
      this.view.setState('reconnecting…', 'warn');
      this.retry = setTimeout(() => this.reconnect(), 2000);
    };
  }

  async reconnect() {
    try {
      const { sessions } = await api('api/terminal');
      const info = sessions.find((s) => s.id === this.info.id);
      if (!info) return this.gone();
      this.info = info;
      if (info.exited) return this.markExited(info.exit_code);
      if (this.view.active === this) this.connect();
    } catch {
      this.retry = setTimeout(() => this.reconnect(), 3000);
    }
    return undefined;
  }

  disconnect() {
    clearTimeout(this.retry);
    if (this.source) this.source.close();
    this.source = null;
  }

  markExited(code) {
    if (!this.info.exited) {
      this.term.write(`\r\n\x1b[2m[shell ended${code != null ? `, exit code ${code}` : ''}]\x1b[0m\r\n`);
    }
    this.info = { ...this.info, exited: true, exit_code: code };
    this.view.renderList();
    this.view.renderToolbar();
  }

  gone() {
    // The server restarted or someone else ended the shell
    this.disconnect();
    this.markExited(this.info.exit_code);
  }

  show() {
    this.el.hidden = false;
    this.fitNow();
    this.connect();
    this.term.focus();
  }

  hide() {
    this.el.hidden = true;
    this.disconnect();
  }

  fitNow() {
    if (this.el.hidden || !this.el.clientWidth) return;
    try { this.fit.fit(); } catch { /* not laid out yet */ }
  }

  dispose() {
    this.disconnect();
    this.term.dispose();
    this.el.remove();
  }
}

export class TerminalView {
  constructor(root) {
    this.root = root;
    this.shells = new Map();   // id -> Shell
    this.active = null;
    this.targets = [];
    this.running = false;
    this.ctrlLatched = false;

    this.screens = $(root, '.term-screens');
    this.list = $(root, '.term-sessions');
    this.targetSelect = $(root, '.term-target');
    this.message = $(root, '.term-message');
    this.title = $(root, '.term-title');
    this.state = $(root, '.term-state');
    this.dot = $(root, '.term-status-dot');
    this.empty = $(root, '.term-empty');

    $(root, '.term-new').addEventListener('submit', (ev) => {
      ev.preventDefault();
      this.open(this.targetSelect.value);
    });
    this.targetSelect.addEventListener('focus', () => this.refresh().catch(() => {}));
    $(root, '.term-close').addEventListener('click', () => this.closeActive());
    $(root, '.term-copy').addEventListener('click', () => {
      if (this.active && this.active.term.hasSelection()) {
        copyText(this.active.term.getSelection());
        this.setState('copied', 'ok');
      }
      if (this.active) this.active.term.focus();
    });
    for (const btn of root.querySelectorAll('[data-key]')) {
      // Keep the focus (and the phone keyboard) in the terminal
      btn.addEventListener('pointerdown', (ev) => ev.preventDefault());
      btn.addEventListener('click', () => this.extraKey(btn.dataset.key));
    }
    new ResizeObserver(() => { if (this.active) this.active.fitNow(); }).observe(this.screens);
    this.fontReady = document.fonts
      ? document.fonts.load('13px "JetBrains Mono"').catch(() => {}) : Promise.resolve();
  }

  async start(target) {
    this.running = true;
    await this.fontReady;
    try {
      const sessions = await this.refresh();
      const live = sessions.filter((s) => !s.exited);
      if (target) {
        await this.open(target);
      } else if (this.active && this.shells.has(this.active.info.id)) {
        this.select(this.active.info.id);
      } else if (live.length) {
        this.select(live[live.length - 1].id);
      } else {
        // First visit: a shell on the Jetson itself if the server offers it
        await this.open(this.targets.length ? this.targets[0].id : 'local');
      }
    } catch (err) {
      this.showEmpty('The terminal is not available', err.message);
    }
  }

  stop() {
    this.running = false;
    if (this.active) this.active.disconnect();
  }

  statusChanged() {
    // A feature started or stopped: the targets change
    if (this.running) this.refresh().catch(() => {});
  }

  async refresh() {
    const { sessions, targets } = await api('api/terminal');
    this.targets = targets;
    for (const info of sessions) {
      const shell = this.shells.get(info.id);
      if (shell) {
        if (info.exited && !shell.info.exited) shell.markExited(info.exit_code);
      } else {
        this.shells.set(info.id, new Shell(this, info));
      }
    }
    // Shells ended elsewhere disappear, except an exited one still on screen
    for (const [id, shell] of this.shells) {
      if (!sessions.some((s) => s.id === id) && shell !== this.active) {
        shell.dispose();
        this.shells.delete(id);
      }
    }
    this.renderTargets();
    this.renderList();
    return sessions;
  }

  async open(target) {
    this.message.textContent = '';
    try {
      const size = this.active ? { cols: this.active.term.cols, rows: this.active.term.rows }
        : { cols: 100, rows: 30 };
      const info = await api('api/terminal', {
        method: 'POST', body: JSON.stringify({ target, ...size }),
      });
      this.shells.set(info.id, new Shell(this, info));
      this.select(info.id);
      this.refresh().catch(() => {});
    } catch (err) {
      this.message.textContent = err.message;
    }
  }

  select(id) {
    const shell = this.shells.get(id);
    if (!shell) return;
    if (this.active && this.active !== shell) this.active.hide();
    this.active = shell;
    this.empty.hidden = true;
    shell.show();
    this.renderList();
    this.renderToolbar();
  }

  async closeActive() {
    const shell = this.active;
    if (!shell) return;
    if (!shell.info.exited && !window.confirm(`End the shell in ${shell.info.title}?`)) return;
    try {
      if (!shell.info.exited) await api(`api/terminal/${shell.info.id}`, { method: 'DELETE' });
    } catch (err) {
      if (err.status !== 404) {
        this.setState(err.message, 'bad');
        return;
      }
    }
    await this.forget(shell);
  }

  async forget(shell) {
    shell.dispose();
    this.shells.delete(shell.info.id);
    this.active = null;
    const remaining = [...this.shells.values()];
    if (remaining.length) this.select(remaining[remaining.length - 1].info.id);
    else {
      this.renderList();
      this.renderToolbar();
      this.showEmpty('No shell open', 'Open one in the feature manager or in a running feature container.');
    }
    this.refresh().catch(() => {});
  }

  showEmpty(title, text) {
    this.empty.hidden = false;
    $(this.empty, 'strong').textContent = title;
    $(this.empty, 'p').textContent = text;
  }

  extraKey(key) {
    if (!this.active) return;
    if (key === 'ctrl') {
      this.setCtrl(!this.ctrlLatched);
      return;
    }
    this.active.send(KEYS[key]);
    this.active.term.focus();
  }

  setCtrl(on) {
    this.ctrlLatched = on;
    $(this.root, '[data-key="ctrl"]').setAttribute('aria-pressed', String(on));
  }

  // ------------------------------------------------------------ rendering

  renderTargets() {
    const previous = this.targetSelect.value;
    this.targetSelect.replaceChildren(...this.targets.map((t) => {
      const o = document.createElement('option');
      o.value = t.id;
      o.textContent = t.label;
      o.title = t.detail;
      return o;
    }));
    if (this.targets.some((t) => t.id === previous)) this.targetSelect.value = previous;
  }

  renderList() {
    const shells = [...this.shells.values()];
    $(this.root, '.term-count').textContent = shells.length ? String(shells.length) : '';
    this.list.replaceChildren(...shells.map((shell) => {
      const li = document.createElement('li');
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'term-session';
      btn.setAttribute('aria-current', String(shell === this.active));
      btn.dataset.state = shell.info.exited ? 'exited' : 'live';
      const dot = document.createElement('span');
      dot.className = 'term-session-dot';
      const name = document.createElement('span');
      name.className = 'term-session-name';
      name.textContent = shell.info.title;
      const meta = document.createElement('span');
      meta.className = 'term-session-meta';
      meta.textContent = shell.info.exited ? 'ended'
        : `since ${new Date(shell.info.created * 1000).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' })}`;
      btn.append(dot, name, meta);
      btn.addEventListener('click', () => this.select(shell.info.id));
      li.append(btn);
      return li;
    }));
    if (!shells.length) {
      const li = document.createElement('li');
      li.className = 'term-none';
      li.textContent = 'No shells open';
      this.list.append(li);
    }
  }

  renderToolbar() {
    const shell = this.active;
    this.title.textContent = shell ? shell.info.title : 'No shell';
    const exited = shell && shell.info.exited;
    this.dot.dataset.state = !shell ? 'none' : exited ? 'exited' : 'live';
    this.setState(!shell ? '' : exited ? 'ended' : 'connected', exited ? 'idle' : 'ok');
    const close = $(this.root, '.term-close');
    close.disabled = !shell;
    $(close, 'span').textContent = exited ? 'Remove' : 'End shell';
    $(this.root, '.term-copy').disabled = !shell;
  }

  setState(text, tone) {
    this.state.textContent = text;
    this.state.dataset.tone = tone || '';
  }
}
