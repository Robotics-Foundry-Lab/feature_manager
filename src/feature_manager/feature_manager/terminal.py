"""Interactive shells for the web UI's Terminal tab.

Every session is a bash on a pseudo terminal: in the feature manager's own container,
`docker exec` into a running feature container, or a login shell on the Jetson itself. Output
is kept in a scrollback buffer, so a browser can leave and reattach (tab switch, reload,
second device) without losing the screen.
The web layer streams the buffer over SSE and sends keystrokes with POST.
"""

import fcntl
import logging
import os
from pathlib import Path
import pty
import re
import secrets
import signal
import struct
import subprocess
import termios
import threading
import time
from typing import Callable, Dict, List, Optional, Tuple

LOG = logging.getLogger('feature_manager.terminal')

SCROLLBACK_BYTES = 512 * 1024
MAX_SESSIONS = 8
DETACHED_TTL_S = 24 * 3600   # a shell nobody looked at for a day is closed
READ_CHUNK = 64 * 1024

# Prefer bash, but some feature images only have sh
CONTAINER_SHELL = ['sh', '-c',
                   'if command -v bash >/dev/null; then exec bash -l; else exec sh -l; fi']


# A shell on the Jetson: the container cannot see the host's processes, so a short-lived helper
# container (own image, host PID namespace) enters PID 1's namespaces and logs in the workspace
# owner. That is a normal login: sudo still asks for the password.
HOST_SHELL_PREFIX = 'fm-host-shell-'
# The pty belongs to the container's /dev/pts, which the host does not see: `script` opens a
# host pty, so tty, tmux and screen work, and passes window size changes on. It must run outside
# `su -c`, whose new session would never get those changes.
HOST_LOGIN = 'exec script -qfec "su -l $(id -nu {uid})" /dev/null'


def _own_image() -> Optional[str]:
    """Image id of the container this process runs in, None outside docker."""
    try:
        text = Path('/proc/self/mountinfo').read_text()
    except OSError:
        return None
    match = re.search(r'/containers/([0-9a-f]{64})/', text)
    if not match:
        return None
    try:
        out = subprocess.run(['docker', 'inspect', '-f', '{{.Image}}', match.group(1)],
                             capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.TimeoutExpired):
        return None
    return out.stdout.strip() or None


def _remove_container(name: str):
    subprocess.run(['docker', 'rm', '-f', name], capture_output=True, timeout=30)


def _set_ctty():
    # Runs in the child between fork and exec: new session with the pty as controlling
    # terminal, so job control and Ctrl+C work
    os.setsid()
    fcntl.ioctl(0, termios.TIOCSCTTY, 0)


class TerminalSession:
    """One shell process on a pty, with its output buffer."""

    def __init__(self, target: str, title: str, argv: List[str], cwd: Optional[str],
                 cols: int, rows: int, session_id: Optional[str] = None,
                 cleanup: Optional[Callable[[], None]] = None):
        self.id = session_id or secrets.token_urlsafe(12)
        self._cleanup = cleanup
        self.target = target
        self.title = title
        self.created = time.time()
        self.exit_code: Optional[int] = None
        self.clients = 0
        self.last_detached = time.time()

        self._lock = threading.Lock()
        self._buffer = bytearray()
        self._start = 0          # stream offset of _buffer[0]
        self._waiters: List[Callable[[], None]] = []

        master, slave = pty.openpty()
        self._fd = master
        self._resize(cols, rows)
        env = dict(os.environ, TERM='xterm-256color', COLORTERM='truecolor')
        try:
            self._proc = subprocess.Popen(
                argv, stdin=slave, stdout=slave, stderr=slave, cwd=cwd, env=env,
                preexec_fn=_set_ctty, close_fds=True)
        except OSError:
            os.close(master)
            raise
        finally:
            os.close(slave)
        threading.Thread(target=self._read_loop, name=f'term-{self.id[:6]}', daemon=True).start()

    # ------------------------------------------------------------------ output

    @property
    def end(self) -> int:
        return self._start + len(self._buffer)

    @property
    def exited(self) -> bool:
        return self.exit_code is not None

    def _read_loop(self):
        while True:
            try:
                data = os.read(self._fd, READ_CHUNK)
            except OSError:      # EIO: the shell and all its children closed the pty
                data = b''
            if not data:
                break
            with self._lock:
                self._buffer += data
                overflow = len(self._buffer) - SCROLLBACK_BYTES
                if overflow > 0:
                    del self._buffer[:overflow]
                    self._start += overflow
            self._notify()
        try:
            self.exit_code = self._proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self._proc.kill()
            self.exit_code = self._proc.wait()
        try:
            os.close(self._fd)
        except OSError:
            pass
        LOG.info('Terminal %s (%s) exited with %s', self.id[:6], self.title, self.exit_code)
        self._run_cleanup()
        self._notify()

    def _run_cleanup(self):
        cleanup, self._cleanup = self._cleanup, None
        if cleanup:
            try:
                cleanup()
            except Exception:  # noqa: B902 - best effort, e.g. docker unreachable
                LOG.exception('Cleanup of terminal %s failed', self.id[:6])

    def _notify(self):
        with self._lock:
            waiters = list(self._waiters)
        for wake in waiters:
            wake()

    def add_waiter(self, wake: Callable[[], None]):
        with self._lock:
            self._waiters.append(wake)
            self.clients += 1

    def remove_waiter(self, wake: Callable[[], None]):
        with self._lock:
            self._waiters.remove(wake)
            self.clients -= 1
            if not self.clients:
                self.last_detached = time.time()

    def read(self, offset: int) -> Tuple[bytes, int]:
        """Output from `offset` on (or from the oldest kept byte), and the new offset."""
        with self._lock:
            offset = max(offset, self._start)
            return bytes(self._buffer[offset - self._start:]), self._start + len(self._buffer)

    # ------------------------------------------------------------------ input

    def write(self, data: bytes):
        if self.exited:
            raise RuntimeError('The shell has exited.')
        view = memoryview(data)
        while view:
            written = os.write(self._fd, view)
            view = view[written:]

    def _resize(self, cols: int, rows: int):
        cols = max(2, min(int(cols), 1000))
        rows = max(2, min(int(rows), 500))
        fcntl.ioctl(self._fd, termios.TIOCSWINSZ, struct.pack('HHHH', rows, cols, 0, 0))

    def resize(self, cols: int, rows: int):
        if not self.exited:
            self._resize(cols, rows)  # the kernel sends SIGWINCH to the shell

    def close(self):
        if self.exited:
            return
        if self._cleanup:
            # The helper container outlives its docker CLI: remove it, which ends the shell
            threading.Thread(target=self._run_cleanup, daemon=True).start()
        try:
            os.killpg(self._proc.pid, signal.SIGHUP)
        except ProcessLookupError:
            return

        def force():
            if not self.exited:
                try:
                    os.killpg(self._proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
        threading.Timer(3.0, force).start()

    def to_dict(self) -> Dict:
        return {
            'id': self.id,
            'target': self.target,
            'title': self.title,
            'created': self.created,
            'exited': self.exited,
            'exit_code': self.exit_code,
            'clients': self.clients,
        }


class TerminalManager:
    """Creates, finds and cleans up the shells; `targets` lists where a shell can run."""

    def __init__(self, controller, workspace_root: Optional[Path] = None):
        self.controller = controller
        self.workspace_root = workspace_root
        self._sessions: Dict[str, TerminalSession] = {}
        self._lock = threading.Lock()
        self._image = _own_image()
        self.host_uid = workspace_root.stat().st_uid if workspace_root and \
            workspace_root.is_dir() else 1000
        if self._image:
            # Helpers left over from a crash or restart still hold root shells: end them
            threading.Thread(target=self._remove_stale_helpers, daemon=True).start()
        else:
            LOG.info('Not running in a container: no shell on the host')

    def _remove_stale_helpers(self):
        try:
            out = subprocess.run(['docker', 'ps', '-aq', '--filter', f'name={HOST_SHELL_PREFIX}'],
                                 capture_output=True, text=True, timeout=30)
            for container in out.stdout.split():
                _remove_container(container)
        except (OSError, subprocess.TimeoutExpired):
            pass

    def targets(self) -> List[Dict]:
        out = [{'id': 'local', 'label': 'Feature manager', 'detail': 'bash in this container'}]
        if self._image:
            out.insert(0, {'id': 'host', 'label': 'Jetson (host)',
                           'detail': f'login shell on the Jetson as uid {self.host_uid}'})
        status = self.controller.snapshot().get('features', {})
        for feature in self.controller.config.features.values():
            if (status.get(feature.id) or {}).get('running'):
                out.append({'id': feature.id, 'label': feature.display_name,
                            'detail': f'docker exec {feature.container}'})
        return out

    def list(self) -> List[Dict]:
        self._reap()
        with self._lock:
            return [s.to_dict() for s in sorted(self._sessions.values(), key=lambda s: s.created)]

    def get(self, session_id: str) -> TerminalSession:
        with self._lock:
            session = self._sessions.get(session_id)
        if session is None:
            raise KeyError(f'No terminal {session_id}')
        return session

    def create(self, target: str, cols: int = 80, rows: int = 24) -> TerminalSession:
        self._reap()
        with self._lock:
            if sum(not s.exited for s in self._sessions.values()) >= MAX_SESSIONS:
                raise RuntimeError(f'At most {MAX_SESSIONS} shells at once. Close one first.')
        session_id, cleanup = None, None
        if target == 'host':
            if not self._image:
                raise RuntimeError('The feature manager does not run in a container.')
            session_id = secrets.token_urlsafe(12)
            name = HOST_SHELL_PREFIX + re.sub(r'[^a-zA-Z0-9]', '', session_id)[:12]
            argv = ['docker', 'run', '--rm', '-it', '--name', name,
                    '--privileged', '--pid=host', '--net=host', '--ipc=host', '--user', '0',
                    '-e', 'TERM=xterm-256color', '-e', 'COLORTERM=truecolor',
                    '--entrypoint', 'nsenter', self._image,
                    '-t', '1', '-m', '-u', '-i', '-n', '-p', '--',
                    'sh', '-c', HOST_LOGIN.format(uid=self.host_uid)]
            cwd, title = None, 'jetson'
            cleanup = lambda: _remove_container(name)  # noqa: E731
        elif target == 'local':
            cwd = self.workspace_root if self.workspace_root and self.workspace_root.is_dir() \
                else Path.home()
            argv, title = ['bash', '-l'], 'feature_manager'
        else:
            feature = self.controller.config.find(target)
            if feature is None:
                raise ValueError(f'Unknown feature: {target}')
            if not (self.controller.snapshot().get('features', {}).get(feature.id) or {}).get(
                    'running'):
                raise RuntimeError(f'{feature.display_name} is not running.')
            argv = ['docker', 'exec', '-it', '-e', 'TERM=xterm-256color', '-e',
                    'COLORTERM=truecolor', feature.container, *CONTAINER_SHELL]
            cwd, title = None, feature.container
        session = TerminalSession(target, title, argv, str(cwd) if cwd else None, cols, rows,
                                  session_id, cleanup)
        with self._lock:
            self._sessions[session.id] = session
        LOG.info('Terminal %s opened: %s', session.id[:6], ' '.join(argv))
        return session

    def remove(self, session_id: str):
        session = self.get(session_id)
        session.close()
        with self._lock:
            self._sessions.pop(session_id, None)

    def _reap(self):
        now = time.time()
        with self._lock:
            stale = [s for s in self._sessions.values()
                     if not s.clients and now - s.last_detached > DETACHED_TTL_S]
            for s in stale:
                self._sessions.pop(s.id, None)
        for s in stale:
            LOG.info('Closing terminal %s, detached for a day', s.id[:6])
            s.close()

    def shutdown(self):
        with self._lock:
            sessions = list(self._sessions.values())
            self._sessions.clear()
        for s in sessions:
            s.close()
