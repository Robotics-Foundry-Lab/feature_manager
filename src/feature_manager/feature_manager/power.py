"""Switch off the Jetson from the web UI."""

import logging
import subprocess
from typing import List, Optional

from .terminal import _own_image

LOG = logging.getLogger('feature_manager.power')

# Through a timer of the host's systemd, so the browser gets its answer before the shutdown
# stops this container. systemd stops all services and containers cleanly.
POWEROFF = ['systemd-run', '--on-active=2', '--timer-property=AccuracySec=100ms',
            'systemctl', 'poweroff']
TIMEOUT_S = 30


class HostPower:
    """Runs the power-off command on the host, which this container cannot reach directly."""

    def __init__(self, command: Optional[List[str]] = None):
        self.command = command or POWEROFF
        self._image = _own_image()

    @property
    def available(self) -> bool:
        return self._image is not None

    def off(self):
        """Schedule the shutdown; raises RuntimeError when the host did not accept it."""
        if not self.available:
            raise RuntimeError('The feature manager does not run in a container.')
        # Same way onto the host as the Jetson shell in terminal.py
        argv = ['docker', 'run', '--rm', '--privileged', '--pid=host', '--net=none',
                '--user', '0', '--entrypoint', 'nsenter', self._image,
                '-t', '1', '-m', '-u', '-i', '-n', '-p', '--', *self.command]
        LOG.warning('Switching off the Jetson')
        try:
            result = subprocess.run(argv, capture_output=True, text=True, timeout=TIMEOUT_S)
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise RuntimeError(f'Could not switch off the Jetson: {exc}')
        if result.returncode != 0:
            detail = result.stderr.strip()[-500:] or f'exit code {result.returncode}'
            LOG.error('Power off failed: %s', detail)
            raise RuntimeError(f'Could not switch off the Jetson: {detail}')
