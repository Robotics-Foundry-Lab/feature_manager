"""Stored 2D maps of Navigation: save, list, load (with finding the robot) and delete.

A map is stored as four files in the maps folder of the navigation workspace:
  <name>.posegraph, <name>.data   slam_toolbox's pose graph (serialize_map), what is loaded
  <name>.png, <name>.yaml         the occupancy grid as map_server image, for the web UI's preview
                                  and for finding the robot on the map
  <name>.json                     name, time, size
slam_toolbox runs in the Navigation container, where the folder has another path: the services
are called there with `ros2 service call` (the feature manager has no slam_toolbox messages).
"""

import json
import logging
import math
from pathlib import Path
import shlex
import struct
import threading
import time
from typing import Any, Callable, Dict, List, Optional
import zlib

import numpy as np

from . import localize

LOG = logging.getLogger('feature_manager.maps')

MAX_NAME = 60
SUFFIXES = ('.posegraph', '.data', '.png', '.yaml', '.json')
SERVICE_TIMEOUT_S = 40
# map_server's trinary image values
PIXEL = {localize.OCCUPIED: 0, localize.FREE: 254, localize.UNKNOWN: 205}


def clean_name(name: str) -> str:
    name = ' '.join(str(name).split())
    if not name:
        raise ValueError('The map needs a name')
    if len(name) > MAX_NAME:
        raise ValueError(f'Names have at most {MAX_NAME} characters')
    # The name is a file name here and in the Navigation container, and goes into a service call
    if not all(c.isalnum() or c in ' -_.()' for c in name) or name.startswith('.'):
        raise ValueError('Names may contain letters, digits, spaces and - _ . ( )')
    return name


# ---------------------------------------------------------------- PNG (8 bit grey, no library)

def _chunk(kind: bytes, data: bytes) -> bytes:
    return (struct.pack('>I', len(data)) + kind + data
            + struct.pack('>I', zlib.crc32(kind + data) & 0xffffffff))


def write_png(path: Path, image: np.ndarray):
    """8 bit greyscale PNG; row 0 is the top of the image."""
    h, w = image.shape
    raw = np.zeros((h, w + 1), np.uint8)
    raw[:, 1:] = image  # filter byte 0 = none
    data = (b'\x89PNG\r\n\x1a\n' + _chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 0, 0, 0, 0))
            + _chunk(b'IDAT', zlib.compress(raw.tobytes(), 6)) + _chunk(b'IEND', b''))
    path.write_bytes(data)


def read_png(path: Path) -> np.ndarray:
    """Reads the PNGs write_png makes (8 bit grey, filter 0)."""
    data = path.read_bytes()
    if data[:8] != b'\x89PNG\r\n\x1a\n':
        raise ValueError(f'{path.name} is not a PNG')
    pos, idat, w, h = 8, b'', 0, 0
    while pos < len(data):
        length, kind = struct.unpack('>I4s', data[pos:pos + 8])
        body = data[pos + 8:pos + 8 + length]
        if kind == b'IHDR':
            w, h, depth, color = struct.unpack('>IIBB', body[:10])
            if depth != 8 or color != 0:
                raise ValueError(f'{path.name}: only 8 bit grey images are supported')
        elif kind == b'IDAT':
            idat += body
        pos += 12 + length
    raw = np.frombuffer(zlib.decompress(idat), np.uint8).reshape(h, w + 1)
    if raw[:, 0].any():
        raise ValueError(f'{path.name}: PNG filters are not supported')
    return raw[:, 1:]


# ---------------------------------------------------------------- store

class MapStore:
    """The map files. `call` runs a command in the Navigation container: (argv) -> output."""

    def __init__(self, folder: Path, slam_folder: str, call: Callable[[List[str]], str]):
        self.folder = Path(folder)
        self.slam_folder = slam_folder.rstrip('/')
        self._call = call
        self._lock = threading.Lock()   # one save or load at a time
        self.loaded: Optional[Dict[str, Any]] = None  # name and pose of the last load

    def _path(self, name: str, suffix: str) -> Path:
        return self.folder / f'{name}{suffix}'

    def list(self) -> List[Dict[str, Any]]:
        if not self.folder.is_dir():
            return []
        out = []
        for meta in self.folder.glob('*.json'):
            name = meta.stem
            if not self._path(name, '.posegraph').exists():
                continue
            try:
                info = json.loads(meta.read_text())
            except (OSError, ValueError):
                info = {}
            info['name'] = name
            info['preview'] = self._path(name, '.png').exists()
            out.append(info)
        return sorted(out, key=lambda m: -(m.get('saved_at') or 0))

    def exists(self, name: str) -> bool:
        return self._path(clean_name(name), '.posegraph').exists()

    def preview(self, name: str) -> Path:
        path = self._path(clean_name(name), '.png')
        if not path.exists():
            raise KeyError(f'No map named {name!r}')
        return path

    def delete(self, name: str) -> bool:
        name = clean_name(name)
        found = False
        for suffix in SUFFIXES:
            try:
                self._path(name, suffix).unlink()
                found = True
            except FileNotFoundError:
                pass
        if self.loaded and self.loaded['name'] == name:
            self.loaded = None
        return found

    # ------------------------------------------------------------ slam_toolbox

    def _service(self, service: str, kind: str, request: str) -> str:
        argv = ['timeout', str(SERVICE_TIMEOUT_S), 'ros2', 'service', 'call', service, kind,
                request]
        return self._call(['bash', '-c', 'source /opt/ros/humble/setup.bash && '
                           + ' '.join(shlex.quote(a) for a in argv)])

    def save(self, name: str, occupancy: Dict[str, Any]) -> Dict[str, Any]:
        """Store slam_toolbox's current map as `name` (replaces a map of that name)."""
        name = clean_name(name)
        if not self._lock.acquire(blocking=False):
            raise RuntimeError('A map is being saved or loaded. Try again in a moment.')
        try:
            self.folder.mkdir(parents=True, exist_ok=True)
            for suffix in ('.posegraph', '.data'):
                self._path(name, suffix).unlink(missing_ok=True)
            out = self._service('/slam_toolbox/serialize_map',
                                'slam_toolbox/srv/SerializePoseGraph',
                                f"{{filename: '{self.slam_folder}/{name}'}}")
            if not self._path(name, '.posegraph').exists():
                raise RuntimeError(f'slam_toolbox did not write the map: {_tail(out)}')
            grid = localize.grid_from_occupancy(occupancy['data'], occupancy['width'],
                                                occupancy['height'])
            self._write_grid(name, grid, occupancy)
            info = {'name': name, 'saved_at': time.time(),
                    'width_m': round(occupancy['width'] * occupancy['resolution'], 2),
                    'height_m': round(occupancy['height'] * occupancy['resolution'], 2),
                    'resolution': occupancy['resolution'],
                    # for drawing the robot onto the preview image
                    'origin': list(occupancy['origin']), 'width': occupancy['width'],
                    'height': occupancy['height']}
            self._path(name, '.json').write_text(json.dumps(info, indent=1))
            LOG.info('Saved map %r (%d x %d cells)', name, occupancy['width'], occupancy['height'])
            self.loaded = {'name': name, 'pose': None, 'match': None}
            return info
        finally:
            self._lock.release()

    def _write_grid(self, name: str, grid: np.ndarray, occupancy: Dict[str, Any]):
        image = np.full(grid.shape, PIXEL[localize.UNKNOWN], np.uint8)
        for value, pixel in PIXEL.items():
            image[grid == value] = pixel
        write_png(self._path(name, '.png'), image[::-1])   # image top = largest y
        ox, oy = occupancy['origin']
        self._path(name, '.yaml').write_text(
            f'image: {name}.png\nmode: trinary\nresolution: {occupancy["resolution"]}\n'
            f'origin: [{ox}, {oy}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\n'
            f'free_thresh: 0.25\n')

    def read_grid(self, name: str):
        """(grid, resolution, origin) of a stored map, grid in OccupancyGrid row order."""
        yaml_text = self._path(name, '.yaml').read_text()
        values = dict(line.split(':', 1) for line in yaml_text.splitlines() if ':' in line)
        resolution = float(values['resolution'])
        origin = [float(v) for v in values['origin'].strip(' []').split(',')[:2]]
        image = read_png(self._path(name, '.png'))[::-1]
        grid = np.full(image.shape, localize.UNKNOWN, np.int8)
        grid[image == PIXEL[localize.OCCUPIED]] = localize.OCCUPIED
        grid[image == PIXEL[localize.FREE]] = localize.FREE
        return grid, resolution, origin

    def _require(self, name: str) -> str:
        name = clean_name(name)
        if not self._path(name, '.posegraph').exists():
            raise KeyError(f'No map named {name!r}')
        return name

    def locate(self, name: str, scan_points: Callable[[], np.ndarray]) -> localize.Match:
        """Where the robot is on the stored map, from a current lidar scan."""
        name = self._require(name)
        if not self._path(name, '.png').exists():
            raise RuntimeError(f'{name!r} has no map picture to find the robot on.')
        points = scan_points()
        grid, resolution, origin = self.read_grid(name)
        started = time.monotonic()
        match = localize.localize(grid, resolution, origin, points)
        LOG.info('Located the robot on %r in %.1f s: %s', name, time.monotonic() - started,
                 match.to_dict())
        return match

    def load(self, name: str, pose: Dict[str, float],
             match: Optional[localize.Match] = None) -> Dict[str, Any]:
        """Load a stored map into slam_toolbox with the robot at `pose` (x, y, yaw on the map)."""
        name = self._require(name)
        if not all(math.isfinite(pose[k]) for k in ('x', 'y', 'yaw')):
            raise ValueError('x, y and yaw must be finite numbers')
        if not self._lock.acquire(blocking=False):
            raise RuntimeError('A map is being saved or loaded. Try again in a moment.')
        try:
            self._service('/slam_toolbox/deserialize_map', 'slam_toolbox/srv/DeserializePoseGraph',
                          f"{{filename: '{self.slam_folder}/{name}', match_type: 2, "
                          f"initial_pose: {{x: {pose['x']:.4f}, y: {pose['y']:.4f}, "
                          f"theta: {pose['yaw']:.4f}}}}}")
            LOG.info('Loaded map %r at x %.2f y %.2f yaw %.0f deg', name, pose['x'], pose['y'],
                     math.degrees(pose['yaw']))
            self.loaded = {'name': name,
                           'pose': {k: round(pose[k], 4) for k in ('x', 'y', 'yaw')},
                           'match': match.to_dict() if match else None, 'loaded_at': time.time()}
            return self.loaded
        finally:
            self._lock.release()


def _tail(text: str) -> str:
    return ' '.join(text.strip().splitlines()[-3:])[-400:] or 'no output'
