"""What saving and loading maps needs from ROS: the current /map and a lidar scan.

Both are subscribed only for the moment they are needed (the map is large and published often).
Subscriptions are created and destroyed in the executor thread, like the calls in nav_goal.py.
"""

import queue
import threading
from typing import Any, Callable, Dict, Tuple

from nav_msgs.msg import OccupancyGrid
import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from .localize import scan_points

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
LATCHED_TF = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        reliability=ReliabilityPolicy.RELIABLE)
WAIT_S = 5.0


def _matrix(translation, rotation) -> np.ndarray:
    x, y, z, w = rotation.x, rotation.y, rotation.z, rotation.w
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = [translation.x, translation.y, translation.z]
    return m


class MapSensors:

    def __init__(self, node: Node, base_frame: str = 'base_footprint'):
        self.node = node
        self.base_frame = base_frame
        self._static: Dict[str, Tuple[str, np.ndarray]] = {}   # child -> (parent, transform)
        self._lock = threading.Lock()
        self._calls: queue.SimpleQueue = queue.SimpleQueue()
        self._wake = node.create_guard_condition(self._run_calls)
        # The lidar mount is static: /tf_static is enough and cheap to keep
        node.create_subscription(TFMessage, '/tf_static', self._on_static, LATCHED_TF)

    def _on_static(self, msg: TFMessage):
        with self._lock:
            for t in msg.transforms:
                self._static[t.child_frame_id.lstrip('/')] = (
                    t.header.frame_id.lstrip('/'),
                    _matrix(t.transform.translation, t.transform.rotation))

    def _run_calls(self):
        while not self._calls.empty():
            self._calls.get_nowait()()

    def _in_executor(self, fn: Callable[[], Any]):
        self._calls.put(fn)
        self._wake.trigger()

    def _first(self, msg_type, topic: str, qos, accept: Callable[[Any], bool]):
        """Subscribe, wait for the first message that `accept`s, unsubscribe."""
        got = queue.Queue(maxsize=1)
        holder = {}

        def on_msg(msg):
            if got.empty() and accept(msg):
                got.put_nowait(msg)

        self._in_executor(lambda: holder.update(
            sub=self.node.create_subscription(msg_type, topic, on_msg, qos)))
        try:
            return got.get(timeout=WAIT_S)
        except queue.Empty:
            return None
        finally:
            def drop():
                if 'sub' in holder:
                    self.node.destroy_subscription(holder['sub'])
            self._in_executor(drop)

    def occupancy(self) -> Dict[str, Any]:
        """The current /map of slam_toolbox."""
        msg = self._first(OccupancyGrid, '/map', LATCHED, lambda m: m.info.width > 0)
        if msg is None:
            raise RuntimeError('No map on /map. Is Navigation running with Lidar SLAM + Nav2?')
        info = msg.info
        if abs(info.origin.orientation.z) > 1e-6:
            raise RuntimeError('Maps with a rotated origin are not supported')
        return {'data': np.array(msg.data, np.int8), 'width': info.width,
                'height': info.height, 'resolution': info.resolution,
                'origin': (info.origin.position.x, info.origin.position.y)}

    def _to_base(self, frame: str) -> np.ndarray:
        frame = frame.lstrip('/')
        m = np.eye(4)
        with self._lock:
            for _ in range(20):
                if frame == self.base_frame:
                    return m
                if frame not in self._static:
                    break
                parent, transform = self._static[frame]
                m = transform @ m
                frame = parent
        raise RuntimeError(f'No static transform from the lidar frame to {self.base_frame}. '
                           'Is Robot Model (TF) running?')

    def scan(self) -> np.ndarray:
        """End points of a current lidar scan in the robot frame (N x 2)."""
        count = {'n': 0}

        def second(_msg):
            # The first message can be an old one still in a queue: take the next
            count['n'] += 1
            return count['n'] >= 2

        msg = self._first(LaserScan, '/scan', qos_profile_sensor_data, second)
        if msg is None:
            raise RuntimeError('No lidar scan on /scan. Is the RPLIDAR running?')
        return scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
                           min(msg.range_max, 40.0), self._to_base(msg.header.frame_id))
