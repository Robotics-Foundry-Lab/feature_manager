"""Camera tilt of the robot model for the web UI.

The camera_tilt node in the transformations container measures the angle with the camera's IMU. It
runs with another middleware (Fast DDS) than this node, where services do not work, so the request
and the answer are plain topics: /camera_tilt/measure and the latched /camera_tilt/status.
"""

import json
import threading
from typing import Any, Dict, Optional

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty, String


class CameraTiltClient:

    def __init__(self, node: Node):
        """Create the publisher and the latched subscription on `node`."""
        self._lock = threading.Lock()
        self._status: Optional[Dict[str, Any]] = None
        self.version = 0
        self._pub = node.create_publisher(Empty, '/camera_tilt/measure', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, '/camera_tilt/status', self._on_status, latched)

    def _on_status(self, msg: String):
        try:
            status = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(status, dict):
            return
        with self._lock:
            self._status = status
            self.version += 1

    def snapshot(self) -> Optional[Dict[str, Any]]:
        """Return the last status of the node, None before the first one."""
        with self._lock:
            return dict(self._status) if self._status else None

    def measure(self):
        """Ask for a measurement; the result arrives with the status."""
        if self._pub.get_subscription_count() == 0:
            raise RuntimeError('The camera tilt node does not answer. Restart Robot Model (TF).')
        self._pub.publish(Empty())
