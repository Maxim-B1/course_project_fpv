"""Знімки оглядової камери Gazebo на ключових етапах польоту (для звіту)."""
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


class SnapshotRecorder(Node):
    def __init__(self):
        super().__init__("snapshot_recorder")
        self.declare_parameter("output_dir", "snapshots")
        self.output = Path(self.get_parameter("output_dir").value)
        self.output.mkdir(parents=True, exist_ok=True)
        self.state = None
        self.count = 0
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/mission/state", self._on_state, latched)
        self.create_subscription(Image, "/overview_camera", self._on_image, qos_profile_sensor_data)

    def _on_state(self, msg: String) -> None:
        self.state = msg.data

    def _on_image(self, msg: Image) -> None:
        if self.state is None:
            return
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        cv2.imwrite(str(self.output / f"{self.count:03d}_{self.state}.png"), image[:, :, ::-1])
        self.count += 1
        self.state = None


def main() -> None:
    rclpy.init()
    node = SnapshotRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:  # контекст закрито сигналом між двома ітераціями spin
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
