"""Перешкоди сценарію: статичні до зльоту, динамічні під час польоту."""
import argparse
import subprocess
import time
from typing import List, Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from uav_mission.config import load_config
from uav_mission.geometry import distance

WORLD = "maze"
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def box_sdf(name: str, x: float, y: float, size: float, height: float = 4.0) -> str:
    geometry = f"<geometry><box><size>{size} {size} {height}</size></box></geometry>"
    return (f"<sdf version='1.9'><model name='{name}'><static>true</static>"
            f"<pose>{x} {y} {height / 2} 0 0 0</pose><link name='link'>"
            f"<collision name='collision'>{geometry}</collision>"
            f"<visual name='visual'>{geometry}<material><ambient>0.85 0.2 0.2 1</ambient>"
            f"<diffuse>0.85 0.2 0.2 1</diffuse></material></visual></link></model></sdf>")


def create_box(name: str, x: float, y: float, size: float) -> bool:
    """Створює куб через сервіс Gazebo; True, якщо симулятор підтвердив."""
    request = f'sdf: "{box_sdf(name, x, y, size)}" name: "{name}"'
    result = subprocess.run(
        ["gz", "service", "-s", f"/world/{WORLD}/create", "--reqtype", "gz.msgs.EntityFactory",
         "--reptype", "gz.msgs.Boolean", "--timeout", "2000", "--req", request],
        capture_output=True, text=True, check=False)
    return "data: true" in result.stdout


class ObstacleSpawner(Node):
    def __init__(self):
        super().__init__("obstacle_spawner")
        self.declare_parameter("config_file", "")
        self.declare_parameter("scenario", "T2")
        config = load_config(self.get_parameter("config_file").value)
        scenario = config.scenarios[self.get_parameter("scenario").value]
        self.static: List[dict] = list(scenario.get("static_obstacles", []))
        self.dynamic: List[dict] = list(scenario.get("dynamic_obstacles", []))
        self.start: Optional[Tuple[float, float]] = None
        self.ready_pub = self.create_publisher(Bool, "/scenario/ready", LATCHED)
        self.create_subscription(String, "/mission/state", self._on_state, LATCHED)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.flying = False
        for index, box in enumerate(self.static):
            self._spawn(f"static_{index}", box)
        self.ready_pub.publish(Bool(data=True))

    def _spawn(self, name: str, box: dict) -> None:
        for _ in range(30):
            if create_box(name, box["x"], box["y"], box["size"]):
                self.get_logger().info(f"Перешкоду {name} створено: ({box['x']}; {box['y']})")
                return
            time.sleep(1.0)
        raise RuntimeError(f"Gazebo не створив перешкоду {name}")

    def _on_state(self, msg: String) -> None:
        self.flying = msg.data == "FOLLOW" or (self.flying and msg.data in ("PLAN", "HOLD_POINT"))

    def _on_odom(self, msg: Odometry) -> None:
        position = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.start is None:
            self.start = position
        if self.flying and self.dynamic and distance(position, self.start) >= self.dynamic[0]["after_m"]:
            self._spawn(f"dynamic_{len(self.dynamic)}", self.dynamic.pop(0))


def add_obstacle() -> None:
    """CLI для захисту: перешкода в точці, яку назвав керівник."""
    parser = argparse.ArgumentParser(description="Додати перешкоду у світ Gazebo")
    parser.add_argument("x", type=float)
    parser.add_argument("y", type=float)
    parser.add_argument("--size", type=float, default=0.45)
    args = parser.parse_args()
    created = create_box(f"manual_{time.time_ns()}", args.x, args.y, args.size)
    print("Створено" if created else "Не вдалося створити: чи запущено Gazebo?")
    raise SystemExit(0 if created else 1)


def main() -> None:
    rclpy.init()
    node = ObstacleSpawner()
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
