"""Вузол місії: збирає дані ROS 2 для автомата станів і виконує його рішення."""
import math
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from uav_mission.config import load_config
from uav_mission.geometry import rotate, yaw_from_quaternion
from uav_mission.grid_map import GridMap, LaserScanData
from uav_mission.mission_controller import FINAL_STATES, MissionController, Observation
from uav_mission.run_recorder import RunRecorder

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission_node")
        self.declare_parameter("config_file", "")
        self.declare_parameter("results_dir", "results")
        self.declare_parameter("scenario", "T2")
        self.declare_parameter("safe_distance", 0.0)  # 0 - значення з конфігурації
        scenario = self.get_parameter("scenario").value
        safe_distance = float(self.get_parameter("safe_distance").value)
        overrides = {"planner": {"safe_distance_m": safe_distance}} if safe_distance > 0 else None
        config = load_config(self.get_parameter("config_file").value, overrides)

        self.recorder = RunRecorder(self.get_parameter("results_dir").value, scenario)
        self.controller = MissionController(
            config, scenario, log=self._log, check_only=config.scenarios[scenario].get("check_only", False))
        self.scan: Optional[LaserScanData] = None
        self.grid: Optional[GridMap] = None
        self.odom: Optional[Odometry] = None
        self.armed: Optional[bool] = None
        self.received = {"odometry": None, "lidar": None, "map": None, "scenario": None}
        self.map_to_odom_yaw = 0.0
        self.last_state = None
        self.finished = False

        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, LATCHED)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(Bool, "/autopilot/armed", self._on_armed, 10)
        self.create_subscription(Bool, "/scenario/ready", self._on_scenario, LATCHED)
        self.velocity_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.path_pub = self.create_publisher(Path, "/planned_path", LATCHED)
        self.state_pub = self.create_publisher(String, "/mission/state", LATCHED)
        self.autopilot = {n: self.create_client(Trigger, f"/autopilot/{n}")
                          for n in ("guided", "arm", "takeoff", "land")}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(1.0 / config.mission.control_rate_hz, self._tick)

    # ---------- вхідні дані ----------
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _log(self, text: str) -> None:
        self.get_logger().info(text)
        self.recorder.event(self._now(), text)

    def _on_scan(self, msg: LaserScan) -> None:
        self.scan = LaserScanData(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
        self.received["lidar"] = self._now()

    def _on_map(self, msg: OccupancyGrid) -> None:
        info = msg.info
        if not info.width or not info.height:
            return
        cells = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)
        self.grid = GridMap(cells, info.resolution, (info.origin.position.x, info.origin.position.y))
        self.received["map"] = self._now()

    def _on_odom(self, msg: Odometry) -> None:
        self.odom = msg
        self.received["odometry"] = self._now()

    def _on_armed(self, msg: Bool) -> None:
        self.armed = msg.data

    def _on_scenario(self, msg: Bool) -> None:
        self.received["scenario"] = self._now() if msg.data else None

    def _lookup(self, child: str):
        transform = self.tf_buffer.lookup_transform("map", child, Time())
        rotation, shift = transform.transform.rotation, transform.transform.translation
        yaw = yaw_from_quaternion(rotation.x, rotation.y, rotation.z, rotation.w)
        return (shift.x, shift.y, yaw), Time.from_msg(transform.header.stamp).nanoseconds * 1e-9

    def _observe(self) -> Observation:
        now = self._now()
        ages = {name: None if stamp is None else now - stamp for name, stamp in self.received.items()}
        if ages["scenario"] is not None:
            ages["scenario"] = 0.0  # одноразовий сигнал, не застаріває
        ages["autopilot"] = 0.0 if all(c.service_is_ready() for c in self.autopilot.values()) else None
        pose = None
        ages["tf"] = None
        try:
            pose, stamp = self._lookup("base_footprint")
            self.map_to_odom_yaw = self._lookup("odom")[0][2]
            ages["tf"] = now - stamp
        except TransformException:
            pass
        altitude = speed = 0.0
        if self.odom:
            altitude = self.odom.pose.pose.position.z
            speed = math.hypot(self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y)
        return Observation(now=now, pose=pose, altitude=altitude, speed=speed, armed=self.armed,
                           scan=self.scan, grid=self.grid, ages=ages)

    # ---------- керування ----------
    def _tick(self) -> None:
        if self._now() == 0.0 or self.finished:  # /clock ще не надійшов
            return
        obs = self._observe()
        action = self.controller.step(obs)
        if action.velocity is not None:
            self._publish_velocity(action.velocity)
        if action.path is not None:
            self._publish_path(action.path)
        if action.request:
            self._call(action.request)
        self._record(obs)
        if self.controller.state in FINAL_STATES:
            self.close()

    def _publish_velocity(self, velocity) -> None:
        # Швидкість обчислено в системі map, автопілот очікує odom.
        msg = Twist()
        msg.linear.x, msg.linear.y = rotate(velocity, -self.map_to_odom_yaw)
        self.velocity_pub.publish(msg)

    def _publish_path(self, points) -> None:
        msg = Path()
        msg.header.frame_id, msg.header.stamp = "map", self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped(header=msg.header)
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.path_pub.publish(msg)
        self.recorder.path(self._now(), points)

    def _call(self, name: str) -> None:
        def done(future):
            result = future.result()
            self.controller.on_service_result(name, result.success, result.message)
        self.autopilot[name].call_async(Trigger.Request()).add_done_callback(done)

    def _record(self, obs: Observation) -> None:
        state = self.controller.state
        if state is not self.last_state:
            self.last_state = state
            self.state_pub.publish(String(data=state.name))
        if obs.pose and obs.scan:
            nearest = self.controller.safety.check_obstacles(obs.scan, None).nearest_m
            self.recorder.telemetry(obs.now, state.name, *obs.pose[:2], obs.altitude, obs.speed, nearest)

    def close(self) -> None:
        if self.finished:
            return
        self.finished = True
        metrics = self.controller.metrics
        self._log(f"Результат: {'УСПІХ' if metrics.success else 'НЕВДАЧА ' + metrics.reason}")
        self.recorder.targets = list(self.controller.targets)
        self.recorder.finish(metrics, self.grid)


def main() -> None:
    rclpy.init()
    node = MissionNode()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.5)
        rclpy.spin_once(node, timeout_sec=0.5)  # щоб фінальний стан встиг дійти
    except (KeyboardInterrupt, ExternalShutdownException, RCLError) as error:
        if isinstance(error, RCLError) and rclpy.ok():
            raise
        node.controller.abort("перервано користувачем")
        if rclpy.ok():
            node.autopilot["land"].call_async(Trigger.Request())
            rclpy.spin_once(node, timeout_sec=0.5)
        node.close()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
