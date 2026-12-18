"""Вузол-міст між ROS 2 та ArduPilot: /odom і TF, сервіси польоту, /cmd_vel."""
import math
from typing import Callable, Optional

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from uav_mission.config import load_config
from uav_mission.geometry import rotate
from uav_mission.mavlink_client import CommandError, MavlinkClient, Telemetry

COMMAND_TIMEOUT_S = 0.5   # після паузи в /cmd_vel дрон зависає
ALTITUDE_GAIN = 0.8       # 1/с, утримання висоти
MAX_CLIMB_MPS = 0.4


class AutopilotBridge(Node):
    def __init__(self):
        super().__init__("autopilot_bridge")
        self.declare_parameter("config_file", "")
        self.declare_parameter("connection_url", "udpin:127.0.0.1:14550")
        config = load_config(self.get_parameter("config_file").value)
        self.target_altitude = config.mission.target_altitude_m
        self.ground_altitude = 0.0
        self.velocity_enabled = False
        self.last_command: Optional[Twist] = None
        self.last_command_time = 0.0

        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.armed_pub = self.create_publisher(Bool, "/autopilot/armed", 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        group = ReentrantCallbackGroup()
        self.create_subscription(Twist, "/cmd_vel", self._on_command, 10, callback_group=group)
        for name, action in (("guided", self._guided), ("arm", self._arm),
                             ("takeoff", self._takeoff), ("land", self._land)):
            self.create_service(Trigger, f"/autopilot/{name}", self._service(action), callback_group=group)

        self.client = MavlinkClient(self.get_parameter("connection_url").value, self._on_position)
        self.client.start()
        self.create_timer(0.05, self._send_velocity, callback_group=group)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9  # час симуляції

    def _service(self, action: Callable[[], None]):
        def callback(_request, response):
            try:
                action()
                response.success = True
            except (CommandError, KeyError) as error:
                response.success, response.message = False, str(error)
            return response
        return callback

    def _guided(self) -> None:
        self.client.set_mode("GUIDED")

    def _arm(self) -> None:
        self.ground_altitude = self.client.telemetry.z
        self.client.arm()

    def _takeoff(self) -> None:
        self.client.takeoff(self.target_altitude)
        self.velocity_enabled = True

    def _land(self) -> None:
        self.velocity_enabled = False  # NFR-4: після команди посадки швидкість не надсилаємо
        self.client.set_mode("LAND")

    def _on_command(self, msg: Twist) -> None:
        self.last_command, self.last_command_time = msg, self._now()

    def _send_velocity(self) -> None:
        if not self.velocity_enabled or self.last_command is None:
            return
        fresh = self._now() - self.last_command_time < COMMAND_TIMEOUT_S
        linear = self.last_command.linear
        velocity = (linear.x, linear.y) if fresh else (0.0, 0.0)
        error = self.target_altitude - (self.client.telemetry.z - self.ground_altitude)
        climb = max(-MAX_CLIMB_MPS, min(MAX_CLIMB_MPS, ALTITUDE_GAIN * error))
        self.client.send_velocity(velocity, climb)

    def _on_position(self, state: Telemetry) -> None:
        stamp = self.get_clock().now().to_msg()
        half = state.yaw / 2.0
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = stamp, "odom"
        odom.child_frame_id = "base_footprint"
        odom.pose.pose.position.x, odom.pose.pose.position.y = state.x, state.y
        odom.pose.pose.position.z = state.z - self.ground_altitude
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(half), math.cos(half)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = rotate((state.vx, state.vy), -state.yaw)
        self.odom_pub.publish(odom)
        self.armed_pub.publish(Bool(data=state.armed))

        transform = TransformStamped()
        transform.header, transform.child_frame_id = odom.header, "base_footprint"
        transform.transform.translation.x, transform.transform.translation.y = state.x, state.y
        transform.transform.rotation = odom.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)

    def destroy_node(self) -> None:
        self.client.stop()
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = AutopilotBridge()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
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
