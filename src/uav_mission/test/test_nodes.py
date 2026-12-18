"""Вузли ROS 2 без симулятора: обмін темами й сервісами в одному процесі."""
import math
import os
from types import SimpleNamespace

import pytest

os.environ["ROS_DOMAIN_ID"] = "77"  # ізоляція від запущеної системи
import rclpy  # noqa: E402
from geometry_msgs.msg import TransformStamped, Twist  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Odometry  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from conftest import CONFIG_FILE  # noqa: E402
from uav_mission import autopilot_bridge, mission_node, obstacle_spawner  # noqa: E402
from uav_mission.mavlink_client import CommandError, Telemetry  # noqa: E402
from uav_mission.mission_controller import State  # noqa: E402


@pytest.fixture
def ros():
    """Запускає rclpy з потрібними параметрами вузла."""
    def start(**parameters):
        args = ["--ros-args", "-p", f"config_file:={CONFIG_FILE}"]
        for name, value in parameters.items():
            args += ["-p", f"{name}:={value}"]
        rclpy.init(args=args)
    yield start
    rclpy.try_shutdown()


def transform(parent, child, x=0.0, yaw=0.0):
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id = parent, child
    msg.transform.translation.x = x
    msg.transform.rotation.z, msg.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return msg


def feed(node):
    """Готовий набір вхідних даних для вузла місії."""
    grid = OccupancyGrid()
    grid.info.width = grid.info.height = 20
    grid.info.resolution = 0.5
    grid.data = [0] * 400
    node._on_map(grid)
    node._on_scan(LaserScan(angle_increment=0.1, range_min=0.1, range_max=12.0, ranges=[5.0] * 60))
    node._on_odom(Odometry())
    node._on_armed(Bool(data=False))
    node._on_scenario(Bool(data=True))
    stamp = node.get_clock().now().to_msg()
    for msg in (transform("map", "odom", yaw=math.pi / 2), transform("odom", "base_footprint", 1.0)):
        msg.header.stamp = stamp
        node.tf_buffer.set_transform(msg, "test")
    node.autopilot = {n: SimpleNamespace(service_is_ready=lambda: True) for n in node.autopilot}


def test_mission_node_check_only(ros, tmp_path):
    ros(scenario="T1", results_dir=tmp_path)
    node = mission_node.MissionNode()
    node._on_map(OccupancyGrid())  # порожня карта ігнорується
    assert node.grid is None and node._observe().ages["tf"] is None
    feed(node)
    obs = node._observe()
    assert obs.pose == pytest.approx((0.0, 1.0, math.pi / 2)) and None not in obs.ages.values()
    node._tick()
    assert node.finished and node.controller.state is State.DONE
    node.close()  # повторний виклик безпечний
    assert len((tmp_path / "experiments.csv").read_text(encoding="utf-8").splitlines()) == 2
    node.destroy_node()


def test_velocity_is_rotated_to_odom_frame(ros, tmp_path):
    ros(scenario="T2", results_dir=tmp_path, safe_distance=0.9)
    node = mission_node.MissionNode()
    assert node.controller.metrics.safe_distance_m == 0.9
    sent = []
    node.velocity_pub = SimpleNamespace(publish=sent.append)
    node.map_to_odom_yaw = math.pi / 2
    node._publish_velocity((0.5, 0.0))
    assert (sent[0].linear.x, sent[0].linear.y) == pytest.approx((0.0, -0.5))
    node._publish_path([(0.0, 0.0), (1.0, 2.0)])
    assert node.recorder.paths[0]["points"][1] == (1.0, 2.0)
    node.controller.abort("тест")
    node.close()
    assert "тест" in (tmp_path / "experiments.csv").read_text(encoding="utf-8")
    node.destroy_node()


class FakeClient:
    def __init__(self, _url, on_position):
        self.on_position, self.telemetry, self.calls = on_position, Telemetry(z=0.2), []

    def __getattr__(self, name):
        return lambda *args: self.calls.append((name, *args))

    def arm(self):
        raise CommandError("тест")


def test_autopilot_bridge(ros, monkeypatch):
    monkeypatch.setattr(autopilot_bridge, "MavlinkClient", FakeClient)
    ros()
    bridge = autopilot_bridge.AutopilotBridge()
    client = bridge.client

    def call(action):
        return bridge._service(action)(None, Trigger.Response())
    assert call(bridge._guided).success
    refused = call(bridge._arm)
    assert not refused.success and refused.message == "тест" and bridge.ground_altitude == 0.2

    command = Twist()
    command.linear.x = 0.6
    bridge._on_command(command)
    bridge._send_velocity()
    assert client.calls[-1] == ("set_mode", "GUIDED")  # до зльоту швидкість не надсилається
    assert call(bridge._takeoff).success
    bridge._send_velocity()
    assert client.calls[-1] == ("send_velocity", (0.6, 0.0), 0.4)
    bridge.last_command_time -= 1.0                    # команда застаріла
    bridge._send_velocity()
    assert client.calls[-1][1] == (0.0, 0.0)
    assert call(bridge._land).success
    count = len(client.calls)
    bridge._send_velocity()
    assert len(client.calls) == count                  # NFR-4

    published = []
    bridge.odom_pub = SimpleNamespace(publish=published.append)
    bridge._on_position(Telemetry(x=1.0, y=2.0, z=2.2, vx=0.0, vy=0.5, yaw=math.pi / 2, armed=True))
    odom = published[0]
    assert (odom.pose.pose.position.x, odom.pose.pose.position.z) == pytest.approx((1.0, 2.0))
    assert odom.twist.twist.linear.x == pytest.approx(0.5)
    bridge.destroy_node()


def test_dynamic_obstacle_appears_only_in_flight(ros, monkeypatch):
    created = []
    monkeypatch.setattr(obstacle_spawner, "create_box", lambda *args: created.append(args) or True)
    ros(scenario="T4")
    node = obstacle_spawner.ObstacleSpawner()
    far = Odometry()
    far.pose.pose.position.x = 1.0
    node._on_odom(Odometry())
    node._on_odom(far)
    assert created == []
    node._on_state(String(data="FOLLOW"))
    node._on_odom(far)
    node._on_odom(far)
    assert [c[1:] for c in created] == [(2.6, 1.1, 0.45)]
    node.destroy_node()


def test_static_obstacles_and_gazebo_failure(ros, monkeypatch):
    monkeypatch.setattr(obstacle_spawner, "create_box", lambda *args: False)
    monkeypatch.setattr(obstacle_spawner.time, "sleep", lambda _s: None)
    ros(scenario="T3")
    with pytest.raises(RuntimeError, match="static_0"):
        obstacle_spawner.ObstacleSpawner()


@pytest.mark.parametrize("answer, code", [("data: true", 0), ("", 1)])
def test_add_obstacle_cli(monkeypatch, answer, code):
    calls = []
    monkeypatch.setattr(obstacle_spawner.subprocess, "run",
                        lambda cmd, **_: calls.append(cmd) or SimpleNamespace(stdout=answer))
    monkeypatch.setattr("sys.argv", ["add_obstacle", "3.0", "0.5", "--size", "0.3"])
    with pytest.raises(SystemExit) as result:
        obstacle_spawner.add_obstacle()
    assert result.value.code == code
    assert "<pose>3.0 0.5 2.0" in calls[0][-1] and "0.3 0.3 4.0" in calls[0][-1]
