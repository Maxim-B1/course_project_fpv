"""MAVLink-клієнт із підробленим каналом зв'язку."""
import math
import threading
import time
from types import SimpleNamespace

import pytest
from pymavlink import mavutil

from uav_mission.mavlink_client import CommandError, MavlinkClient, ekf_has_position

mavlink = mavutil.mavlink


def message(kind, **fields):
    return SimpleNamespace(get_type=lambda: kind, **fields)


class FakeLink:
    target_system = 1

    def __init__(self, client):
        self.client, self.sent, self.results = client, [], {}
        self.mav = SimpleNamespace(command_long_send=self.command, heartbeat_send=lambda *_: self.sent.append("hb"),
                                   set_position_target_local_ned_send=self.velocity)
        self.incoming, self.closed = [], False

    def command(self, _sys, _comp, command, _confirm, *params):
        self.sent.append((command, params))
        if command in self.results:
            ack = message("COMMAND_ACK", command=command, result=self.results[command])
            threading.Timer(0.01, self.client.handle, [ack]).start()

    def velocity(self, *args):
        self.sent.append(args)

    def recv_match(self, blocking, timeout):
        time.sleep(0.001)
        return self.incoming.pop() if self.incoming else None

    def close(self):
        self.closed = True

    def mode_mapping(self):
        return {"GUIDED": 4, "LAND": 9}

    def set_mode(self, mode):
        if mode == 4:
            self.client.handle(message("HEARTBEAT", base_mode=0, custom_mode=4))


@pytest.fixture
def client():
    positions = []
    result = MavlinkClient("", lambda state: positions.append((state.x, state.y, state.z)))
    result._link, result.positions = FakeLink(result), positions
    return result


def test_telemetry_in_enu_after_ekf_ready(client):
    position = message("LOCAL_POSITION_NED", x=1.5, y=4.0, z=-2.0, vx=0.1, vy=0.7, vz=0.0)
    client.handle(position)
    assert client.positions == []
    client.handle(message("EKF_STATUS_REPORT", flags=mavlink.EKF_POS_HORIZ_ABS))
    client.handle(message("ATTITUDE", yaw=math.pi / 2))
    client.handle(position)
    assert client.positions == [(4.0, 1.5, 2.0)]
    assert (client.telemetry.vx, client.telemetry.vy) == (0.7, 0.1)
    assert client.telemetry.yaw == pytest.approx(0.0)
    assert not ekf_has_position(mavlink.EKF_POS_HORIZ_ABS | mavlink.EKF_CONST_POS_MODE)


def test_mode_change(client):
    client.set_mode("GUIDED", 0.1)
    with pytest.raises(CommandError, match="LAND"):
        client.set_mode("LAND", 0.05)


def test_arm(client):
    client._link.results[mavlink.MAV_CMD_COMPONENT_ARM_DISARM] = mavlink.MAV_RESULT_ACCEPTED
    client.telemetry.armed = True
    client.arm(1.0)
    client._link.results[mavlink.MAV_CMD_COMPONENT_ARM_DISARM] = mavlink.MAV_RESULT_FAILED
    client.handle(message("STATUSTEXT", text="PreArm: test"))
    with pytest.raises(CommandError, match="PreArm: test"):
        client.arm(0.1)


def test_takeoff(client):
    client._link.results[mavlink.MAV_CMD_NAV_TAKEOFF] = mavlink.MAV_RESULT_ACCEPTED
    client.takeoff(2.0)
    assert client._link.sent[-1][1][6] == 2.0
    client._link.results[mavlink.MAV_CMD_NAV_TAKEOFF] = mavlink.MAV_RESULT_DENIED
    with pytest.raises(CommandError, match="зліт"):
        client.takeoff(2.0)


def test_command_without_ack(client):
    with pytest.raises(CommandError, match="не підтвердив"):
        client._command(mavlink.MAV_CMD_NAV_TAKEOFF, timeout_s=0.05)


def test_velocity_is_sent_in_ned(client):
    client.send_velocity((0.7, -0.1), 0.2)
    assert client._link.sent[-1][8:11] == (-0.1, 0.7, -0.2)
    with pytest.raises(ValueError):
        client.send_velocity((math.nan, 0.0), 0.0)


def test_reader_thread(client, monkeypatch):
    link = client._link
    beat = message("HEARTBEAT", base_mode=mavlink.MAV_MODE_FLAG_SAFETY_ARMED, custom_mode=4,
                   get_srcComponent=lambda: mavlink.MAV_COMP_ID_AUTOPILOT1)
    foreign = message("HEARTBEAT", base_mode=0, custom_mode=0, get_srcComponent=lambda: 190)
    link.incoming = [foreign, beat]  # повідомлення іншої станції не змінює стан
    monkeypatch.setattr(mavutil, "mavlink_connection", lambda *_args, **_kwargs: link)
    client.start()
    assert client._wait(lambda: client.telemetry.armed, 2.0)
    time.sleep(0.05)
    client.stop()
    assert link.closed and client.telemetry.mode == 4 and "hb" in link.sent
    assert len([s for s in link.sent if s[0] == mavlink.MAV_CMD_SET_MESSAGE_INTERVAL]) == 3
