"""Клієнт MAVLink для ArduPilot SITL: телеметрія у фоновому потоці та команди з підтвердженням."""
import math
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional, Tuple

from pymavlink import mavutil

from uav_mission.geometry import ned_to_enu

mavlink = mavutil.mavlink
STREAMS_HZ = {
    mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED: 30,
    mavlink.MAVLINK_MSG_ID_ATTITUDE: 30,
    mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT: 2,
}
VELOCITY_ONLY_MASK = (
    mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE | mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE | mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE | mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE | mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)


class CommandError(RuntimeError):
    """Автопілот відхилив команду або не відповів."""


@dataclass
class Telemetry:
    """Останній стан дрона в ENU."""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    yaw: float = 0.0
    armed: bool = False
    mode: int = -1
    ekf_ready: bool = False


def ekf_has_position(flags: int) -> bool:
    return bool(flags & mavlink.EKF_POS_HORIZ_ABS) and not flags & mavlink.EKF_CONST_POS_MODE


class MavlinkClient:
    def __init__(self, url: str, on_position: Callable[[Telemetry], None]):
        self.url = url
        self.telemetry = Telemetry()
        self._on_position = on_position
        self._changed = threading.Condition()
        self._acks = {}
        self._running = False
        self._link = None
        self._last_text = ""

    def start(self) -> None:
        self._link = mavutil.mavlink_connection(self.url, source_system=255)
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._link:
            self._thread.join(timeout=2.0)
            self._link.close()

    def _read_loop(self) -> None:
        last_heartbeat = 0.0
        while self._running:
            message = self._link.recv_match(blocking=True, timeout=0.2)
            if message is not None and message.get_srcComponent() == mavlink.MAV_COMP_ID_AUTOPILOT1:
                self.handle(message)
            if time.monotonic() - last_heartbeat > 1.0 and self._link.target_system:
                last_heartbeat = time.monotonic()
                self._link.mav.heartbeat_send(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                if not self.telemetry.ekf_ready:
                    self._request_streams()

    def _request_streams(self) -> None:
        for message_id, rate in STREAMS_HZ.items():
            self._send_command(mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, message_id, 1e6 / rate)

    def handle(self, message) -> None:
        """Оновлює телеметрію за одним повідомленням."""
        kind, state = message.get_type(), self.telemetry
        with self._changed:
            if kind == "HEARTBEAT":
                state.armed = bool(message.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                state.mode = message.custom_mode
            elif kind == "ATTITUDE":
                state.yaw = ned_to_enu(0.0, 0.0, message.yaw)[2]
            elif kind == "EKF_STATUS_REPORT":
                state.ekf_ready = ekf_has_position(message.flags)
            elif kind == "COMMAND_ACK":
                self._acks[message.command] = message.result
            elif kind == "STATUSTEXT":
                self._last_text = message.text
            elif kind == "LOCAL_POSITION_NED":
                state.x, state.y, _ = ned_to_enu(message.x, message.y, 0.0)
                state.vx, state.vy, _ = ned_to_enu(message.vx, message.vy, 0.0)
                state.z = -message.z
            self._changed.notify_all()
        if kind == "LOCAL_POSITION_NED" and state.ekf_ready:
            self._on_position(state)

    def _wait(self, condition: Callable[[], bool], timeout_s: float) -> bool:
        with self._changed:
            return self._changed.wait_for(condition, timeout=timeout_s)

    def _send_command(self, command: int, *params: float) -> None:
        values = list(params) + [0.0] * (7 - len(params))
        self._link.mav.command_long_send(self._link.target_system, 1, command, 0, *values)

    def _command(self, command: int, *params: float, timeout_s: float = 2.0) -> int:
        self._acks.pop(command, None)
        self._send_command(command, *params)
        if not self._wait(lambda: command in self._acks, timeout_s):
            raise CommandError("автопілот не підтвердив команду")
        return self._acks[command]

    def set_mode(self, name: str, timeout_s: float = 5.0) -> None:
        mode = self._link.mode_mapping()[name]
        self._link.set_mode(mode)
        if not self._wait(lambda: self.telemetry.mode == mode, timeout_s):
            raise CommandError(f"режим {name} не встановлено")

    def arm(self, timeout_s: float = 90.0) -> None:
        """Повторює arm, доки не пройдуть передпольотні перевірки ArduPilot (реальний час, з запасом)."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            result = self._command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1.0)
            if result == mavlink.MAV_RESULT_ACCEPTED and self._wait(lambda: self.telemetry.armed, 3.0):
                return
            time.sleep(1.0)
        raise CommandError(f"arm відхилено ({self._last_text})")

    def takeoff(self, altitude_m: float) -> None:
        result = self._command(mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, altitude_m)
        if result != mavlink.MAV_RESULT_ACCEPTED:
            raise CommandError(f"зліт відхилено, код {result}")

    def send_velocity(self, velocity_enu: Tuple[float, float], climb: float) -> None:
        vx, vy = velocity_enu
        if not all(math.isfinite(v) for v in (vx, vy, climb)):
            raise ValueError("Швидкість має бути скінченним числом")
        self._link.mav.set_position_target_local_ned_send(
            0, self._link.target_system, 1, mavlink.MAV_FRAME_LOCAL_NED, VELOCITY_ONLY_MASK,
            0, 0, 0, vy, vx, -climb, 0, 0, 0, 0, 0)
