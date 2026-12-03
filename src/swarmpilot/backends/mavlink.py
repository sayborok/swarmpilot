"""MAVLink multi-UAV fleet adapter for ArduPilot / PX4 SITL, Pixhawk, and Fiber-over-Ethernet UAVs."""

from __future__ import annotations

import logging
import math
import time
from typing import Any, Dict, List, Tuple

from swarmpilot.backends.base import FleetBackend
from swarmpilot.models import LinkType, UAVState, UAVStatus, Vec3, VelocityCommand

logger = logging.getLogger(__name__)


class MavlinkFleetBackend(FleetBackend):
    """Connects to multiple MAVLink vehicles (ArduPilot GUIDED / PX4 OFFBOARD / Fiber-Eth MAVLink).

    Prefix any endpoint with `fiber:` to mark it as a fiber-optic tethered drone:
        ["udp:127.0.0.1:14550", "fiber:udp:192.168.1.20:14551"]

    Requires optional dependency: `pip install -e ".[mavlink]"`
    """

    name: str = "mavlink"

    def __init__(self, connection_strings: List[str], heartbeat_timeout: float = 5.0) -> None:
        try:
            from pymavlink import mavutil  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "pymavlink is required for the MAVLink backend. "
                'Install it with: pip install -e ".[mavlink]"'
            ) from exc

        self._mavutil = mavutil
        self._heartbeat_timeout = heartbeat_timeout
        self._conns: Dict[str, Any] = {}
        self._uavs: Dict[str, UAVState] = {}
        self._last_hb: Dict[str, float] = {}

        for idx, raw_conn in enumerate(connection_strings):
            is_fiber = raw_conn.lower().startswith("fiber:")
            conn_str = raw_conn[6:] if is_fiber else raw_conn
            sysid = idx + 1
            uav_id = f"UAV-{sysid:02d}"
            logger.info("Connecting %s (%s) to %s ...", uav_id, "FIBER" if is_fiber else "RF", conn_str)
            master = mavutil.mavlink_connection(conn_str, autoreconnect=True)
            self._conns[uav_id] = master
            self._last_hb[uav_id] = time.monotonic()
            self._uavs[uav_id] = UAVState(
                id=uav_id,
                sysid=sysid,
                protocol="fiber_mavlink" if is_fiber else "mavlink",
                link_type=LinkType.FIBER if is_fiber else LinkType.RF,
                position=Vec3(x=0.0, y=0.0, z=0.0),
                velocity=Vec3(x=0.0, y=0.0, z=0.0),
                armed=False,
                status=UAVStatus.OFFLINE,
            )

    def _poll_messages(self) -> None:
        now = time.monotonic()
        mavutil = self._mavutil
        for uav_id, master in self._conns.items():
            uav = self._uavs[uav_id]
            while True:
                msg = master.recv_match(blocking=False)
                if msg is None:
                    break
                mtype = msg.get_type()
                if mtype == "HEARTBEAT":
                    self._last_hb[uav_id] = now
                    uav.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    if uav.status == UAVStatus.OFFLINE:
                        uav.status = UAVStatus.ACTIVE if uav.armed else UAVStatus.GROUNDED
                    if hasattr(master, "target_system") and master.target_system:
                        uav.sysid = int(master.target_system)
                elif mtype == "LOCAL_POSITION_NED":
                    uav.position.x = float(msg.y)
                    uav.position.y = float(msg.x)
                    uav.position.z = max(0.0, float(-msg.z))
                    uav.velocity.x = float(msg.vy)
                    uav.velocity.y = float(msg.vx)
                    uav.velocity.z = float(-msg.vz)
                elif mtype == "ATTITUDE":
                    uav.yaw_rad = math.pi / 2.0 - float(msg.yaw)
                elif mtype == "SYS_STATUS":
                    if msg.battery_remaining >= 0:
                        uav.battery_pct = float(msg.battery_remaining)
                    if msg.voltage_battery > 0 and msg.voltage_battery != 65535:
                        uav.battery_voltage = round(msg.voltage_battery / 1000.0, 2)

            if now - self._last_hb[uav_id] > self._heartbeat_timeout:
                uav.status = UAVStatus.OFFLINE

    def get_uavs(self) -> List[UAVState]:
        self._poll_messages()
        return sorted(self._uavs.values(), key=lambda u: u.sysid)

    def arm_and_takeoff(self, altitude: float = 20.0) -> None:
        mavutil = self._mavutil
        for uav_id, master in self._conns.items():
            uav = self._uavs[uav_id]
            if uav.status == UAVStatus.OFFLINE:
                continue
            target_sys = master.target_system or uav.sysid
            target_comp = master.target_component or 1
            # Arm
            master.mav.command_long_send(
                target_sys, target_comp,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0, 1, 0, 0, 0, 0, 0, 0,
            )
            # Takeoff
            master.mav.command_long_send(
                target_sys, target_comp,
                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                0, 0, 0, 0, 0, 0, 0, float(altitude),
            )
            uav.armed = True
            uav.status = UAVStatus.TAKING_OFF

    def land_all(self) -> None:
        mavutil = self._mavutil
        for uav_id, master in self._conns.items():
            uav = self._uavs[uav_id]
            if uav.status == UAVStatus.OFFLINE:
                continue
            master.mav.command_long_send(
                master.target_system or uav.sysid,
                master.target_component or 1,
                mavutil.mavlink.MAV_CMD_NAV_LAND,
                0, 0, 0, 0, 0, 0, 0, 0,
            )
            uav.status = UAVStatus.LANDING

    def set_payload(self, active: bool, payload_type: str = "camera", uav_id: str | None = None) -> int:
        """Trigger standard auxiliary servo/relay channel (AUX OUT ch 9) for civil payloads."""
        mavutil = self._mavutil
        pwm = 1900.0 if active else 1100.0
        count = 0
        for uid, master in self._conns.items():
            if uav_id is not None and uid != uav_id:
                continue
            uav = self._uavs[uid]
            if uav.status == UAVStatus.OFFLINE:
                continue
            master.mav.command_long_send(
                master.target_system or uav.sysid,
                master.target_component or 1,
                mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
                0, 9.0, pwm, 0, 0, 0, 0, 0,
            )
            uav.payload_type = payload_type
            uav.payload_active = active
            count += 1
        return count

    def apply_commands(
        self,
        commands: List[VelocityCommand],
        dt: float,
        wind: Tuple[float, float] = (0.0, 0.0),
    ) -> None:
        mavutil = self._mavutil
        type_mask = 0b0000_1001_1100_0111
        for cmd in commands:
            master = self._conns.get(cmd.uav_id)
            uav = self._uavs.get(cmd.uav_id)
            if master is None or uav is None or uav.status in (UAVStatus.OFFLINE, UAVStatus.FAULT, UAVStatus.GROUNDED):
                continue

            vn = float(cmd.vy)
            ve = float(cmd.vx)
            vd = float(-cmd.vz)
            ned_yaw = math.pi / 2.0 - float(cmd.yaw_rad)

            master.mav.set_position_target_local_ned_send(
                0,
                master.target_system or uav.sysid,
                master.target_component or 1,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                type_mask,
                0.0, 0.0, 0.0,
                vn, ve, vd,
                0.0, 0.0, 0.0,
                ned_yaw, 0.0,
            )

    def close(self) -> None:
        for master in self._conns.values():
            try:
                master.close()
            except Exception:
                pass
        self._conns.clear()
