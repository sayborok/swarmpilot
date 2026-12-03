"""Universal JSON-over-UDP bridge backend for ANY custom, fiber-Ethernet, ROS2, or DIY drone."""

from __future__ import annotations

import json
import socket
import time
from typing import Dict, List, Tuple

from swarmpilot.backends.base import FleetBackend
from swarmpilot.models import LinkType, UAVState, UAVStatus, Vec3, VelocityCommand


class UniversalUDPBackend(FleetBackend):
    """Protocol-agnostic JSON-over-UDP fleet adapter.

    Any drone (ESP32, STM32, Betaflight/iNav companion, DJI Tello wrapper, Crazyflie,
    ROS 2 node, or Fiber-Optic Ethernet UAV) simply sends JSON telemetry packets to `listen_port`:

        {"id": "UAV-01", "x": 10.2, "y": -5.1, "z": 18.0, "vx": 1.0, "vy": 0.0,
         "yaw": 0.5, "battery_pct": 87, "voltage": 24.4, "link_type": "fiber", "reply_port": 15001}

    SwarmPilot immediately registers the drone and sends back JSON velocity / LED / lifecycle commands:

        {"type": "vel", "vx": 3.2, "vy": -1.1, "vz": 0.0, "yaw": 0.2, "led": "#fbbf24"}
    """

    name: str = "udp"

    def __init__(self, listen_host: str = "0.0.0.0", listen_port: int = 14600, timeout: float = 5.0) -> None:
        self._timeout = timeout
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((listen_host, listen_port))
        self._sock.setblocking(False)
        self._uavs: Dict[str, UAVState] = {}
        self._addrs: Dict[str, Tuple[str, int]] = {}
        self._last_seen: Dict[str, float] = {}

    def _poll(self) -> None:
        now = time.monotonic()
        while True:
            try:
                raw, addr = self._sock.recvfrom(4096)
            except BlockingIOError:
                break
            except OSError:
                break
            try:
                data = json.loads(raw.decode("utf-8"))
            except Exception:
                continue

            uav_id = str(data.get("id", f"UDP-{addr[1]}"))
            reply_port = int(data.get("reply_port", addr[1]))
            self._addrs[uav_id] = (addr[0], reply_port)
            self._last_seen[uav_id] = now

            link = LinkType.FIBER if str(data.get("link_type", "rf")).lower() == "fiber" else LinkType.RF
            if uav_id not in self._uavs:
                sysid = len(self._uavs) + 1
                self._uavs[uav_id] = UAVState(
                    id=uav_id,
                    sysid=sysid,
                    protocol="fiber_udp" if link == LinkType.FIBER else "udp_json",
                    link_type=link,
                    status=UAVStatus.ACTIVE,
                )

            u = self._uavs[uav_id]
            u.link_type = link
            u.position.x = float(data.get("x", u.position.x))
            u.position.y = float(data.get("y", u.position.y))
            u.position.z = max(0.0, float(data.get("z", u.position.z)))
            u.velocity.x = float(data.get("vx", u.velocity.x))
            u.velocity.y = float(data.get("vy", u.velocity.y))
            u.velocity.z = float(data.get("vz", u.velocity.z))
            u.yaw_rad = float(data.get("yaw", u.yaw_rad))
            if "battery_pct" in data:
                u.battery_pct = float(data["battery_pct"])
            if "voltage" in data:
                u.battery_voltage = float(data["voltage"])
            if u.status == UAVStatus.OFFLINE:
                u.status = UAVStatus.ACTIVE

        for uav_id, last in self._last_seen.items():
            if now - last > self._timeout:
                self._uavs[uav_id].status = UAVStatus.OFFLINE

    def get_uavs(self) -> List[UAVState]:
        self._poll()
        return sorted(self._uavs.values(), key=lambda u: u.sysid)

    def _send(self, uav_id: str, payload: dict) -> None:
        addr = self._addrs.get(uav_id)
        if addr is None:
            return
        try:
            self._sock.sendto(json.dumps(payload).encode("utf-8"), addr)
        except OSError:
            pass

    def arm_and_takeoff(self, altitude: float = 20.0) -> None:
        for uav_id, u in self._uavs.items():
            if u.status != UAVStatus.OFFLINE:
                self._send(uav_id, {"type": "takeoff", "altitude": altitude})
                u.armed = True
                u.status = UAVStatus.TAKING_OFF

    def land_all(self) -> None:
        for uav_id, u in self._uavs.items():
            if u.status != UAVStatus.OFFLINE:
                self._send(uav_id, {"type": "land"})
                u.status = UAVStatus.LANDING

    def set_payload(self, active: bool, payload_type: str = "camera", uav_id: str | None = None) -> int:
        count = 0
        for uid, u in self._uavs.items():
            if uav_id is not None and uid != uav_id:
                continue
            if u.status == UAVStatus.OFFLINE:
                continue
            u.payload_type = payload_type
            u.payload_active = active
            self._send(uid, {"type": "payload", "payload_type": payload_type, "active": active})
            count += 1
        return count

    def apply_commands(
        self,
        commands: List[VelocityCommand],
        dt: float,
        wind: Tuple[float, float] = (0.0, 0.0),
    ) -> None:
        for cmd in commands:
            u = self._uavs.get(cmd.uav_id)
            if u is None or u.status in (UAVStatus.OFFLINE, UAVStatus.FAULT):
                continue
            self._send(
                cmd.uav_id,
                {
                    "type": "vel",
                    "vx": round(cmd.vx, 3),
                    "vy": round(cmd.vy, 3),
                    "vz": round(cmd.vz, 3),
                    "yaw": round(cmd.yaw_rad, 4),
                    "led": u.led_color,
                },
            )

    def close(self) -> None:
        try:
            self._sock.close()
        except OSError:
            pass
