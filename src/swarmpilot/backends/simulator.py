"""Built-in lightweight multi-UAV kinematic simulator backend (RF + Fiber-Optic)."""

from __future__ import annotations

import math
from typing import Dict, List, Tuple

from swarmpilot.backends.base import FleetBackend
from swarmpilot.models import AirframeType, LinkType, UAVState, UAVStatus, Vec3, VelocityCommand


class SimFleetBackend(FleetBackend):
    """Zero-dependency 2.5D multi-UAV physics simulator with inertia, battery, charging, fiber, and fixed-wing."""

    name: str = "sim"

    def __init__(self, count: int = 8, base_altitude: float = 20.0) -> None:
        self._base_altitude = base_altitude
        self._uavs: Dict[str, UAVState] = {}
        self._tau_vel: float = 0.35
        self._arena_limit: float = 280.0
        self._tether_max_m: float = 240.0
        self.set_fleet_size(count)

    @staticmethod
    def _pct_to_voltage(pct: float) -> float:
        # 6S LiPo curve approximation: 21.0V (0%) -> 25.2V (100%)
        return round(21.0 + 4.2 * max(0.0, min(100.0, pct)) / 100.0, 2)

    def _spawn_uav(self, index: int, total: int) -> UAVState:
        sysid = index + 1
        uav_id = f"UAV-{sysid:02d}"
        angle = (2.0 * math.pi * index) / max(total, 1)
        radius = 22.0 + (index % 2) * 10.0
        x = -90.0 + radius * math.cos(angle)
        y = -60.0 + radius * math.sin(angle)
        home = Vec3(x=x, y=y, z=self._base_altitude)
        # Default mix: last 2 UAVs in fleets >= 6 spawn as Fiber-Optic tethered for demo
        is_fiber = total >= 6 and index >= total - 2
        return UAVState(
            id=uav_id,
            sysid=sysid,
            protocol="fiber_sim" if is_fiber else "sim",
            link_type=LinkType.FIBER if is_fiber else LinkType.RF,
            position=Vec3(x=x, y=y, z=self._base_altitude),
            velocity=Vec3(x=0.0, y=0.0, z=0.0),
            yaw_rad=0.0,
            armed=True,
            battery_pct=100.0,
            battery_voltage=self._pct_to_voltage(100.0),
            tether_max_m=240.0,
            status=UAVStatus.LEADER if index == 0 else UAVStatus.ACTIVE,
            home=home,
        )

    def set_fleet_size(self, count: int) -> None:
        count = max(2, min(40, count))
        current = len(self._uavs)
        if count == current:
            return
        if count > current:
            for idx in range(current, count):
                u = self._spawn_uav(idx, count)
                self._uavs[u.id] = u
        else:
            ordered = sorted(self._uavs.values(), key=lambda u: u.sysid)
            for u in ordered[count:]:
                del self._uavs[u.id]

    def get_uavs(self) -> List[UAVState]:
        return sorted(self._uavs.values(), key=lambda u: u.sysid)

    def arm_and_takeoff(self, altitude: float = 20.0) -> None:
        self._base_altitude = altitude
        for u in self._uavs.values():
            if u.status in (UAVStatus.FAULT, UAVStatus.OFFLINE):
                continue
            u.armed = True
            if u.status in (UAVStatus.GROUNDED, UAVStatus.LANDING) or u.position.z < altitude - 1.5:
                u.status = UAVStatus.TAKING_OFF

    def land_all(self) -> None:
        for u in self._uavs.values():
            if u.status not in (UAVStatus.FAULT, UAVStatus.OFFLINE, UAVStatus.GROUNDED):
                u.status = UAVStatus.LANDING

    def apply_commands(
        self,
        commands: List[VelocityCommand],
        dt: float,
        wind: Tuple[float, float] = (0.0, 0.0),
    ) -> None:
        alpha = min(1.0, dt / max(self._tau_vel, 1e-3))
        wx, wy = wind
        for cmd in commands:
            uav = self._uavs.get(cmd.uav_id)
            if uav is None:
                continue

            if uav.status == UAVStatus.CHARGING:
                uav.velocity.x = 0.0
                uav.velocity.y = 0.0
                uav.velocity.z = 0.0
                uav.position.z = 0.0
                # Rapid automated battery-swap / fast-charge dock in simulator
                uav.battery_pct = min(100.0, round(uav.battery_pct + 18.0 * dt, 2))
                uav.battery_voltage = self._pct_to_voltage(uav.battery_pct)
                continue

            if uav.status in (UAVStatus.FAULT, UAVStatus.OFFLINE, UAVStatus.GROUNDED):
                uav.velocity.x *= max(0.0, 1.0 - dt * 3.0)
                uav.velocity.y *= max(0.0, 1.0 - dt * 3.0)
                uav.velocity.z = 0.0
                if uav.status == UAVStatus.GROUNDED:
                    uav.position.z = 0.0
                continue

            # First-order lag for realistic inertia + residual aerodynamic wind drift
            target_vx = cmd.vx + wx * 0.45
            target_vy = cmd.vy + wy * 0.45
            uav.velocity.x += (target_vx - uav.velocity.x) * alpha
            uav.velocity.y += (target_vy - uav.velocity.y) * alpha
            uav.velocity.z += (cmd.vz - uav.velocity.z) * alpha

            uav.position.x += uav.velocity.x * dt
            uav.position.y += uav.velocity.y * dt
            uav.position.z = max(0.0, uav.position.z + uav.velocity.z * dt)

            # Dynamic arena clamp (scales with Local 250m / District 1km / Wide 3km presets)
            r = math.hypot(uav.position.x, uav.position.y)
            if r > self._arena_limit:
                uav.position.x *= self._arena_limit / r
                uav.position.y *= self._arena_limit / r

            diff = math.atan2(
                math.sin(cmd.yaw_rad - uav.yaw_rad),
                math.cos(cmd.yaw_rad - uav.yaw_rad),
            )
            uav.yaw_rad += diff * min(1.0, dt * 6.0)

            # Battery drain (Fixed-Wing has ~60% better endurance than Multirotor)
            speed = math.hypot(uav.velocity.x, uav.velocity.y)
            climb = max(0.0, uav.velocity.z)
            eff = 0.4 if uav.airframe == AirframeType.FIXED_WING else 1.0
            drain = (0.014 + 0.002 * speed + 0.005 * climb) * eff * dt
            uav.battery_pct = max(2.0, round(uav.battery_pct - drain, 3))
            uav.battery_voltage = self._pct_to_voltage(uav.battery_pct)

    def toggle_fault(self, uav_id: str) -> bool:
        uav = self._uavs.get(uav_id)
        if uav is None:
            return False
        if uav.status == UAVStatus.FAULT:
            uav.status = UAVStatus.ACTIVE if uav.position.z > 1.0 else UAVStatus.GROUNDED
        else:
            uav.status = UAVStatus.FAULT
        return True

    def toggle_link_type(self, uav_id: str) -> bool:
        uav = self._uavs.get(uav_id)
        if uav is None:
            return False
        if uav.link_type == LinkType.FIBER:
            uav.link_type = LinkType.RF
            uav.protocol = "sim"
        else:
            uav.link_type = LinkType.FIBER
            uav.protocol = "fiber_sim"
            uav.tether_max_m = self._tether_max_m
        return True

    def toggle_airframe(self, uav_id: str) -> bool:
        uav = self._uavs.get(uav_id)
        if uav is None:
            return False
        uav.airframe = (
            AirframeType.FIXED_WING
            if uav.airframe == AirframeType.MULTIROTOR
            else AirframeType.MULTIROTOR
        )
        return True

    def set_arena_limits(self, geofence_radius: float, tether_max_m: float) -> None:
        self._arena_limit = max(260.0, geofence_radius * 1.15)
        self._tether_max_m = tether_max_m
        for u in self._uavs.values():
            u.tether_max_m = tether_max_m

    def set_battery(self, uav_id: str, pct: float) -> bool:
        uav = self._uavs.get(uav_id)
        if uav is None:
            return False
        uav.battery_pct = max(1.0, min(100.0, pct))
        uav.battery_voltage = self._pct_to_voltage(uav.battery_pct)
        return True

    def recharge_all(self) -> None:
        for u in self._uavs.values():
            u.battery_pct = 100.0
            u.battery_voltage = self._pct_to_voltage(100.0)
            if u.status == UAVStatus.LOW_BATTERY_RTL:
                u.status = UAVStatus.ACTIVE

    def set_payload(self, active: bool, payload_type: str = "camera", uav_id: str | None = None) -> int:
        count = 0
        for u in self._uavs.values():
            if uav_id is not None and u.id != uav_id:
                continue
            if u.status in (UAVStatus.FAULT, UAVStatus.OFFLINE):
                continue
            u.payload_type = payload_type
            u.payload_active = active
            count += 1
        return count

    def reset(self) -> None:
        count = len(self._uavs)
        self._uavs.clear()
        for idx in range(count):
            u = self._spawn_uav(idx, count)
            self._uavs[u.id] = u
