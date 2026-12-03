"""Abstract interface for universal UAV fleet backends."""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import List, Tuple

from swarmpilot.models import UAVState, VelocityCommand


class FleetBackend(ABC):
    """Common adapter interface so identical swarm logic runs on Sim, MAVLink, Fiber-Eth, or Custom UDP drones."""

    name: str = "base"

    @abstractmethod
    def get_uavs(self) -> List[UAVState]:
        """Return current states of all UAVs in the fleet."""

    @abstractmethod
    def apply_commands(
        self,
        commands: List[VelocityCommand],
        dt: float,
        wind: Tuple[float, float] = (0.0, 0.0),
    ) -> None:
        """Send/apply velocity commands to the fleet."""

    def arm_and_takeoff(self, altitude: float = 20.0) -> None:
        """Arm grounded/idle vehicles and initiate takeoff to target altitude."""

    def land_all(self) -> None:
        """Command all active vehicles to land at current positions."""

    def set_fleet_size(self, count: int) -> None:
        """Resize fleet if supported by backend."""
        raise NotImplementedError(f"Backend '{self.name}' does not support dynamic fleet resizing.")

    def toggle_fault(self, uav_id: str) -> bool:
        """Toggle simulated fault on a UAV."""
        return False

    def toggle_link_type(self, uav_id: str) -> bool:
        """Toggle RF vs Fiber-Optic tethered mode on a UAV."""
        return False

    def toggle_airframe(self, uav_id: str) -> bool:
        """Toggle Multirotor vs Fixed-Wing airframe profile."""
        return False

    def set_arena_limits(self, geofence_radius: float, tether_max_m: float) -> None:
        """Update dynamic arena clamp & fiber spool length when scaling coverage area."""

    def set_battery(self, uav_id: str, pct: float) -> bool:
        """Override battery percentage (simulator testing)."""
        return False

    def recharge_all(self) -> None:
        """Restore battery to 100% (simulator testing)."""

    def set_payload(self, active: bool, payload_type: str = "camera", uav_id: str | None = None) -> int:
        """Activate/deactivate auxiliary civil payload module (camera, spotlight, beacon, relay)."""
        return 0

    def reset(self) -> None:
        """Reset backend state if supported."""

    def close(self) -> None:
        """Clean up sockets / resources."""
