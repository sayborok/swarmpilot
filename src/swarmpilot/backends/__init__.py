"""Fleet backend adapters (Sim, MAVLink RF/Fiber, and Universal JSON-UDP)."""

from swarmpilot.backends.base import FleetBackend
from swarmpilot.backends.mavlink import MavlinkFleetBackend
from swarmpilot.backends.simulator import SimFleetBackend
from swarmpilot.backends.udp_bridge import UniversalUDPBackend

__all__ = [
    "FleetBackend",
    "SimFleetBackend",
    "MavlinkFleetBackend",
    "UniversalUDPBackend",
]
