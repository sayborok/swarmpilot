"""External sensor, active radar link, and Acoustic+RF self-learning fusion modules."""

from swarmpilot.sensors.acoustic_rf import (
    AcousticRFFusionEngine,
    DroneSignatureClassifier,
    triangulate_bearings,
)
from swarmpilot.sensors.radar_link import RadarUDPLink

__all__ = [
    "RadarUDPLink",
    "AcousticRFFusionEngine",
    "DroneSignatureClassifier",
    "triangulate_bearings",
]
