"""Swarm guidance, formation geometry, area coverage, light-show shapes, and avoidance."""

from swarmpilot.swarm.coverage import CoveragePlanner
from swarmpilot.swarm.engine import SwarmGuidanceEngine
from swarmpilot.swarm.formations import assign_slots_min_cost, compute_formation_slots
from swarmpilot.swarm.shapes import compute_show_slots, resample_polyline

__all__ = [
    "CoveragePlanner",
    "SwarmGuidanceEngine",
    "compute_formation_slots",
    "assign_slots_min_cost",
    "compute_show_slots",
    "resample_polyline",
]
