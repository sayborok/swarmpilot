"""Formation geometry generators and crossing-free slot assignment."""

from __future__ import annotations

import math
from typing import Dict, List, Tuple

from swarmpilot.models import FormationType, UAVState, Vec3


def _rotate_2d(lx: float, ly: float, heading_rad: float) -> Tuple[float, float]:
    """Rotate local body-frame offset (forward=lx, left=ly) into world East/North."""
    cos_h = math.cos(heading_rad)
    sin_h = math.sin(heading_rad)
    wx = lx * cos_h - ly * sin_h
    wy = lx * sin_h + ly * cos_h
    return wx, wy


def compute_formation_slots(
    center: Vec3,
    heading_rad: float,
    count: int,
    formation: FormationType,
    spacing: float = 16.0,
    encircle_radius: float = 30.0,
    orbit_phase: float = 0.0,
    base_altitude: float = 20.0,
    altitude_layering: bool = False,
    altitude_step: float = 3.0,
) -> List[Vec3]:
    """Compute world-frame formation slot positions for `count` active UAVs."""
    if count <= 0 or formation == FormationType.BOIDS:
        return []

    local_offsets: List[Tuple[float, float]] = []

    if formation == FormationType.V_FORMATION:
        # Index 0 is the apex (leader), subsequent UAVs alternate left/right wings swept back
        local_offsets.append((0.0, 0.0))
        sweep_back = math.radians(38.0)
        for i in range(1, count):
            rank = (i + 1) // 2
            side = 1.0 if i % 2 == 1 else -1.0
            lx = -rank * spacing * math.cos(sweep_back)
            ly = side * rank * spacing * math.sin(sweep_back)
            local_offsets.append((lx, ly))

    elif formation == FormationType.CIRCLE:
        radius = max(spacing, (spacing * count) / (2.0 * math.pi))
        for i in range(count):
            angle = (2.0 * math.pi * i) / count
            local_offsets.append((radius * math.cos(angle), radius * math.sin(angle)))

    elif formation == FormationType.ENCIRCLE:
        radius = max(encircle_radius, (spacing * count) / (2.0 * math.pi) * 0.75)
        slots: List[Vec3] = []
        for i in range(count):
            angle = orbit_phase + (2.0 * math.pi * i) / count
            wx = center.x + radius * math.cos(angle)
            wy = center.y + radius * math.sin(angle)
            z = base_altitude + (i * altitude_step if altitude_layering else 0.0)
            slots.append(Vec3(x=wx, y=wy, z=z))
        return slots

    elif formation == FormationType.GRID:
        cols = max(1, math.ceil(math.sqrt(count)))
        rows = math.ceil(count / cols)
        idx = 0
        for r in range(rows):
            for c in range(cols):
                if idx >= count:
                    break
                lx = -((r - (rows - 1) / 2.0) * spacing)
                ly = (c - (cols - 1) / 2.0) * spacing
                local_offsets.append((lx, ly))
                idx += 1

    elif formation == FormationType.LINE:
        # Abreast line perpendicular to heading (ideal for area sweep / search)
        for i in range(count):
            ly = (i - (count - 1) / 2.0) * spacing
            local_offsets.append((0.0, ly))

    slots = []
    for i, (lx, ly) in enumerate(local_offsets):
        wx, wy = _rotate_2d(lx, ly, heading_rad)
        z = base_altitude + (i * altitude_step if altitude_layering else 0.0)
        slots.append(Vec3(x=center.x + wx, y=center.y + wy, z=z))
    return slots


def assign_slots_min_cost(
    uavs: List[UAVState],
    slots: List[Vec3],
    pin_leader_to_first: bool = False,
    leader_id: str | None = None,
) -> Dict[str, Vec3]:
    """Assign UAVs to formation slots minimizing total squared distance (2-opt refined).

    Minimizing squared Euclidean distance guarantees crossing-free transition paths
    when the swarm switches formations.
    """
    n = min(len(uavs), len(slots))
    if n == 0:
        return {}

    remaining_uavs = list(uavs[:n])
    remaining_slots = list(slots[:n])
    assignment: Dict[str, Vec3] = {}

    if pin_leader_to_first and leader_id is not None:
        leader_idx = next(
            (i for i, u in enumerate(remaining_uavs) if u.id == leader_id), None
        )
        if leader_idx is not None:
            leader = remaining_uavs.pop(leader_idx)
            first_slot = remaining_slots.pop(0)
            assignment[leader.id] = first_slot

    m = len(remaining_uavs)
    if m == 0:
        return assignment

    # Initial greedy nearest assignment
    used_slots = [False] * m
    slot_for_uav: List[int] = [-1] * m
    for i, u in enumerate(remaining_uavs):
        best_j = -1
        best_d2 = float("inf")
        for j, s in enumerate(remaining_slots):
            if used_slots[j]:
                continue
            d2 = (u.position.x - s.x) ** 2 + (u.position.y - s.y) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_j = j
        used_slots[best_j] = True
        slot_for_uav[i] = best_j

    # 2-opt swap refinement to eliminate path crossings
    improved = True
    max_iters = 20
    iters = 0
    while improved and iters < max_iters:
        improved = False
        iters += 1
        for i in range(m):
            for k in range(i + 1, m):
                si = remaining_slots[slot_for_uav[i]]
                sk = remaining_slots[slot_for_uav[k]]
                ui = remaining_uavs[i].position
                uk = remaining_uavs[k].position
                cur = (ui.x - si.x) ** 2 + (ui.y - si.y) ** 2 + (uk.x - sk.x) ** 2 + (uk.y - sk.y) ** 2
                swp = (ui.x - sk.x) ** 2 + (ui.y - sk.y) ** 2 + (uk.x - si.x) ** 2 + (uk.y - si.y) ** 2
                if swp + 1e-6 < cur:
                    slot_for_uav[i], slot_for_uav[k] = slot_for_uav[k], slot_for_uav[i]
                    improved = True

    for i, u in enumerate(remaining_uavs):
        assignment[u.id] = remaining_slots[slot_for_uav[i]]

    return assignment
