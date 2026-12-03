"""Cooperative multi-UAV area search, polygon zones, adaptive DEM mapping, and GeoJSON export."""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Set, Tuple

from swarmpilot.models import CoverageState, GeoOrigin, MappedCell, Obstacle, SearchZone, UAVState, Vec3


def _point_in_polygon(x: float, y: float, poly: List[Tuple[float, float]]) -> bool:
    """Standard ray-casting point-in-polygon check."""
    inside = False
    n = len(poly)
    if n < 3:
        return True
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / ((yj - yi) or 1e-9) + xi):
            inside = not inside
        j = i
    return inside


class CoveragePlanner:
    """Supports arbitrary polygon zones, multi-zone queues, adaptive resolution, and live DEM mapping."""

    def __init__(
        self,
        grid_size: int = 16,
        zone: Optional[SearchZone] = None,
        sensor_radius: float = 17.5,
    ) -> None:
        self.grid_size = max(8, min(40, grid_size))
        self.zone = zone or SearchZone()
        self.zone_queue: List[SearchZone] = [self.zone.model_copy(deep=True)]
        self.active_zone_index: int = 0
        self.sensor_radius = sensor_radius
        self._visited: Set[int] = set()
        self._centers: List[Tuple[float, float]] = []
        self._in_zone_mask: List[bool] = []
        self._terrain: Dict[int, MappedCell] = {}
        self._rebuild_grid()

    def _synthesize_cell(self, idx: int, cx: float, cy: float) -> MappedCell:
        elev = (
            14.0
            - 0.055 * cy
            + 11.0 * math.sin(cx * 0.015) * math.cos(cy * 0.014)
            + 5.0 * math.cos((cx + cy) * 0.025)
        )
        elev = round(max(0.0, elev), 1)
        hash_val = abs(math.sin(cx * 12.9898 + cy * 78.233) * 43758.5453) % 1.0
        if elev <= 1.2:
            surface = "water"
        elif elev <= 4.5:
            surface = "coast"
        elif hash_val > 0.965:
            surface = "hotspot"
        elif elev > 18.0:
            surface = "vegetation"
        else:
            surface = "urban"
        return MappedCell(idx=idx, elevation_m=elev, surface=surface)

    def _normalize_zone(self, zone: SearchZone) -> SearchZone:
        if zone.polygon and len(zone.polygon) >= 3:
            xs = [p[0] for p in zone.polygon]
            ys = [p[1] for p in zone.polygon]
            min_x, max_x = min(xs), max(xs)
            min_y, max_y = min(ys), max(ys)
        else:
            min_x = min(zone.min_x, zone.max_x)
            max_x = max(zone.min_x, zone.max_x)
            min_y = min(zone.min_y, zone.max_y)
            max_y = max(zone.min_y, zone.max_y)

        if max_x - min_x < 40.0:
            cx = (min_x + max_x) / 2.0
            min_x, max_x = cx - 20.0, cx + 20.0
        if max_y - min_y < 40.0:
            cy = (min_y + max_y) / 2.0
            min_y, max_y = cy - 20.0, cy + 20.0
        return SearchZone(
            label=zone.label,
            min_x=min_x,
            max_x=max_x,
            min_y=min_y,
            max_y=max_y,
            polygon=list(zone.polygon),
        )

    def _rebuild_grid(self) -> None:
        cell_w = (self.zone.max_x - self.zone.min_x) / self.grid_size
        cell_h = (self.zone.max_y - self.zone.min_y) / self.grid_size
        cell_diag = math.hypot(cell_w, cell_h)
        self.sensor_radius = max(14.0, cell_diag * 0.72)
        self._centers = []
        self._in_zone_mask = []
        self._terrain = {}
        has_poly = len(self.zone.polygon) >= 3
        idx = 0
        for r in range(self.grid_size):
            cy = self.zone.min_y + (r + 0.5) * cell_h
            for c in range(self.grid_size):
                cx = self.zone.min_x + (c + 0.5) * cell_w
                self._centers.append((cx, cy))
                in_poly = _point_in_polygon(cx, cy, self.zone.polygon) if has_poly else True
                self._in_zone_mask.append(in_poly)
                self._terrain[idx] = self._synthesize_cell(idx, cx, cy)
                idx += 1

    def set_resolution(self, grid_size: int) -> None:
        new_size = max(8, min(40, int(grid_size)))
        if new_size != self.grid_size:
            self.grid_size = new_size
            self._visited.clear()
            self._rebuild_grid()

    def set_zone(self, zone: SearchZone, append: bool = False) -> SearchZone:
        norm = self._normalize_zone(zone)
        if append:
            if not norm.label or norm.label == "Zone-1":
                norm.label = f"Zone-{len(self.zone_queue) + 1}"
            self.zone_queue.append(norm)
            if len(self.zone_queue) == 1:
                self.active_zone_index = 0
                self.zone = norm
                self._visited.clear()
                self._rebuild_grid()
        else:
            self.zone = norm
            self.zone_queue = [norm]
            self.active_zone_index = 0
            self._visited.clear()
            self._rebuild_grid()
        return norm

    def advance_zone_if_ready(self) -> Optional[SearchZone]:
        if self.active_zone_index + 1 < len(self.zone_queue):
            self.active_zone_index += 1
            self.zone = self.zone_queue[self.active_zone_index]
            self._visited.clear()
            self._rebuild_grid()
            return self.zone
        return None

    def reset(self) -> None:
        self._visited.clear()

    def _is_blocked(self, idx: int, cx: float, cy: float, obstacles: List[Obstacle]) -> bool:
        if not self._in_zone_mask[idx]:
            return True
        for obs in obstacles:
            if math.hypot(cx - obs.x, cy - obs.y) <= obs.radius + 8.0:
                return True
        return False

    def update_visited(self, active_uavs: List[UAVState]) -> None:
        r2 = self.sensor_radius ** 2
        for uav in active_uavs:
            ux, uy = uav.position.x, uav.position.y
            for idx, (cx, cy) in enumerate(self._centers):
                if idx in self._visited or not self._in_zone_mask[idx]:
                    continue
                if (ux - cx) ** 2 + (uy - cy) ** 2 <= r2:
                    self._visited.add(idx)

    def build_state(self, coverage_pct: float = 0.0) -> CoverageState:
        mapped = [self._terrain[i] for i in sorted(self._visited) if i in self._terrain]
        hotspots = sum(1 for c in mapped if c.surface == "hotspot")
        return CoverageState(
            grid_size=self.grid_size,
            zone=self.zone.model_copy(deep=True),
            zone_queue=[z.model_copy(deep=True) for z in self.zone_queue],
            active_zone_index=self.active_zone_index,
            visited=sorted(self._visited),
            mapped_cells=mapped,
            coverage_pct=coverage_pct,
            hotspots_found=hotspots,
        )

    def export_geojson(self, origin: GeoOrigin) -> Dict[str, Any]:
        cell_w = (self.zone.max_x - self.zone.min_x) / self.grid_size
        cell_h = (self.zone.max_y - self.zone.min_y) / self.grid_size
        cos_lat = max(0.2, math.cos(math.radians(origin.lat)))

        def _to_lonlat(x: float, y: float) -> List[float]:
            lat = origin.lat + y / 111320.0
            lon = origin.lon + x / (111320.0 * cos_lat)
            return [round(lon, 6), round(lat, 6)]

        features: List[Dict[str, Any]] = []
        for idx in sorted(self._visited):
            cell = self._terrain.get(idx)
            if cell is None:
                continue
            r = idx // self.grid_size
            c = idx % self.grid_size
            x0 = self.zone.min_x + c * cell_w
            x1 = x0 + cell_w
            y0 = self.zone.min_y + r * cell_h
            y1 = y0 + cell_h
            ring = [
                _to_lonlat(x0, y0),
                _to_lonlat(x1, y0),
                _to_lonlat(x1, y1),
                _to_lonlat(x0, y1),
                _to_lonlat(x0, y0),
            ]
            features.append(
                {
                    "type": "Feature",
                    "properties": {
                        "zone": self.zone.label,
                        "cell_id": idx,
                        "elevation_m": cell.elevation_m,
                        "surface": cell.surface,
                    },
                    "geometry": {"type": "Polygon", "coordinates": [ring]},
                }
            )
        return {"type": "FeatureCollection", "features": features}

    def plan_targets(
        self,
        active_uavs: List[UAVState],
        obstacles: List[Obstacle],
        base_altitude: float = 20.0,
        altitude_layering: bool = False,
        altitude_step: float = 3.0,
    ) -> Tuple[Dict[str, Vec3], CoverageState]:
        self.update_visited(active_uavs)

        valid_cells: List[int] = []
        unvisited_set: Set[int] = set()
        for idx, (cx, cy) in enumerate(self._centers):
            if self._is_blocked(idx, cx, cy, obstacles):
                continue
            valid_cells.append(idx)
            if idx not in self._visited:
                unvisited_set.add(idx)

        total_valid = max(len(valid_cells), 1)
        scanned_valid = total_valid - len(unvisited_set)
        coverage_pct = round((scanned_valid / total_valid) * 100.0, 1)
        state = self.build_state(coverage_pct=coverage_pct)

        targets: Dict[str, Vec3] = {}
        n = len(active_uavs)
        if n == 0:
            return targets, state

        if not unvisited_set:
            for i, uav in enumerate(active_uavs):
                z = base_altitude + (i * altitude_step if altitude_layering else 0.0)
                targets[uav.id] = Vec3(x=uav.position.x, y=uav.position.y, z=z)
            return targets, state

        claimed: Set[int] = set()
        for i, uav in enumerate(active_uavs):
            col_start = (i * self.grid_size) // n
            col_end = max(col_start + 1, ((i + 1) * self.grid_size) // n)

            chosen_idx = None
            for c in range(col_start, min(col_end, self.grid_size)):
                rows = range(self.grid_size) if (c - col_start) % 2 == 0 else range(self.grid_size - 1, -1, -1)
                for r in rows:
                    idx = r * self.grid_size + c
                    if idx in unvisited_set and idx not in claimed:
                        chosen_idx = idx
                        break
                if chosen_idx is not None:
                    break

            if chosen_idx is None:
                best_d2 = float("inf")
                for idx in unvisited_set:
                    if idx in claimed:
                        continue
                    cx, cy = self._centers[idx]
                    d2 = (uav.position.x - cx) ** 2 + (uav.position.y - cy) ** 2
                    if d2 < best_d2:
                        best_d2 = d2
                        chosen_idx = idx
                if chosen_idx is None:
                    chosen_idx = next(iter(unvisited_set))

            claimed.add(chosen_idx)
            cx, cy = self._centers[chosen_idx]
            z = base_altitude + (i * altitude_step if altitude_layering else 0.0)
            targets[uav.id] = Vec3(x=cx, y=cy, z=z)

        return targets, state
