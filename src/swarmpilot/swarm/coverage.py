"""Cooperative multi-UAV area search, live ground terrain/DEM mapping, and GeoJSON export."""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Set, Tuple

from swarmpilot.models import CoverageState, GeoOrigin, MappedCell, Obstacle, SearchZone, UAVState, Vec3


class CoveragePlanner:
    """Divides a user-defined search zone into grid cells, assigns sweep lanes, and builds a live ground map."""

    def __init__(
        self,
        grid_size: int = 16,
        zone: Optional[SearchZone] = None,
        sensor_radius: float = 17.5,
    ) -> None:
        self.grid_size = grid_size
        self.zone = zone or SearchZone()
        self.sensor_radius = sensor_radius
        self._visited: Set[int] = set()
        self._centers: List[Tuple[float, float]] = []
        self._terrain: Dict[int, MappedCell] = {}
        self._rebuild_grid()

    def _synthesize_cell(self, idx: int, cx: float, cy: float) -> MappedCell:
        """Synthesize realistic elevation (DEM) & surface class for simulated ground mapping."""
        # Smooth multi-frequency topographic field (higher inland south, coastal north near Marmara)
        elev = (
            14.0
            - 0.075 * cy
            + 8.5 * math.sin(cx * 0.022) * math.cos(cy * 0.019)
            + 4.0 * math.cos((cx + cy) * 0.035)
        )
        elev = round(max(0.0, elev), 1)
        # Deterministic sparse thermal/structural anomalies (~4% of cells)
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

    def _rebuild_grid(self) -> None:
        cell_w = (self.zone.max_x - self.zone.min_x) / self.grid_size
        cell_h = (self.zone.max_y - self.zone.min_y) / self.grid_size
        self._centers = []
        self._terrain = {}
        idx = 0
        for r in range(self.grid_size):
            cy = self.zone.min_y + (r + 0.5) * cell_h
            for c in range(self.grid_size):
                cx = self.zone.min_x + (c + 0.5) * cell_w
                self._centers.append((cx, cy))
                self._terrain[idx] = self._synthesize_cell(idx, cx, cy)
                idx += 1

    def set_zone(self, zone: SearchZone) -> None:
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
        self.zone = SearchZone(min_x=min_x, max_x=max_x, min_y=min_y, max_y=max_y)
        cell_diag = math.hypot((max_x - min_x) / self.grid_size, (max_y - min_y) / self.grid_size)
        self.sensor_radius = max(12.0, cell_diag * 0.85)
        self._visited.clear()
        self._rebuild_grid()

    def reset(self) -> None:
        self._visited.clear()

    def _is_blocked(self, cx: float, cy: float, obstacles: List[Obstacle]) -> bool:
        for obs in obstacles:
            if math.hypot(cx - obs.x, cy - obs.y) <= obs.radius + 8.0:
                return True
        return False

    def update_visited(self, active_uavs: List[UAVState]) -> None:
        r2 = self.sensor_radius ** 2
        for uav in active_uavs:
            ux, uy = uav.position.x, uav.position.y
            for idx, (cx, cy) in enumerate(self._centers):
                if idx in self._visited:
                    continue
                if (ux - cx) ** 2 + (uy - cy) ** 2 <= r2:
                    self._visited.add(idx)

    def build_state(self, coverage_pct: float = 0.0) -> CoverageState:
        mapped = [self._terrain[i] for i in sorted(self._visited) if i in self._terrain]
        hotspots = sum(1 for c in mapped if c.surface == "hotspot")
        return CoverageState(
            grid_size=self.grid_size,
            zone=self.zone.model_copy(),
            visited=sorted(self._visited),
            mapped_cells=mapped,
            coverage_pct=coverage_pct,
            hotspots_found=hotspots,
        )

    def export_geojson(self, origin: GeoOrigin) -> Dict[str, Any]:
        """Export all mapped ground cells as a WGS84 GeoJSON FeatureCollection (QGIS/Google Earth ready)."""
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
            if self._is_blocked(cx, cy, obstacles):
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
