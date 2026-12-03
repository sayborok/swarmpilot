"""In-memory flight telemetry black-box recorder with CSV export."""

from __future__ import annotations

import csv
import io
import math
from typing import List

from swarmpilot.models import GeoOrigin, RecorderStatus, UAVState


class FlightRecorder:
    """Records fleet telemetry snapshots for post-flight analysis and CSV export."""

    def __init__(self, max_rows: int = 12000) -> None:
        self._recording: bool = False
        self._max_rows = max_rows
        self._frames: int = 0
        self._last_record_t: float = -1.0
        self._rows: List[List[object]] = []

    @property
    def status(self) -> RecorderStatus:
        return RecorderStatus(recording=self._recording, frames=self._frames)

    def start(self) -> RecorderStatus:
        self._rows.clear()
        self._frames = 0
        self._last_record_t = -1.0
        self._recording = True
        return self.status

    def stop(self) -> RecorderStatus:
        self._recording = False
        return self.status

    def record(self, sim_time: float, origin: GeoOrigin, uavs: List[UAVState]) -> None:
        if not self._recording:
            return
        # Sample at 5 Hz (every 0.2s) to keep logs compact and crisp
        if self._last_record_t >= 0.0 and (sim_time - self._last_record_t) < 0.2:
            return
        self._last_record_t = sim_time
        self._frames += 1

        cos_lat = max(0.2, math.cos(math.radians(origin.lat)))
        for u in uavs:
            lat = origin.lat + u.position.y / 111320.0
            lon = origin.lon + u.position.x / (111320.0 * cos_lat)
            self._rows.append(
                [
                    round(sim_time, 2),
                    u.id,
                    u.link_type.value,
                    u.status.value,
                    round(lat, 6),
                    round(lon, 6),
                    round(u.position.x, 2),
                    round(u.position.y, 2),
                    round(u.position.z, 2),
                    round(u.velocity.x, 2),
                    round(u.velocity.y, 2),
                    round(u.battery_pct, 1),
                    round(u.battery_voltage, 2),
                    round(u.tether_used_m, 1),
                ]
            )
        if len(self._rows) > self._max_rows:
            self._rows = self._rows[-self._max_rows :]

    def export_csv(self) -> str:
        buf = io.StringIO()
        writer = csv.writer(buf)
        writer.writerow(
            [
                "sim_time_s",
                "uav_id",
                "link_type",
                "status",
                "lat",
                "lon",
                "x_m",
                "y_m",
                "alt_m",
                "vx_ms",
                "vy_ms",
                "battery_pct",
                "voltage_v",
                "tether_used_m",
            ]
        )
        writer.writerows(self._rows)
        return buf.getvalue()
