"""Active UDP JSON radar / AIS / ADS-B track listener."""

from __future__ import annotations

import json
import socket
import time
from typing import Dict, List, Optional

from swarmpilot.models import RadarTrack, Vec3


class RadarUDPLink:
    """Non-blocking UDP socket listener that ingests live tracks from any external radar system.

    Accepted JSON packet formats (single track or batch):
      {"track_id": "R-01", "x": 120, "y": -40, "z": 30, "vx": -3.0, "vy": 1.5,
       "source": "xband_radar", "classification": "uav", "confidence": 0.94}
    or:
      {"tracks": [ ... ]}
    """

    def __init__(self, track_timeout: float = 8.0) -> None:
        self._sock: Optional[socket.socket] = None
        self._host: str = "0.0.0.0"
        self._port: int = 0
        self._track_timeout = track_timeout
        self._tracks: Dict[str, RadarTrack] = {}
        self._last_seen: Dict[str, float] = {}
        self._packets_rx: int = 0

    @property
    def connected(self) -> bool:
        return self._sock is not None

    @property
    def endpoint(self) -> str:
        if not self.connected:
            return "disconnected"
        return f"udp://{self._host}:{self._port}"

    @property
    def packets_rx(self) -> int:
        return self._packets_rx

    def connect(self, host: str = "0.0.0.0", port: int = 14700) -> str:
        self.disconnect()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((host, port))
        sock.setblocking(False)
        self._sock = sock
        self._host = host
        self._port = port
        self._packets_rx = 0
        return self.endpoint

    def disconnect(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
        self._tracks.clear()
        self._last_seen.clear()

    @staticmethod
    def _parse_item(item: dict) -> Optional[RadarTrack]:
        if "track_id" not in item:
            return None
        pos = item.get("position")
        if isinstance(pos, dict):
            px, py, pz = float(pos.get("x", 0.0)), float(pos.get("y", 0.0)), float(pos.get("z", 0.0))
        else:
            px, py, pz = float(item.get("x", 0.0)), float(item.get("y", 0.0)), float(item.get("z", 0.0))

        vel = item.get("velocity")
        if isinstance(vel, dict):
            vx, vy, vz = float(vel.get("x", 0.0)), float(vel.get("y", 0.0)), float(vel.get("z", 0.0))
        else:
            vx, vy, vz = float(item.get("vx", 0.0)), float(item.get("vy", 0.0)), float(item.get("vz", 0.0))

        return RadarTrack(
            track_id=str(item["track_id"]),
            source=str(item.get("source", "udp_radar")),
            classification=str(item.get("classification", "unknown")),
            position=Vec3(x=px, y=py, z=pz),
            velocity=Vec3(x=vx, y=vy, z=vz),
            confidence=max(0.0, min(1.0, float(item.get("confidence", 0.9)))),
        )

    def poll(self) -> List[RadarTrack]:
        if self._sock is None:
            return []
        now = time.monotonic()
        while True:
            try:
                raw, _ = self._sock.recvfrom(8192)
            except BlockingIOError:
                break
            except OSError:
                break
            self._packets_rx += 1
            try:
                data = json.loads(raw.decode("utf-8"))
            except Exception:
                continue

            items = data.get("tracks", [data]) if isinstance(data, dict) else []
            for item in items:
                if not isinstance(item, dict):
                    continue
                trk = self._parse_item(item)
                if trk is not None:
                    self._tracks[trk.track_id] = trk
                    self._last_seen[trk.track_id] = now

        # Drop stale tracks
        stale = [tid for tid, ts in self._last_seen.items() if now - ts > self._track_timeout]
        for tid in stale:
            self._last_seen.pop(tid, None)
            self._tracks.pop(tid, None)

        return list(self._tracks.values())
