"""Real-time swarm runtime loop combining backend, guidance engine, global origin, zones, and light show."""

from __future__ import annotations

import math
import uuid
from typing import Any, Dict, List, Optional, Tuple

from swarmpilot.backends.base import FleetBackend
from swarmpilot.models import (
    AcousticDetectionResult,
    AcousticFeatures,
    AcousticNode,
    DroneProfileSummary,
    GeoOrigin,
    MissionMode,
    Obstacle,
    RadarStatus,
    RadarTrack,
    SearchZone,
    ShowShape,
    SwarmConfig,
    TargetState,
    Vec3,
    WorldSnapshot,
)
from swarmpilot.recorder import FlightRecorder
from swarmpilot.sensors.acoustic_rf import AcousticRFFusionEngine
from swarmpilot.sensors.radar_link import RadarUDPLink
from swarmpilot.swarm.engine import SwarmGuidanceEngine
from swarmpilot.swarm.shapes import RECOMMENDED_SHAPE_COUNTS


class SwarmRuntime:
    """Orchestrates the guidance engine, fleet backend, global origin, target, zones, and light show."""

    def __init__(
        self,
        backend: FleetBackend,
        config: Optional[SwarmConfig] = None,
        origin: Optional[GeoOrigin] = None,
    ) -> None:
        self.backend = backend
        self.engine = SwarmGuidanceEngine()
        self.config = config or SwarmConfig()
        self.origin = origin or GeoOrigin()
        self.waypoint = Vec3(x=0.0, y=0.0, z=self.config.base_altitude)
        self.mission_waypoints: List[Vec3] = []
        self.current_wp_index: int = 0
        self.recorder = FlightRecorder()
        self.target = TargetState(
            position=Vec3(x=85.0, y=40.0, z=0.0),
            velocity=Vec3(x=0.0, y=0.0, z=0.0),
            moving=True,
        )
        self.obstacles: List[Obstacle] = self._default_obstacles()
        self.custom_shape_points: List[Tuple[float, float]] = []
        self.radar_link = RadarUDPLink()
        self.acoustic = AcousticRFFusionEngine()
        self.radar_tracks: Dict[str, RadarTrack] = {}
        self._selected_track_id: Optional[str] = None
        self._sim_radar_enabled: bool = False
        self._radar_auto_track: bool = True
        self._radar_sweep_rad: float = 0.0
        self._sim_time: float = 0.0
        self._target_phase: float = 0.0
        self._last_snapshot: Optional[WorldSnapshot] = None

    @staticmethod
    def _default_obstacles() -> List[Obstacle]:
        return [
            Obstacle(id="obs-1", x=0.0, y=15.0, radius=24.0, label="NFZ Alpha"),
            Obstacle(id="obs-2", x=75.0, y=-55.0, radius=20.0, label="NFZ Bravo"),
        ]

    def _step_target(self, dt: float) -> None:
        if not self.target.moving or self.config.paused:
            self.target.velocity.x = 0.0
            self.target.velocity.y = 0.0
            return

        omega = 0.045
        self._target_phase += dt * omega
        rx = 125.0
        ry = 85.0
        goal_x = rx * math.sin(self._target_phase)
        goal_y = ry * math.sin(2.0 * self._target_phase) * 0.85

        dx = goal_x - self.target.position.x
        dy = goal_y - self.target.position.y
        step_dist = math.hypot(dx, dy)
        max_step = 10.0 * dt
        if step_dist > max_step and step_dist > 1e-6:
            scale = max_step / step_dist
            new_x = self.target.position.x + dx * scale
            new_y = self.target.position.y + dy * scale
        else:
            new_x, new_y = goal_x, goal_y

        self.target.velocity.x = (new_x - self.target.position.x) / max(dt, 1e-3)
        self.target.velocity.y = (new_y - self.target.position.y) / max(dt, 1e-3)
        self.target.position.x = new_x
        self.target.position.y = new_y

    def _compute_wind(self) -> Vec3:
        if self.config.wind_speed <= 0.01:
            return Vec3(x=0.0, y=0.0, z=0.0)
        rad = math.radians(self.config.wind_direction_deg)
        speed = self.config.wind_speed
        if self.config.wind_gusts:
            gust = 1.0 + 0.45 * math.sin(self._sim_time * 0.9) * math.cos(self._sim_time * 0.37)
            angle_jitter = math.radians(14.0 * math.sin(self._sim_time * 0.55))
            speed = max(0.0, speed * gust)
            rad += angle_jitter
        return Vec3(x=round(speed * math.cos(rad), 2), y=round(speed * math.sin(rad), 2), z=0.0)

    def _step_radar_tracks(self, dt: float) -> None:
        if not self.config.paused and (self._sim_radar_enabled or self.radar_link.connected):
            self._radar_sweep_rad = (self._radar_sweep_rad + dt * 1.4) % (2.0 * math.pi)

        # Poll active UDP radar listener
        if self.radar_link.connected:
            live_tracks = self.radar_link.poll()
            for trk in live_tracks:
                is_new = trk.track_id not in self.radar_tracks
                trk.selected = trk.track_id == self._selected_track_id
                self.radar_tracks[trk.track_id] = trk
                if is_new:
                    self.engine._log_event(
                        f"DETECTED: {trk.track_id} ({trk.classification}) via {trk.source}"
                    )
                    if self._radar_auto_track and self._selected_track_id is None:
                        self.select_radar_track(trk.track_id)

        # Step simulated wireless Acoustic+RF triangulation nodes
        if self.acoustic.enabled and not self.config.paused:
            ac_tracks = self.acoustic.step_sim(dt)
            for trk in ac_tracks:
                is_new = trk.track_id not in self.radar_tracks
                trk.selected = trk.track_id == self._selected_track_id
                self.radar_tracks[trk.track_id] = trk
                if is_new:
                    self.engine._log_event(
                        f"ACOUSTIC+RF: Triangulated {trk.track_id} -> {trk.classification}"
                    )
                    if self._radar_auto_track and self._selected_track_id is None:
                        self.select_radar_track(trk.track_id)

        if self.config.paused:
            return
        # Dead-reckon external radar tracks smoothly between sensor updates
        for trk in self.radar_tracks.values():
            trk.position.x += trk.velocity.x * dt
            trk.position.y += trk.velocity.y * dt
            if trk.source == "sim_radar":
                if abs(trk.position.x) > 190.0:
                    trk.velocity.x *= -1.0
                if abs(trk.position.y) > 165.0:
                    trk.velocity.y *= -1.0
            trk.selected = trk.track_id == self._selected_track_id

        # If a radar track is selected, feed its live state directly into target tracking
        if self._selected_track_id and self._selected_track_id in self.radar_tracks:
            sel = self.radar_tracks[self._selected_track_id]
            self.target.position.x = sel.position.x
            self.target.position.y = sel.position.y
            self.target.velocity.x = sel.velocity.x
            self.target.velocity.y = sel.velocity.y

    def step(self, dt: float = 0.04) -> WorldSnapshot:
        if not self.config.paused:
            self._sim_time += dt
        if self._selected_track_id and self._selected_track_id in self.radar_tracks:
            self._step_radar_tracks(dt)
        else:
            self._step_radar_tracks(dt)
            self._step_target(dt)
        wind = self._compute_wind()

        uavs = self.backend.get_uavs()

        # Advance multi-waypoint mission route when leader arrives near current leg
        active_wp = self.waypoint
        if self.config.mode == MissionMode.MISSION_ROUTE and self.mission_waypoints:
            self.current_wp_index = self.current_wp_index % len(self.mission_waypoints)
            active_wp = self.mission_waypoints[self.current_wp_index]
            leader = next(
                (u for u in uavs if u.id == self.engine.leader_id),
                uavs[0] if uavs else None,
            )
            if leader is not None and leader.position.distance_2d(active_wp) < 14.0:
                next_idx = (self.current_wp_index + 1) % len(self.mission_waypoints)
                if next_idx != self.current_wp_index:
                    self.current_wp_index = next_idx
                    active_wp = self.mission_waypoints[self.current_wp_index]
                    self.engine._log_event(
                        f"ROUTE: Advancing to WP-{self.current_wp_index + 1}/{len(self.mission_waypoints)}"
                    )

        commands, metrics, comm_links, coverage = self.engine.step(
            uavs=uavs,
            obstacles=self.obstacles,
            target=self.target,
            waypoint=active_wp,
            config=self.config,
            dt=dt,
            sim_time=self._sim_time,
            custom_shape_points=self.custom_shape_points,
            radar_tracks=list(self.radar_tracks.values()),
        )
        self.backend.apply_commands(commands, dt, wind=(wind.x, wind.y))

        uavs = self.backend.get_uavs()
        self.recorder.record(self._sim_time, self.origin, uavs)
        snapshot = WorldSnapshot(
            backend=self.backend.name,
            origin=self.origin.model_copy(),
            uavs=uavs,
            obstacles=list(self.obstacles),
            target=self.target.model_copy(deep=True),
            waypoint=active_wp.model_copy(deep=True),
            mission_waypoints=[w.model_copy() for w in self.mission_waypoints],
            current_wp_index=self.current_wp_index,
            config=self.config.model_copy(deep=True),
            metrics=metrics,
            coverage=coverage,
            recorder=self.recorder.status,
            radar_status=RadarStatus(
                connected=self.radar_link.connected,
                endpoint=self.radar_link.endpoint,
                sim_sweep=self._sim_radar_enabled,
                sweep_angle_rad=round(self._radar_sweep_rad, 3),
                auto_track=self._radar_auto_track,
                packets_rx=self.radar_link.packets_rx,
            ),
            radar_tracks=list(self.radar_tracks.values()),
            acoustic=self.acoustic.get_state(),
            custom_shape_points=list(self.custom_shape_points),
            wind_vector=wind,
            comm_links=comm_links,
            events=list(self.engine.events),
        )
        self._last_snapshot = snapshot
        return snapshot

    def get_snapshot(self) -> WorldSnapshot:
        if self._last_snapshot is None:
            return self.step(0.01)
        return self._last_snapshot

    def update_config(self, patch: Dict[str, Any]) -> SwarmConfig:
        merged = self.config.model_dump()
        merged.update(patch)
        self.config = SwarmConfig.model_validate(merged)

        # In simulator mode, auto-size fleet to recommended UAV count for the selected show shape
        if (
            self.backend.name == "sim"
            and self.config.auto_shape_fleet_size
            and self.config.mode == MissionMode.LIGHT_SHOW
            and ("show_shape" in patch or patch.get("mode") == MissionMode.LIGHT_SHOW.value)
        ):
            rec = RECOMMENDED_SHAPE_COUNTS.get(self.config.show_shape)
            if rec is not None:
                self.backend.set_fleet_size(rec)
                self.engine._log_event(
                    f"SHOW: Auto-sized simulator fleet to {rec} UAVs for {self.config.show_shape.value}"
                )
        return self.config

    def connect_radar_udp(self, host: str = "0.0.0.0", port: int = 14700) -> str:
        ep = self.radar_link.connect(host=host, port=port)
        self.engine._log_event(f"RADAR LINK: Listening on {ep}")
        return ep

    def disconnect_radar_udp(self) -> None:
        self.radar_link.disconnect()
        self.engine._log_event("RADAR LINK: Disconnected")

    def set_radar_auto_track(self, enabled: bool) -> bool:
        self._radar_auto_track = enabled
        return self._radar_auto_track

    def ingest_radar_tracks(self, tracks: List[RadarTrack]) -> List[RadarTrack]:
        for trk in tracks:
            is_new = trk.track_id not in self.radar_tracks
            trk.selected = trk.track_id == self._selected_track_id
            self.radar_tracks[trk.track_id] = trk
            if is_new:
                self.engine._log_event(f"DETECTED: {trk.track_id} ({trk.classification}) via {trk.source}")
                if self._radar_auto_track and self._selected_track_id is None:
                    self.select_radar_track(trk.track_id)
        return list(self.radar_tracks.values())

    def select_radar_track(self, track_id: str) -> Optional[RadarTrack]:
        trk = self.radar_tracks.get(track_id)
        if trk is None:
            return None
        self._selected_track_id = track_id
        for t in self.radar_tracks.values():
            t.selected = t.track_id == track_id
        self.config.mode = MissionMode.TRACK_TARGET
        self.engine._log_event(f"RADAR: Tracking {trk.track_id} ({trk.classification} via {trk.source})")
        return trk

    def clear_radar_tracks(self) -> None:
        self.radar_tracks.clear()
        self._selected_track_id = None
        self._sim_radar_enabled = False

    def toggle_sim_radar_demo(self) -> List[RadarTrack]:
        if self._sim_radar_enabled:
            self.clear_radar_tracks()
            return []
        self._sim_radar_enabled = True
        demo = [
            RadarTrack(
                track_id="TRK-101",
                source="sim_radar",
                classification="vessel",
                position=Vec3(x=-120.0, y=95.0, z=0.0),
                velocity=Vec3(x=4.5, y=-1.5, z=0.0),
                confidence=0.96,
            ),
            RadarTrack(
                track_id="TRK-204",
                source="sim_radar",
                classification="uav",
                position=Vec3(x=130.0, y=80.0, z=45.0),
                velocity=Vec3(x=-5.2, y=-2.8, z=0.0),
                confidence=0.91,
            ),
            RadarTrack(
                track_id="TRK-309",
                source="sim_radar",
                classification="vessel",
                position=Vec3(x=95.0, y=-110.0, z=0.0),
                velocity=Vec3(x=-3.2, y=2.6, z=0.0),
                confidence=0.94,
            ),
        ]
        self.ingest_radar_tracks(demo)
        self.select_radar_track("TRK-204")
        return list(self.radar_tracks.values())

    def set_origin(self, lat: float, lon: float, zoom: int = 14) -> GeoOrigin:
        lat = max(-85.0, min(85.0, lat))
        lon = max(-180.0, min(180.0, lon))
        zoom = max(11, min(18, zoom))
        self.origin = GeoOrigin(lat=round(lat, 6), lon=round(lon, 6), zoom=zoom)
        self.engine._log_event(f"MAP: Origin moved to ({lat:.4f}, {lon:.4f}) Z{zoom}")
        return self.origin

    def set_search_zone(self, zone: SearchZone, append: bool = False) -> SearchZone:
        return self.engine.set_search_zone(zone, append=append)

    def apply_arena_preset(self, preset: str) -> SwarmConfig:
        presets = {
            "local": (240.0, 120.0, 14.0, 240.0, 140.0, 16),
            "district": (1000.0, 420.0, 24.0, 1200.0, 550.0, 24),
            "wide": (3000.0, 900.0, 34.0, 3500.0, 1500.0, 32),
        }
        p = preset if preset in presets else "local"
        geo_r, comm_r, max_spd, tether_m, zone_b, grid_res = presets[p]
        self.config.arena_preset = p
        self.config.geofence_radius = geo_r
        self.config.comm_range = comm_r
        self.config.max_speed = max_spd
        self.config.grid_resolution = grid_res
        self.backend.set_arena_limits(geofence_radius=geo_r, tether_max_m=tether_m)
        self.engine.coverage.set_resolution(grid_res)
        self.engine.set_search_zone(
            SearchZone(label=f"{p.title()}-Zone", min_x=-zone_b, max_x=zone_b, min_y=-zone_b, max_y=zone_b),
            append=False,
        )
        self.engine._log_event(f"ARENA: Scaled to {p.upper()} ({geo_r:.0f}m radius, {grid_res}x{grid_res} DEM)")
        return self.config

    def toggle_airframe(self, uav_id: str) -> bool:
        ok = self.backend.toggle_airframe(uav_id)
        if ok:
            self.engine._log_event(f"AIRFRAME: {uav_id} toggled Multirotor <-> Fixed-Wing")
        return ok

    def set_custom_shape(self, points: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
        self.custom_shape_points = [(float(x), float(y)) for x, y in points]
        if len(self.custom_shape_points) >= 2:
            self.config.show_shape = ShowShape.CUSTOM
            self.config.mode = MissionMode.LIGHT_SHOW
            self.engine._log_event(f"SHOW: Custom light-show path drawn ({len(self.custom_shape_points)} pts)")
        return self.custom_shape_points

    def arm_and_takeoff(self, altitude: Optional[float] = None) -> None:
        alt = altitude if altitude is not None else self.config.base_altitude
        self.config.base_altitude = max(5.0, min(120.0, alt))
        self.backend.arm_and_takeoff(self.config.base_altitude)
        self.engine._log_event(f"FLIGHT: Fleet ARM & TAKEOFF to {self.config.base_altitude:.0f}m")

    def land_all(self) -> None:
        self.backend.land_all()
        self.engine._log_event("FLIGHT: Fleet LANDING initiated")

    def recharge_all(self) -> None:
        self.backend.recharge_all()
        self.engine._log_event("BATTERY: Fleet batteries recharged to 100%")

    def trigger_payload(
        self,
        active: bool,
        payload_type: str = "camera",
        uav_id: Optional[str] = None,
    ) -> int:
        allowed = {"camera", "spotlight", "beacon", "relay"}
        ptype = payload_type if payload_type in allowed else "camera"
        affected = self.backend.set_payload(active=active, payload_type=ptype, uav_id=uav_id)
        scope = uav_id or f"fleet ({affected} UAVs)"
        state_str = "ACTIVATED" if active else "DEACTIVATED"
        self.engine._log_event(f"PAYLOAD: {ptype.upper()} {state_str} on {scope}")
        return affected

    def toggle_link_type(self, uav_id: str) -> bool:
        ok = self.backend.toggle_link_type(uav_id)
        if ok:
            self.engine._log_event(f"LINK: {uav_id} toggled RF <-> Fiber-Optic")
        return ok

    def set_battery(self, uav_id: str, pct: float) -> bool:
        return self.backend.set_battery(uav_id, pct)

    def set_waypoint(self, x: float, y: float) -> Vec3:
        self.waypoint = Vec3(x=x, y=y, z=self.config.base_altitude)
        return self.waypoint

    def add_mission_waypoint(self, x: float, y: float) -> List[Vec3]:
        wp = Vec3(x=round(x, 2), y=round(y, 2), z=self.config.base_altitude)
        self.mission_waypoints.append(wp)
        self.config.mode = MissionMode.MISSION_ROUTE
        self.engine._log_event(f"ROUTE: Added WP-{len(self.mission_waypoints)} ({x:.0f}m, {y:.0f}m)")
        return self.mission_waypoints

    def clear_mission_route(self) -> None:
        self.mission_waypoints.clear()
        self.current_wp_index = 0
        self.engine._log_event("ROUTE: Mission waypoints cleared")

    def export_mission_plan(self) -> Dict[str, Any]:
        """Export current mission waypoints as QGC-compatible JSON mission plan."""
        cos_lat = max(0.2, math.cos(math.radians(self.origin.lat)))
        items = []
        for idx, wp in enumerate(self.mission_waypoints):
            lat = round(self.origin.lat + wp.y / 111320.0, 6)
            lon = round(self.origin.lon + wp.x / (111320.0 * cos_lat), 6)
            items.append(
                {
                    "seq": idx + 1,
                    "command": 16,  # MAV_CMD_NAV_WAYPOINT
                    "lat": lat,
                    "lon": lon,
                    "alt_m": wp.z,
                }
            )
        return {
            "fileType": "SwarmPilotMissionPlan",
            "version": 1,
            "origin": self.origin.model_dump(),
            "formation": self.config.formation.value,
            "items": items,
        }

    def export_ground_map_geojson(self) -> Dict[str, Any]:
        return self.engine.coverage.export_geojson(self.origin)

    def set_target(self, x: float, y: float, moving: Optional[bool] = None) -> TargetState:
        self.target.position.x = x
        self.target.position.y = y
        if moving is not None:
            self.target.moving = moving
        if not self.target.moving:
            self.target.velocity.x = 0.0
            self.target.velocity.y = 0.0
        return self.target

    def add_obstacle(self, x: float, y: float, radius: float = 20.0, label: str = "NFZ") -> Obstacle:
        obs = Obstacle(
            id=f"obs-{uuid.uuid4().hex[:6]}",
            x=x,
            y=y,
            radius=max(6.0, min(80.0, radius)),
            label=label,
        )
        self.obstacles.append(obs)
        return obs

    def remove_obstacle(self, obs_id: str) -> bool:
        before = len(self.obstacles)
        self.obstacles = [o for o in self.obstacles if o.id != obs_id]
        return len(self.obstacles) < before

    def clear_obstacles(self) -> None:
        self.obstacles.clear()

    def set_fleet_size(self, count: int) -> None:
        self.backend.set_fleet_size(count)

    def toggle_fault(self, uav_id: str) -> bool:
        return self.backend.toggle_fault(uav_id)

    def emergency_stop(self) -> None:
        self.config.mode = MissionMode.HOLD
        self.config.paused = False

    def reset_coverage(self) -> None:
        self.engine.reset_coverage()

    def toggle_acoustic_sim(self) -> bool:
        if self.acoustic.enabled:
            self.acoustic.disable()
            for tid in [k for k, v in self.radar_tracks.items() if v.source == "acoustic_rf"]:
                self.radar_tracks.pop(tid, None)
            self.engine._log_event("ACOUSTIC+RF: Sensor array disabled")
        else:
            self.acoustic.enable_sim_network()
            self.engine._log_event("ACOUSTIC+RF: 4 wireless mic+RF nodes active (triangulation + AI)")
        return self.acoustic.enabled

    def classify_acoustic(
        self,
        features: AcousticFeatures,
        node_id: Optional[str] = None,
        bearing_deg: Optional[float] = None,
    ) -> AcousticDetectionResult:
        res, tri_track = self.acoustic.classify_and_record(features, node_id=node_id, bearing_deg=bearing_deg)
        if tri_track is not None:
            self.ingest_radar_tracks([tri_track])
        if res.is_novel:
            self.engine._log_event(
                f"AI NOVELTY: Unrecognized signature -> {res.label} (BPF {features.bpf_hz:.0f}Hz)"
            )
        return res

    def delete_drone_signature(self, label: str) -> bool:
        ok = self.acoustic.classifier.delete_profile(label)
        if ok:
            self.engine._log_event(f"AI: Removed custom profile '{label}'")
        return ok

    def learn_drone_signature(
        self,
        label: str,
        features: Optional[AcousticFeatures] = None,
    ) -> Optional[DroneProfileSummary]:
        feat = features
        if feat is None and self.acoustic.latest_detection is not None:
            feat = self.acoustic.latest_detection.features
        if feat is None:
            return None
        prof = self.acoustic.classifier.learn(label, feat)
        self.engine._log_event(
            f"AI LEARNED: '{prof.label}' updated (samples={prof.samples}, BPF={prof.bpf_hz:.0f}Hz)"
        )
        return prof

    def set_acoustic_auto_learn(self, enabled: bool) -> bool:
        self.acoustic.auto_learn = enabled
        return enabled

    def reset(self) -> None:
        self._sim_time = 0.0
        self._target_phase = 0.0
        self.custom_shape_points.clear()
        self.mission_waypoints.clear()
        self.current_wp_index = 0
        self.radar_tracks.clear()
        self._selected_track_id = None
        self._sim_radar_enabled = False
        self.acoustic.disable()
        self.engine.reset_state()
        self.obstacles = self._default_obstacles()
        self.waypoint = Vec3(x=0.0, y=0.0, z=self.config.base_altitude)
        self.target = TargetState(
            position=Vec3(x=85.0, y=40.0, z=0.0),
            velocity=Vec3(x=0.0, y=0.0, z=0.0),
            moving=True,
        )
        self.config.paused = False
        self.backend.reset()
