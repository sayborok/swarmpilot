"""Core UAV swarm guidance, flocking, obstacle avoidance, fiber tether, light show, and failover engine."""

from __future__ import annotations

from collections import deque
import math
from typing import Dict, List, Optional, Set, Tuple

from swarmpilot.models import (
    AirframeType,
    CoverageState,
    FormationType,
    LinkType,
    MissionMode,
    Obstacle,
    RadarTrack,
    SearchZone,
    SwarmConfig,
    SwarmMetrics,
    TargetState,
    UAVState,
    UAVStatus,
    Vec3,
    VelocityCommand,
)
from swarmpilot.swarm.coverage import CoveragePlanner
from swarmpilot.swarm.formations import assign_slots_min_cost, compute_formation_slots
from swarmpilot.swarm.shapes import compute_show_slots


def _clamp_vec2(x: float, y: float, max_mag: float) -> Tuple[float, float]:
    mag = math.hypot(x, y)
    if mag > max_mag and mag > 1e-9:
        scale = max_mag / mag
        return x * scale, y * scale
    return x, y


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


_NON_MISSION_STATUSES = (
    UAVStatus.FAULT,
    UAVStatus.OFFLINE,
    UAVStatus.GROUNDED,
    UAVStatus.CHARGING,
    UAVStatus.TAKING_OFF,
    UAVStatus.LANDING,
    UAVStatus.LOW_BATTERY_RTL,
    UAVStatus.RELAY,
    UAVStatus.RECONNECTING,
)


class SwarmGuidanceEngine:
    """Computes collision-free velocity commands for an entire heterogeneous UAV swarm."""

    def __init__(self) -> None:
        self._orbit_phase: float = 0.0
        self._patrol_phase: float = 0.0
        self._heading_rad: float = 0.0
        self._leader_id: Optional[str] = None
        self.coverage = CoveragePlanner()
        self._bypass_side: Dict[Tuple[str, str], float] = {}
        self.events: List[str] = []

    def _log_event(self, message: str) -> None:
        if self.events and self.events[-1] == message:
            return
        self.events.append(message)
        if len(self.events) > 8:
            self.events = self.events[-8:]

    def reset_coverage(self) -> None:
        self.coverage.reset()

    def set_search_zone(self, zone: SearchZone, append: bool = False) -> SearchZone:
        norm = self.coverage.set_zone(zone, append=append)
        action = "Queued" if append else "Set"
        self._log_event(
            f"ZONE: {action} {norm.label} ({norm.min_x:.0f}..{norm.max_x:.0f}m, {norm.min_y:.0f}..{norm.max_y:.0f}m)"
        )
        return norm

    def _compute_mesh_hops(
        self,
        airborne: List[UAVState],
        comm_range: float,
    ) -> List[List[str]]:
        """Compute mesh links and BFS multi-hop connectivity from GCS origin (0, 0)."""
        adj: Dict[str, List[str]] = {u.id: [] for u in airborne}
        comm_links: List[List[str]] = []
        for i in range(len(airborne)):
            for j in range(i + 1, len(airborne)):
                d = airborne[i].position.distance_2d(airborne[j].position)
                if (
                    d <= comm_range
                    or (airborne[i].link_type == LinkType.FIBER and airborne[j].link_type == LinkType.FIBER)
                ):
                    comm_links.append([airborne[i].id, airborne[j].id])
                    adj[airborne[i].id].append(airborne[j].id)
                    adj[airborne[j].id].append(airborne[i].id)

        hops: Dict[str, int] = {}
        q: deque[str] = deque()
        for u in airborne:
            if u.link_type == LinkType.FIBER:
                hops[u.id] = 0
                q.append(u.id)
            elif math.hypot(u.position.x, u.position.y) <= comm_range:
                hops[u.id] = 1
                q.append(u.id)

        while q:
            cur = q.popleft()
            next_hop = hops[cur] + 1
            for nb in adj.get(cur, []):
                if nb not in hops:
                    hops[nb] = next_hop
                    q.append(nb)

        for u in airborne:
            if u.id in hops:
                u.mesh_connected = True
                u.mesh_hops = hops[u.id]
            else:
                u.mesh_connected = False
                u.mesh_hops = -1
        return comm_links

    def reset_state(self) -> None:
        self._bypass_side.clear()
        self._leader_id = None
        self.events.clear()
        self.coverage = CoveragePlanner()

    @property
    def leader_id(self) -> Optional[str]:
        return self._leader_id

    def _elect_leader(self, uavs: List[UAVState], anchor: Vec3) -> Optional[str]:
        """Self-healing leader election: keep current leader if healthy & mission-ready, else auto-elect best."""
        candidates = [u for u in uavs if u.status not in _NON_MISSION_STATUSES]
        if not candidates:
            if self._leader_id is not None:
                self._log_event(f"CRITICAL: Leader {self._leader_id} unavailable — no mission-ready UAVs")
            self._leader_id = None
            return None

        if self._leader_id is not None and any(u.id == self._leader_id for u in candidates):
            return self._leader_id

        prev_leader = self._leader_id

        def _score(u: UAVState) -> Tuple[float, int]:
            dist = u.position.distance_2d(anchor)
            return (dist - u.battery_pct * 0.4, u.sysid)

        candidates.sort(key=_score)
        new_leader = candidates[0].id
        self._leader_id = new_leader
        if prev_leader is not None and prev_leader != new_leader:
            self._log_event(f"FAILOVER: Leader {prev_leader} lost -> {new_leader} auto-elected")
        return self._leader_id

    def _compute_anchor(
        self,
        config: SwarmConfig,
        target: TargetState,
        waypoint: Vec3,
        dt: float,
    ) -> Tuple[Vec3, Tuple[float, float]]:
        if config.mode == MissionMode.TRACK_TARGET:
            ff = (target.velocity.x, target.velocity.y) if target.moving else (0.0, 0.0)
            return target.position, ff

        if config.mode == MissionMode.PATROL_ORBIT:
            self._patrol_phase = (self._patrol_phase + dt * 0.22) % (2.0 * math.pi)
            patrol_r = 95.0
            ax = waypoint.x + patrol_r * math.cos(self._patrol_phase)
            ay = waypoint.y + patrol_r * math.sin(self._patrol_phase)
            vx = -patrol_r * 0.22 * math.sin(self._patrol_phase)
            vy = patrol_r * 0.22 * math.cos(self._patrol_phase)
            return Vec3(x=ax, y=ay, z=config.base_altitude), (vx, vy)

        return waypoint, (0.0, 0.0)

    def _separation_vector(
        self,
        uav: UAVState,
        neighbors: List[UAVState],
        min_sep: float,
    ) -> Tuple[float, float]:
        sx, sy = 0.0, 0.0
        influence = min_sep * 1.45
        for other in neighbors:
            if other.id == uav.id:
                continue
            dx = uav.position.x - other.position.x
            dy = uav.position.y - other.position.y
            dist = math.hypot(dx, dy)
            if dist < 1e-4:
                angle = (uav.sysid * 1.6180339) % (2.0 * math.pi)
                sx += math.cos(angle) * 8.0
                sy += math.sin(angle) * 8.0
                continue
            if dist < influence:
                strength = ((influence - dist) / max(dist, min_sep * 0.25)) ** 1.5
                if dist < min_sep:
                    strength *= 2.5
                sx += (dx / dist) * strength * 4.5
                sy += (dy / dist) * strength * 4.5
        return sx, sy

    def _project_point_outside_obstacles(
        self,
        pt: Vec3,
        obstacles: List[Obstacle],
        clearance: float = 12.0,
    ) -> Vec3:
        x, y = pt.x, pt.y
        for _ in range(4):
            moved = False
            for obs in obstacles:
                dx = x - obs.x
                dy = y - obs.y
                dist = math.hypot(dx, dy)
                min_r = obs.radius + clearance
                if dist < min_r:
                    if dist < 1e-4:
                        dx, dy, dist = 1.0, 0.0, 1.0
                    x = obs.x + (dx / dist) * (min_r + 1.0)
                    y = obs.y + (dy / dist) * (min_r + 1.0)
                    moved = True
            if not moved:
                break
        return Vec3(x=x, y=y, z=pt.z)

    def _apply_obstacle_avoidance(
        self,
        uav: UAVState,
        vx: float,
        vy: float,
        obstacles: List[Obstacle],
        max_speed: float,
    ) -> Tuple[float, float]:
        if not obstacles:
            return vx, vy

        for obs in obstacles:
            dx = uav.position.x - obs.x
            dy = uav.position.y - obs.y
            dist = math.hypot(dx, dy)
            key = (uav.id, obs.id)
            safe_r = obs.radius + 9.0
            detect_r = obs.radius + 26.0

            if dist >= detect_r:
                self._bypass_side.pop(key, None)
                continue

            if dist < 1e-4:
                angle = (uav.sysid * 1.6180339) % (2.0 * math.pi)
                nx, ny = math.cos(angle), math.sin(angle)
                dist = 0.1
            else:
                nx, ny = dx / dist, dy / dist

            if key not in self._bypass_side:
                cross = (-nx) * vy - (-ny) * vx
                if abs(cross) < 0.25:
                    self._bypass_side[key] = 1.0 if (uav.sysid % 2 == 0) else -1.0
                else:
                    self._bypass_side[key] = 1.0 if cross > 0.0 else -1.0
            sign = self._bypass_side[key]
            tx, ty = -ny * sign, nx * sign

            if dist < obs.radius + 3.0:
                escape_spd = max(max_speed * 0.9, 8.0)
                vx = nx * escape_spd + tx * (escape_spd * 0.45)
                vy = ny * escape_spd + ty * (escape_spd * 0.45)
                continue

            v_inward = vx * (-nx) + vy * (-ny)
            if v_inward > 0.0:
                blend = _clamp((detect_r - dist) / max(detect_r - safe_r, 1.0), 0.0, 1.0)
                vx += nx * v_inward * blend * 1.15
                vy += ny * v_inward * blend * 1.15
                slide = max(v_inward, max_speed * 0.45) * blend * 0.95
                vx += tx * slide
                vy += ty * slide

            if dist < safe_r:
                push = ((safe_r - dist) / max(safe_r - obs.radius, 1.0)) * max_speed * 0.65
                vx += nx * push + tx * (push * 0.5)
                vy += ny * push + ty * (push * 0.5)

        return vx, vy

    def _apply_fiber_tether_constraint(
        self,
        uav: UAVState,
        vx: float,
        vy: float,
    ) -> Tuple[float, float]:
        """Keep fiber-optic tethered UAVs smoothly within their spool length."""
        dx = uav.position.x - uav.home.x
        dy = uav.position.y - uav.home.y
        dz = uav.position.z
        dist_3d = math.sqrt(dx * dx + dy * dy + dz * dz)
        uav.tether_used_m = round(dist_3d, 1)

        soft_limit = uav.tether_max_m * 0.93
        if dist_3d > soft_limit and math.hypot(dx, dy) > 1e-4:
            horiz = math.hypot(dx, dy)
            nx, ny = dx / horiz, dy / horiz
            v_out = vx * nx + vy * ny
            if v_out > 0.0:
                # Prevent paying out past spool limit
                vx -= nx * v_out
                vy -= ny * v_out
            if dist_3d > uav.tether_max_m * 0.97:
                pull = min((dist_3d - soft_limit) * 1.5, 8.0)
                vx -= nx * pull
                vy -= ny * pull
        return vx, vy

    def _geofence_vector(self, uav: UAVState, radius: float) -> Tuple[float, float]:
        dist = math.hypot(uav.position.x, uav.position.y)
        soft_r = radius * 0.88
        if dist > soft_r and dist > 1e-4:
            excess = (dist - soft_r) / max(radius - soft_r, 1.0)
            strength = min(excess * 14.0, 22.0)
            return -(uav.position.x / dist) * strength, -(uav.position.y / dist) * strength
        return 0.0, 0.0

    def step(
        self,
        uavs: List[UAVState],
        obstacles: List[Obstacle],
        target: TargetState,
        waypoint: Vec3,
        config: SwarmConfig,
        dt: float,
        sim_time: float = 0.0,
        custom_shape_points: Optional[List[Tuple[float, float]]] = None,
        radar_tracks: Optional[List[RadarTrack]] = None,
    ) -> Tuple[List[VelocityCommand], SwarmMetrics, List[List[str]], CoverageState]:
        """Compute one guidance tick for all UAVs and return commands, metrics, comm links, and coverage."""
        anchor, ff_vel = self._compute_anchor(config, target, waypoint, dt)

        # Pre-check battery RTL & takeoff/landing state transitions
        for idx, u in enumerate(uavs):
            if u.status in (UAVStatus.FAULT, UAVStatus.OFFLINE):
                continue

            # Update fiber tether readout
            if u.link_type == LinkType.FIBER:
                u.tether_used_m = round(
                    math.sqrt(
                        (u.position.x - u.home.x) ** 2
                        + (u.position.y - u.home.y) ** 2
                        + u.position.z ** 2
                    ),
                    1,
                )
            else:
                u.tether_used_m = 0.0

            target_alt = config.base_altitude + (idx * config.altitude_step if config.altitude_layering else 0.0)
            if u.status == UAVStatus.CHARGING:
                if u.battery_pct >= 98.0:
                    u.armed = True
                    u.status = UAVStatus.TAKING_OFF
                    self._log_event(f"REJOIN: {u.id} charged (100%) -> Auto-Takeoff")
            elif u.status == UAVStatus.TAKING_OFF:
                if u.position.z >= target_alt - 0.8:
                    u.status = UAVStatus.ACTIVE
            elif u.status == UAVStatus.LANDING:
                if u.position.z <= 0.35:
                    if config.auto_rejoin and u.battery_pct <= config.battery_rtl_pct + 5.0:
                        u.status = UAVStatus.CHARGING
                        u.armed = False
                    else:
                        u.status = UAVStatus.GROUNDED
                        u.armed = False
            elif u.status == UAVStatus.LOW_BATTERY_RTL:
                if u.position.distance_2d(u.home) < 3.5:
                    u.status = UAVStatus.LANDING
            elif u.status == UAVStatus.RECONNECTING:
                if u.mesh_connected:
                    u.status = UAVStatus.ACTIVE
            elif u.status != UAVStatus.GROUNDED:
                # Reset transient relay tag each tick before re-assigning relays
                if u.status == UAVStatus.RELAY:
                    u.status = UAVStatus.ACTIVE
                if u.battery_pct <= config.battery_rtl_pct:
                    u.status = UAVStatus.LOW_BATTERY_RTL
                    self._log_event(
                        f"BATTERY: {u.id} low ({u.battery_pct:.0f}%) -> Auto-RTL"
                    )

        # Compute multi-hop mesh connectivity before relay & reconnect decisions
        airborne = [
            u
            for u in uavs
            if u.status not in (UAVStatus.FAULT, UAVStatus.OFFLINE, UAVStatus.GROUNDED, UAVStatus.CHARGING)
        ]
        comm_links = self._compute_mesh_hops(airborne, config.comm_range)

        if config.enforce_mesh_reconnect:
            for u in airborne:
                if not u.mesh_connected and u.status in (UAVStatus.ACTIVE, UAVStatus.LEADER):
                    u.status = UAVStatus.RECONNECTING
                    self._log_event(f"MESH: {u.id} out of range -> Pulling back to reconnect")

        leader_id = self._elect_leader(uavs, anchor)

        # Autonomous Relay UAV assignment (positions between GCS origin and mission centroid)
        relay_ids: Set[str] = set()
        desired_relays = max(0, min(3, config.relay_count))
        if desired_relays > 0:
            relay_pool = [
                u for u in uavs
                if u.status not in _NON_MISSION_STATUSES and u.id != leader_id
            ]
            # Prefer UAVs with relay payload, then highest sysid RF UAVs
            relay_pool.sort(key=lambda u: (0 if u.payload_type == "relay" else 1, -u.sysid))
            for ru in relay_pool[:desired_relays]:
                ru.status = UAVStatus.RELAY
                relay_ids.add(ru.id)

        mission_active = [u for u in uavs if u.status not in _NON_MISSION_STATUSES]
        faulted = sum(1 for u in uavs if u.status in (UAVStatus.FAULT, UAVStatus.OFFLINE))

        valid_obs_ids = {o.id for o in obstacles}
        if self._bypass_side:
            self._bypass_side = {k: v for k, v in self._bypass_side.items() if k[1] in valid_obs_ids}

        # Update status labels & default LED colors
        for u in uavs:
            if u.status in _NON_MISSION_STATUSES:
                u.assigned_slot = None
            elif config.mode == MissionMode.RTL:
                u.status = UAVStatus.RTL
            elif u.id == leader_id:
                u.status = UAVStatus.LEADER
            else:
                u.status = UAVStatus.ACTIVE

            if config.mode != MissionMode.LIGHT_SHOW:
                if u.status == UAVStatus.LEADER:
                    u.led_color = "#fbbf24"
                elif u.status in (UAVStatus.FAULT, UAVStatus.OFFLINE):
                    u.led_color = "#f87171"
                elif u.status in (UAVStatus.RTL, UAVStatus.LOW_BATTERY_RTL):
                    u.led_color = "#c084fc"
                elif u.status == UAVStatus.RELAY:
                    u.led_color = "#3fb950"
                elif u.status == UAVStatus.RECONNECTING:
                    u.led_color = "#d29922"
                elif u.status in (UAVStatus.GROUNDED, UAVStatus.CHARGING):
                    u.led_color = "#64748b"
                elif u.link_type == LinkType.FIBER:
                    u.led_color = "#22d3ee"
                else:
                    u.led_color = "#38bdf8"

        if (config.formation == FormationType.ENCIRCLE or config.mode == MissionMode.MULTI_TARGET) and not config.paused:
            angular_speed = min(config.max_speed * 0.45 / max(config.encircle_radius, 10.0), 0.7)
            self._orbit_phase = (self._orbit_phase + dt * angular_speed) % (2.0 * math.pi)

        # Reference heading
        if math.hypot(ff_vel[0], ff_vel[1]) > 0.6:
            target_h = math.atan2(ff_vel[1], ff_vel[0])
            diff = math.atan2(math.sin(target_h - self._heading_rad), math.cos(target_h - self._heading_rad))
            self._heading_rad += diff * min(1.0, dt * 3.0)
        elif mission_active:
            leader = next((u for u in mission_active if u.id == leader_id), mission_active[0])
            if math.hypot(anchor.x - leader.position.x, anchor.y - leader.position.y) > 12.0:
                target_h = math.atan2(anchor.y - leader.position.y, anchor.x - leader.position.x)
                diff = math.atan2(math.sin(target_h - self._heading_rad), math.cos(target_h - self._heading_rad))
                self._heading_rad += diff * min(1.0, dt * 2.5)

        # Compute mission slots (Coverage / Light Show / Multi-Target Sub-Swarms / Formation)
        slot_map: Dict[str, Vec3] = {}
        uav_ff_vel: Dict[str, Tuple[float, float]] = {}
        coverage_state = self.coverage.build_state(coverage_pct=0.0)

        if mission_active and config.mode == MissionMode.AREA_COVERAGE:
            self.coverage.set_resolution(config.grid_resolution)
            slot_map, coverage_state = self.coverage.plan_targets(
                active_uavs=mission_active,
                obstacles=obstacles,
                base_altitude=config.base_altitude,
                altitude_layering=config.altitude_layering,
                altitude_step=config.altitude_step,
            )
            if coverage_state.coverage_pct >= 98.5:
                next_z = self.coverage.advance_zone_if_ready()
                if next_z is not None:
                    self._log_event(f"ZONE: Completed previous zone -> Advancing to {next_z.label}")
                    slot_map, coverage_state = self.coverage.plan_targets(
                        active_uavs=mission_active,
                        obstacles=obstacles,
                        base_altitude=config.base_altitude,
                        altitude_layering=config.altitude_layering,
                        altitude_step=config.altitude_step,
                    )
        elif mission_active and config.mode == MissionMode.MULTI_TARGET:
            # Partition fleet evenly across all active radar tracks (or single target fallback)
            tracks = radar_tracks if radar_tracks else [
                RadarTrack(track_id="PRIMARY", position=target.position, velocity=target.velocity)
            ]
            k = len(tracks)
            n = len(mission_active)
            all_slots: List[Vec3] = []
            slot_ff: Dict[int, Tuple[float, float]] = {}
            for t_idx, trk in enumerate(tracks):
                sub_count = (n // k) + (1 if t_idx < (n % k) else 0)
                if sub_count <= 0:
                    continue
                sub_slots = compute_formation_slots(
                    center=trk.position,
                    heading_rad=0.0,
                    count=sub_count,
                    formation=FormationType.ENCIRCLE,
                    spacing=config.spacing,
                    encircle_radius=config.encircle_radius,
                    orbit_phase=self._orbit_phase + t_idx * 0.7,
                    base_altitude=config.base_altitude,
                    altitude_layering=config.altitude_layering,
                    altitude_step=config.altitude_step,
                )
                for s in sub_slots:
                    all_slots.append(s)
                    slot_ff[id(s)] = (trk.velocity.x, trk.velocity.y)
            slot_map = assign_slots_min_cost(uavs=mission_active, slots=all_slots)
            for u in mission_active:
                s = slot_map.get(u.id)
                if s is not None and id(s) in slot_ff:
                    uav_ff_vel[u.id] = slot_ff[id(s)]
        elif mission_active and config.mode == MissionMode.LIGHT_SHOW:
            show_slots, show_colors = compute_show_slots(
                center=waypoint,
                count=len(mission_active),
                shape=config.show_shape,
                scale=config.show_scale,
                custom_points=custom_shape_points,
                base_altitude=config.base_altitude,
                altitude_layering=config.altitude_layering,
                altitude_step=config.altitude_step,
            )
            slot_map = assign_slots_min_cost(uavs=mission_active, slots=show_slots)
            # Match LED color to each UAV's assigned slot index
            slot_to_color = {id(s): c for s, c in zip(show_slots, show_colors)}
            for u in mission_active:
                s = slot_map.get(u.id)
                if s is not None and id(s) in slot_to_color:
                    u.led_color = slot_to_color[id(s)]
        elif mission_active and config.mode not in (MissionMode.HOLD, MissionMode.RTL):
            slots = compute_formation_slots(
                center=anchor,
                heading_rad=self._heading_rad,
                count=len(mission_active),
                formation=config.formation,
                spacing=config.spacing,
                encircle_radius=config.encircle_radius,
                orbit_phase=self._orbit_phase,
                base_altitude=config.base_altitude,
                altitude_layering=config.altitude_layering,
                altitude_step=config.altitude_step,
            )
            slot_map = assign_slots_min_cost(
                uavs=mission_active,
                slots=slots,
                pin_leader_to_first=(config.formation == FormationType.V_FORMATION),
                leader_id=leader_id,
            )

        # Compute relay chain positions evenly spaced from GCS (0,0) to mission centroid
        relay_slots: Dict[str, Vec3] = {}
        if relay_ids and mission_active:
            mcx = sum(u.position.x for u in mission_active) / len(mission_active)
            mcy = sum(u.position.y for u in mission_active) / len(mission_active)
            ordered_relays = sorted(relay_ids)
            rc = len(ordered_relays)
            for r_i, rid in enumerate(ordered_relays):
                frac = (r_i + 1) / (rc + 1)
                relay_slots[rid] = Vec3(
                    x=mcx * frac,
                    y=mcy * frac,
                    z=config.base_altitude + 25.0 + r_i * 4.0,
                )

        # Compute per-UAV velocity commands
        commands: List[VelocityCommand] = []
        formation_errors: List[float] = []

        for idx, uav in enumerate(uavs):
            if uav.status in (UAVStatus.FAULT, UAVStatus.OFFLINE, UAVStatus.GROUNDED, UAVStatus.CHARGING) or config.paused:
                commands.append(VelocityCommand(uav_id=uav.id, vx=0.0, vy=0.0, vz=0.0, yaw_rad=uav.yaw_rad))
                continue

            target_alt = config.base_altitude + (idx * config.altitude_step if config.altitude_layering else 0.0)

            if uav.status == UAVStatus.TAKING_OFF:
                vz = _clamp((target_alt - uav.position.z) * 1.4, 1.0, config.max_climb_rate)
                commands.append(VelocityCommand(uav_id=uav.id, vx=0.0, vy=0.0, vz=vz, yaw_rad=uav.yaw_rad))
                continue

            if uav.status == UAVStatus.LANDING:
                vz = -min(2.6, config.max_climb_rate)
                commands.append(VelocityCommand(uav_id=uav.id, vx=0.0, vy=0.0, vz=vz, yaw_rad=uav.yaw_rad))
                continue

            if uav.status == UAVStatus.RELAY:
                rslot = relay_slots.get(uav.id, Vec3(x=0.0, y=0.0, z=config.base_altitude + 25.0))
                uav.assigned_slot = rslot
                dvx = (rslot.x - uav.position.x) * 0.9
                dvy = (rslot.y - uav.position.y) * 0.9
                target_z = rslot.z
            elif uav.status == UAVStatus.RECONNECTING:
                # Pull directly toward GCS (0, 0) to restore multi-hop mesh link
                uav.assigned_slot = Vec3(x=0.0, y=0.0, z=target_alt)
                dvx = (0.0 - uav.position.x) * 0.8
                dvy = (0.0 - uav.position.y) * 0.8
                target_z = target_alt
            elif config.mode == MissionMode.HOLD and uav.status != UAVStatus.LOW_BATTERY_RTL:
                uav.assigned_slot = None
                if uav.airframe == AirframeType.FIXED_WING:
                    # Fixed-wing cannot hover -> loiter circle at min airspeed
                    yaw_next = uav.yaw_rad + config.fixed_wing_turn_rate * dt
                    spd = min(config.max_speed, config.fixed_wing_min_speed)
                    commands.append(
                        VelocityCommand(
                            uav_id=uav.id,
                            vx=spd * math.cos(yaw_next),
                            vy=spd * math.sin(yaw_next),
                            vz=0.0,
                            yaw_rad=yaw_next,
                        )
                    )
                else:
                    commands.append(VelocityCommand(uav_id=uav.id, vx=0.0, vy=0.0, vz=0.0, yaw_rad=uav.yaw_rad))
                continue
            elif config.mode == MissionMode.RTL or uav.status == UAVStatus.LOW_BATTERY_RTL:
                target_pt = uav.home
                uav.assigned_slot = target_pt
                dvx = (target_pt.x - uav.position.x) * config.kp_formation
                dvy = (target_pt.y - uav.position.y) * config.kp_formation
                target_z = target_alt

            elif config.mode == MissionMode.AREA_COVERAGE:
                slot = slot_map.get(uav.id, uav.position)
                uav.assigned_slot = slot
                dvx = (slot.x - uav.position.x) * max(config.kp_formation, 1.35)
                dvy = (slot.y - uav.position.y) * max(config.kp_formation, 1.35)
                target_z = slot.z

            elif config.mode == MissionMode.LIGHT_SHOW:
                raw_slot = slot_map.get(uav.id, waypoint)
                slot = self._project_point_outside_obstacles(raw_slot, obstacles) if obstacles else raw_slot
                uav.assigned_slot = slot
                err_x = slot.x - uav.position.x
                err_y = slot.y - uav.position.y
                formation_errors.append(math.hypot(err_x, err_y))
                dvx = err_x * max(config.kp_formation, 1.15)
                dvy = err_y * max(config.kp_formation, 1.15)
                target_z = slot.z

            elif config.formation == FormationType.BOIDS:
                uav.assigned_slot = None
                ax, ay, cx, cy, ncount = 0.0, 0.0, 0.0, 0.0, 0
                for other in mission_active:
                    if other.id == uav.id:
                        continue
                    if uav.position.distance_2d(other.position) < config.comm_range * 0.75:
                        ax += other.velocity.x
                        ay += other.velocity.y
                        cx += other.position.x
                        cy += other.position.y
                        ncount += 1
                dvx, dvy = 0.0, 0.0
                if ncount > 0:
                    dvx += (ax / ncount - uav.velocity.x) * config.weight_alignment
                    dvy += (ay / ncount - uav.velocity.y) * config.weight_alignment
                    dvx += (cx / ncount - uav.position.x) * config.weight_cohesion
                    dvy += (cy / ncount - uav.position.y) * config.weight_cohesion
                dvx += (anchor.x - uav.position.x) * 0.35 + ff_vel[0] * 0.6
                dvy += (anchor.y - uav.position.y) * 0.35 + ff_vel[1] * 0.6
                target_z = target_alt

            else:
                raw_slot = slot_map.get(uav.id, anchor)
                slot = self._project_point_outside_obstacles(raw_slot, obstacles) if obstacles else raw_slot
                uav.assigned_slot = slot
                err_x = slot.x - uav.position.x
                err_y = slot.y - uav.position.y
                formation_errors.append(math.hypot(err_x, err_y))
                ff_x, ff_y = uav_ff_vel.get(uav.id, ff_vel)
                dvx = err_x * config.kp_formation + ff_x
                dvy = err_y * config.kp_formation + ff_y
                target_z = slot.z

            # Safety layers: inter-UAV separation + geofence + deadlock-free NFZ avoidance + fiber tether
            sep_x, sep_y = self._separation_vector(uav, airborne, config.min_separation)
            geo_x, geo_y = self._geofence_vector(uav, config.geofence_radius)

            vx = dvx + sep_x * config.weight_separation + geo_x
            vy = dvy + sep_y * config.weight_separation + geo_y
            vx, vy = self._apply_obstacle_avoidance(uav, vx, vy, obstacles, config.max_speed)
            if uav.link_type == LinkType.FIBER:
                vx, vy = self._apply_fiber_tether_constraint(uav, vx, vy)

            # Fixed-wing kinematic constraints (minimum cruise airspeed + bounded bank turn rate)
            if uav.airframe == AirframeType.FIXED_WING:
                des_spd = math.hypot(vx, vy)
                des_yaw = math.atan2(vy, vx) if des_spd > 0.4 else uav.yaw_rad + config.fixed_wing_turn_rate * dt
                dyaw = math.atan2(math.sin(des_yaw - uav.yaw_rad), math.cos(des_yaw - uav.yaw_rad))
                max_turn = config.fixed_wing_turn_rate * dt * 2.4
                yaw_rad = uav.yaw_rad + _clamp(dyaw, -max_turn, max_turn)
                cruise = max(min(config.max_speed, config.fixed_wing_min_speed), min(des_spd, config.max_speed))
                vx = cruise * math.cos(yaw_rad)
                vy = cruise * math.sin(yaw_rad)
            else:
                vx, vy = _clamp_vec2(vx, vy, config.max_speed)
                yaw_rad = math.atan2(vy, vx) if math.hypot(vx, vy) > 0.35 else uav.yaw_rad

            vz = _clamp((target_z - uav.position.z) * 1.2, -config.max_climb_rate, config.max_climb_rate)

            commands.append(VelocityCommand(uav_id=uav.id, vx=vx, vy=vy, vz=vz, yaw_rad=yaw_rad))

        # Compute metrics (comm_links already computed via BFS above)
        min_dist = float("inf")
        collision_warnings = 0
        for i in range(len(airborne)):
            for j in range(i + 1, len(airborne)):
                d = airborne[i].position.distance_2d(airborne[j].position)
                if d < min_dist:
                    min_dist = d
                if d < config.min_separation * 0.85:
                    collision_warnings += 1

        if min_dist == float("inf"):
            min_dist = 0.0

        avg_err = sum(formation_errors) / len(formation_errors) if formation_errors else 0.0
        avg_bat = sum(u.battery_pct for u in uavs) / max(len(uavs), 1)
        fiber_count = sum(1 for u in uavs if u.link_type == LinkType.FIBER)
        mesh_conn_count = sum(1 for u in airborne if u.mesh_connected)

        metrics = SwarmMetrics(
            active_uavs=len(mission_active),
            airborne_uavs=len(airborne),
            faulted_uavs=faulted,
            fiber_uavs=fiber_count,
            relay_uavs=len(relay_ids),
            mesh_connected_uavs=mesh_conn_count,
            avg_battery_pct=round(avg_bat, 1),
            leader_id=leader_id,
            min_inter_uav_dist=round(min_dist, 2),
            avg_formation_error=round(avg_err, 2),
            collision_warnings=collision_warnings,
            coverage_pct=coverage_state.coverage_pct,
            sim_time=round(sim_time, 2),
        )

        return commands, metrics, comm_links, coverage_state
