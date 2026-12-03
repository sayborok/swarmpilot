"""Core data models for SwarmPilot."""

from __future__ import annotations

import math
from enum import Enum
from typing import List, Optional, Tuple

from pydantic import BaseModel, Field


class FormationType(str, Enum):
    V_FORMATION = "v_formation"
    CIRCLE = "circle"
    GRID = "grid"
    LINE = "line"
    ENCIRCLE = "encircle"
    BOIDS = "boids"


class MissionMode(str, Enum):
    FOLLOW_WAYPOINT = "follow_waypoint"
    MISSION_ROUTE = "mission_route"
    TRACK_TARGET = "track_target"
    MULTI_TARGET = "multi_target"
    PATROL_ORBIT = "patrol_orbit"
    AREA_COVERAGE = "area_coverage"
    LIGHT_SHOW = "light_show"
    RTL = "rtl"
    HOLD = "hold"


class ShowShape(str, Enum):
    STAR = "star"
    HEART = "heart"
    CRESCENT_STAR = "crescent_star"
    SPIRAL = "spiral"
    CUSTOM = "custom"


class LinkType(str, Enum):
    RF = "rf"
    FIBER = "fiber"


class AirframeType(str, Enum):
    MULTIROTOR = "multirotor"
    FIXED_WING = "fixed_wing"


class UAVStatus(str, Enum):
    GROUNDED = "grounded"
    CHARGING = "charging"
    TAKING_OFF = "taking_off"
    ACTIVE = "active"
    LEADER = "leader"
    RELAY = "relay"
    RECONNECTING = "reconnecting"
    LANDING = "landing"
    LOW_BATTERY_RTL = "low_battery_rtl"
    RTL = "rtl"
    FAULT = "fault"
    OFFLINE = "offline"


class Vec3(BaseModel):
    x: float = 0.0  # East (meters)
    y: float = 0.0  # North (meters)
    z: float = 20.0  # Altitude AGL (meters)

    def distance_2d(self, other: Vec3) -> float:
        return math.hypot(self.x - other.x, self.y - other.y)

    def distance_3d(self, other: Vec3) -> float:
        return math.sqrt(
            (self.x - other.x) ** 2 + (self.y - other.y) ** 2 + (self.z - other.z) ** 2
        )


class GeoOrigin(BaseModel):
    lat: float = 40.6589  # Yalova Heykel Meydani (15 Temmuz Demokrasi ve Cumhuriyet Meydani)
    lon: float = 29.2696
    zoom: int = 16  # Tile zoom level (11..18)


class SearchZone(BaseModel):
    label: str = "Zone-1"
    min_x: float = -140.0
    max_x: float = 140.0
    min_y: float = -140.0
    max_y: float = 140.0
    polygon: List[Tuple[float, float]] = Field(default_factory=list)


class VelocityCommand(BaseModel):
    uav_id: str
    vx: float = 0.0  # m/s East
    vy: float = 0.0  # m/s North
    vz: float = 0.0  # m/s Up
    yaw_rad: float = 0.0


class UAVState(BaseModel):
    id: str
    sysid: int
    protocol: str = "sim"  # sim | mavlink | udp_json | fiber_eth
    link_type: LinkType = LinkType.RF
    airframe: AirframeType = AirframeType.MULTIROTOR
    position: Vec3 = Field(default_factory=Vec3)
    velocity: Vec3 = Field(default_factory=lambda: Vec3(x=0.0, y=0.0, z=0.0))
    yaw_rad: float = 0.0
    armed: bool = True
    battery_pct: float = 100.0
    battery_voltage: float = 24.8  # 6S LiPo nominal (21.0V..25.2V)
    tether_max_m: float = 240.0  # Fiber spool length (only used when link_type == FIBER)
    tether_used_m: float = 0.0
    mesh_connected: bool = True
    mesh_hops: int = 1
    payload_type: str = "camera"  # camera | spotlight | beacon | relay
    payload_active: bool = False
    led_color: str = "#38bdf8"
    status: UAVStatus = UAVStatus.ACTIVE
    assigned_slot: Optional[Vec3] = None
    home: Vec3 = Field(default_factory=lambda: Vec3(x=0.0, y=0.0, z=20.0))


class Obstacle(BaseModel):
    id: str
    x: float
    y: float
    radius: float = 18.0
    label: str = "No-Fly Zone"


class TargetState(BaseModel):
    position: Vec3 = Field(default_factory=lambda: Vec3(x=80.0, y=60.0, z=0.0))
    velocity: Vec3 = Field(default_factory=lambda: Vec3(x=4.0, y=2.5, z=0.0))
    moving: bool = True


class RadarTrack(BaseModel):
    track_id: str
    source: str = "radar"  # radar | adsb | ais | optical
    classification: str = "unknown"  # unknown | uav | vessel | aircraft
    position: Vec3 = Field(default_factory=lambda: Vec3(x=0.0, y=0.0, z=0.0))
    velocity: Vec3 = Field(default_factory=lambda: Vec3(x=0.0, y=0.0, z=0.0))
    confidence: float = 0.95
    selected: bool = False


class MappedCell(BaseModel):
    idx: int
    elevation_m: float
    surface: str = "urban"  # water | coast | urban | vegetation | hotspot


class CoverageState(BaseModel):
    grid_size: int = 16
    zone: SearchZone = Field(default_factory=SearchZone)
    zone_queue: List[SearchZone] = Field(default_factory=list)
    active_zone_index: int = 0
    visited: List[int] = Field(default_factory=list)
    mapped_cells: List[MappedCell] = Field(default_factory=list)
    coverage_pct: float = 0.0
    hotspots_found: int = 0


class RecorderStatus(BaseModel):
    recording: bool = False
    frames: int = 0


class SwarmConfig(BaseModel):
    formation: FormationType = FormationType.V_FORMATION
    mode: MissionMode = MissionMode.TRACK_TARGET
    show_shape: ShowShape = ShowShape.STAR
    show_scale: float = 95.0
    auto_shape_fleet_size: bool = True
    spacing: float = 16.0  # meters between UAVs in formation
    encircle_radius: float = 30.0  # meters around target
    max_speed: float = 14.0  # m/s horizontal speed cap
    max_climb_rate: float = 4.0  # m/s vertical speed cap
    min_separation: float = 8.0  # meters hard safety bubble
    comm_range: float = 120.0  # meters mesh link visualization range
    geofence_radius: float = 240.0  # meters from origin (scalable up to 5000m)
    arena_preset: str = "local"  # local (250m) | district (1000m) | wide (3000m)
    grid_resolution: int = 16  # 16 | 24 | 32
    relay_count: int = 0  # 0..3 autonomous comms relay UAVs
    auto_rejoin: bool = True  # auto-recharge & rejoin mission after low-battery RTL
    enforce_mesh_reconnect: bool = False  # pull back RF UAVs that drop off multi-hop mesh
    fixed_wing_min_speed: float = 11.0  # m/s cruise speed for fixed-wing airframes
    fixed_wing_turn_rate: float = 0.75  # rad/s max bank turn rate for fixed-wing airframes
    base_altitude: float = 20.0  # meters AGL
    altitude_layering: bool = False  # stagger altitude by 3m per UAV for safe real-world flight
    altitude_step: float = 3.0
    battery_rtl_pct: float = 20.0  # auto-RTL threshold (%)
    wind_speed: float = 0.0  # m/s steady wind speed (0..10)
    wind_direction_deg: float = 45.0  # degrees (0=East, 90=North)
    wind_gusts: bool = False  # enable sinusoidal turbulence gusts
    kp_formation: float = 0.95
    weight_separation: float = 2.4
    weight_alignment: float = 0.35
    weight_cohesion: float = 0.25
    weight_obstacle: float = 3.2
    paused: bool = False


class SwarmMetrics(BaseModel):
    active_uavs: int = 0
    airborne_uavs: int = 0
    faulted_uavs: int = 0
    fiber_uavs: int = 0
    relay_uavs: int = 0
    mesh_connected_uavs: int = 0
    avg_battery_pct: float = 100.0
    leader_id: Optional[str] = None
    min_inter_uav_dist: float = 0.0
    avg_formation_error: float = 0.0
    collision_warnings: int = 0
    coverage_pct: float = 0.0
    sim_time: float = 0.0


class RadarStatus(BaseModel):
    connected: bool = False
    endpoint: str = "disconnected"
    sim_sweep: bool = False
    sweep_angle_rad: float = 0.0
    auto_track: bool = False
    packets_rx: int = 0


class AcousticFeatures(BaseModel):
    bpf_hz: float = 180.0  # Blade Passage Frequency (Hz)
    h2_ratio: float = 0.65  # 2nd harmonic energy ratio
    h3_ratio: float = 0.40  # 3rd harmonic energy ratio
    spectral_centroid_hz: float = 650.0
    spectral_flatness: float = 0.18  # Low = tonal drone, High = wind/noise
    rf_band_mhz: float = 0.0  # 0 = RF-silent/fiber, 433, 915, 2400, 5800
    rf_bandwidth_mhz: float = 0.0


class DroneProfileSummary(BaseModel):
    label: str
    samples: int
    bpf_hz: float
    rf_band_mhz: float
    custom: bool = False


class AcousticNode(BaseModel):
    node_id: str
    x: float
    y: float
    range_m: float = 180.0
    detecting: bool = False
    bearing_deg: Optional[float] = None
    last_label: Optional[str] = None
    last_confidence: float = 0.0


class AcousticDetectionResult(BaseModel):
    label: str
    confidence: float
    is_novel: bool = False
    rf_silent: bool = False
    features: AcousticFeatures
    spectrum_bins: List[float] = Field(default_factory=list)


class AcousticSystemState(BaseModel):
    enabled: bool = False
    auto_learn: bool = False
    nodes: List[AcousticNode] = Field(default_factory=list)
    latest_detection: Optional[AcousticDetectionResult] = None
    profiles: List[DroneProfileSummary] = Field(default_factory=list)


class WorldSnapshot(BaseModel):
    backend: str
    origin: GeoOrigin = Field(default_factory=GeoOrigin)
    uavs: List[UAVState]
    obstacles: List[Obstacle]
    target: TargetState
    waypoint: Vec3
    mission_waypoints: List[Vec3] = Field(default_factory=list)
    current_wp_index: int = 0
    config: SwarmConfig
    metrics: SwarmMetrics
    coverage: CoverageState = Field(default_factory=CoverageState)
    recorder: RecorderStatus = Field(default_factory=RecorderStatus)
    radar_status: RadarStatus = Field(default_factory=RadarStatus)
    radar_tracks: List[RadarTrack] = Field(default_factory=list)
    acoustic: AcousticSystemState = Field(default_factory=AcousticSystemState)
    custom_shape_points: List[Tuple[float, float]] = Field(default_factory=list)
    wind_vector: Vec3 = Field(default_factory=lambda: Vec3(x=0.0, y=0.0, z=0.0))
    comm_links: List[List[str]] = Field(default_factory=list)
    events: List[str] = Field(default_factory=list)
