"""Unit tests for swarm formation geometry, collision avoidance, and self-healing failover."""

from __future__ import annotations

import math

from swarmpilot.backends.simulator import SimFleetBackend
from swarmpilot.models import (
    FormationType,
    MissionMode,
    Obstacle,
    SwarmConfig,
    TargetState,
    UAVStatus,
    Vec3,
)
from swarmpilot.runtime import SwarmRuntime
from swarmpilot.swarm.formations import assign_slots_min_cost, compute_formation_slots


def test_formation_slot_counts_and_layering():
    center = Vec3(x=10.0, y=20.0, z=20.0)
    for fmt in [
        FormationType.V_FORMATION,
        FormationType.CIRCLE,
        FormationType.GRID,
        FormationType.LINE,
        FormationType.ENCIRCLE,
    ]:
        slots = compute_formation_slots(
            center=center,
            heading_rad=0.0,
            count=6,
            formation=fmt,
            spacing=15.0,
            base_altitude=20.0,
            altitude_layering=True,
            altitude_step=3.0,
        )
        assert len(slots) == 6
        assert [s.z for s in slots] == [20.0, 23.0, 26.0, 29.0, 32.0, 35.0]

    assert compute_formation_slots(center, 0.0, 6, FormationType.BOIDS) == []


def test_swarm_converges_without_collisions():
    backend = SimFleetBackend(count=6)
    config = SwarmConfig(
        formation=FormationType.V_FORMATION,
        mode=MissionMode.FOLLOW_WAYPOINT,
        spacing=16.0,
        min_separation=8.0,
    )
    runtime = SwarmRuntime(backend=backend, config=config)
    runtime.clear_obstacles()
    runtime.set_waypoint(50.0, 40.0)

    for _ in range(300):
        snap = runtime.step(0.05)

    assert snap.metrics.active_uavs == 6
    assert snap.metrics.avg_formation_error < 3.0
    assert snap.metrics.min_inter_uav_dist > config.min_separation * 0.9


def test_self_healing_leader_failover():
    backend = SimFleetBackend(count=5)
    runtime = SwarmRuntime(backend=backend)
    snap1 = runtime.step(0.05)
    initial_leader = snap1.metrics.leader_id
    assert initial_leader is not None

    # Inject fault on the leader -> must auto-elect a healthy replacement and log failover event
    assert runtime.toggle_fault(initial_leader) is True
    snap2 = runtime.step(0.05)

    assert snap2.metrics.active_uavs == 4
    assert snap2.metrics.faulted_uavs == 1
    assert snap2.metrics.leader_id is not None
    assert snap2.metrics.leader_id != initial_leader
    assert any("FAILOVER" in ev for ev in snap2.events)

    # Recovering old leader should not cause unnecessary leader flapping
    new_leader = snap2.metrics.leader_id
    assert runtime.toggle_fault(initial_leader) is True
    snap3 = runtime.step(0.05)
    assert snap3.metrics.leader_id == new_leader


def test_obstacle_avoidance_keeps_uavs_out_of_nfz():
    backend = SimFleetBackend(count=4)
    config = SwarmConfig(
        formation=FormationType.LINE,
        mode=MissionMode.FOLLOW_WAYPOINT,
        spacing=14.0,
    )
    runtime = SwarmRuntime(backend=backend, config=config)
    runtime.clear_obstacles()
    obs = runtime.add_obstacle(x=-20.0, y=-10.0, radius=22.0, label="Center NFZ")
    runtime.set_waypoint(60.0, 50.0)

    min_clearance = float("inf")
    for _ in range(420):
        snap = runtime.step(0.05)
        for u in snap.uavs:
            d = math.hypot(u.position.x - obs.x, u.position.y - obs.y)
            min_clearance = min(min_clearance, d)

    # UAVs should stay clear of the obstacle interior
    assert min_clearance > obs.radius * 0.75


def test_encircle_moving_target():
    backend = SimFleetBackend(count=6)
    config = SwarmConfig(
        formation=FormationType.ENCIRCLE,
        mode=MissionMode.TRACK_TARGET,
        encircle_radius=30.0,
    )
    runtime = SwarmRuntime(backend=backend, config=config)
    runtime.clear_obstacles()

    for _ in range(420):
        snap = runtime.step(0.05)

    # All active UAVs should stay close to the encircle radius around the moving target
    dists = [
        u.position.distance_2d(snap.target.position)
        for u in snap.uavs
        if u.status != UAVStatus.FAULT
    ]
    avg_dist = sum(dists) / len(dists)
    assert abs(avg_dist - config.encircle_radius) < 8.0


def test_area_coverage_mission_and_reset():
    backend = SimFleetBackend(count=6)
    config = SwarmConfig(mode=MissionMode.AREA_COVERAGE, max_speed=16.0)
    runtime = SwarmRuntime(backend=backend, config=config)

    for _ in range(220):
        snap = runtime.step(0.05)

    assert snap.metrics.coverage_pct > 25.0
    assert len(snap.coverage.visited) > 40

    runtime.reset_coverage()
    snap2 = runtime.step(0.05)
    assert len(snap2.coverage.visited) < 20


def test_wind_and_gust_simulation():
    backend = SimFleetBackend(count=4)
    config = SwarmConfig(
        mode=MissionMode.FOLLOW_WAYPOINT,
        wind_speed=6.0,
        wind_direction_deg=90.0,
        wind_gusts=True,
    )
    runtime = SwarmRuntime(backend=backend, config=config)
    runtime.clear_obstacles()
    runtime.set_waypoint(0.0, 0.0)

    for _ in range(180):
        snap = runtime.step(0.05)

    assert math.hypot(snap.wind_vector.x, snap.wind_vector.y) > 2.0
    # Swarm still converges reasonably near waypoint despite wind
    avg_dist = sum(u.position.distance_2d(snap.waypoint) for u in snap.uavs) / len(snap.uavs)
    assert avg_dist < 40.0


def test_nfz_on_waypoint_and_on_uav_no_deadlock():
    backend = SimFleetBackend(count=5)
    config = SwarmConfig(
        formation=FormationType.V_FORMATION,
        mode=MissionMode.FOLLOW_WAYPOINT,
        spacing=15.0,
    )
    runtime = SwarmRuntime(backend=backend, config=config)
    runtime.clear_obstacles()

    # Place an NFZ directly on top of the waypoint AND another on top of UAV spawn
    obs_wp = runtime.add_obstacle(x=40.0, y=40.0, radius=24.0, label="WP NFZ")
    uav0 = backend.get_uavs()[0]
    obs_uav = runtime.add_obstacle(x=uav0.position.x, y=uav0.position.y, radius=20.0, label="Spawn NFZ")
    runtime.set_waypoint(40.0, 40.0)

    for _ in range(280):
        snap = runtime.step(0.05)

    # All UAVs should escape Spawn NFZ and settle cleanly outside WP NFZ without getting stuck inside
    for u in snap.uavs:
        assert math.hypot(u.position.x - obs_uav.x, u.position.y - obs_uav.y) > obs_uav.radius
        assert math.hypot(u.position.x - obs_wp.x, u.position.y - obs_wp.y) > obs_wp.radius


def test_takeoff_land_and_low_battery_auto_rtl():
    backend = SimFleetBackend(count=4)
    runtime = SwarmRuntime(backend=backend)

    # Land all UAVs -> should reach GROUNDED
    runtime.land_all()
    for _ in range(250):
        snap = runtime.step(0.05)
    assert all(u.status == UAVStatus.GROUNDED for u in snap.uavs)

    # Arm & Takeoff -> should climb back to ACTIVE/LEADER
    runtime.arm_and_takeoff(altitude=18.0)
    for _ in range(180):
        snap = runtime.step(0.05)
    assert snap.metrics.active_uavs == 4
    assert snap.metrics.leader_id is not None

    # Drop leader battery below threshold -> triggers LOW_BATTERY_RTL and leader failover
    old_leader = snap.metrics.leader_id
    runtime.set_battery(old_leader, 15.0)
    snap2 = runtime.step(0.05)
    old_uav = next(u for u in snap2.uavs if u.id == old_leader)
    assert old_uav.status == UAVStatus.LOW_BATTERY_RTL
    assert snap2.metrics.leader_id != old_leader


def test_fiber_optic_tether_constraint():
    from swarmpilot.models import LinkType

    backend = SimFleetBackend(count=6)
    runtime = SwarmRuntime(backend=backend)
    runtime.clear_obstacles()
    runtime.update_config({"mode": MissionMode.FOLLOW_WAYPOINT})
    # Place waypoint far beyond the fiber spool limit (240m)
    runtime.set_waypoint(220.0, 180.0)

    for _ in range(300):
        snap = runtime.step(0.05)

    fiber_uavs = [u for u in snap.uavs if u.link_type == LinkType.FIBER]
    assert len(fiber_uavs) >= 2
    for fu in fiber_uavs:
        assert fu.tether_used_m <= fu.tether_max_m + 3.0


def test_drone_light_show_presets_and_custom_shape():
    from swarmpilot.models import ShowShape

    backend = SimFleetBackend(count=12)
    runtime = SwarmRuntime(backend=backend)
    runtime.clear_obstacles()

    for shape in [ShowShape.STAR, ShowShape.HEART, ShowShape.CRESCENT_STAR, ShowShape.SPIRAL]:
        runtime.update_config({"mode": MissionMode.LIGHT_SHOW, "show_shape": shape})
        snap = runtime.step(0.05)
        assert all(u.assigned_slot is not None for u in snap.uavs)
        assert all(u.led_color.startswith("#") for u in snap.uavs)

    # Custom drawn polyline
    runtime.set_custom_shape([(-60.0, 0.0), (0.0, 70.0), (60.0, 0.0)])
    for _ in range(250):
        snap = runtime.step(0.05)
    assert snap.config.mode == MissionMode.LIGHT_SHOW
    assert snap.config.show_shape == ShowShape.CUSTOM
    assert snap.metrics.avg_formation_error < 4.0


def test_multi_target_subswarm_encirclement_and_payload():
    from swarmpilot.models import RadarTrack

    backend = SimFleetBackend(count=9)
    runtime = SwarmRuntime(backend=backend)
    runtime.clear_obstacles()

    tracks = [
        RadarTrack(track_id="T1", position=Vec3(x=-80.0, y=60.0, z=0.0), velocity=Vec3(x=0.0, y=0.0, z=0.0)),
        RadarTrack(track_id="T2", position=Vec3(x=80.0, y=60.0, z=0.0), velocity=Vec3(x=0.0, y=0.0, z=0.0)),
        RadarTrack(track_id="T3", position=Vec3(x=0.0, y=-80.0, z=0.0), velocity=Vec3(x=0.0, y=0.0, z=0.0)),
    ]
    runtime.ingest_radar_tracks(tracks)
    runtime.update_config({"mode": MissionMode.MULTI_TARGET, "encircle_radius": 25.0})
    affected = runtime.trigger_payload(active=True, payload_type="spotlight")
    assert affected == 9

    for _ in range(360):
        snap = runtime.step(0.05)

    # Every track should have 3 UAVs orbiting nearby
    for trk in tracks:
        near = [u for u in snap.uavs if u.position.distance_2d(trk.position) < 42.0]
        assert len(near) == 3
    assert all(u.payload_active and u.payload_type == "spotlight" for u in snap.uavs)


def test_wide_area_polygon_relay_and_fixed_wing():
    from swarmpilot.models import AirframeType, SearchZone

    backend = SimFleetBackend(count=8)
    runtime = SwarmRuntime(backend=backend)
    runtime.clear_obstacles()

    # Scale to 1km District preset & enable 2 autonomous relays
    cfg = runtime.apply_arena_preset("district")
    assert cfg.geofence_radius == 1000.0
    assert cfg.grid_resolution == 24
    runtime.update_config({"relay_count": 2, "mode": MissionMode.AREA_COVERAGE})

    # Queue a custom polygon zone
    poly = [(-200.0, -150.0), (250.0, -100.0), (180.0, 220.0), (-220.0, 180.0)]
    runtime.set_search_zone(SearchZone(label="Poly-1", polygon=poly), append=False)
    runtime.toggle_airframe("UAV-01")

    for _ in range(120):
        snap = runtime.step(0.05)

    assert snap.metrics.relay_uavs == 2
    assert snap.metrics.mesh_connected_uavs > 0
    uav1 = next(u for u in snap.uavs if u.id == "UAV-01")
    assert uav1.airframe == AirframeType.FIXED_WING
    assert math.hypot(uav1.velocity.x, uav1.velocity.y) >= 8.0


def test_auto_charge_and_rejoin_continuity():
    backend = SimFleetBackend(count=4)
    runtime = SwarmRuntime(backend=backend)
    runtime.clear_obstacles()
    runtime.update_config({"auto_rejoin": True, "mode": MissionMode.FOLLOW_WAYPOINT})
    runtime.set_waypoint(-90.0, -60.0)

    # Trigger low battery on UAV-04 near home -> should RTL -> Land -> Charge -> Auto-Takeoff -> Rejoin
    runtime.set_battery("UAV-04", 15.0)
    saw_charging = False
    for _ in range(420):
        snap = runtime.step(0.05)
        u4 = next(u for u in snap.uavs if u.id == "UAV-04")
        if u4.status == UAVStatus.CHARGING:
            saw_charging = True
        if saw_charging and u4.status in (UAVStatus.ACTIVE, UAVStatus.LEADER):
            break

    assert saw_charging is True
    assert u4.battery_pct > 90.0





