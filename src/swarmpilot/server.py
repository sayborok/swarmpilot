"""FastAPI server, REST control API, and WebSocket telemetry broadcaster."""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, Dict, List, Optional, Set, Tuple

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, PlainTextResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from swarmpilot.backends.base import FleetBackend
from swarmpilot.backends.simulator import SimFleetBackend
from swarmpilot.models import (
    AcousticFeatures,
    AcousticNode,
    GeoOrigin,
    RadarTrack,
    SearchZone,
    SwarmConfig,
)
from swarmpilot.runtime import SwarmRuntime

WEB_DIR = Path(__file__).parent / "web"


class PointRequest(BaseModel):
    x: float
    y: float


class TargetRequest(BaseModel):
    x: float
    y: float
    moving: Optional[bool] = None


class ObstacleRequest(BaseModel):
    x: float
    y: float
    radius: float = 20.0
    label: str = "No-Fly Zone"


class FleetSizeRequest(BaseModel):
    count: int


class TakeoffRequest(BaseModel):
    altitude: Optional[float] = None


class BatteryRequest(BaseModel):
    pct: float


class CustomShapeRequest(BaseModel):
    points: List[Tuple[float, float]]


class RadarIngestRequest(BaseModel):
    tracks: List[RadarTrack]


class RadarConnectRequest(BaseModel):
    host: str = "0.0.0.0"
    port: int = 14700


class RadarAutoTrackRequest(BaseModel):
    enabled: bool


class PayloadTriggerRequest(BaseModel):
    active: bool
    payload_type: str = "camera"  # camera | spotlight | beacon | relay
    uav_id: Optional[str] = None


class ArenaPresetRequest(BaseModel):
    preset: str = "local"  # local | district | wide


class ZoneRequest(SearchZone):
    append: bool = False


class AcousticClassifyRequest(BaseModel):
    features: AcousticFeatures
    node_id: Optional[str] = None
    bearing_deg: Optional[float] = None


class AcousticLearnRequest(BaseModel):
    label: str
    features: Optional[AcousticFeatures] = None


def create_app(
    backend: Optional[FleetBackend] = None,
    config: Optional[SwarmConfig] = None,
    tick_hz: float = 25.0,
) -> FastAPI:
    """Create and configure the SwarmPilot FastAPI application."""
    fleet_backend = backend or SimFleetBackend(count=8)
    runtime = SwarmRuntime(backend=fleet_backend, config=config)
    clients: Set[WebSocket] = set()

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        stop_event = asyncio.Event()

        async def _sim_loop() -> None:
            dt = 1.0 / tick_hz
            while not stop_event.is_set():
                snapshot = runtime.step(dt)
                if clients:
                    payload = snapshot.model_dump_json()
                    dead: Set[WebSocket] = set()
                    for ws in list(clients):
                        try:
                            await ws.send_text(payload)
                        except Exception:
                            dead.add(ws)
                    clients.difference_update(dead)
                await asyncio.sleep(dt)

        task = asyncio.create_task(_sim_loop())
        try:
            yield
        finally:
            stop_event.set()
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
            runtime.radar_link.disconnect()
            runtime.backend.close()

    app = FastAPI(
        title="SwarmPilot GCS",
        description="Open-source autonomous UAV swarm guidance & tactical Ground Control Station.",
        version="0.2.0",
        lifespan=lifespan,
    )
    app.state.runtime = runtime

    # --- REST Control API ---

    @app.get("/api/state")
    async def get_state():
        return runtime.get_snapshot()

    @app.post("/api/config")
    async def update_config(patch: Dict[str, Any]):
        try:
            return runtime.update_config(patch)
        except Exception as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/origin")
    async def set_origin(req: GeoOrigin):
        return runtime.set_origin(req.lat, req.lon, req.zoom)

    @app.post("/api/zone")
    async def set_search_zone(req: ZoneRequest):
        zone = SearchZone(
            label=req.label,
            min_x=req.min_x,
            max_x=req.max_x,
            min_y=req.min_y,
            max_y=req.max_y,
            polygon=req.polygon,
        )
        return runtime.set_search_zone(zone, append=req.append)

    @app.post("/api/arena/preset")
    async def set_arena_preset(req: ArenaPresetRequest):
        return runtime.apply_arena_preset(req.preset)

    @app.post("/api/uav/{uav_id}/toggle-airframe")
    async def toggle_airframe(uav_id: str):
        ok = runtime.toggle_airframe(uav_id)
        if not ok:
            raise HTTPException(status_code=404, detail="UAV not found or unsupported")
        return {"uav_id": uav_id, "toggled_airframe": True}

    @app.post("/api/show/shape")
    async def set_custom_shape(req: CustomShapeRequest):
        return {"points": runtime.set_custom_shape(req.points)}

    @app.post("/api/radar/tracks")
    async def ingest_radar_tracks(req: RadarIngestRequest):
        return {"tracks": runtime.ingest_radar_tracks(req.tracks)}

    @app.post("/api/radar/select/{track_id}")
    async def select_radar_track(track_id: str):
        trk = runtime.select_radar_track(track_id)
        if trk is None:
            raise HTTPException(status_code=404, detail="Radar track not found")
        return trk

    @app.post("/api/radar/demo")
    async def toggle_sim_radar_demo():
        return {"tracks": runtime.toggle_sim_radar_demo()}

    @app.post("/api/radar/connect")
    async def connect_radar(req: RadarConnectRequest):
        try:
            ep = runtime.connect_radar_udp(host=req.host, port=req.port)
            return {"connected": True, "endpoint": ep}
        except OSError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/radar/disconnect")
    async def disconnect_radar():
        runtime.disconnect_radar_udp()
        return {"connected": False}

    @app.post("/api/radar/autotrack")
    async def set_radar_autotrack(req: RadarAutoTrackRequest):
        return {"auto_track": runtime.set_radar_auto_track(req.enabled)}

    @app.delete("/api/radar/tracks")
    async def clear_radar_tracks():
        runtime.clear_radar_tracks()
        return {"cleared": True}

    @app.post("/api/acoustic/sim")
    async def toggle_acoustic_sim():
        return {"enabled": runtime.toggle_acoustic_sim()}

    @app.post("/api/acoustic/nodes")
    async def upsert_acoustic_node(node: AcousticNode):
        return runtime.acoustic.upsert_node(node)

    @app.post("/api/acoustic/classify")
    async def classify_acoustic(req: AcousticClassifyRequest):
        return runtime.classify_acoustic(
            features=req.features,
            node_id=req.node_id,
            bearing_deg=req.bearing_deg,
        )

    @app.post("/api/acoustic/learn")
    async def learn_acoustic(req: AcousticLearnRequest):
        prof = runtime.learn_drone_signature(label=req.label, features=req.features)
        if prof is None:
            raise HTTPException(status_code=400, detail="No acoustic signature available to learn")
        return prof

    @app.post("/api/acoustic/autolearn")
    async def set_acoustic_autolearn(req: RadarAutoTrackRequest):
        return {"auto_learn": runtime.set_acoustic_auto_learn(req.enabled)}

    @app.delete("/api/acoustic/profiles/{label}")
    async def delete_acoustic_profile(label: str):
        if not runtime.delete_drone_signature(label):
            raise HTTPException(status_code=404, detail="Custom profile not found")
        return {"deleted": label}

    @app.websocket("/ws/radar")
    async def ws_radar_ingest(ws: WebSocket):
        await ws.accept()
        try:
            while True:
                data = await ws.receive_json()
                raw_list = data.get("tracks", [data]) if isinstance(data, dict) else []
                parsed = [RadarTrack.model_validate(item) for item in raw_list]
                runtime.ingest_radar_tracks(parsed)
                await ws.send_json({"accepted": len(parsed)})
        except WebSocketDisconnect:
            pass
        except Exception:
            pass

    @app.post("/api/waypoint")
    async def set_waypoint(req: PointRequest):
        return runtime.set_waypoint(req.x, req.y)

    @app.post("/api/mission/waypoints")
    async def add_mission_waypoint(req: PointRequest):
        return {"waypoints": runtime.add_mission_waypoint(req.x, req.y)}

    @app.delete("/api/mission/waypoints")
    async def clear_mission_route():
        runtime.clear_mission_route()
        return {"cleared": True}

    @app.get("/api/mission/export")
    async def export_mission_plan():
        return JSONResponse(
            content=runtime.export_mission_plan(),
            headers={"Content-Disposition": 'attachment; filename="swarmpilot_mission.json"'},
        )

    @app.get("/api/mapping/export")
    async def export_ground_map():
        return JSONResponse(
            content=runtime.export_ground_map_geojson(),
            headers={"Content-Disposition": 'attachment; filename="swarmpilot_ground_map.geojson"'},
        )

    @app.post("/api/recorder/start")
    async def start_recorder():
        return runtime.recorder.start()

    @app.post("/api/recorder/stop")
    async def stop_recorder():
        return runtime.recorder.stop()

    @app.get("/api/recorder/download")
    async def download_flight_log():
        csv_data = runtime.recorder.export_csv()
        return PlainTextResponse(
            content=csv_data,
            media_type="text/csv",
            headers={"Content-Disposition": 'attachment; filename="swarmpilot_flight_log.csv"'},
        )

    @app.post("/api/target")
    async def set_target(req: TargetRequest):
        return runtime.set_target(req.x, req.y, req.moving)

    @app.post("/api/obstacles")
    async def add_obstacle(req: ObstacleRequest):
        return runtime.add_obstacle(req.x, req.y, req.radius, req.label)

    @app.delete("/api/obstacles/{obs_id}")
    async def remove_obstacle(obs_id: str):
        if not runtime.remove_obstacle(obs_id):
            raise HTTPException(status_code=404, detail="Obstacle not found")
        return {"deleted": obs_id}

    @app.delete("/api/obstacles")
    async def clear_obstacles():
        runtime.clear_obstacles()
        return {"cleared": True}

    @app.post("/api/fleet/size")
    async def set_fleet_size(req: FleetSizeRequest):
        try:
            runtime.set_fleet_size(req.count)
            return {"count": len(runtime.backend.get_uavs())}
        except NotImplementedError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/fleet/takeoff")
    async def fleet_takeoff(req: TakeoffRequest):
        runtime.arm_and_takeoff(req.altitude)
        return {"takeoff": True, "altitude": runtime.config.base_altitude}

    @app.post("/api/fleet/land")
    async def fleet_land():
        runtime.land_all()
        return {"landing": True}

    @app.post("/api/fleet/recharge")
    async def fleet_recharge():
        runtime.recharge_all()
        return {"recharged": True}

    @app.post("/api/payload/trigger")
    async def trigger_payload(req: PayloadTriggerRequest):
        count = runtime.trigger_payload(
            active=req.active,
            payload_type=req.payload_type,
            uav_id=req.uav_id,
        )
        return {"affected": count, "active": req.active, "payload_type": req.payload_type}

    @app.post("/api/uav/{uav_id}/toggle-fault")
    async def toggle_fault(uav_id: str):
        ok = runtime.toggle_fault(uav_id)
        if not ok:
            raise HTTPException(status_code=404, detail="UAV not found or unsupported")
        return {"uav_id": uav_id, "toggled": True}

    @app.post("/api/uav/{uav_id}/toggle-link")
    async def toggle_link(uav_id: str):
        ok = runtime.toggle_link_type(uav_id)
        if not ok:
            raise HTTPException(status_code=404, detail="UAV not found or unsupported")
        return {"uav_id": uav_id, "toggled_link": True}

    @app.post("/api/uav/{uav_id}/battery")
    async def set_battery(uav_id: str, req: BatteryRequest):
        ok = runtime.set_battery(uav_id, req.pct)
        if not ok:
            raise HTTPException(status_code=404, detail="UAV not found or unsupported")
        return {"uav_id": uav_id, "battery_pct": req.pct}

    @app.post("/api/estop")
    async def emergency_stop():
        runtime.emergency_stop()
        return {"status": "HOLD"}

    @app.post("/api/coverage/reset")
    async def reset_coverage():
        runtime.reset_coverage()
        return {"coverage_reset": True}

    @app.post("/api/reset")
    async def reset():
        runtime.reset()
        return {"reset": True}

    # --- WebSocket Telemetry Stream ---

    @app.websocket("/ws/telemetry")
    async def ws_telemetry(ws: WebSocket):
        await ws.accept()
        clients.add(ws)
        try:
            await ws.send_text(runtime.get_snapshot().model_dump_json())
            while True:
                await ws.receive_text()
        except WebSocketDisconnect:
            clients.discard(ws)
        except Exception:
            clients.discard(ws)

    # --- Static Web GCS ---

    if WEB_DIR.exists():
        app.mount("/static", StaticFiles(directory=str(WEB_DIR)), name="static")

    @app.get("/")
    async def index():
        index_file = WEB_DIR / "index.html"
        if not index_file.exists():
            raise HTTPException(status_code=404, detail="Web GCS UI not found")
        return FileResponse(str(index_file))

    return app
