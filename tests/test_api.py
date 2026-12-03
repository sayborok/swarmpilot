"""Integration tests for SwarmPilot FastAPI endpoints and WebSocket stream."""

from __future__ import annotations

from fastapi.testclient import TestClient

from swarmpilot.backends.simulator import SimFleetBackend
from swarmpilot.server import create_app


def test_rest_api_endpoints():
    app = create_app(backend=SimFleetBackend(count=6), tick_hz=20.0)
    with TestClient(app) as client:
        res = client.get("/api/state")
        assert res.status_code == 200
        data = res.json()
        assert data["backend"] == "sim"
        assert len(data["uavs"]) == 6

        # Change formation & mode
        res = client.post("/api/config", json={"formation": "encircle", "mode": "track_target"})
        assert res.status_code == 200
        assert res.json()["formation"] == "encircle"

        # Resize fleet
        res = client.post("/api/fleet/size", json={"count": 10})
        assert res.status_code == 200
        assert res.json()["count"] == 10

        # Add obstacle
        res = client.post("/api/obstacles", json={"x": 30, "y": -20, "radius": 18, "label": "Test NFZ"})
        assert res.status_code == 200
        obs_id = res.json()["id"]

        # Delete obstacle
        res = client.delete(f"/api/obstacles/{obs_id}")
        assert res.status_code == 200

        # Fault failover
        res = client.post("/api/uav/UAV-01/toggle-fault")
        assert res.status_code == 200

        # Emergency stop
        res = client.post("/api/estop")
        assert res.status_code == 200
        assert res.json()["status"] == "HOLD"

        # Area coverage reset
        res = client.post("/api/coverage/reset")
        assert res.status_code == 200
        assert res.json()["coverage_reset"] is True

        # Global coordinate origin
        res = client.post("/api/origin", json={"lat": 41.0082, "lon": 28.9784, "zoom": 15})
        assert res.status_code == 200
        assert res.json()["lat"] == 41.0082

        # Custom search zone
        res = client.post("/api/zone", json={"min_x": -80, "max_x": 80, "min_y": -60, "max_y": 60})
        assert res.status_code == 200

        # Custom light-show shape
        res = client.post("/api/show/shape", json={"points": [[-50, -50], [0, 60], [50, -50]]})
        assert res.status_code == 200

        # Takeoff, Land, Recharge, Link toggle, Battery test
        assert client.post("/api/fleet/land").status_code == 200
        assert client.post("/api/fleet/takeoff", json={"altitude": 22.0}).status_code == 200
        assert client.post("/api/uav/UAV-01/toggle-link").status_code == 200
        assert client.post("/api/uav/UAV-01/battery", json={"pct": 15.0}).status_code == 200
        assert client.post("/api/fleet/recharge").status_code == 200

        # External Radar track ingestion & selection
        res = client.post(
            "/api/radar/tracks",
            json={
                "tracks": [
                    {
                        "track_id": "TRK-99",
                        "source": "radar",
                        "classification": "vessel",
                        "position": {"x": 40.0, "y": 50.0, "z": 0.0},
                        "velocity": {"x": 2.0, "y": 1.0, "z": 0.0},
                    }
                ]
            },
        )
        assert res.status_code == 200
        assert client.post("/api/radar/select/TRK-99").status_code == 200
        assert client.post("/api/radar/autotrack", json={"enabled": True}).status_code == 200
        assert client.post("/api/radar/connect", json={"host": "127.0.0.1", "port": 14799}).status_code == 200
        assert client.post("/api/radar/disconnect").status_code == 200
        assert client.delete("/api/radar/tracks").status_code == 200

        # Ground mapping GeoJSON export
        res = client.get("/api/mapping/export")
        assert res.status_code == 200
        assert res.json()["type"] == "FeatureCollection"

        # Multi-waypoint mission route & export
        assert client.post("/api/mission/waypoints", json={"x": 40.0, "y": 30.0}).status_code == 200
        assert client.post("/api/mission/waypoints", json={"x": 90.0, "y": -20.0}).status_code == 200
        plan = client.get("/api/mission/export").json()
        assert len(plan["items"]) == 2
        assert client.delete("/api/mission/waypoints").status_code == 200

        # Flight black-box recorder & CSV download
        assert client.post("/api/recorder/start").status_code == 200
        assert client.post("/api/recorder/stop").status_code == 200
        csv_res = client.get("/api/recorder/download")
        assert csv_res.status_code == 200
        assert "sim_time_s,uav_id" in csv_res.text

        # Wide-area preset & fixed-wing airframe toggle
        assert client.post("/api/arena/preset", json={"preset": "district"}).status_code == 200
        assert client.post("/api/uav/UAV-01/toggle-airframe").status_code == 200

        # Web GCS HTML served at /
        res = client.get("/")
        assert res.status_code == 200
        assert "SWARM" in res.text


def test_websocket_telemetry():
    app = create_app(backend=SimFleetBackend(count=4), tick_hz=20.0)
    with TestClient(app) as client:
        with client.websocket_connect("/ws/telemetry") as ws:
            msg = ws.receive_json()
            assert "uavs" in msg
            assert len(msg["uavs"]) == 4
            assert "metrics" in msg
