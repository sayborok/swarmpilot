# Universal Drone & External Radar Integration Guide

SwarmPilot is designed to be **hardware-agnostic** and **sensor-agnostic**. Any multi-rotor UAV platform (RF or Fiber-Optic) and any external tracking radar / maritime AIS / ADS-B sensor can integrate via standard open protocols.

---

## 1. Universal Drone Adapters

| Platform / Protocol | Backend Flag | Notes |
|---|---|---|
| Built-in Simulator (RF + Fiber) | `--backend sim` | Zero-setup testing (2–40 UAVs) |
| ArduPilot / PX4 / Pixhawk (RF) | `--backend mavlink` | `SET_POSITION_TARGET_LOCAL_NED`, `ARM/TAKEOFF/LAND`, `SYS_STATUS` battery |
| Fiber-Optic MAVLink-over-Ethernet | `--backend mavlink` | Prefix endpoint with `fiber:` (e.g. `fiber:udp:192.168.1.20:14550`) |
| ESP32 / STM32 / Betaflight / Tello / Crazyflie / ROS 2 / Custom | `--backend udp` | Lightweight JSON-over-UDP bridge (default port `14600`) |

### JSON-over-UDP Protocol (`--backend udp --udp-port 14600`)

**Drone -> SwarmPilot (Telemetry, 10–25 Hz):**
```json
{
  "id": "UAV-01",
  "x": 12.4,
  "y": -8.2,
  "z": 20.0,
  "vx": 1.5,
  "vy": 0.4,
  "vz": 0.0,
  "yaw": 0.35,
  "battery_pct": 88,
  "voltage": 24.5,
  "link_type": "fiber",
  "reply_port": 15001
}
```

**SwarmPilot -> Drone (Guidance & Show Commands, 25 Hz):**
```json
{"type": "vel", "vx": 3.2, "vy": -1.1, "vz": 0.0, "yaw": 0.25, "led": "#fbbf24"}
```
Lifecycle commands:
```json
{"type": "takeoff", "altitude": 20.0}
{"type": "land"}
```

---

## 2. External Radar / AIS / ADS-B Track Ingestion

Any external radar, maritime AIS receiver, ADS-B receiver, or optical tracker can stream live tracks into SwarmPilot via REST:

### Push Live Tracks (`POST /api/radar/tracks`)
```bash
curl -X POST http://127.0.0.1:8000/api/radar/tracks \
  -H "Content-Type: application/json" \
  -d '{
    "tracks": [
      {
        "track_id": "TRK-101",
        "source": "maritime_radar",
        "classification": "vessel",
        "position": {"x": 80.0, "y": 45.0, "z": 0.0},
        "velocity": {"x": 3.5, "y": -1.2, "z": 0.0},
        "confidence": 0.96
      }
    ]
  }'
```

### Lock Swarm Monitoring / Escort Onto a Radar Track (`POST /api/radar/select/{track_id}`)
```bash
curl -X POST http://127.0.0.1:8000/api/radar/select/TRK-101
```
SwarmPilot automatically transitions to `TRACK_TARGET` (supporting `V-Formation`, `Encircle`, `Circle`, etc.) and dead-reckons the track smoothly between radar sweeps.
