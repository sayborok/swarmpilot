<p align="center">
  <b>English</b> |
  <a href="docs/README.tr.md">Türkçe</a> |
  <a href="docs/README.ru.md">Русский</a> |
  <a href="docs/README.es.md">Español</a>
</p>

# SwarmPilot

**SwarmPilot** is an open-source multi-UAV swarm guidance engine and browser-based Ground Control Station (GCS) written in Python and HTML5 Canvas.

It is built around a single principle: the exact same swarm guidance, collision avoidance, ground mapping, and failover code runs inside a zero-dependency kinematic simulator (`--backend sim`), over **MAVLink** with ArduPilot / PX4 SITL and real Pixhawk flight controllers (`--backend mavlink`), and over a lightweight **JSON-over-UDP** bridge (`--backend udp`) for custom ESP32, STM32, Betaflight/iNav, Crazyflie, Tello, ROS 2, or fiber-optic Ethernet drones.

<p align="center">
  <img src="docs/media/swarmpilot_demo.gif" alt="SwarmPilot Live Demo" width="900" />
</p>

| V-Formation & Target Tracking | Multi-Target Radar Encirclement |
| :---: | :---: |
| ![V-Formation](docs/media/01_v_formation_yalova.png) | ![Multi-Target Radar](docs/media/02_multi_target_radar.png) |

| Cooperative Area Ground Mapping (DEM) | Drone Light Show (Crescent & Star) |
| :---: | :---: |
| ![Area Ground Mapping](docs/media/03_area_ground_mapping.png) | ![Light Show](docs/media/04_light_show_crescent_star.png) |

<p align="center">
  <b>Acoustic + Passive RF Triangulation &amp; Online Self-Learning AI Classifier</b><br/>
  <img src="docs/media/05_acoustic_rf_ai_detection.png" alt="Acoustic + RF AI Drone Detection" width="900" />
</p>

---

## Architecture

```text
                    Web Tactical GCS (HTML5 Canvas + 25 Hz WebSocket)
                    Global Satellite/OSM Map • Zoom/Pan • Live Charts
                                           │
                          FastAPI REST + WebSocket Server
                        SwarmRuntime • FlightRecorder • RadarUDPLink
                                           │
                                  SwarmGuidanceEngine
            Formations • 2-Opt Slot Allocator • Multi-Target Sub-Swarms
            NFZ Tangent Sliding • Boids • DEM Coverage • Light Show • Failover
                      ┌────────────────────┼────────────────────┐
                      ▼                    ▼                    ▼
              SimFleetBackend     MavlinkFleetBackend   UniversalUDPBackend
             (2-40 RF & Fiber     (ArduPilot / PX4 /    (JSON-over-UDP for
              Built-in Sim)       Fiber-Eth MAVLink)     any custom UAV)
```

---

## What It Does

### Swarm Guidance & Formation Control
- **Six formation geometries:** `V-Formation`, `Encircle` (continuous orbit), `Circle`, `Grid`, `Sweep Line`, and decentralized `Boids` flocking.
- **Crossing-free transitions:** Slot assignment minimizes total squared Euclidean distance with 2-opt refinement so UAV paths do not cross when switching shapes.
- **Multi-target sub-swarm splitting:** In `Multi-Target` mode, the fleet splits evenly across all active radar/sensor tracks and orbits each target simultaneously, rebalancing automatically if a UAV drops out.

### Collision, NFZ & Failsafe Engineering
- **Deadlock-free No-Fly Zone (NFZ) avoidance:** Formation slots inside an NFZ are projected safely outside; approaching UAVs lock a persistent bypass direction (left/right hysteresis) and slide tangentially around the boundary instead of oscillating.
- **Inter-UAV separation & altitude layering:** Quadratic repulsive separation keeps vehicles outside `min_separation`. Optional `--altitude-layering` staggers each UAV by `+3m` AGL for safer real-world testing.
- **Self-healing leader failover:** If the leader faults, loses heartbeat, or triggers low-battery RTL, the healthiest UAV closest to the mission anchor is promoted automatically.
- **Flight lifecycle & battery management:** `ARM & TAKEOFF`, `LAND`, `RTL`, `E-STOP (HOLD)`, 6S LiPo voltage/percentage telemetry, and configurable automatic low-battery RTL.

### Ground Mapping, Routes & Black-Box Recording
- **Cooperative area mapping (DEM):** Splits any user-drawn map region into boustrophedon sweep lanes, builds a live elevation and surface classification grid (`water`, `coast`, `urban`, `vegetation`, `hotspot`), and exports WGS84 **GeoJSON** (`GET /api/mapping/export`) ready for QGIS or Google Earth.
- **Multi-waypoint mission planner:** Click sequential waypoints (`WP1 -> WP2 -> WP3`) directly on the map and export QGC-compatible JSON mission plans (`GET /api/mission/export`).
- **Flight telemetry recorder:** Records 5 Hz WGS84 position, velocity, altitude, battery, and fiber spool telemetry into downloadable `.csv` logs (`GET /api/recorder/download`).

### External Radar, Fiber-Optic UAVs & Drone Light Show
- **Active radar / AIS / ADS-B ingestion:** Non-blocking UDP listener (`POST /api/radar/connect`), WebSocket (`/ws/radar`), and REST (`/api/radar/tracks`) endpoints with optional auto-tracking of newly detected targets.
- **Fiber-optic tethered UAVs:** Tracks 3D spool payout from the ground reel, enforces the maximum tether envelope, and renders live fiber lines. Prefix any MAVLink endpoint with `fiber:` for real tethered Ethernet UAVs.
- **Auxiliary payload triggers:** Standard `MAV_CMD_DO_SET_SERVO` (AUX channel 9) and UDP payload commands for civil modules (`camera`, `spotlight`, `beacon`, `relay`).
- **Drone light show:** Built-in RGB LED patterns (`Star`, `Heart`, `Crescent & Star`, `Spiral`) with shape-adaptive simulator fleet sizing, plus freehand path drawing resampled by arc length for any fleet size.

---

## Quick Start

```bash
git clone https://github.com/sayborok/swarmpilot.git
cd swarmpilot
python -m venv .venv
# Windows:
.venv\Scripts\activate
# Linux / macOS:
# source .venv/bin/activate

pip install -e ".[dev]"
python -m swarmpilot --backend sim --uavs 12
```

Open **http://127.0.0.1:8000** in your browser.

### Connecting Real UAVs or SITL

```bash
# ArduPilot / PX4 SITL or Real Pixhawk (use fiber: prefix for tethered UAVs)
pip install -e ".[mavlink]"
python -m swarmpilot --backend mavlink \
  --vehicles udp:127.0.0.1:14550,udp:127.0.0.1:14551,fiber:udp:192.168.1.20:14552 \
  --altitude-layering

# Universal JSON-over-UDP bridge (ESP32, STM32, Betaflight, Tello, Crazyflie, ROS 2)
python -m swarmpilot --backend udp --udp-port 14600
```

## Documentation (4 Languages)

- **Complete User Guide (All Features + Acoustic/RF AI):** [English](docs/USER_GUIDE.md) | [Türkçe](docs/USER_GUIDE.tr.md) | [Русский](docs/USER_GUIDE.ru.md) | [Español](docs/USER_GUIDE.es.md)
- **ArduPilot / PX4 SITL & Real Flight Guide:** [English](docs/SITL_GUIDE.md) | [Türkçe](docs/SITL_GUIDE.tr.md) | [Русский](docs/SITL_GUIDE.ru.md) | [Español](docs/SITL_GUIDE.es.md)
- **Universal Drone & External Radar Protocols:** [English](docs/UNIVERSAL_ADAPTERS.md) | [Türkçe](docs/UNIVERSAL_ADAPTERS.tr.md) | [Русский](docs/UNIVERSAL_ADAPTERS.ru.md) | [Español](docs/UNIVERSAL_ADAPTERS.es.md)

## Tests

```bash
pytest -v
```

## License

MIT License — see [LICENSE](LICENSE).
