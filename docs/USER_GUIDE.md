<p align="center">
  <b>English</b> |
  <a href="USER_GUIDE.tr.md">Türkçe</a> |
  <a href="USER_GUIDE.ru.md">Русский</a> |
  <a href="USER_GUIDE.es.md">Español</a>
</p>

# SwarmPilot Complete User Guide

This guide covers every operational mode, hardware workflow, and sensor module in **SwarmPilot**.

---

## 1. Map Navigation & Global Coordinates
- **Switch Map Layers (Top-Right):** Choose between `SAT` (Global Satellite), `DARK` (Dark Maritime/Tactical), `OSM` (OpenStreetMap), or `GRID`.
- **Jump Anywhere on Earth:** Enter any `Lat`, `Lon`, and `Zoom (Z12–Z17)` and click **`SET`**.
- **Zoom & Pan:** Use the mouse wheel or `+ / - / 1:1` buttons. Hold `Shift + Drag`, middle-click drag, or select the **`PAN`** tool to pan freely.

## 2. Flight Lifecycle, Battery & Airframe Control (`FLEET` Tab + Top Bar)
- **Takeoff & Land:** Click **`TAKEOFF`** (`ARM & TAKEOFF`) or **`LAND`** (`LAND ALL`) from the top avionics bar.
- **Emergency Controls:** **`RTL`** sends all active UAVs home; **`E-STOP`** immediately commands `HOLD` (multirotors hover; fixed-wing UAVs enter a safe loiter circle).
- **RF vs. Fiber-Optic (`RF` / `FIBER`):** Click the link tag on any UAV in the `FLEET` roster to toggle between RF and fiber-optic tethered operation (displays ground reel and 3D spool payout).
- **Multirotor vs. Fixed-Wing (`MR` / `FW`):** Click the airframe tag to switch a UAV to fixed-wing kinematics (minimum cruise speed, turn-rate limit, and 60% better battery endurance).
- **Low-Battery Auto-RTL & 24/7 Auto-Rejoin:** Click **`15%`** on any UAV to simulate low battery. It automatically enters `LOW_BATTERY_RTL`, lands at home, recharges (`CHARGING`), and automatically takes off (`TAKING_OFF`) to rejoin the mission when `Auto-Charge & Rejoin` is enabled in `PARAMS`.
- **Leader Failover:** Click **`DROP LDR`** (or `FLT` on the current leader) to verify instant automatic leader re-election.

## 3. Formations, NFZ Avoidance & Mission Routes (`MISSION` Tab)
- **Formations:** Select `V-Formation`, `Encircle`, `Circle`, `Grid`, `Sweep Line`, or `Boids Flock`.
- **No-Fly Zones (NFZ):** Select **`NFZ`** in the top-left toolbar and click anywhere to add a circular NFZ. **Right-click** any NFZ to delete it individually.
- **Multi-Waypoint Routes:** Select **`ROUTE`** and click sequential points (`WP1 -> WP2 -> WP3`) on the map. Export QGC-compatible mission JSON via **`EXPORT PLAN`**.

## 4. Wide-Area Scaling, Polygon Mapping & GeoJSON (`PARAMS` + `MISSION`)
- **Wide-Area Presets (`PARAMS`):** Switch between **`250m`**, **`1 km`**, and **`3 km`** arenas — geofence, comm range, max speed, fiber spool length, and DEM grid resolution scale automatically.
- **Rectangle or Polygon Zones:** Use **`ZONE`** (drag rectangle) or **`POLY`** (left-click vertices, right-click to finish and queue a polygon zone). Queued zones advance automatically once each zone reaches `98.5%` coverage.
- **Ground DEM Mapping & GeoJSON Export:** Run **`Area Mapping`** to build a live elevation & surface classification map (`water`, `coast`, `urban`, `vegetation`, `hotspot`). Click **`EXPORT GEOJSON`** to download a WGS84 `.geojson` file for QGIS or Google Earth.

## 5. Multi-Hop Mesh & Autonomous Relay UAVs (`PARAMS`)
- Set **`Autonomous Relay UAVs`** (`1–3`) to automatically position elevated relay UAVs between the GCS `(0,0)` and the active mission centroid.
- Enable **`Multi-Hop Mesh Reconnect Guard`** so any RF UAV that drops off the BFS multi-hop graph automatically pulls back to restore its link.

## 6. Active Radar, Acoustic + RF Detection & Self-Learning AI (`RADAR` Tab)
- **External Radar / AIS / ADS-B:** Enter a UDP port (default `14700`) and click **`CONNECT UDP`**, or stream to `/ws/radar` or `POST /api/radar/tracks`. Click **`SIM SWEEP`** to test 3 live targets, and switch to **`Multi-Target`** mode to split the fleet across all tracks simultaneously.
- **Wireless Acoustic + RF Sensor Network:**
  - Click **`SIM NODES`** to activate 4 wireless microphone+RF nodes that triangulate unidentified drones (including **RF-silent fiber-optic drones**) via DOA bearing rays.
  - Connect real edge nodes (Raspberry Pi / ESP32-S3) using `examples/edge_acoustic_node.py`.
- **Real Computer Microphone (`MIC LIVE`):** Click **`MIC LIVE`** to stream your real microphone's FFT spectrum directly into the classifier.
- **Online Self-Learning AI Classifier:**
  - Every captured acoustic+RF signature (BPF, harmonics, spectral centroid, RF band) is classified in real time against known profiles (`micro_quad_250g`, `fpv_5inch_freestyle`, `fpv_fiber_silent`, `commercial_camera_quad`, `heavy_lift_hexacopter`, `fixed_wing_pusher`).
  - **Teach New Drone Types:** Enter a label (e.g. `custom_fpv_7inch`) and click **`LEARN`** to immediately add/update that signature in persistent storage (`data/drone_signatures.json`). Enable **`Auto-learn unrecognized signatures`** for unsupervised novelty registration.

## 7. Drone Light Show & Black-Box Flight Recorder
- **Light Show (`MISSION`):** Select `Star`, `Heart`, `Crescent & Star`, `Spiral`, or use the **`DRAW`** tool to sketch any custom shape on the map.
- **Flight Recorder (Top Bar):** Click **`REC`** to log 5 Hz WGS84 telemetry and click **`CSV`** to download `swarmpilot_flight_log.csv`. Inspect live separation, formation error, and altitude layering profiles in the **`TELEM`** tab.
