<p align="center">
  <a href="UNIVERSAL_ADAPTERS.md">English</a> | <a href="UNIVERSAL_ADAPTERS.tr.md">Türkçe</a> | <a href="UNIVERSAL_ADAPTERS.ru.md">Русский</a> | <b>Español</b>
</p>

# Guía de Adaptadores Universales de Drones y Radar Externo

SwarmPilot es agnóstico al hardware y a los sensores. Cualquier plataforma UAV (RF o fibra óptica) y cualquier radar / AIS / ADS-B externo se integra mediante protocolos abiertos.

## 1. Adaptadores Universales de Drones
- `--backend sim`: Simulador integrado RF + Fibra (2–40 UAV).
- `--backend mavlink`: ArduPilot, PX4, Pixhawk y MAVLink sobre Ethernet de fibra (`fiber:udp:192.168.1.20:14550`).
- `--backend udp --udp-port 14600`: Puente **JSON-over-UDP** (ESP32, STM32, Betaflight/iNav, Tello, Crazyflie, ROS 2).

**Dron → SwarmPilot (telemetría, 10–25 Hz):**
```json
{"id": "UAV-01", "x": 12.4, "y": -8.2, "z": 20.0, "vx": 1.5, "vy": 0.4, "yaw": 0.35, "battery_pct": 88, "voltage": 24.5, "link_type": "fiber", "reply_port": 15001}
```

**SwarmPilot → Dron (comandos de guiado y AUX, 25 Hz):**
```json
{"type": "vel", "vx": 3.2, "vy": -1.1, "vz": 0.0, "yaw": 0.25, "led": "#fbbf24"}
{"type": "payload", "payload_type": "spotlight", "active": true}
```

## 2. Ingesta de Radar Externo / AIS / ADS-B
- **Receptor UDP en vivo:** Pestaña `RADAR` → puerto `14700` → `CONNECT UDP` (o `POST /api/radar/connect`).
- **WebSocket:** `ws://127.0.0.1:8000/ws/radar`
- **REST:** `POST /api/radar/tracks` y selección de objetivo `POST /api/radar/select/{track_id}`.
