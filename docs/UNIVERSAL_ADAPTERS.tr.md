<p align="center">
  <a href="UNIVERSAL_ADAPTERS.md">English</a> | <b>Türkçe</b> | <a href="UNIVERSAL_ADAPTERS.ru.md">Русский</a> | <a href="UNIVERSAL_ADAPTERS.es.md">Español</a>
</p>

# Evrensel Drone ve Harici Radar Entegrasyon Rehberi

SwarmPilot donanımdan ve sensörden bağımsız çalışır. RF veya fiber-optik herhangi bir drone platformu ve herhangi bir harici radar / AIS / ADS-B sensörü standart açık protokollerle bağlanabilir.

## 1. Evrensel Drone Adaptörleri
- `--backend sim`: Karma RF + Fiber dahili simülatör (2–40 İHA).
- `--backend mavlink`: ArduPilot, PX4, Pixhawk ve Fiber-Ethernet MAVLink (`fiber:udp:192.168.1.20:14550`).
- `--backend udp --udp-port 14600`: Protokol bağımsız **JSON-over-UDP** köprüsü (ESP32, STM32, Betaflight/iNav, Tello, Crazyflie, ROS 2).

**Drone → SwarmPilot (Telemetri, 10–25 Hz):**
```json
{"id": "UAV-01", "x": 12.4, "y": -8.2, "z": 20.0, "vx": 1.5, "vy": 0.4, "yaw": 0.35, "battery_pct": 88, "voltage": 24.5, "link_type": "fiber", "reply_port": 15001}
```

**SwarmPilot → Drone (Yönlendirme & AUX Komutları, 25 Hz):**
```json
{"type": "vel", "vx": 3.2, "vy": -1.1, "vz": 0.0, "yaw": 0.25, "led": "#fbbf24"}
{"type": "payload", "payload_type": "spotlight", "active": true}
```

## 2. Harici Radar / AIS / ADS-B İz Aktarımı
- **Canlı UDP Dinleyici:** Web GCS'de `RADAR` sekmesinden port (varsayılan `14700`) girip `CONNECT UDP` basın veya `POST /api/radar/connect` çağırın.
- **WebSocket:** `ws://127.0.0.1:8000/ws/radar`
- **REST:** `POST /api/radar/tracks` ve takip kilidi için `POST /api/radar/select/{track_id}`.
