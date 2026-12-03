<p align="center">
  <a href="UNIVERSAL_ADAPTERS.md">English</a> | <a href="UNIVERSAL_ADAPTERS.tr.md">Türkçe</a> | <b>Русский</b> | <a href="UNIVERSAL_ADAPTERS.es.md">Español</a>
</p>

# Универсальные адаптеры БПЛА и интеграция внешних радаров

SwarmPilot не привязан к конкретному оборудованию или сенсору. Любая платформа (RF или оптоволокно) и любой радар / AIS / ADS-B подключаются через открытые протоколы.

## 1. Универсальные адаптеры БПЛА
- `--backend sim`: Встроенный симулятор RF + Fiber (2–40 БПЛА).
- `--backend mavlink`: ArduPilot, PX4, Pixhawk и MAVLink по оптоволоконному Ethernet (`fiber:udp:192.168.1.20:14550`).
- `--backend udp --udp-port 14600`: Универсальный мост **JSON-over-UDP** (ESP32, STM32, Betaflight/iNav, Tello, Crazyflie, ROS 2).

**БПЛА → SwarmPilot (телеметрия, 10–25 Гц):**
```json
{"id": "UAV-01", "x": 12.4, "y": -8.2, "z": 20.0, "vx": 1.5, "vy": 0.4, "yaw": 0.35, "battery_pct": 88, "voltage": 24.5, "link_type": "fiber", "reply_port": 15001}
```

**SwarmPilot → БПЛА (команды управления и AUX, 25 Гц):**
```json
{"type": "vel", "vx": 3.2, "vy": -1.1, "vz": 0.0, "yaw": 0.25, "led": "#fbbf24"}
{"type": "payload", "payload_type": "spotlight", "active": true}
```

## 2. Подключение внешних радаров / AIS / ADS-B
- **UDP-слушатель:** Вкладка `RADAR` → порт `14700` → `CONNECT UDP` (или `POST /api/radar/connect`).
- **WebSocket:** `ws://127.0.0.1:8000/ws/radar`
- **REST:** `POST /api/radar/tracks` и выбор цели `POST /api/radar/select/{track_id}`.
