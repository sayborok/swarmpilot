<p align="center">
  <a href="../README.md">English</a> |
  <a href="README.tr.md">Türkçe</a> |
  <a href="README.ru.md">Русский</a> |
  <b>Español</b>
</p>

# SwarmPilot

**SwarmPilot** es un motor abierto de guiado autónomo para enjambres de UAV y una Estación de Control Terrestre (GCS) web desarrollada en Python y HTML5 Canvas.

Está diseñado bajo una premisa directa: exactamente el mismo motor de guiado, evasión de colisiones, mapeo del terreno y tolerancia a fallos funciona en un simulador cinemático integrado sin dependencias externas (`--backend sim`), sobre **MAVLink** con ArduPilot / PX4 SITL y controladores reales Pixhawk (`--backend mavlink`), y mediante un puente universal **JSON-over-UDP** (`--backend udp`) para drones ESP32, STM32, Betaflight/iNav, Crazyflie, Tello, ROS 2 o drones con enlace Ethernet de fibra óptica.

<p align="center">
  <img src="media/swarmpilot_demo.gif" alt="SwarmPilot Live Demo" width="900" />
</p>

| Formación en V y seguimiento | Seguimiento multiobjetivo por radar |
| :---: | :---: |
| ![V-Formation](media/01_v_formation_yalova.png) | ![Multi-Target Radar](media/02_multi_target_radar.png) |

| Mapeo de terreno (DEM) | Show de drones (Crescent & Star) |
| :---: | :---: |
| ![Area Ground Mapping](media/03_area_ground_mapping.png) | ![Light Show](media/04_light_show_crescent_star.png) |

<p align="center">
  <b>Triangulación Acústica + RF y Clasificador IA Autoaprendible</b><br/>
  <img src="media/05_acoustic_rf_ai_detection.png" alt="Acoustic + RF AI Drone Detection" width="900" />
</p>

---

## Arquitectura

```text
               GCS Táctico Web (HTML5 Canvas + WebSocket 25 Hz)
           Mapa Global Satélite/OSM • Zoom/Pan • Gráficos en vivo
                                     │
                     Servidor FastAPI REST + WebSocket
                 SwarmRuntime • FlightRecorder • RadarUDPLink
                                     │
                            SwarmGuidanceEngine
        Formaciones • Asignación 2-Opt • Sub-enjambres Multiobjetivo
        Deslizamiento Tangencial NFZ • Boids • Mapeo DEM • Show • Failover
                  ┌──────────────────┼──────────────────┐
                  ▼                  ▼                  ▼
          SimFleetBackend    MavlinkFleetBackend  UniversalUDPBackend
         (Simulador RF y     (ArduPilot / PX4 /   (JSON-over-UDP para
          Fibra 2-40 UAV)     MAVLink Fibra-Eth)   cualquier dron)
```

---

## Funcionalidades

### Guiado de enjambre y control de formaciones
- **Seis geometrías de formación:** `V-Formation`, `Encircle` (órbita continua), `Circle`, `Grid`, `Sweep Line` y `Boids` descentralizado.
- **Transiciones sin cruces:** La asignación de posiciones minimiza la distancia euclidiana al cuadrado con refinamiento 2-opt para evitar cruces de trayectoria al cambiar de forma.
- **Sub-enjambres multiobjetivo:** En modo `Multi-Target`, la flota se reparte equitativamente entre todas las pistas activas de radar/sensores y se rebalancea automáticamente ante cualquier fallo.

### Evasión de colisiones, NFZ y seguridad (Failsafe)
- **Evasión de zonas restringidas (NFZ) sin bloqueos:** Los puntos dentro de una NFZ se proyectan fuera del límite; al aproximarse, cada UAV fija una dirección de rodeo (histéresis) y se desliza tangencialmente sin oscilar.
- **Separación y escalonamiento de altitud:** Campo repulsivo cuadrático para mantener `min_separation`. La opción `--altitude-layering` separa cada UAV en capas de `+3 m` AGL para pruebas reales seguras.
- **Reelección automática de líder (Failover):** Si el líder falla, pierde heartbeat o entra en RTL por batería baja, el UAV sano más cercano al objetivo con mejor batería asume el liderazgo al instante.
- **Ciclo de vuelo y batería:** `TAKEOFF`, `LAND`, `RTL`, `E-STOP (HOLD)`, telemetría LiPo 6S (voltaje y `%`) y RTL automático configurable por batería baja.

### Mapeo de terreno, rutas y caja negra
- **Mapeo cooperativo (DEM):** Divide cualquier zona dibujada en el mapa en franjas sin solapamiento, construye en vivo un mapa de elevación y superficie (`water`, `coast`, `urban`, `vegetation`, `hotspot`) y exporta **GeoJSON** WGS84 (`GET /api/mapping/export`) compatible con QGIS y Google Earth.
- **Planificador multi-waypoint:** Añade puntos secuenciales (`WP1 -> WP2 -> WP3`) en el mapa y exporta el plan en JSON (`GET /api/mission/export`).
- **Grabador de vuelo:** Registra telemetría a 5 Hz (WGS84, velocidad, altitud, batería y fibra) y descarga logs `.csv` (`GET /api/recorder/download`).

### Radar externo, drones de fibra óptica y show de luces
- **Ingesta activa de radar / AIS / ADS-B:** Receptor UDP no bloqueante (`POST /api/radar/connect`), WebSocket (`/ws/radar`) y REST (`/api/radar/tracks`) con seguimiento automático opcional.
- **Drones con fibra óptica:** Monitoreo 3D del cable desplegado desde el carrete terrestre, límite de alcance físico y prefijo `fiber:` para enlaces MAVLink-over-Ethernet.
- **Cargas útiles AUX:** Comandos estándar `MAV_CMD_DO_SET_SERVO` (canal 9) y UDP para módulos civiles (`camera`, `spotlight`, `beacon`, `relay`).
- **Show de luces con drones:** Figuras RGB integradas (`Star`, `Heart`, `Crescent & Star`, `Spiral`) con tamaño de flota automático en simulación y dibujo libre remuestreado por longitud de arco.

---

## Inicio rápido

```bash
git clone https://github.com/sayborok/swarmpilot.git
cd swarmpilot
python -m venv .venv
# Windows: .venv\Scripts\activate
# Linux/macOS: source .venv/bin/activate

pip install -e ".[dev]"
python -m swarmpilot --backend sim --uavs 12
```

Abre **http://127.0.0.1:8000** en tu navegador.

## Documentación (4 idiomas)

- **Guía Completa de Usuario (Todas las funciones + IA Acústica/RF):** [English](USER_GUIDE.md) | [Türkçe](USER_GUIDE.tr.md) | [Русский](USER_GUIDE.ru.md) | [Español](USER_GUIDE.es.md)
- **Guía de ArduPilot / PX4 SITL y vuelos reales:** [English](SITL_GUIDE.md) | [Türkçe](SITL_GUIDE.tr.md) | [Русский](SITL_GUIDE.ru.md) | [Español](SITL_GUIDE.es.md)
- **Protocolos universales de drones y radar externo:** [English](UNIVERSAL_ADAPTERS.md) | [Türkçe](UNIVERSAL_ADAPTERS.tr.md) | [Русский](UNIVERSAL_ADAPTERS.ru.md) | [Español](UNIVERSAL_ADAPTERS.es.md)

## Pruebas

```bash
pytest -v
```

## Licencia

MIT — [LICENSE](../LICENSE).
