<p align="center">
  <a href="USER_GUIDE.md">English</a> |
  <a href="USER_GUIDE.tr.md">Türkçe</a> |
  <a href="USER_GUIDE.ru.md">Русский</a> |
  <b>Español</b>
</p>

# Guía Completa de Usuario de SwarmPilot

Esta guía explica paso a paso todos los modos de misión, control de flota, sensores y el clasificador de IA autoaprendible de **SwarmPilot**.

---

## 1. Navegación en Mapa y Coordenadas Globales
- **Capas de mapa (arriba a la derecha):** `SAT` (Satélite), `DARK` (Oscuro táctico), `OSM` (OpenStreetMap) o `GRID`.
- **Ir a cualquier punto del mundo:** Introduce `Lat`, `Lon` y `Z12–Z17` y pulsa **`SET`**.
- **Zoom y Pan:** Rueda del ratón o `+ / - / 1:1`; usa `Shift + Arrastrar`, botón central o la herramienta **`PAN`**.

## 2. Despegue/Aterrizaje, Batería y Tipo de Aeronave (`FLEET` + Barra Superior)
- **Ciclo de vuelo:** **`TAKEOFF`**, **`LAND`**, **`RTL`** y **`E-STOP`** (`HOLD`; los drones de ala fija pasan a órbita de espera).
- **RF ↔ Fibra Óptica (`RF` / `FIBER`):** Pulsa la etiqueta de enlace en la lista de flota para alternar a fibra óptica con monitoreo 3D de cable.
- **Multirrotor ↔ Ala Fija (`MR` / `FW`):** Cambia la cinemática a ala fija (velocidad mínima de crucero, límite de giro y 60% mayor autonomía).
- **Auto-RTL y Auto-Rejoin 24/7:** Pulsa **`15%`** para probar batería baja; el UAV regresa, aterriza, se recarga (`CHARGING`) y despega automáticamente para reincorporarse si `Auto-Charge & Rejoin` está activo.
- **Failover de líder:** Pulsa **`DROP LDR`** para verificar la reelección automática inmediata.

## 3. Formaciones, NFZ y Rutas Multi-Waypoint (`MISSION`)
- **Formaciones:** `V-Formation`, `Encircle`, `Circle`, `Grid`, `Sweep Line` y `Boids Flock`.
- **Zonas NFZ:** Selecciona **`NFZ`** y haz clic para crear una zona restringida; **clic derecho** sobre una NFZ la elimina.
- **Rutas:** Usa **`ROUTE`** para añadir `WP1 -> WP2 -> WP3` y **`EXPORT PLAN`** para descargar el JSON.

## 4. Escala Amplia (1–3 km), Polígonos y GeoJSON (`PARAMS` + `MISSION`)
- **Escala operativa (`PARAMS`):** Alterna entre **`250m`**, **`1 km`** y **`3 km`** — escala automáticamente geofence, alcance de radio, velocidad, fibra y resolución DEM (`16x16 / 24x24 / 32x32`).
- **Polígonos y cola de zonas:** Usa **`ZONE`** (rectángulo) o **`POLY`** (clic izquierdo para vértices, clic derecho para cerrar y encolar).
- **Mapeo DEM y GeoJSON:** En **`Area Mapping`** se construye el mapa de elevación y superficie; **`EXPORT GEOJSON`** descarga el archivo WGS84 para QGIS / Google Earth.

## 5. Malla Multi-Salto y Drones Repetidores Autónomos (`PARAMS`)
- Configura **`Autonomous Relay UAVs` (`1–3`)** para posicionar repetidores a mayor altitud entre la GCS `(0,0)` y el enjambre.
- Activa **`Multi-Hop Mesh Reconnect Guard`** para que los UAV RF fuera de alcance regresen automáticamente a recuperar enlace.

## 6. Radar Activo, Detección Acústica + RF e IA Autoaprendible (`RADAR`)
- **Radar / AIS / ADS-B:** Introduce puerto UDP (`14700`) → **`CONNECT UDP`**, o envía pistas a `/ws/radar` / `POST /api/radar/tracks`. Usa **`Multi-Target`** para dividir la flota entre todos los objetivos.
- **Red inalámbrica Acústica + RF:**
  - **`SIM NODES`** activa 4 nodos inalámbricos de micrófono+RF que triangulan drones no identificados (incluyendo **drones de fibra silenciosos en RF**) mediante rayos DOA.
  - Conecta nodos reales (Raspberry Pi / ESP32-S3) con `examples/edge_acoustic_node.py`.
- **Micrófono real (`MIC LIVE`):** Captura el micrófono del navegador (Web Audio API) y clasifica en vivo el espectro FFT.
- **Clasificador IA Online:**
  - Identifica tipos de drones por BPF, armónicos y banda RF.
  - Escribe un nombre y pulsa **`LEARN`** para enseñarle una nueva firma (guardada en `data/drone_signatures.json`), o activa **`Auto-learn unrecognized signatures`**.

## 7. Show de Luces y Caja Negra
- **Show de drones (`MISSION`):** Patrones integrados (`Star`, `Heart`, `Crescent & Star`, `Spiral`) o dibujo libre con **`DRAW`**.
- **Grabador y Telemetría:** Pulsa **`REC`** para grabar a 5 Hz y **`CSV`** para descargar `swarmpilot_flight_log.csv`. Consulta los gráficos en vivo en la pestaña **`TELEM`**.
