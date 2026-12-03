<p align="center">
  <a href="../README.md">English</a> |
  <a href="README.tr.md">Türkçe</a> |
  <b>Русский</b> |
  <a href="README.es.md">Español</a>
</p>

# SwarmPilot

**SwarmPilot** — открытый движок автономного управления роем БПЛА и веб-станция наземного управления (GCS), написанные на Python и HTML5 Canvas.

Проект построен вокруг единой архитектуры: один и тот же код построения строя, обхода препятствий, картографирования местности и отказоустойчивости работает во встроенном кинематическом симуляторе без внешних зависимостей (`--backend sim`), через **MAVLink** с ArduPilot / PX4 SITL и реальными полётными контроллерами Pixhawk (`--backend mavlink`), а также через универсальный мост **JSON-over-UDP** (`--backend udp`) для кастомных дронов на ESP32, STM32, Betaflight/iNav, Crazyflie, Tello, ROS 2 и оптоволоконных Ethernet-БПЛА.

<p align="center">
  <img src="media/swarmpilot_demo.gif" alt="SwarmPilot Live Demo" width="900" />
</p>

| V-Формация и сопровождение | Многоцелевой радарный охват |
| :---: | :---: |
| ![V-Formation](media/01_v_formation_yalova.png) | ![Multi-Target Radar](media/02_multi_target_radar.png) |

| Картографирование местности (DEM) | Шоу дронов (Crescent & Star) |
| :---: | :---: |
| ![Area Ground Mapping](media/03_area_ground_mapping.png) | ![Light Show](media/04_light_show_crescent_star.png) |

<p align="center">
  <b>Акустическая + RF триангуляция и самообучаемый ИИ-классификатор БПЛА</b><br/>
  <img src="media/05_acoustic_rf_ai_detection.png" alt="Acoustic + RF AI Drone Detection" width="900" />
</p>

---

## Архитектура

```text
                Веб-GCS (HTML5 Canvas + 25 Гц WebSocket)
             Спутник/OSM карты • Зум/Панорама • Живые графики
                                    │
                     FastAPI REST + WebSocket сервер
                 SwarmRuntime • FlightRecorder • RadarUDPLink
                                    │
                           SwarmGuidanceEngine
        Формации • 2-Opt распределение • Многоцелевые подгруппы
        Обход NFZ по касательной • Boids • DEM-карта • Шоу • Failover
                 ┌──────────────────┼──────────────────┐
                 ▼                  ▼                  ▼
         SimFleetBackend    MavlinkFleetBackend  UniversalUDPBackend
        (2-40 RF и Fiber    (ArduPilot / PX4 /   (JSON-over-UDP для
         Симулятор)          Fiber-Eth MAVLink)   любых кастомных БПЛА)
```

---

## Возможности

### Управление роем и формациями
- **Шесть геометрий строя:** `V-Formation`, `Encircle` (круговое сопровождение), `Circle`, `Grid`, `Sweep Line` и децентрализованный `Boids`.
- **Перестроение без пересечения траекторий:** Назначение слотов минимизирует суммарный квадрат евклидова расстояния с оптимизацией 2-opt.
- **Многоцелевое разделение роя:** В режиме `Multi-Target` флот автоматически делится на равные подгруппы по всем активным трекам радара/сенсоров и перебалансируется при потере любого БПЛА.

### Безопасность, обход NFZ и отказоустойчивость
- **Обход бесполётных зон (NFZ) без зацикливания:** Целевые точки внутри NFZ проецируются за границу зоны; при приближении БПЛА фиксирует сторону обхода (гистерезис) и плавно скользит по касательной.
- **Разделение БПЛА и эшелонирование по высоте:** Квадратичное поле отталкивания удерживает дистанцию `min_separation`. Флаг `--altitude-layering` разводит дроны по высоте с шагом `+3 м` AGL.
- **Самовосстановление лидера (Failover):** При отказе, потере heartbeat или уходе лидера на RTL по низкому заряду автоматически назначается ближайший к цели исправный БПЛА с наибольшим зарядом.
- **Полётный цикл и контроль батареи:** `TAKEOFF`, `LAND`, `RTL`, `E-STOP (HOLD)`, телеметрия 6S LiPo (напряжение и `%`) и автоматический RTL по порогу заряда.

### Картографирование, маршруты и «чёрный ящик»
- **Кооперативное картографирование (DEM):** Разбивает выбранную пользователем зону на непересекающиеся полосы, строит карту высот и классов поверхности (`water`, `coast`, `urban`, `vegetation`, `hotspot`) и экспортирует WGS84 **GeoJSON** (`GET /api/mapping/export`) для QGIS / Google Earth.
- **Маршруты по точкам:** Последовательная расстановка `WP1 -> WP2 -> WP3` на карте с экспортом плана миссии в JSON (`GET /api/mission/export`).
- **Регистратор телеметрии:** Запись логов 5 Гц (WGS84, скорости, высота, батарея, длина оптоволокна) с выгрузкой в `.csv` (`GET /api/recorder/download`).

### Внешний радар, оптоволоконные БПЛА и шоу дронов
- **Приём данных радаров / AIS / ADS-B:** Неблокирующий UDP-слушатель (`POST /api/radar/connect`), WebSocket (`/ws/radar`) и REST (`/api/radar/tracks`) с опциональным автозахватом новых треков.
- **Оптоволоконные БПЛА:** Контроль 3D-длины размотки катушки, ограничение радиуса кабеля и префикс `fiber:` для MAVLink-over-Ethernet.
- **Полезная нагрузка AUX:** Стандартный `MAV_CMD_DO_SET_SERVO` (канал 9) и UDP-команды для гражданских модулей (`camera`, `spotlight`, `beacon`, `relay`).
- **Шоу дронов:** Встроенные RGB-паттерны (`Star`, `Heart`, `Crescent & Star`, `Spiral`) с автоподбором числа БПЛА в симуляторе и свободное рисование траектории на карте.

---

## Быстрый старт

```bash
git clone https://github.com/sayborok/swarmpilot.git
cd swarmpilot
python -m venv .venv
# Windows: .venv\Scripts\activate
# Linux/macOS: source .venv/bin/activate

pip install -e ".[dev]"
python -m swarmpilot --backend sim --uavs 12
```

Откройте **http://127.0.0.1:8000** в браузере.

## Документация (4 языка)

- **Полное руководство пользователя (все функции + Акустика/RF ИИ):** [English](USER_GUIDE.md) | [Türkçe](USER_GUIDE.tr.md) | [Русский](USER_GUIDE.ru.md) | [Español](USER_GUIDE.es.md)
- **Руководство по ArduPilot / PX4 SITL и реальным полётам:** [English](SITL_GUIDE.md) | [Türkçe](SITL_GUIDE.tr.md) | [Русский](SITL_GUIDE.ru.md) | [Español](SITL_GUIDE.es.md)
- **Универсальные протоколы БПЛА и внешних радаров:** [English](UNIVERSAL_ADAPTERS.md) | [Türkçe](UNIVERSAL_ADAPTERS.tr.md) | [Русский](UNIVERSAL_ADAPTERS.ru.md) | [Español](UNIVERSAL_ADAPTERS.es.md)

## Тесты

```bash
pytest -v
```

## Лицензия

MIT — [LICENSE](../LICENSE).
