<p align="center">
  <a href="SITL_GUIDE.md">English</a> | <a href="SITL_GUIDE.tr.md">Türkçe</a> | <b>Русский</b> | <a href="SITL_GUIDE.es.md">Español</a>
</p>

# Руководство по запуску ArduPilot / PX4 SITL и реальных БПЛА

Как подключить **SwarmPilot** к реальным прошивкам **ArduPilot** или **PX4** — сначала в многоагентном SITL, затем на реальных дронах по MAVLink.

## 1. Установка MAVLink-адаптера
```bash
pip install -e ".[mavlink]"
```

## 2. Запуск нескольких ArduPilot SITL (3 БПЛА)
```bash
# Терминал 1 — UAV-01 (SysID 1, UDP 14550)
sim_vehicle.py -v ArduCopter -I0 --sysid 1 --custom-location=40.6589,29.2696,10,0 --out=udp:127.0.0.1:14550 --out=udp:127.0.0.1:14560

# Терминал 2 — UAV-02 (SysID 2, UDP 14551)
sim_vehicle.py -v ArduCopter -I1 --sysid 2 --custom-location=40.6591,29.2696,10,0 --out=udp:127.0.0.1:14551 --out=udp:127.0.0.1:14560

# Терминал 3 — UAV-03 (SysID 3, UDP 14552)
sim_vehicle.py -v ArduCopter -I2 --sysid 3 --custom-location=40.6593,29.2696,10,0 --out=udp:127.0.0.1:14552 --out=udp:127.0.0.1:14560
```

В каждом терминале MAVProxy:
```text
mode GUIDED
arm throttle
takeoff 20
```

Запуск SwarmPilot (добавьте префикс `fiber:` для оптоволоконного БПЛА):
```bash
python -m swarmpilot \
  --backend mavlink \
  --vehicles udp:127.0.0.1:14550,udp:127.0.0.1:14551,fiber:udp:127.0.0.1:14552 \
  --altitude-layering
```

## 3. Чек-лист безопасности для реальных полётов
1. Назначьте уникальный `SYSID_THISMAV` (`1, 2, 3...`) каждому полётному контроллеру.
2. Используйте `--altitude-layering` (+3 м между бортами) на первых испытаниях.
3. Проверьте мгновенный перехват управления с пульта RC (`LOITER` / `RTL`).
4. Проверьте срабатывание failsafe при потере heartbeat со снятыми пропеллерами.
5. Без RTK GPS держите `Min Separation >= 8 м` и `Spacing >= 14 м`.
