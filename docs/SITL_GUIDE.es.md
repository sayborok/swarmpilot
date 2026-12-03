<p align="center">
  <a href="SITL_GUIDE.md">English</a> | <a href="SITL_GUIDE.tr.md">Türkçe</a> | <a href="SITL_GUIDE.ru.md">Русский</a> | <b>Español</b>
</p>

# Guía de ArduPilot / PX4 SITL y Vuelos Reales

Esta guía explica cómo ejecutar **SwarmPilot** con firmware real de **ArduPilot** o **PX4**, primero en **SITL multi-vehículo** y luego en drones MAVLink reales.

## 1. Instalar soporte MAVLink
```bash
pip install -e ".[mavlink]"
```

## 2. ArduPilot SITL Multi-Vehículo (3 UAV)
```bash
# Terminal 1 — UAV-01 (SysID 1, UDP 14550)
sim_vehicle.py -v ArduCopter -I0 --sysid 1 --custom-location=40.6589,29.2696,10,0 --out=udp:127.0.0.1:14550 --out=udp:127.0.0.1:14560

# Terminal 2 — UAV-02 (SysID 2, UDP 14551)
sim_vehicle.py -v ArduCopter -I1 --sysid 2 --custom-location=40.6591,29.2696,10,0 --out=udp:127.0.0.1:14551 --out=udp:127.0.0.1:14560

# Terminal 3 — UAV-03 (SysID 3, UDP 14552)
sim_vehicle.py -v ArduCopter -I2 --sysid 3 --custom-location=40.6593,29.2696,10,0 --out=udp:127.0.0.1:14552 --out=udp:127.0.0.1:14560
```

En cada terminal MAVProxy:
```text
mode GUIDED
arm throttle
takeoff 20
```

Ejecuta SwarmPilot (usa el prefijo `fiber:` para drones con enlace de fibra óptica):
```bash
python -m swarmpilot \
  --backend mavlink \
  --vehicles udp:127.0.0.1:14550,udp:127.0.0.1:14551,fiber:udp:127.0.0.1:14552 \
  --altitude-layering
```

## 3. Lista de seguridad para vuelos en campo
1. Configura un `SYSID_THISMAV` único (`1, 2, 3...`) en cada controlador.
2. Activa siempre `--altitude-layering` (+3 m por UAV) en pruebas iniciales.
3. Verifica la toma de control manual por radio RC (`LOITER` / `RTL`).
4. Prueba el failsafe de pérdida de heartbeat en banco sin hélices.
5. Sin RTK GPS, mantén `Min Separation >= 8 m` y `Spacing >= 14 m`.
