# ArduPilot & PX4 Multi-UAV SITL / Real Hardware Guide

This guide explains how to run **SwarmPilot** with real **ArduPilot** or **PX4** flight controller firmware — first in **Multi-Vehicle SITL (Software-In-The-Loop)** on your computer, and then on **real MAVLink UAVs**.

---

## 1. Install MAVLink Support in SwarmPilot

```bash
pip install -e ".[mavlink]"
```

---

## 2. Multi-Vehicle ArduPilot SITL (3 UAVs Example)

Each simulated quadcopter runs as its own SITL instance (`-I0`, `-I1`, `-I2`) with a unique MAVLink System ID (`SYSID_THISMAV`) and its own UDP telemetry output port.

### Terminal 1 — UAV-01 (SysID 1, UDP 14550)
```bash
sim_vehicle.py -v ArduCopter -I0 --sysid 1 \
  --custom-location=39.9255,32.8663,850,0 \
  --out=udp:127.0.0.1:14550 \
  --out=udp:127.0.0.1:14560
```

### Terminal 2 — UAV-02 (SysID 2, UDP 14551)
```bash
sim_vehicle.py -v ArduCopter -I1 --sysid 2 \
  --custom-location=39.9257,32.8663,850,0 \
  --out=udp:127.0.0.1:14551 \
  --out=udp:127.0.0.1:14560
```

### Terminal 3 — UAV-03 (SysID 3, UDP 14552)
```bash
sim_vehicle.py -v ArduCopter -I2 --sysid 3 \
  --custom-location=39.9259,32.8663,850,0 \
  --out=udp:127.0.0.1:14552 \
  --out=udp:127.0.0.1:14560
```

> **Tip:** The second `--out=udp:127.0.0.1:14560` lets you simultaneously watch all 3 vehicles in **QGroundControl** or **Mission Planner** while SwarmPilot controls them!

### Arm & Takeoff Each SITL Vehicle (in MAVProxy)
In each MAVProxy terminal:
```text
mode GUIDED
arm throttle
takeoff 20
```

### Terminal 4 — Start SwarmPilot in MAVLink Mode
```bash
python -m swarmpilot \
  --backend mavlink \
  --vehicles udp:127.0.0.1:14550,udp:127.0.0.1:14551,udp:127.0.0.1:14552 \
  --altitude-layering
```
Open **http://127.0.0.1:8000**, select **Esri Satellite** or **OpenStreetMap**, and command formations, waypoints, or area search live!

---

## 3. PX4 SITL Notes

For PX4 (`PX4-Autopilot`), launch multiple Gazebo/jMAVSim instances on separate MAVLink UDP ports (`14540`, `14541`, `14542`):
```bash
python -m swarmpilot \
  --backend mavlink \
  --vehicles udp:127.0.0.1:14540,udp:127.0.0.1:14541,udp:127.0.0.1:14542 \
  --altitude-layering
```
> **Note:** PX4 requires a continuous velocity setpoint stream (`>= 2 Hz`) before switching into `OFFBOARD` mode. SwarmPilot streams at `25 Hz` automatically.

---

## 4. Real UAV Field Flight Safety Checklist

Before flying real multi-rotor UAVs with SwarmPilot:

1. **Unique System IDs:** Set `SYSID_THISMAV` (`1, 2, 3...`) on every Pixhawk/Cube flight controller.
2. **Altitude Layering (Strongly Recommended):** Always launch with `--altitude-layering` during early field tests so each UAV flies in its own vertical corridor (e.g., 15m, 18m, 21m) to eliminate mid-air collision risk.
3. **Hardware RC Override:** Verify every safety pilot can flip a physical RC switch to `LOITER` or `RTL` at any instant.
4. **Failsafe Verification (Props Off):** Test GCS disconnect / heartbeat loss on the bench with propellers removed and confirm every flight controller triggers `RTL` or `LAND`.
5. **GPS Accuracy:** Standard GPS has ±1.5–2 m horizontal drift — set `Min Separation >= 8m` and `Spacing >= 14m` unless using **RTK GPS** or indoor **UWB/Motion Capture**.
6. **Emergency Stop:** Keep the red **E-STOP** button in the Web GCS accessible to immediately zero all commanded velocities (`HOLD`).
