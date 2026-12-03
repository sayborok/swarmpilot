<p align="center">
  <a href="SITL_GUIDE.md">English</a> | <b>Türkçe</b> | <a href="SITL_GUIDE.ru.md">Русский</a> | <a href="SITL_GUIDE.es.md">Español</a>
</p>

# ArduPilot & PX4 Çoklu-İHA SITL ve Gerçek Uçuş Rehberi

Bu rehber, **SwarmPilot** yazılımını gerçek **ArduPilot** veya **PX4** uçuş kontrolcü yazılımıyla — önce bilgisayarınızda çoklu **SITL**, ardından gerçek MAVLink İHA'larda — nasıl çalıştıracağınızı anlatır.

## 1. MAVLink Desteğini Kurun
```bash
pip install -e ".[mavlink]"
```

## 2. Çoklu ArduPilot SITL Başlatma (3 İHA Örneği)
Her İHA ayrı bir SITL örneği (`-I0`, `-I1`, `-I2`), benzersiz `SYSID_THISMAV` ve kendi UDP portuyla başlar:

```bash
# Terminal 1 — UAV-01 (SysID 1, UDP 14550)
sim_vehicle.py -v ArduCopter -I0 --sysid 1 --custom-location=40.6589,29.2696,10,0 --out=udp:127.0.0.1:14550 --out=udp:127.0.0.1:14560

# Terminal 2 — UAV-02 (SysID 2, UDP 14551)
sim_vehicle.py -v ArduCopter -I1 --sysid 2 --custom-location=40.6591,29.2696,10,0 --out=udp:127.0.0.1:14551 --out=udp:127.0.0.1:14560

# Terminal 3 — UAV-03 (SysID 3, UDP 14552)
sim_vehicle.py -v ArduCopter -I2 --sysid 3 --custom-location=40.6593,29.2696,10,0 --out=udp:127.0.0.1:14552 --out=udp:127.0.0.1:14560
```

Her MAVProxy terminalinde:
```text
mode GUIDED
arm throttle
takeoff 20
```

Ardından SwarmPilot'ı MAVLink modunda başlatın (fiber kablolu İHA için `fiber:` ön ekini ekleyin):
```bash
python -m swarmpilot \
  --backend mavlink \
  --vehicles udp:127.0.0.1:14550,udp:127.0.0.1:14551,fiber:udp:127.0.0.1:14552 \
  --altitude-layering
```

## 3. Saha Uçuşu Güvenlik Kontrol Listesi
1. Her uçuş kontrolcüsünde benzersiz `SYSID_THISMAV` (`1, 2, 3...`) tanımlayın.
2. İlk gerçek uçuşlarda mutlaka `--altitude-layering` (+3m irtifa ayrımı) kullanın.
3. Kumandada (RC) tek anahtarla `LOITER` / `RTL` geçişini doğrulayın.
4. Pervanesiz masaüstü testinde GCS bağlantısını kesip heartbeat failsafe (`RTL`) davranışını doğrulayın.
5. RTK GPS yoksa `Min Separation >= 8m`, `Spacing >= 14m` tutun.
