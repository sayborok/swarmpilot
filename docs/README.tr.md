<p align="center">
  <a href="../README.md">English</a> |
  <b>Türkçe</b> |
  <a href="README.ru.md">Русский</a> |
  <a href="README.es.md">Español</a>
</p>

# SwarmPilot

**SwarmPilot**, Python ve HTML5 Canvas ile geliştirilmiş açık kaynaklı bir çoklu-İHA sürü yönlendirme motoru ve tarayıcı tabanlı Yer Kontrol İstasyonudur (GCS).

Tek bir temel prensip üzerine kuruldu: aynı sürü yönlendirme, çarpışma önleme, yer haritalama ve hata toleransı kodu; hiçbir harici kurulum gerektirmeyen dahili kinematik simülatörde (`--backend sim`), **MAVLink** üzerinden ArduPilot / PX4 SITL ve gerçek Pixhawk uçuş kontrolcülerinde (`--backend mavlink`) ve protokol bağımsız **JSON-over-UDP** köprüsüyle (`--backend udp`) özel ESP32, STM32, Betaflight/iNav, Crazyflie, Tello, ROS 2 veya fiber-Ethernet dronlarda birebir çalışır.

<p align="center">
  <img src="media/swarmpilot_demo.gif" alt="SwarmPilot Canlı Demo" width="900" />
</p>

| V-Formasyonu & Hedef Takibi | Çoklu Hedef Radar Çevreleme |
| :---: | :---: |
| ![V-Formation](media/01_v_formation_yalova.png) | ![Multi-Target Radar](media/02_multi_target_radar.png) |

| Alan Tarama & Yer Haritalama (DEM) | Gösteri Uçuşu (Crescent & Star) |
| :---: | :---: |
| ![Area Ground Mapping](media/03_area_ground_mapping.png) | ![Light Show](media/04_light_show_crescent_star.png) |

<p align="center">
  <b>Akustik + Pasif RF Üçgenleme &amp; Öz-Öğrenen AI Drone Sınıflandırıcı</b><br/>
  <img src="media/05_acoustic_rf_ai_detection.png" alt="Akustik + RF AI Drone Tespiti" width="900" />
</p>

---

## Mimari

```text
                Web Taktik GCS (HTML5 Canvas + 25 Hz WebSocket)
                Küresel Uydu/OSM Harita • Zoom/Pan • Canlı Grafikler
                                      │
                       FastAPI REST + WebSocket Sunucusu
                   SwarmRuntime • FlightRecorder • RadarUDPLink
                                      │
                             SwarmGuidanceEngine
         Formasyonlar • 2-Opt Slot Atama • Çoklu Hedef Alt-Sürüleri
         NFZ Teğet Geçiş • Boids • DEM Haritalama • Gösteri • Failover
                   ┌──────────────────┼──────────────────┐
                   ▼                  ▼                  ▼
           SimFleetBackend    MavlinkFleetBackend  UniversalUDPBackend
          (2-40 RF & Fiber    (ArduPilot / PX4 /   (Her türlü özel İHA
           Dahili Simülatör)   Fiber-Eth MAVLink)   için JSON-over-UDP)
```

---

## Neler Yapabiliyor?

### Sürü Yönlendirme & Formasyon Kontrolü
- **Altı formasyon geometrisi:** `V-Formation`, `Encircle` (sürekli yörünge), `Circle`, `Grid`, `Sweep Line` ve merkeziyetsiz `Boids`.
- **Kesişimsiz geçişler:** Slot ataması, 2-opt optimizasyonu ile toplam Öklid mesafesini en aza indirerek formasyon değiştirirken İHA rotalarının kesişmesini engeller.
- **Çoklu hedef alt-sürü bölünmesi:** `Multi-Target` modunda filo tüm aktif radar/sensör hedeflerine eşit bölünür ve her hedefi eşzamanlı çevreler; bir İHA devre dışı kalırsa gruplar otomatik dengelenir.

### Çarpışma, NFZ ve Güvenlik (Failsafe) Mühendisliği
- **Kilitlenmesiz Yasaklı Bölge (NFZ) kaçınması:** NFZ içine düşen slotlar güvenli dış sınıra ötelenir; yaklaşan İHA'lar geçiş yönünü (sol/sağ histerezis) kilitleyip duvara takılmadan çember etrafından teğetsel kayarak geçer.
- **İHA arası ayrım & irtifa katmanlaması:** Karesel itici alan İHA'ları `min_separation` dışında tutar. `--altitude-layering` seçeneği gerçek uçuş güvenliği için her İHA'yı `+3m` farklı irtifa katmanında uçurur.
- **Kendini iyileştiren lider devri (Failover):** Lider arızalandığında, bağlantısı koptuğunda veya düşük pil RTL'ye geçtiğinde hedefe en yakın ve bataryası en sağlıklı İHA otomatik lider seçilir.
- **Uçuş yaşam döngüsü & pil yönetimi:** `TAKEOFF`, `LAND`, `RTL`, `E-STOP (HOLD)`, 6S LiPo voltaj/yüzde telemetrisi ve ayarlanabilir düşük pil otomatik RTL.

### Yer Haritalama, Rota Planlama & Uçuş Kara Kutusu
- **Kooperatif yer haritalama (DEM):** Haritada çizilen özel bölgeyi çakışmayan şeritlere böler, canlı yükselti ve yüzey sınıflandırma haritası (`water`, `coast`, `urban`, `vegetation`, `hotspot`) çıkarır ve QGIS / Google Earth uyumlu WGS84 **GeoJSON** (`GET /api/mapping/export`) olarak indirir.
- **Çoklu waypoint görev planlayıcı:** Haritada sırayla `WP1 -> WP2 -> WP3` noktaları ekleyip QGC uyumlu JSON görev planı (`GET /api/mission/export`) dışa aktarır.
- **Uçuş kara kutusu:** 5 Hz WGS84 konum, hız, irtifa, pil ve fiber makara verilerini `.csv` olarak kaydedip indirir (`GET /api/recorder/download`).

### Harici Radar, Fiber-Optik İHA ve Gösteri Uçuşu
- **Aktif radar / AIS / ADS-B akışı:** UDP dinleyici (`POST /api/radar/connect`), WebSocket (`/ws/radar`) ve REST (`/api/radar/tracks`) üzerinden canlı hedef izi alma ve isteğe bağlı otomatik takip.
- **Fiber-optik kablolu İHA'lar:** Yer makarasından 3B kablo uzunluğu takibi, makara sınırı koruması ve gerçek fiber-Ethernet MAVLink için `fiber:` ön eki desteği.
- **Yardımcı faydalı yük (AUX):** Sivil modüller (`camera`, `spotlight`, `beacon`, `relay`) için standart `MAV_CMD_DO_SET_SERVO` (kanal 9) ve UDP komutları.
- **Drone ışık gösterisi:** Hazır RGB LED desenleri (`Star`, `Heart`, `Crescent & Star`, `Spiral`), şekle göre otomatik filo boyutu ve haritada serbest çizilen yolun yay uzunluğuna göre tüm İHA'lara eşit dağıtımı.

---

## Hızlı Başlangıç

```bash
git clone https://github.com/sayborok/swarmpilot.git
cd swarmpilot
python -m venv .venv
# Windows:
.venv\Scripts\activate
# Linux / macOS:
# source .venv/bin/activate

pip install -e ".[dev]"
python -m swarmpilot --backend sim --uavs 12
```

Tarayıcıda **http://127.0.0.1:8000** adresini açın.

## Dokümantasyon (4 Dil)

- **Kapsamlı Kullanım Kılavuzu (Tüm Özellikler + Akustik/RF AI):** [English](USER_GUIDE.md) | [Türkçe](USER_GUIDE.tr.md) | [Русский](USER_GUIDE.ru.md) | [Español](USER_GUIDE.es.md)
- **ArduPilot / PX4 SITL & Gerçek Uçuş Rehberi:** [English](SITL_GUIDE.md) | [Türkçe](SITL_GUIDE.tr.md) | [Русский](SITL_GUIDE.ru.md) | [Español](SITL_GUIDE.es.md)
- **Evrensel Drone & Harici Radar Protokolleri:** [English](UNIVERSAL_ADAPTERS.md) | [Türkçe](UNIVERSAL_ADAPTERS.tr.md) | [Русский](UNIVERSAL_ADAPTERS.ru.md) | [Español](UNIVERSAL_ADAPTERS.es.md)

## Testler

```bash
pytest -v
```

## Lisans

MIT Lisansı — [LICENSE](../LICENSE).
