<p align="center">
  <a href="USER_GUIDE.md">English</a> |
  <b>Türkçe</b> |
  <a href="USER_GUIDE.ru.md">Русский</a> |
  <a href="USER_GUIDE.es.md">Español</a>
</p>

# SwarmPilot Kapsamlı Kullanım Kılavuzu

Bu kılavuz, **SwarmPilot** içindeki tüm görev modlarını, donanım bağlantılarını ve sensör/AI modüllerini adım adım açıklar.

---

## 1. Harita Kontrolü ve Küresel Koordinatlar
- **Harita Katmanı (Sağ Üst):** `SAT` (Uydu), `DARK` (Koyu Taktik), `OSM` (OpenStreetMap) veya `GRID` seçin.
- **Dünyada İstediğin Koordinata Git:** `Lat`, `Lon` ve `Z12–Z17` girip **`SET`** butonuna basın.
- **Zoom & Pan:** Fare tekerleği veya `+ / - / 1:1` ile yakınlaştırın; `Shift + Sürükle`, orta tuş veya **`PAN`** aracıyla haritada gezinin.

## 2. Kalkış/İniş, Pil ve Gövde Kontrolü (`FLEET` Sekmesi + Üst Bar)
- **Kalkış & İniş:** Üst bardan **`TAKEOFF`** veya **`LAND`** verin.
- **Acil Komutlar:** **`RTL`** tüm filoyu eve döndürür; **`E-STOP`** anında `HOLD` yapar (multirotor havada asılı kalır, sabit kanat güvenli daire uçuşuna geçer).
- **RF ↔ Fiber-Optik (`RF` / `FIBER`):** `FLEET` listesinde herhangi bir İHA'nın link etiketine tıklayarak fiber kablolu moda geçirebilirsiniz (yer makarası ve 3B kablo uzunluğu canlı izlenir).
- **Multirotor ↔ Sabit Kanat (`MR` / `FW`):** İHA'yı sabit kanat kinematiğine geçirir (minimum seyir hızı, dönüş yarıçapı kısıtı ve `%60` daha uzun batarya ömrü).
- **Düşük Pil RTL & 7/24 Auto-Rejoin:** Herhangi bir İHA'da **`15%`** butonuna basarak düşük pil test edin; İHA eve döner, iner, otomatik şarj olur (`CHARGING`) ve `Auto-Charge & Rejoin` açıksa tekrar kalkıp göreve katılır.
- **Lider Devri (Failover):** **`DROP LDR`** ile lideri düşürüp yeni liderin anında seçildiğini test edin.

## 3. Formasyonlar, NFZ Kaçınması ve Çoklu Waypoint Rota (`MISSION`)
- **Formasyonlar:** `V-Formation`, `Encircle`, `Circle`, `Grid`, `Sweep Line` ve `Boids Flock`.
- **Yasaklı Bölge (NFZ):** **`NFZ`** aracıyla haritaya tıklayıp engel ekleyin; herhangi bir NFZ'ye **sağ tıklayarak** tekil silin.
- **Çoklu Rota:** **`ROUTE`** seçip haritada sırayla `WP1 -> WP2 -> WP3` noktaları koyun; **`EXPORT PLAN`** ile QGC uyumlu `.json` rota indirin.

## 4. Geniş Alan Ölçekleme, Poligon Tarama & GeoJSON (`PARAMS` + `MISSION`)
- **Saha Ölçeği (`PARAMS`):** **`250m`**, **`1 km`** veya **`3 km`** seçtiğinizde geofence, iletişim menzili, hız, fiber makara ve DEM çözünürlüğü otomatik ölçeklenir.
- **Dikdörtgen / Poligon Bölge:** **`ZONE`** (sürükle) veya **`POLY`** (sol tıkla köşe ekle, sağ tıkla poligonu tamamla ve kuyruğa ekle). Bir bölge `%98.5` tamamlandığında sürü sonraki bölgeye otomatik geçer.
- **Yer Haritalama (DEM) & GeoJSON:** **`Area Mapping`** çalıştırıp canlı yükselti ve yüzey haritası oluşturun; **`EXPORT GEOJSON`** ile QGIS / Google Earth uyumlu `.geojson` indirin.

## 5. Çok-Atlamalı (Multi-Hop) Mesh & Otonom Röle İHA (`PARAMS`)
- **`Autonomous Relay UAVs` (`1–3`)** ayarlandığında seçilen İHA'lar GCS `(0,0)` ile uzak görev sürüsü arasına yüksek irtifada röle olarak yerleşir.
- **`Multi-Hop Mesh Reconnect Guard`** açıldığında bağlantı zincirinden kopan RF İHA'lar otomatik geri çekilip bağlantıyı yeniler.

## 6. Aktif Radar, Akustik + RF Tespit ve Öz-Öğrenen AI (`RADAR` Sekmesi)
- **Harici Radar / AIS / ADS-B:** Port (`14700`) girip **`CONNECT UDP`** basın veya `/ws/radar` / `POST /api/radar/tracks` üzerinden veri yollayın. **`SIM SWEEP`** ile 3 hedefi test edip **`Multi-Target`** moduyla sürüyü tüm hedeflere eşzamanlı bölün.
- **Kablosuz Akustik + RF Sensör Ağı:**
  - **`SIM NODES`** ile 4 kablosuz mikrofon+RF düğümünü açıp **RF-sessiz fiber dronlar dahil** tanımsız dronların DOA kerteriz kesişimiyle (triangulation) yerini bulun.
  - Gerçek uç düğümleri (Raspberry Pi / ESP32-S3) `examples/edge_acoustic_node.py` ile bağlayın.
- **Gerçek Bilgisayar Mikrofonu (`MIC LIVE`):** Tarayıcı mikrofonunu açarak gerçek ses frekanslarını canlı FFT analizine ve AI sınıflandırıcıya gönderin.
- **Öz-Öğrenen AI Sınıflandırıcı:**
  - Yakalanan ses (BPF, harmonikler, spektral merkez) + RF bandı imzası anlık olarak sınıflandırılır (`micro_quad_250g`, `fpv_5inch_freestyle`, `fpv_fiber_silent`, `commercial_camera_quad`, `heavy_lift_hexacopter`, `fixed_wing_pusher`).
  - **Yeni Drone Tipi Öğretme:** İsim yazıp **`LEARN`** butonuna bastığınızda model imzayı anında öğrenir ve `data/drone_signatures.json` dosyasına kalıcı kaydeder. **`Auto-learn unrecognized signatures`** ile bilinmeyen yeni tipler otomatik kaydedilir.

## 7. Gösteri Uçuşu, Kara Kutu ve Canlı Grafikler
- **Gösteri Uçuşu (`MISSION`):** `Star`, `Heart`, `Crescent & Star`, `Spiral` veya **`DRAW`** aracıyla haritada serbest şekil çizin.
- **Kara Kutu & Telemetri:** Üst bardaki **`REC`** ile 5 Hz uçuş kaydı alın, **`CSV`** ile indirin; **`TELEM`** sekmesinden canlı ayrım, formasyon hatası ve irtifa profili grafiklerini izleyin.
