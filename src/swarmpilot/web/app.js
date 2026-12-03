(() => {
  const canvas = document.getElementById("tacticalCanvas");
  const ctx = canvas.getContext("2d");

  let state = null;
  let activeTool = "waypoint";
  let mapLayer = "satellite"; // "satellite" | "dark" | "osm" | "grid"
  let originLat = 40.6589;
  let originLon = 29.2696;
  let mapZoom = 16;

  // Interactive camera zoom & pan (allows zooming out to km-scale coastline or tight in on UAVs)
  let viewZoom = 0.65; // 0.12x (wide Marmara Sea) .. 4.5x (tight close-up)
  let panX = 0; // screen pixels offset
  let panY = 0;
  let isPanning = false;
  let panStart = null;

  // Interactive drag states for Draw Zone, Polygon & Draw Show
  let isDragging = false;
  let dragStart = null;
  let dragCurrent = null;
  let drawnShowPoints = [];
  let polyPoints = [];

  const trails = new Map();
  const MAX_TRAIL = 55;
  const tileCache = new Map();
  const sepHistory = [];
  const errHistory = [];
  const MAX_HIST = 110;

  const WORLD_RADIUS = 265;
  function getTransform() {
    const w = canvas.clientWidth;
    const h = canvas.clientHeight;
    const baseScale = Math.min(w, h) / (WORLD_RADIUS * 2.08);
    const scale = baseScale * viewZoom;
    return { cx: w / 2 + panX, cy: h / 2 + panY, scale };
  }

  function updateScaleBar() {
    const { scale } = getTransform(); // px per meter
    const niceSteps = [25, 50, 100, 200, 500, 1000, 2000, 5000];
    let chosen = 100;
    for (const m of niceSteps) {
      if (m * scale >= 55 && m * scale <= 145) {
        chosen = m;
        break;
      }
      if (m * scale < 55) chosen = m;
    }
    const px = Math.max(36, Math.min(150, chosen * scale));
    const line = document.getElementById("scaleLine");
    const lbl = document.getElementById("scaleLabel");
    if (line && lbl) {
      line.style.width = `${px.toFixed(0)}px`;
      lbl.textContent = chosen >= 1000 ? `${(chosen / 1000).toFixed(chosen % 1000 === 0 ? 0 : 1)} km` : `${chosen} m`;
    }
  }

  function worldToScreen(wx, wy) {
    const { cx, cy, scale } = getTransform();
    return { x: cx + wx * scale, y: cy - wy * scale };
  }

  function screenToWorld(sx, sy) {
    const { cx, cy, scale } = getTransform();
    return { x: (sx - cx) / scale, y: (cy - sy) / scale };
  }

  // Global Web Mercator tile projection (any lat/lon on Earth)
  function latLonToTileFrac(lat, lon, zoom) {
    const clampedLat = Math.max(-85.05, Math.min(85.05, lat));
    const latRad = (clampedLat * Math.PI) / 180;
    const n = 2 ** zoom;
    const x = ((lon + 180) / 360) * n;
    const y = ((1 - Math.log(Math.tan(latRad) + 1 / Math.cos(latRad)) / Math.PI) / 2) * n;
    return { x, y };
  }

  function getTileImage(layer, z, tx, ty) {
    const n = 2 ** z;
    const wrapX = ((tx % n) + n) % n;
    if (ty < 0 || ty >= n) return { loaded: false };
    const key = `${layer}/${z}/${wrapX}/${ty}`;
    if (tileCache.has(key)) return tileCache.get(key);
    const img = new Image();
    const entry = { img, loaded: false };
    img.onload = () => { entry.loaded = true; };
    img.onerror = () => {
      // Automatic fallback to Carto Dark Maritime/Global tiles if primary tile fails
      if (!img.dataset.fallback) {
        img.dataset.fallback = "1";
        img.src = `https://a.basemaps.cartocdn.com/dark_all/${z}/${wrapX}/${ty}.png`;
      }
    };
    if (layer === "satellite") {
      // Google Satellite hybrid tiles have full global ocean/sea & land coverage without "Map data not available"
      img.src = `https://mt1.google.com/vt/lyrs=y&x=${wrapX}&y=${ty}&z=${z}`;
    } else if (layer === "dark") {
      img.src = `https://a.basemaps.cartocdn.com/dark_all/${z}/${wrapX}/${ty}.png`;
    } else {
      img.src = `https://tile.openstreetmap.org/${z}/${wrapX}/${ty}.png`;
    }
    tileCache.set(key, entry);
    return entry;
  }

  function drawRealMapUnderlay(w, h) {
    if (mapLayer === "grid") return;
    const { cx, cy, scale } = getTransform();
    // Auto-select sharp Web Mercator tile zoom matching current pixel-per-meter scale
    const cosLat = Math.max(0.2, Math.cos((originLat * Math.PI) / 180));
    const idealZ = Math.round(Math.log2((156543.03392 * cosLat) * scale));
    const zoom = Math.max(10, Math.min(18, idealZ));
    const metersPerPixelTile = (156543.03392 * cosLat) / (2 ** zoom);
    const tileMeters = 256 * metersPerPixelTile;
    const tileScreenPx = tileMeters * scale;

    const originTile = latLonToTileFrac(originLat, originLon, zoom);
    const baseTx = Math.floor(originTile.x);
    const baseTy = Math.floor(originTile.y);
    const fracX = originTile.x - baseTx;
    const fracY = originTile.y - baseTy;

    const minDx = Math.floor((-cx) / tileScreenPx) - 1;
    const maxDx = Math.ceil((w - cx) / tileScreenPx) + 1;
    const minDy = Math.floor((-cy) / tileScreenPx) - 1;
    const maxDy = Math.ceil((h - cy) / tileScreenPx) + 1;

    ctx.save();
    ctx.filter =
      mapLayer === "osm"
        ? "invert(92%) hue-rotate(180deg) brightness(0.78) contrast(1.05)"
        : mapLayer === "dark"
        ? "brightness(1.05) contrast(1.08)"
        : "brightness(0.68) contrast(1.06)";
    for (let dx = minDx; dx <= maxDx; dx++) {
      for (let dy = minDy; dy <= maxDy; dy++) {
        const entry = getTileImage(mapLayer, zoom, baseTx + dx, baseTy + dy);
        if (!entry.loaded) continue;
        const px = cx + (dx - fracX) * tileScreenPx;
        const py = cy + (dy - fracY) * tileScreenPx;
        ctx.drawImage(entry.img, px, py, tileScreenPx + 0.6, tileScreenPx + 0.6);
      }
    }
    ctx.restore();
  }

  function resizeCanvas() {
    const dpr = window.devicePixelRatio || 1;
    canvas.width = canvas.clientWidth * dpr;
    canvas.height = canvas.clientHeight * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }
  window.addEventListener("resize", resizeCanvas);
  resizeCanvas();

  async function apiPost(url, body = {}) {
    await fetch(url, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
  }

  // WebSocket connection
  const connDot = document.getElementById("connDot");
  function connectWS() {
    const proto = location.protocol === "https:" ? "wss" : "ws";
    const ws = new WebSocket(`${proto}://${location.host}/ws/telemetry`);
    ws.onopen = () => connDot.classList.add("connected");
    ws.onclose = () => {
      connDot.classList.remove("connected");
      setTimeout(connectWS, 1200);
    };
    ws.onmessage = (ev) => {
      state = JSON.parse(ev.data);
      if (state.origin) {
        originLat = state.origin.lat;
        originLon = state.origin.lon;
        mapZoom = state.origin.zoom || 16;
        const inpLat = document.getElementById("inpLat");
        const inpLon = document.getElementById("inpLon");
        if (document.activeElement !== inpLat) inpLat.value = originLat.toFixed(4);
        if (document.activeElement !== inpLon) inpLon.value = originLon.toFixed(4);
      }
      updateTrails(state);
      syncUI(state);
    };
  }
  connectWS();

  function updateTrails(snap) {
    const seen = new Set();
    for (const u of snap.uavs) {
      seen.add(u.id);
      if (!trails.has(u.id)) trails.set(u.id, []);
      const arr = trails.get(u.id);
      const last = arr[arr.length - 1];
      if (!last || Math.hypot(last.x - u.position.x, last.y - u.position.y) > 1.2) {
        arr.push({ x: u.position.x, y: u.position.y });
        if (arr.length > MAX_TRAIL) arr.shift();
      }
    }
    for (const k of trails.keys()) {
      if (!seen.has(k)) trails.delete(k);
    }
  }

  function syncSlider(id, valId, value, suffix, decimals = 0) {
    const el = document.getElementById(id);
    if (el && document.activeElement !== el) {
      el.value = value;
      document.getElementById(valId).textContent = `${Number(value).toFixed(decimals)}${suffix}`;
    }
  }

  let lastRosterKey = "";
  function syncUI(snap) {
    document.getElementById("backendBadge").textContent = snap.backend.toUpperCase();
    document.getElementById("mActive").textContent = `${snap.metrics.airborne_uavs}/${snap.uavs.length}`;
    document.getElementById("mLeader").textContent = snap.metrics.leader_id || "NONE";
    document.getElementById("mBat").textContent = `${snap.metrics.avg_battery_pct.toFixed(0)}%`;
    document.getElementById("mFiber").textContent = `${snap.metrics.fiber_uavs}`;
    document.getElementById("mMinSep").textContent = `${snap.metrics.min_inter_uav_dist.toFixed(1)}m`;
    document.getElementById("mCoverage").textContent = `${snap.metrics.coverage_pct.toFixed(1)}%`;

    const warnEl = document.getElementById("mWarn");
    warnEl.textContent = snap.metrics.collision_warnings;
    warnEl.style.color = snap.metrics.collision_warnings > 0 ? "#f87171" : "#34d399";

    document.getElementById("btnPause").textContent = snap.config.paused ? "RESUME" : "PAUSE";

    // Recorder button state
    if (snap.recorder) {
      const btnRec = document.getElementById("btnRec");
      if (snap.recorder.recording) {
        btnRec.classList.add("cmd-rec-active");
        btnRec.textContent = `REC ${snap.recorder.frames}`;
      } else {
        btnRec.classList.remove("cmd-rec-active");
        btnRec.textContent = snap.recorder.frames > 0 ? `REC (${snap.recorder.frames})` : "REC";
      }
    }

    if (snap.coverage) {
      const hsEl = document.getElementById("lblHotspots");
      if (hsEl) hsEl.textContent = `${snap.coverage.hotspots_found || 0} ANOMALIES`;
    }

    // Update live telemetry chart buffers
    sepHistory.push(snap.metrics.min_inter_uav_dist);
    errHistory.push(snap.metrics.avg_formation_error);
    if (sepHistory.length > MAX_HIST) sepHistory.shift();
    if (errHistory.length > MAX_HIST) errHistory.shift();
    drawTelemetryCharts(snap);
    syncAcousticUI(snap);
    document.getElementById("chkMovingTarget").checked = snap.target.moving;
    document.getElementById("chkAltLayer").checked = snap.config.altitude_layering;
    document.getElementById("chkWindGusts").checked = snap.config.wind_gusts;
    document.getElementById("chkAutoShapeCount").checked = snap.config.auto_shape_fleet_size;
    document.getElementById("chkAutoRejoin").checked = snap.config.auto_rejoin;
    document.getElementById("chkMeshGuard").checked = snap.config.enforce_mesh_reconnect;

    syncSlider("rngFleet", "valFleet", snap.uavs.length, "", 0);
    syncSlider("rngRelays", "valRelays", snap.config.relay_count, "", 0);
    syncSlider("rngSpacing", "valSpacing", snap.config.spacing, " m", 0);
    syncSlider("rngSpeed", "valSpeed", snap.config.max_speed, " m/s", 0);
    syncSlider("rngSep", "valSep", snap.config.min_separation, " m", 0);
    syncSlider("rngBatRtl", "valBatRtl", snap.config.battery_rtl_pct, "%", 0);
    syncSlider("rngShowScale", "valShowScale", snap.config.show_scale, " m", 0);
    syncSlider("rngWindSpd", "valWindSpd", snap.config.wind_speed, " m/s", 1);
    syncSlider("rngWindDir", "valWindDir", snap.config.wind_direction_deg, "°", 0);

    document.querySelectorAll("#arenaGrid .seg-btn").forEach((b) => {
      b.classList.toggle("active", b.dataset.arena === snap.config.arena_preset);
    });
    document.querySelectorAll("#gridResGroup .seg-btn").forEach((b) => {
      b.classList.toggle("active", Number(b.dataset.res) === snap.config.grid_resolution);
    });

    document.querySelectorAll("#modeGrid .seg-btn").forEach((b) => {
      b.classList.toggle("active", b.dataset.mode === snap.config.mode);
    });
    document.querySelectorAll("#formationGrid .seg-btn").forEach((b) => {
      b.classList.toggle("active", b.dataset.formation === snap.config.formation);
    });
    document.querySelectorAll("#showGrid .seg-btn").forEach((b) => {
      b.classList.toggle("active", b.dataset.shape === snap.config.show_shape);
    });

    const banner = document.getElementById("eventBanner");
    if (snap.events && snap.events.length > 0) {
      banner.style.display = "block";
      banner.textContent = snap.events[snap.events.length - 1];
    } else {
      banner.style.display = "none";
    }

    // Active Radar Link status sync
    if (snap.radar_status) {
      const badge = document.getElementById("radarStatusBadge");
      const btnConn = document.getElementById("btnRadarConnect");
      document.getElementById("chkRadarAutoTrack").checked = snap.radar_status.auto_track;
      if (snap.radar_status.connected) {
        badge.className = "tag status-taking_off";
        badge.textContent = `UDP RX:${snap.radar_status.packets_rx}`;
        btnConn.textContent = "DISCONNECT";
      } else if (snap.radar_status.sim_sweep) {
        badge.className = "tag status-leader";
        badge.textContent = "SIM SWEEP";
        btnConn.textContent = "CONNECT UDP";
      } else {
        badge.className = "tag tag-off";
        badge.textContent = "OFFLINE";
        btnConn.textContent = "CONNECT UDP";
      }
    }

    // Radar track list sync
    const radarEl = document.getElementById("radarList");
    if (snap.radar_tracks && snap.radar_tracks.length > 0) {
      const rKey = snap.radar_tracks.map((t) => `${t.track_id}:${t.selected}`).join("|");
      if (radarEl.dataset.key !== rKey) {
        radarEl.dataset.key = rKey;
        radarEl.innerHTML = snap.radar_tracks
          .map(
            (t) => `
            <div class="roster-item">
              <div class="roster-meta">
                <div class="roster-id">
                  <span>${t.track_id}</span>
                  <span class="tag ${t.selected ? "status-leader" : "status-active"}">${t.classification}</span>
                </div>
                <div class="roster-sub">${t.source} · conf ${(t.confidence * 100).toFixed(0)}%</div>
              </div>
              <button class="mini-btn" data-select-track="${t.track_id}">${t.selected ? "LOCKED" : "TRACK"}</button>
            </div>
          `
          )
          .join("");
      }
    } else if (radarEl.dataset.key !== "empty") {
      radarEl.dataset.key = "empty";
      radarEl.innerHTML = `<div class="roster-sub" style="padding:4px 2px">No external radar tracks. Click "Sim Radar" or POST /api/radar/tracks.</div>`;
    }

    const key = snap.uavs
      .map((u) => `${u.id}:${u.status}:${u.link_type}:${u.airframe}:${u.mesh_hops}:${Math.round(u.position.z)}:${Math.round(u.battery_pct)}:${Math.round(u.tether_used_m)}`)
      .join("|");
    if (key !== lastRosterKey) {
      lastRosterKey = key;
      const list = document.getElementById("rosterList");
      list.innerHTML = snap.uavs
        .map((u) => {
          const isFault = u.status === "fault";
          const isFiber = u.link_type === "fiber";
          const isFw = u.airframe === "fixed_wing";
          const spool = isFiber ? ` · FIB ${u.tether_used_m.toFixed(0)}/${u.tether_max_m.toFixed(0)}m` : "";
          const hop = u.mesh_hops >= 0 ? `H${u.mesh_hops}` : "NO-LINK";
          return `
            <div class="roster-item">
              <div class="roster-meta">
                <div class="roster-id">
                  <span>${u.id}</span>
                  <span class="tag status-${u.status}">${u.status.replace(/_/g, " ")}</span>
                  <span class="link-tag link-${u.link_type}" data-link-uav="${u.id}" title="Toggle RF / Fiber-Optic">${isFiber ? "FIBER" : "RF"}</span>
                  <span class="link-tag link-rf" data-airframe-uav="${u.id}" title="Toggle Multirotor / Fixed-Wing">${isFw ? "FW" : "MR"}</span>
                </div>
                <div class="roster-sub">ALT ${u.position.z.toFixed(0)}m · ${u.battery_pct.toFixed(0)}% (${u.battery_voltage.toFixed(1)}V) · ${hop}${spool}</div>
              </div>
              <div class="roster-actions">
                <button class="mini-btn" data-lowbat-uav="${u.id}" title="Simulate 15% low battery">15%</button>
                <button class="mini-btn" data-fault-uav="${u.id}">${isFault ? "OK" : "FLT"}</button>
              </div>
            </div>
          `;
        })
        .join("");
    }
  }

  // Sidebar Tabs
  document.getElementById("sidebarTabs").addEventListener("click", (e) => {
    const btn = e.target.closest("[data-tab]");
    if (!btn) return;
    const target = btn.dataset.tab;
    document.querySelectorAll("#sidebarTabs .tab-btn").forEach((b) => b.classList.toggle("active", b === btn));
    document.querySelectorAll(".tab-pane").forEach((p) => p.classList.toggle("active", p.dataset.pane === target));
  });

  // Global Coordinates & Map Layer
  document.getElementById("selMapLayer").addEventListener("change", (e) => {
    mapLayer = e.target.value;
  });

  document.getElementById("selZoom").addEventListener("change", (e) => {
    const z = Number(e.target.value);
    viewZoom = Math.max(0.12, Math.min(4.5, 0.65 * (2 ** (z - 15))));
    updateScaleBar();
  });

  document.getElementById("btnGoCoord").addEventListener("click", () => {
    const lat = Number(document.getElementById("inpLat").value);
    const lon = Number(document.getElementById("inpLon").value);
    const zoom = Number(document.getElementById("selZoom").value);
    if (!Number.isNaN(lat) && !Number.isNaN(lon)) {
      apiPost("/api/origin", { lat, lon, zoom });
      if (mapLayer === "grid") {
        mapLayer = "satellite";
        document.getElementById("selMapLayer").value = "satellite";
      }
    }
  });

  // Mission, Show, Formation controls
  document.getElementById("modeGrid").addEventListener("click", (e) => {
    const btn = e.target.closest("[data-mode]");
    if (!btn) return;
    const mode = btn.dataset.mode;
    if (mode === "multi_target" && state && (!state.radar_tracks || state.radar_tracks.length === 0)) {
      // Auto-start simulated radar tracks if none exist so Multi-Target encirclement works in 1 click
      apiPost("/api/radar/demo").then(() => apiPost("/api/config", { mode }));
    } else {
      apiPost("/api/config", { mode });
    }
  });

  document.getElementById("btnPayloadOn").addEventListener("click", () => {
    const ptype = document.getElementById("selPayloadType").value;
    apiPost("/api/payload/trigger", { active: true, payload_type: ptype });
  });
  document.getElementById("btnPayloadOff").addEventListener("click", () => {
    const ptype = document.getElementById("selPayloadType").value;
    apiPost("/api/payload/trigger", { active: false, payload_type: ptype });
  });

  document.getElementById("showGrid").addEventListener("click", (e) => {
    const btn = e.target.closest("[data-shape]");
    if (btn) {
      apiPost("/api/config", { show_shape: btn.dataset.shape, mode: "light_show" });
      if (btn.dataset.shape === "custom") {
        setActiveTool("show");
      }
    }
  });

  document.getElementById("formationGrid").addEventListener("click", (e) => {
    const btn = e.target.closest("[data-formation]");
    if (btn) apiPost("/api/config", { formation: btn.dataset.formation });
  });

  function setActiveTool(name) {
    activeTool = name;
    if (name !== "poly") polyPoints = [];
    document.querySelectorAll(".tool-btn[data-tool]").forEach((b) => {
      b.classList.toggle("active", b.dataset.tool === name);
    });
  }

  document.querySelectorAll(".tool-btn[data-tool]").forEach((btn) => {
    btn.addEventListener("click", () => setActiveTool(btn.dataset.tool));
  });

  // Top & Sidebar actions
  document.getElementById("btnTakeoff").addEventListener("click", () => apiPost("/api/fleet/takeoff", {}));
  document.getElementById("btnLand").addEventListener("click", () => apiPost("/api/fleet/land"));
  document.getElementById("btnRtl").addEventListener("click", () => apiPost("/api/config", { mode: "rtl" }));
  document.getElementById("btnEstop").addEventListener("click", () => apiPost("/api/estop"));
  document.getElementById("btnPause").addEventListener("click", () => {
    if (state) apiPost("/api/config", { paused: !state.config.paused });
  });
  document.getElementById("btnReset").addEventListener("click", () => {
    trails.clear();
    apiPost("/api/reset");
  });
  document.getElementById("btnClearObs").addEventListener("click", () => fetch("/api/obstacles", { method: "DELETE" }));
  document.getElementById("btnClearCoverage").addEventListener("click", () => apiPost("/api/coverage/reset"));
  document.getElementById("btnClearRoute").addEventListener("click", () => fetch("/api/mission/waypoints", { method: "DELETE" }));
  document.getElementById("btnExportGeoJSON").addEventListener("click", () => {
    window.location.href = "/api/mapping/export";
  });
  document.getElementById("btnExportPlan").addEventListener("click", () => {
    window.location.href = "/api/mission/export";
  });
  document.getElementById("btnRec").addEventListener("click", () => {
    if (state && state.recorder && state.recorder.recording) {
      apiPost("/api/recorder/stop");
    } else {
      apiPost("/api/recorder/start");
    }
  });
  document.getElementById("btnDownloadLog").addEventListener("click", () => {
    window.location.href = "/api/recorder/download";
  });
  document.getElementById("btnRecharge").addEventListener("click", () => apiPost("/api/fleet/recharge"));
  document.getElementById("btnDropLeader").addEventListener("click", () => {
    if (state && state.metrics.leader_id) apiPost(`/api/uav/${state.metrics.leader_id}/toggle-fault`);
  });

  document.getElementById("chkMovingTarget").addEventListener("change", (e) => {
    if (!state) return;
    apiPost("/api/target", { x: state.target.position.x, y: state.target.position.y, moving: e.target.checked });
  });
  document.getElementById("chkAltLayer").addEventListener("change", (e) => {
    apiPost("/api/config", { altitude_layering: e.target.checked });
  });
  document.getElementById("chkWindGusts").addEventListener("change", (e) => {
    apiPost("/api/config", { wind_gusts: e.target.checked });
  });
  document.getElementById("chkAutoShapeCount").addEventListener("change", (e) => {
    apiPost("/api/config", { auto_shape_fleet_size: e.target.checked });
  });
  document.getElementById("chkAutoRejoin").addEventListener("change", (e) => {
    apiPost("/api/config", { auto_rejoin: e.target.checked });
  });
  document.getElementById("chkMeshGuard").addEventListener("change", (e) => {
    apiPost("/api/config", { enforce_mesh_reconnect: e.target.checked });
  });
  document.getElementById("arenaGrid").addEventListener("click", (e) => {
    const btn = e.target.closest("[data-arena]");
    if (!btn) return;
    const p = btn.dataset.arena;
    apiPost("/api/arena/preset", { preset: p });
    viewZoom = p === "wide" ? 0.08 : p === "district" ? 0.22 : 0.65;
    panX = 0;
    panY = 0;
    updateScaleBar();
  });
  document.getElementById("gridResGroup").addEventListener("click", (e) => {
    const btn = e.target.closest("[data-res]");
    if (btn) apiPost("/api/config", { grid_resolution: Number(btn.dataset.res) });
  });
  document.getElementById("btnSimRadar").addEventListener("click", () => {
    apiPost("/api/radar/demo");
  });
  document.getElementById("btnRadarConnect").addEventListener("click", () => {
    if (state && state.radar_status && state.radar_status.connected) {
      apiPost("/api/radar/disconnect");
    } else {
      const port = Number(document.getElementById("inpRadarPort").value) || 14700;
      apiPost("/api/radar/connect", { host: "0.0.0.0", port });
    }
  });
  document.getElementById("chkRadarAutoTrack").addEventListener("change", (e) => {
    apiPost("/api/radar/autotrack", { enabled: e.target.checked });
  });
  document.getElementById("radarList").addEventListener("click", (e) => {
    const btn = e.target.closest("[data-select-track]");
    if (btn) apiPost(`/api/radar/select/${btn.dataset.selectTrack}`);
  });

  // Acoustic + RF AI Detector Controls + Real Browser Microphone (Web Audio API)
  document.getElementById("btnAcousticSim").addEventListener("click", () => {
    apiPost("/api/acoustic/sim");
  });
  document.getElementById("chkAutoLearn").addEventListener("change", (e) => {
    apiPost("/api/acoustic/autolearn", { enabled: e.target.checked });
  });
  document.getElementById("btnLearnSig").addEventListener("click", () => {
    const inp = document.getElementById("inpLearnLabel");
    const label = (inp.value || "").trim();
    if (!label) return;
    apiPost("/api/acoustic/learn", { label });
    inp.value = "";
  });

  let micStream = null;
  let micAudioCtx = null;
  let micTimer = null;
  document.getElementById("btnMicLive").addEventListener("click", async () => {
    const btn = document.getElementById("btnMicLive");
    if (micStream) {
      clearInterval(micTimer);
      micStream.getTracks().forEach((t) => t.stop());
      if (micAudioCtx) {
        micAudioCtx.close().catch(() => {});
        micAudioCtx = null;
      }
      micStream = null;
      btn.textContent = "MIC LIVE";
      return;
    }
    try {
      micStream = await navigator.mediaDevices.getUserMedia({ audio: true });
      micAudioCtx = new (window.AudioContext || window.webkitAudioContext)();
      const src = micAudioCtx.createMediaStreamSource(micStream);
      const analyser = micAudioCtx.createAnalyser();
      analyser.fftSize = 2048;
      src.connect(analyser);
      const freqData = new Uint8Array(analyser.frequencyBinCount);
      const binHz = micAudioCtx.sampleRate / analyser.fftSize;
      btn.textContent = "STOP MIC";

      micTimer = setInterval(() => {
        analyser.getByteFrequencyData(freqData);
        const minBin = Math.max(1, Math.floor(65 / binHz));
        const maxBin = Math.min(freqData.length - 1, Math.ceil(420 / binHz));
        let peakBin = minBin;
        let peakVal = 1;
        for (let i = minBin; i <= maxBin; i++) {
          if (freqData[i] > peakVal) {
            peakVal = freqData[i];
            peakBin = i;
          }
        }
        const bpf = peakBin * binHz;
        const h2 = freqData[Math.min(freqData.length - 1, peakBin * 2)] / Math.max(peakVal, 1);
        const h3 = freqData[Math.min(freqData.length - 1, peakBin * 3)] / Math.max(peakVal, 1);
        let num = 0;
        let den = 1e-6;
        let logSum = 0;
        const nBins = Math.min(freqData.length, 250);
        for (let i = 1; i < nBins; i++) {
          const v = Math.max(1, freqData[i]);
          num += i * binHz * v;
          den += v;
          logSum += Math.log(v);
        }
        const centroid = num / den;
        const geoMean = Math.exp(logSum / Math.max(1, nBins - 1));
        const arithMean = den / Math.max(1, nBins - 1);
        const flatness = Math.max(0.05, Math.min(1.0, geoMean / Math.max(arithMean, 1e-6)));
        if (peakVal > 28) {
          apiPost("/api/acoustic/classify", {
            features: {
              bpf_hz: Number(bpf.toFixed(1)),
              h2_ratio: Number(Math.min(1, h2).toFixed(2)),
              h3_ratio: Number(Math.min(1, h3).toFixed(2)),
              spectral_centroid_hz: Number(centroid.toFixed(1)),
              spectral_flatness: Number(flatness.toFixed(2)),
              rf_band_mhz: 0.0,
              rf_bandwidth_mhz: 0.0,
            },
          });
        }
      }, 450);
    } catch (err) {
      document.getElementById("lblAcousticPred").textContent = "Mic permission denied or unavailable";
    }
  });

  // Zoom controls (+ / - / 1:1 / Mouse Wheel)
  function zoomBy(factor) {
    viewZoom = Math.max(0.04, Math.min(4.5, viewZoom * factor));
    updateScaleBar();
  }
  document.getElementById("btnZoomIn").addEventListener("click", () => zoomBy(1.3));
  document.getElementById("btnZoomOut").addEventListener("click", () => zoomBy(1 / 1.3));
  document.getElementById("btnZoomReset").addEventListener("click", () => {
    viewZoom = 0.65;
    panX = 0;
    panY = 0;
    updateScaleBar();
  });
  canvas.addEventListener(
    "wheel",
    (e) => {
      e.preventDefault();
      zoomBy(e.deltaY < 0 ? 1.15 : 1 / 1.15);
    },
    { passive: false }
  );
  updateScaleBar();

  function bindSlider(id, valId, suffix, onChange, decimals = 0) {
    const el = document.getElementById(id);
    const valEl = document.getElementById(valId);
    el.addEventListener("input", () => {
      valEl.textContent = `${Number(el.value).toFixed(decimals)}${suffix}`;
      onChange(Number(el.value));
    });
  }
  bindSlider("rngFleet", "valFleet", "", (v) => apiPost("/api/fleet/size", { count: v }));
  bindSlider("rngRelays", "valRelays", "", (v) => apiPost("/api/config", { relay_count: v }));
  bindSlider("rngSpacing", "valSpacing", " m", (v) => apiPost("/api/config", { spacing: v }));
  bindSlider("rngSpeed", "valSpeed", " m/s", (v) => apiPost("/api/config", { max_speed: v }));
  bindSlider("rngSep", "valSep", " m", (v) => apiPost("/api/config", { min_separation: v }));
  bindSlider("rngBatRtl", "valBatRtl", "%", (v) => apiPost("/api/config", { battery_rtl_pct: v }));
  bindSlider("rngShowScale", "valShowScale", " m", (v) => apiPost("/api/config", { show_scale: v }));
  bindSlider("rngWindSpd", "valWindSpd", " m/s", (v) => apiPost("/api/config", { wind_speed: v }), 1);
  bindSlider("rngWindDir", "valWindDir", "°", (v) => apiPost("/api/config", { wind_direction_deg: v }));

  // Roster actions (Fault, Low Battery, RF<->Fiber, MR<->FW toggle)
  document.getElementById("rosterList").addEventListener("click", (e) => {
    const faultBtn = e.target.closest("[data-fault-uav]");
    if (faultBtn) return apiPost(`/api/uav/${faultBtn.dataset.faultUav}/toggle-fault`);
    const linkBtn = e.target.closest("[data-link-uav]");
    if (linkBtn) return apiPost(`/api/uav/${linkBtn.dataset.linkUav}/toggle-link`);
    const afBtn = e.target.closest("[data-airframe-uav]");
    if (afBtn) return apiPost(`/api/uav/${afBtn.dataset.airframeUav}/toggle-airframe`);
    const batBtn = e.target.closest("[data-lowbat-uav]");
    if (batBtn) return apiPost(`/api/uav/${batBtn.dataset.lowbatUav}/battery`, { pct: 15.0 });
  });

  // Canvas pointer events (click + drag for Pan, Draw Zone & Draw Show)
  canvas.addEventListener("mousedown", (e) => {
    if (!state) return;
    if (e.button === 1 || (e.button === 0 && (activeTool === "pan" || e.shiftKey))) {
      isPanning = true;
      panStart = { x: e.clientX - panX, y: e.clientY - panY };
      return;
    }
    if (e.button !== 0) return;
    const rect = canvas.getBoundingClientRect();
    const pt = screenToWorld(e.clientX - rect.left, e.clientY - rect.top);
    if (activeTool === "zone") {
      isDragging = true;
      dragStart = pt;
      dragCurrent = pt;
    } else if (activeTool === "show") {
      isDragging = true;
      drawnShowPoints = [[pt.x, pt.y]];
    }
  });

  canvas.addEventListener("mousemove", (e) => {
    if (isPanning && panStart) {
      panX = e.clientX - panStart.x;
      panY = e.clientY - panStart.y;
      return;
    }
    const rect = canvas.getBoundingClientRect();
    const pt = screenToWorld(e.clientX - rect.left, e.clientY - rect.top);
    const lat = originLat + pt.y / 111320;
    const lon = originLon + pt.x / (111320 * Math.cos((originLat * Math.PI) / 180));
    document.getElementById("cursorCoords").textContent =
      `X:${pt.x.toFixed(0)}m Y:${pt.y.toFixed(0)}m | ${lat.toFixed(5)}, ${lon.toFixed(5)}`;

    if (isDragging && activeTool === "zone") {
      dragCurrent = pt;
    } else if (isDragging && activeTool === "show") {
      const last = drawnShowPoints[drawnShowPoints.length - 1];
      if (!last || Math.hypot(last[0] - pt.x, last[1] - pt.y) > 4.0) {
        drawnShowPoints.push([pt.x, pt.y]);
      }
    }
  });

  window.addEventListener("mouseup", () => {
    if (isPanning) {
      isPanning = false;
      panStart = null;
      return;
    }
    if (!isDragging) return;
    isDragging = false;
    if (activeTool === "zone" && dragStart && dragCurrent) {
      apiPost("/api/zone", {
        min_x: Math.min(dragStart.x, dragCurrent.x),
        max_x: Math.max(dragStart.x, dragCurrent.x),
        min_y: Math.min(dragStart.y, dragCurrent.y),
        max_y: Math.max(dragStart.y, dragCurrent.y),
      });
      apiPost("/api/config", { mode: "area_coverage" });
      dragStart = null;
      dragCurrent = null;
    } else if (activeTool === "show" && drawnShowPoints.length >= 2) {
      apiPost("/api/show/shape", { points: drawnShowPoints });
      drawnShowPoints = [];
    }
  });

  canvas.addEventListener("contextmenu", (e) => {
    e.preventDefault();
    if (!state) return;
    if (activeTool === "poly" && polyPoints.length >= 3) {
      const append = state.coverage && state.coverage.zone_queue && state.coverage.zone_queue.length > 0;
      apiPost("/api/zone", { polygon: polyPoints, append });
      apiPost("/api/config", { mode: "area_coverage" });
      polyPoints = [];
      return;
    }
    const rect = canvas.getBoundingClientRect();
    const pt = screenToWorld(e.clientX - rect.left, e.clientY - rect.top);
    for (const obs of state.obstacles) {
      if (Math.hypot(obs.x - pt.x, obs.y - pt.y) <= obs.radius + 6) {
        fetch(`/api/obstacles/${obs.id}`, { method: "DELETE" });
        return;
      }
    }
  });

  canvas.addEventListener("click", (e) => {
    if (!state || activeTool === "zone" || activeTool === "show" || activeTool === "pan" || e.shiftKey) return;
    const rect = canvas.getBoundingClientRect();
    const pt = screenToWorld(e.clientX - rect.left, e.clientY - rect.top);

    if (activeTool === "poly") {
      polyPoints.push([pt.x, pt.y]);
      return;
    }

    if (activeTool === "waypoint") {
      apiPost("/api/waypoint", { x: pt.x, y: pt.y });
      if (state.config.mode === "track_target" || state.config.mode === "area_coverage") {
        apiPost("/api/config", { mode: "follow_waypoint" });
      }
    } else if (activeTool === "route") {
      apiPost("/api/mission/waypoints", { x: pt.x, y: pt.y });
    } else if (activeTool === "target") {
      apiPost("/api/target", { x: pt.x, y: pt.y, moving: false });
      apiPost("/api/config", { mode: "track_target" });
    } else if (activeTool === "obstacle") {
      apiPost("/api/obstacles", { x: pt.x, y: pt.y, radius: 22, label: "NFZ" });
    } else if (activeTool === "fault") {
      let nearest = null;
      let bestDist = 28;
      for (const u of state.uavs) {
        const d = Math.hypot(u.position.x - pt.x, u.position.y - pt.y);
        if (d < bestDist) {
          bestDist = d;
          nearest = u;
        }
      }
      if (nearest) apiPost(`/api/uav/${nearest.id}/toggle-fault`);
    }
  });

  function drawWindCompass(w, wind) {
    const spd = Math.hypot(wind.x, wind.y);
    const cx = w - 58;
    const cy = 96;
    const r = 26;
    ctx.save();
    ctx.beginPath();
    ctx.arc(cx, cy, r, 0, Math.PI * 2);
    ctx.fillStyle = "rgba(17, 24, 39, 0.84)";
    ctx.fill();
    ctx.strokeStyle = spd > 0.2 ? "rgba(56, 189, 248, 0.55)" : "rgba(148, 163, 184, 0.28)";
    ctx.lineWidth = 1.4;
    ctx.stroke();

    ctx.fillStyle = "#8b9bb4";
    ctx.font = "700 9px Inter, sans-serif";
    ctx.textAlign = "center";
    ctx.fillText("WIND", cx, cy - r - 6);

    if (spd > 0.1) {
      const ang = Math.atan2(wind.y, wind.x);
      ctx.save();
      ctx.translate(cx, cy);
      ctx.rotate(-ang);
      const len = Math.min(r - 6, 8 + spd * 1.6);
      ctx.strokeStyle = "#38bdf8";
      ctx.fillStyle = "#38bdf8";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(-len * 0.6, 0);
      ctx.lineTo(len * 0.7, 0);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(len * 0.9, 0);
      ctx.lineTo(len * 0.35, -4.5);
      ctx.lineTo(len * 0.35, 4.5);
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    } else {
      ctx.fillStyle = "#64748b";
      ctx.font = "600 9px Inter, sans-serif";
      ctx.fillText("CALM", cx, cy + 3);
    }
    ctx.fillStyle = "#e2e8f0";
    ctx.font = "700 10px monospace";
    ctx.fillText(`${spd.toFixed(1)} m/s`, cx, cy + r + 13);
    ctx.restore();
  }

  // Render Loop
  function draw() {
    requestAnimationFrame(draw);
    const w = canvas.clientWidth;
    const h = canvas.clientHeight;
    ctx.clearRect(0, 0, w, h);

    drawRealMapUnderlay(w, h);
    const { cx, cy, scale } = getTransform();

    // Adaptive world grid covering visible viewport at any zoom level
    const gridStep = scale < 0.22 ? 500 : scale < 0.5 ? 250 : scale < 1.1 ? 100 : 50;
    const minWx = Math.floor((-cx / scale) / gridStep) * gridStep;
    const maxWx = Math.ceil(((w - cx) / scale) / gridStep) * gridStep;
    const minWy = Math.floor((-(h - cy) / scale) / gridStep) * gridStep;
    const maxWy = Math.ceil((cy / scale) / gridStep) * gridStep;
    ctx.strokeStyle = mapLayer === "grid" ? "rgba(148, 163, 184, 0.10)" : "rgba(255, 255, 255, 0.09)";
    ctx.lineWidth = 1;
    for (let gx = minWx; gx <= maxWx; gx += gridStep) {
      const p1 = worldToScreen(gx, minWy);
      const p2 = worldToScreen(gx, maxWy);
      ctx.beginPath();
      ctx.moveTo(p1.x, p1.y);
      ctx.lineTo(p2.x, p2.y);
      ctx.stroke();
    }
    for (let gy = minWy; gy <= maxWy; gy += gridStep) {
      const h1 = worldToScreen(minWx, gy);
      const h2 = worldToScreen(maxWx, gy);
      ctx.beginPath();
      ctx.moveTo(h1.x, h1.y);
      ctx.lineTo(h2.x, h2.y);
      ctx.stroke();
    }

    if (!state) return;

    // Area Coverage & Live Ground Terrain Map (DEM / Surface Classification)
    const showCov = document.getElementById("chkCoverage").checked;
    if (showCov && state.coverage && (state.config.mode === "area_coverage" || state.coverage.visited.length > 0)) {
      const z = state.coverage.zone;
      const gSize = state.coverage.grid_size;
      const cellW = (z.max_x - z.min_x) / gSize;
      const cellH = (z.max_y - z.min_y) / gSize;

      // Queued / Polygon zone outlines
      const qZones = state.coverage.zone_queue || [z];
      qZones.forEach((qz, zi) => {
        ctx.save();
        ctx.setLineDash([5, 4]);
        ctx.strokeStyle = zi === state.coverage.active_zone_index ? "rgba(63, 185, 80, 0.85)" : "rgba(148, 163, 184, 0.45)";
        ctx.lineWidth = zi === state.coverage.active_zone_index ? 1.6 : 1.1;
        if (qz.polygon && qz.polygon.length >= 3) {
          ctx.beginPath();
          qz.polygon.forEach(([px, py], pi) => {
            const sp = worldToScreen(px, py);
            if (pi === 0) ctx.moveTo(sp.x, sp.y);
            else ctx.lineTo(sp.x, sp.y);
          });
          ctx.closePath();
          ctx.stroke();
        } else {
          const ztl = worldToScreen(qz.min_x, qz.max_y);
          const zbr = worldToScreen(qz.max_x, qz.min_y);
          ctx.strokeRect(ztl.x, ztl.y, zbr.x - ztl.x, zbr.y - ztl.y);
        }
        ctx.restore();
      });

      // In-progress polygon preview
      if (polyPoints.length > 0) {
        ctx.save();
        ctx.strokeStyle = "#3fb950";
        ctx.lineWidth = 2;
        ctx.beginPath();
        polyPoints.forEach(([px, py], pi) => {
          const sp = worldToScreen(px, py);
          if (pi === 0) ctx.moveTo(sp.x, sp.y);
          else ctx.lineTo(sp.x, sp.y);
        });
        ctx.stroke();
        ctx.restore();
      }

      const surfaceFill = {
        water: "rgba(37, 99, 235, 0.34)",
        coast: "rgba(217, 179, 108, 0.32)",
        urban: "rgba(100, 116, 139, 0.30)",
        vegetation: "rgba(34, 139, 68, 0.34)",
        hotspot: "rgba(217, 72, 72, 0.62)",
      };
      const cells = state.coverage.mapped_cells || [];
      for (const cell of cells) {
        const r = Math.floor(cell.idx / gSize);
        const c = cell.idx % gSize;
        const p = worldToScreen(z.min_x + c * cellW, z.min_y + (r + 1) * cellH);
        const pw = cellW * scale;
        const ph = cellH * scale;
        ctx.fillStyle = surfaceFill[cell.surface] || "rgba(63, 185, 80, 0.25)";
        ctx.fillRect(p.x, p.y, pw, ph);
        ctx.strokeStyle = "rgba(255, 255, 255, 0.08)";
        ctx.lineWidth = 0.5;
        ctx.strokeRect(p.x, p.y, pw, ph);
        if (pw >= 22) {
          ctx.fillStyle = cell.surface === "hotspot" ? "#fef08a" : "rgba(226, 232, 240, 0.75)";
          ctx.font = "600 8px Consolas, monospace";
          ctx.textAlign = "center";
          ctx.fillText(`${cell.elevation_m.toFixed(0)}m`, p.x + pw / 2, p.y + ph / 2 + 3);
        }
      }
    }

    // Multi-Waypoint Mission Route Legs
    if (state.mission_waypoints && state.mission_waypoints.length > 0) {
      ctx.save();
      ctx.setLineDash([6, 4]);
      ctx.strokeStyle = "rgba(76, 154, 255, 0.75)";
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      state.mission_waypoints.forEach((mwp, i) => {
        const sp = worldToScreen(mwp.x, mwp.y);
        if (i === 0) ctx.moveTo(sp.x, sp.y);
        else ctx.lineTo(sp.x, sp.y);
      });
      ctx.stroke();
      ctx.setLineDash([]);

      state.mission_waypoints.forEach((mwp, i) => {
        const sp = worldToScreen(mwp.x, mwp.y);
        const isCurrent = state.config.mode === "mission_route" && i === state.current_wp_index;
        ctx.fillStyle = isCurrent ? "#d29922" : "#4c9aff";
        ctx.strokeStyle = "#0e1114";
        ctx.lineWidth = 1.2;
        ctx.beginPath();
        ctx.arc(sp.x, sp.y, isCurrent ? 6.5 : 5, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
        ctx.fillStyle = "#dce3ea";
        ctx.font = "700 9px Consolas, monospace";
        ctx.textAlign = "center";
        ctx.fillText(`WP${i + 1}`, sp.x, sp.y - 9);
      });
      ctx.restore();
    }

    // Active drag preview (Draw Zone or Draw Show)
    if (isDragging && activeTool === "zone" && dragStart && dragCurrent) {
      const p1 = worldToScreen(Math.min(dragStart.x, dragCurrent.x), Math.max(dragStart.y, dragCurrent.y));
      const p2 = worldToScreen(Math.max(dragStart.x, dragCurrent.x), Math.min(dragStart.y, dragCurrent.y));
      ctx.save();
      ctx.fillStyle = "rgba(52, 211, 153, 0.14)";
      ctx.strokeStyle = "#34d399";
      ctx.lineWidth = 2;
      ctx.fillRect(p1.x, p1.y, p2.x - p1.x, p2.y - p1.y);
      ctx.strokeRect(p1.x, p1.y, p2.x - p1.x, p2.y - p1.y);
      ctx.restore();
    }
    if (isDragging && activeTool === "show" && drawnShowPoints.length > 1) {
      ctx.save();
      ctx.strokeStyle = "#f472b6";
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      drawnShowPoints.forEach(([x, y], i) => {
        const sp = worldToScreen(x, y);
        if (i === 0) ctx.moveTo(sp.x, sp.y);
        else ctx.lineTo(sp.x, sp.y);
      });
      ctx.stroke();
      ctx.restore();
    }

    // Saved custom light-show guide path
    if (state.config.mode === "light_show" && state.config.show_shape === "custom" && state.custom_shape_points.length > 1) {
      ctx.save();
      ctx.setLineDash([4, 4]);
      ctx.strokeStyle = "rgba(244, 114, 182, 0.35)";
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      state.custom_shape_points.forEach(([x, y], i) => {
        const sp = worldToScreen(x, y);
        if (i === 0) ctx.moveTo(sp.x, sp.y);
        else ctx.lineTo(sp.x, sp.y);
      });
      ctx.stroke();
      ctx.restore();
    }

    // Geofence
    ctx.save();
    ctx.setLineDash([6, 6]);
    ctx.strokeStyle = "rgba(248, 113, 113, 0.45)";
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.arc(cx, cy, state.config.geofence_radius * scale, 0, Math.PI * 2);
    ctx.stroke();
    ctx.restore();

    // Obstacles / NFZs
    for (const obs of state.obstacles) {
      const p = worldToScreen(obs.x, obs.y);
      ctx.beginPath();
      ctx.arc(p.x, p.y, obs.radius * scale, 0, Math.PI * 2);
      ctx.fillStyle = "rgba(248, 113, 113, 0.20)";
      ctx.fill();
      ctx.strokeStyle = "rgba(248, 113, 113, 0.85)";
      ctx.lineWidth = 1.6;
      ctx.stroke();
      ctx.fillStyle = "#fecaca";
      ctx.font = "600 10px Inter, sans-serif";
      ctx.textAlign = "center";
      ctx.fillText(obs.label, p.x, p.y + 3);
    }

    // Waypoint & Target
    const wp = worldToScreen(state.waypoint.x, state.waypoint.y);
    ctx.strokeStyle = "rgba(52, 211, 153, 0.8)";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(wp.x, wp.y, 7, 0, Math.PI * 2);
    ctx.moveTo(wp.x - 11, wp.y);
    ctx.lineTo(wp.x + 11, wp.y);
    ctx.moveTo(wp.x, wp.y - 11);
    ctx.lineTo(wp.x, wp.y + 11);
    ctx.stroke();

    if (state.config.mode === "track_target") {
      const tg = worldToScreen(state.target.position.x, state.target.position.y);
      ctx.save();
      ctx.translate(tg.x, tg.y);
      ctx.strokeStyle = "rgba(251, 191, 36, 0.4)";
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.arc(0, 0, 14 + Math.sin(performance.now() / 220) * 3, 0, Math.PI * 2);
      ctx.stroke();
      ctx.rotate(Math.PI / 4);
      ctx.fillStyle = "#fbbf24";
      ctx.fillRect(-5, -5, 10, 10);
      ctx.restore();
    }

    // Active Radar Sweep Beam overlay
    if (state.radar_status && (state.radar_status.connected || state.radar_status.sim_sweep)) {
      const rPx = state.config.geofence_radius * scale;
      const ang = -state.radar_status.sweep_angle_rad;
      ctx.save();
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.arc(cx, cy, rPx, ang - 0.35, ang);
      ctx.closePath();
      ctx.fillStyle = "rgba(52, 211, 153, 0.14)";
      ctx.fill();
      ctx.strokeStyle = "rgba(52, 211, 153, 0.65)";
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(cx + Math.cos(ang) * rPx, cy + Math.sin(ang) * rPx);
      ctx.stroke();
      ctx.restore();
    }

    // Wireless Acoustic + RF Sensor Nodes & DOA Triangulation Rays
    if (state.acoustic && state.acoustic.nodes && state.acoustic.nodes.length > 0) {
      for (const n of state.acoustic.nodes) {
        const np = worldToScreen(n.x, n.y);
        ctx.save();
        ctx.beginPath();
        ctx.arc(np.x, np.y, n.range_m * scale, 0, Math.PI * 2);
        ctx.strokeStyle = n.detecting ? "rgba(63, 185, 80, 0.22)" : "rgba(148, 163, 184, 0.12)";
        ctx.lineWidth = 1;
        ctx.stroke();

        if (n.detecting && n.bearing_deg !== null && n.bearing_deg !== undefined) {
          const rad = (n.bearing_deg * Math.PI) / 180;
          const ep = worldToScreen(n.x + Math.cos(rad) * n.range_m, n.y + Math.sin(rad) * n.range_m);
          ctx.setLineDash([4, 3]);
          ctx.strokeStyle = "rgba(63, 185, 80, 0.65)";
          ctx.lineWidth = 1.3;
          ctx.beginPath();
          ctx.moveTo(np.x, np.y);
          ctx.lineTo(ep.x, ep.y);
          ctx.stroke();
          ctx.setLineDash([]);
        }

        ctx.fillStyle = n.detecting ? "#3fb950" : "#64748b";
        ctx.strokeStyle = "#0e1114";
        ctx.lineWidth = 1.2;
        ctx.fillRect(np.x - 4, np.y - 4, 8, 8);
        ctx.strokeRect(np.x - 4, np.y - 4, 8, 8);
        ctx.fillStyle = "#9fb0c4";
        ctx.font = "700 9px Consolas, monospace";
        ctx.textAlign = "center";
        ctx.fillText(n.node_id, np.x, np.y - 8);
        ctx.restore();
      }
    }

    // External Radar / Sensor Tracks
    if (state.radar_tracks && state.radar_tracks.length > 0) {
      for (const trk of state.radar_tracks) {
        const pt = worldToScreen(trk.position.x, trk.position.y);
        ctx.save();
        ctx.strokeStyle = trk.selected ? "#fbbf24" : "#f472b6";
        ctx.fillStyle = trk.selected ? "rgba(251, 191, 36, 0.25)" : "rgba(244, 114, 182, 0.22)";
        ctx.lineWidth = trk.selected ? 2 : 1.4;
        // Radar diamond blip
        ctx.beginPath();
        ctx.moveTo(pt.x, pt.y - 8);
        ctx.lineTo(pt.x + 8, pt.y);
        ctx.lineTo(pt.x, pt.y + 8);
        ctx.lineTo(pt.x - 8, pt.y);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();

        // Velocity vector
        const vEnd = worldToScreen(trk.position.x + trk.velocity.x * 3, trk.position.y + trk.velocity.y * 3);
        ctx.beginPath();
        ctx.moveTo(pt.x, pt.y);
        ctx.lineTo(vEnd.x, vEnd.y);
        ctx.stroke();

        ctx.fillStyle = trk.selected ? "#fde68a" : "#fbcfe8";
        ctx.font = "700 10px monospace";
        ctx.textAlign = "center";
        ctx.fillText(`${trk.track_id} [${trk.classification}]`, pt.x, pt.y - 12);
        ctx.restore();
      }
    }

    const uavById = new Map(state.uavs.map((u) => [u.id, u]));

    // Fiber-Optic Tether Cables (ground reel -> UAV)
    if (document.getElementById("chkFiber").checked) {
      for (const u of state.uavs) {
        if (u.link_type !== "fiber") continue;
        const pHome = worldToScreen(u.home.x, u.home.y);
        const pUav = worldToScreen(u.position.x, u.position.y);
        ctx.save();
        ctx.strokeStyle = "rgba(34, 211, 238, 0.55)";
        ctx.lineWidth = 1.4;
        ctx.beginPath();
        ctx.moveTo(pHome.x, pHome.y);
        // Subtle catenary sag curve
        const midX = (pHome.x + pUav.x) / 2;
        const midY = (pHome.y + pUav.y) / 2 + 12;
        ctx.quadraticCurveTo(midX, midY, pUav.x, pUav.y);
        ctx.stroke();
        // Ground reel dot
        ctx.fillStyle = "#22d3ee";
        ctx.beginPath();
        ctx.arc(pHome.x, pHome.y, 3.2, 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();
      }
    }

    // Mesh Comm Links
    if (document.getElementById("chkLinks").checked && state.config.mode !== "light_show") {
      ctx.strokeStyle = "rgba(56, 189, 248, 0.16)";
      ctx.lineWidth = 1;
      for (const [aId, bId] of state.comm_links) {
        const a = uavById.get(aId);
        const b = uavById.get(bId);
        if (!a || !b) continue;
        const pa = worldToScreen(a.position.x, a.position.y);
        const pb = worldToScreen(b.position.x, b.position.y);
        ctx.beginPath();
        ctx.moveTo(pa.x, pa.y);
        ctx.lineTo(pb.x, pb.y);
        ctx.stroke();
      }
    }

    // Trails
    if (document.getElementById("chkTrails").checked) {
      for (const u of state.uavs) {
        const arr = trails.get(u.id);
        if (!arr || arr.length < 2) continue;
        ctx.beginPath();
        arr.forEach((pt, idx) => {
          const sp = worldToScreen(pt.x, pt.y);
          if (idx === 0) ctx.moveTo(sp.x, sp.y);
          else ctx.lineTo(sp.x, sp.y);
        });
        ctx.strokeStyle = `${u.led_color}55`;
        ctx.lineWidth = 1.5;
        ctx.stroke();
      }
    }

    // Assigned slots
    if (document.getElementById("chkSlots").checked) {
      ctx.save();
      ctx.setLineDash([3, 3]);
      for (const u of state.uavs) {
        if (!u.assigned_slot) continue;
        const pu = worldToScreen(u.position.x, u.position.y);
        const ps = worldToScreen(u.assigned_slot.x, u.assigned_slot.y);
        ctx.strokeStyle = "rgba(148, 163, 184, 0.25)";
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(pu.x, pu.y);
        ctx.lineTo(ps.x, ps.y);
        ctx.stroke();
      }
      ctx.restore();
    }

    // UAVs (with RGB LED glow in Light Show mode)
    const isLightShow = state.config.mode === "light_show";
    const showBubbles = document.getElementById("chkBubbles").checked;
    for (const u of state.uavs) {
      const p = worldToScreen(u.position.x, u.position.y);

      if (showBubbles && u.status !== "fault" && u.status !== "grounded") {
        ctx.beginPath();
        ctx.arc(p.x, p.y, (state.config.min_separation * 0.5) * scale, 0, Math.PI * 2);
        ctx.strokeStyle = "rgba(56, 189, 248, 0.30)";
        ctx.lineWidth = 1;
        ctx.stroke();
      }

      // Active auxiliary payload visual indicator (spotlight / sensor / beacon ring)
      if (u.payload_active && u.status !== "fault" && u.status !== "grounded") {
        ctx.save();
        const pulse = 13 + Math.sin(performance.now() / 160) * 3;
        ctx.beginPath();
        ctx.arc(p.x, p.y, pulse, 0, Math.PI * 2);
        ctx.strokeStyle =
          u.payload_type === "spotlight"
            ? "rgba(254, 240, 138, 0.85)"
            : u.payload_type === "beacon"
            ? "rgba(244, 114, 182, 0.85)"
            : "rgba(52, 211, 153, 0.8)";
        ctx.lineWidth = 1.6;
        ctx.stroke();
        ctx.restore();
      }

      // Relay UAV radio halo & GCS backbone line
      if (u.status === "relay") {
        const gcs = worldToScreen(0, 0);
        ctx.save();
        ctx.setLineDash([4, 4]);
        ctx.strokeStyle = "rgba(63, 185, 80, 0.55)";
        ctx.lineWidth = 1.2;
        ctx.beginPath();
        ctx.moveTo(gcs.x, gcs.y);
        ctx.lineTo(p.x, p.y);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.beginPath();
        ctx.arc(p.x, p.y, 14, 0, Math.PI * 2);
        ctx.strokeStyle = "rgba(63, 185, 80, 0.75)";
        ctx.stroke();
        ctx.restore();
      }

      const color = u.led_color || "#38bdf8";

      if (isLightShow && u.status !== "fault" && u.status !== "grounded") {
        ctx.save();
        ctx.shadowColor = color;
        ctx.shadowBlur = 18;
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc(p.x, p.y, 6.5, 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();
      } else if (u.airframe === "fixed_wing") {
        // Swept-wing Fixed-Wing icon
        ctx.save();
        ctx.translate(p.x, p.y);
        ctx.rotate(-u.yaw_rad);
        ctx.beginPath();
        ctx.moveTo(11, 0);
        ctx.lineTo(1, -2);
        ctx.lineTo(-4, -10);
        ctx.lineTo(-7, -10);
        ctx.lineTo(-4, -2);
        ctx.lineTo(-9, -4);
        ctx.lineTo(-9, 4);
        ctx.lineTo(-4, 2);
        ctx.lineTo(-7, 10);
        ctx.lineTo(-4, 10);
        ctx.lineTo(1, 2);
        ctx.closePath();
        ctx.fillStyle = color;
        ctx.fill();
        ctx.strokeStyle = "#0b101b";
        ctx.lineWidth = 1.1;
        ctx.stroke();
        ctx.restore();
      } else {
        ctx.save();
        ctx.translate(p.x, p.y);
        ctx.rotate(-u.yaw_rad);
        ctx.beginPath();
        ctx.moveTo(10, 0);
        ctx.lineTo(-7, -6);
        ctx.lineTo(-4, 0);
        ctx.lineTo(-7, 6);
        ctx.closePath();
        ctx.fillStyle = color;
        ctx.fill();
        ctx.strokeStyle = "#0b101b";
        ctx.lineWidth = 1.2;
        ctx.stroke();
        ctx.restore();
      }

      ctx.fillStyle = "#e2e8f0";
      ctx.font = "600 10px Consolas, monospace";
      ctx.textAlign = "center";
      const tag = u.link_type === "fiber" ? "[F] " : "";
      ctx.fillText(`${tag}${u.id} ${u.position.z.toFixed(0)}m`, p.x, p.y - 11);
    }

    if (state.wind_vector) {
      drawWindCompass(w, state.wind_vector);
    }
  }

  let lastProfKey = "";
  function syncAcousticUI(snap) {
    const ac = snap.acoustic;
    if (!ac) return;
    const badge = document.getElementById("acousticBadge");
    if (badge) {
      badge.className = ac.enabled ? "tag status-taking_off" : "tag tag-off";
      badge.textContent = ac.enabled ? `${ac.nodes.length} NODES` : "OFF";
    }
    const btnSimAc = document.getElementById("btnAcousticSim");
    if (btnSimAc) btnSimAc.textContent = ac.enabled ? "STOP NODES" : "SIM NODES";
    const chkAL = document.getElementById("chkAutoLearn");
    if (chkAL) chkAL.checked = ac.auto_learn;

    const det = ac.latest_detection;
    const lbl = document.getElementById("lblAcousticPred");
    const cFft = document.getElementById("chartFft");
    if (det && lbl && cFft) {
      const rfStr = det.rf_silent ? "RF:SILENT/FIBER" : `RF:${det.features.rf_band_mhz.toFixed(0)}MHz`;
      lbl.textContent = `${det.label} (${(det.confidence * 100).toFixed(0)}%) | BPF ${det.features.bpf_hz.toFixed(0)}Hz | ${rfStr}`;
      const fctx = cFft.getContext("2d");
      const fw = cFft.width;
      const fh = cFft.height;
      fctx.clearRect(0, 0, fw, fh);
      const bins = det.spectrum_bins || [];
      const bw = fw / Math.max(bins.length, 1);
      bins.forEach((v, i) => {
        const bh = v * (fh - 10);
        fctx.fillStyle = det.rf_silent ? "#56d4e8" : "#3fb950";
        fctx.fillRect(i * bw, fh - bh, Math.max(1, bw - 1), bh);
      });
    }

    const profEl = document.getElementById("profileList");
    if (profEl && ac.profiles) {
      const pKey = ac.profiles.map((p) => `${p.label}:${p.samples}`).join("|");
      if (pKey !== lastProfKey) {
        lastProfKey = pKey;
        profEl.innerHTML = ac.profiles
          .map(
            (p) => `
            <div class="roster-item">
              <div class="roster-id">${p.label}${p.custom ? ' <span class="tag status-leader">LEARNED</span>' : ""}</div>
              <div class="roster-sub">${p.bpf_hz}Hz · ${p.rf_band_mhz === 0 ? "SILENT" : p.rf_band_mhz + "M"} · n=${p.samples}</div>
            </div>
          `
          )
          .join("");
      }
    }
  }

  function drawTelemetryCharts(snap) {
    const cSep = document.getElementById("chartSep");
    const cAlt = document.getElementById("chartAlt");
    if (!cSep || !cAlt) return;

    const lbl = document.getElementById("lblTelemNow");
    if (lbl) lbl.textContent = `SEP ${snap.metrics.min_inter_uav_dist.toFixed(1)}m / ERR ${snap.metrics.avg_formation_error.toFixed(1)}m`;

    // 1) Min Separation & Formation Error Sparkline
    const sctx = cSep.getContext("2d");
    const sw = cSep.width;
    const sh = cSep.height;
    sctx.clearRect(0, 0, sw, sh);
    const maxY = Math.max(30, ...sepHistory, ...errHistory);

    // Safety threshold dashed line
    const sepY = sh - (snap.config.min_separation / maxY) * (sh - 12) - 6;
    sctx.save();
    sctx.setLineDash([3, 3]);
    sctx.strokeStyle = "rgba(217, 72, 72, 0.6)";
    sctx.beginPath();
    sctx.moveTo(0, sepY);
    sctx.lineTo(sw, sepY);
    sctx.stroke();
    sctx.restore();

    const plotLine = (arr, color) => {
      if (arr.length < 2) return;
      sctx.strokeStyle = color;
      sctx.lineWidth = 1.5;
      sctx.beginPath();
      arr.forEach((v, i) => {
        const x = (i / (MAX_HIST - 1)) * sw;
        const y = sh - (v / maxY) * (sh - 12) - 6;
        if (i === 0) sctx.moveTo(x, y);
        else sctx.lineTo(x, y);
      });
      sctx.stroke();
    };
    plotLine(sepHistory, "#3fb950");
    plotLine(errHistory, "#4c9aff");

    // 2) Live Altitude Profile Bar Chart
    const actx = cAlt.getContext("2d");
    const aw = cAlt.width;
    const ah = cAlt.height;
    actx.clearRect(0, 0, aw, ah);
    const uavs = snap.uavs;
    if (!uavs.length) return;
    const maxAlt = Math.max(40, ...uavs.map((u) => u.position.z + 5));
    const barW = Math.max(6, (aw - 12) / uavs.length - 3);
    uavs.forEach((u, i) => {
      const bx = 6 + i * ((aw - 12) / uavs.length);
      const bh = (u.position.z / maxAlt) * (ah - 22);
      actx.fillStyle =
        u.status === "leader"
          ? "#d29922"
          : u.status === "fault"
          ? "#d94848"
          : u.link_type === "fiber"
          ? "#56d4e8"
          : "#4c9aff";
      actx.fillRect(bx, ah - 14 - bh, barW, bh);
      if (uavs.length <= 16) {
        actx.fillStyle = "#7f8b99";
        actx.font = "600 8px Consolas, monospace";
        actx.textAlign = "center";
        actx.fillText(u.sysid, bx + barW / 2, ah - 3);
      }
    });
  }

  draw();
})();
