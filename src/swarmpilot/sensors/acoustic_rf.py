"""Acoustic + Passive RF drone detection, bearing triangulation, and online self-learning AI classifier."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from swarmpilot.models import (
    AcousticDetectionResult,
    AcousticFeatures,
    AcousticNode,
    AcousticSystemState,
    DroneProfileSummary,
    RadarTrack,
    Vec3,
)

# Feature standardization scales for weighted prototype distance
_FEATURE_SCALES = {
    "bpf_hz": 42.0,
    "h2_ratio": 0.28,
    "h3_ratio": 0.25,
    "spectral_centroid_hz": 260.0,
    "spectral_flatness": 0.18,
    "rf_band_mhz": 900.0,
    "rf_bandwidth_mhz": 18.0,
}

_SEED_PROFILES: Dict[str, dict] = {
    "micro_quad_250g": {
        "samples": 8,
        "custom": False,
        "mean": {
            "bpf_hz": 215.0,
            "h2_ratio": 0.72,
            "h3_ratio": 0.45,
            "spectral_centroid_hz": 880.0,
            "spectral_flatness": 0.16,
            "rf_band_mhz": 2400.0,
            "rf_bandwidth_mhz": 20.0,
        },
    },
    "commercial_camera_quad": {
        "samples": 10,
        "custom": False,
        "mean": {
            "bpf_hz": 148.0,
            "h2_ratio": 0.62,
            "h3_ratio": 0.38,
            "spectral_centroid_hz": 590.0,
            "spectral_flatness": 0.14,
            "rf_band_mhz": 5800.0,
            "rf_bandwidth_mhz": 20.0,
        },
    },
    "fpv_5inch_freestyle": {
        "samples": 10,
        "custom": False,
        "mean": {
            "bpf_hz": 295.0,
            "h2_ratio": 0.80,
            "h3_ratio": 0.58,
            "spectral_centroid_hz": 1350.0,
            "spectral_flatness": 0.21,
            "rf_band_mhz": 915.0,
            "rf_bandwidth_mhz": 2.0,
        },
    },
    "fpv_fiber_silent": {
        "samples": 8,
        "custom": False,
        "mean": {
            "bpf_hz": 265.0,
            "h2_ratio": 0.76,
            "h3_ratio": 0.52,
            "spectral_centroid_hz": 1180.0,
            "spectral_flatness": 0.19,
            "rf_band_mhz": 0.0,
            "rf_bandwidth_mhz": 0.0,
        },
    },
    "heavy_lift_hexacopter": {
        "samples": 8,
        "custom": False,
        "mean": {
            "bpf_hz": 88.0,
            "h2_ratio": 0.54,
            "h3_ratio": 0.30,
            "spectral_centroid_hz": 360.0,
            "spectral_flatness": 0.15,
            "rf_band_mhz": 2400.0,
            "rf_bandwidth_mhz": 10.0,
        },
    },
    "fixed_wing_pusher": {
        "samples": 8,
        "custom": False,
        "mean": {
            "bpf_hz": 126.0,
            "h2_ratio": 0.42,
            "h3_ratio": 0.22,
            "spectral_centroid_hz": 460.0,
            "spectral_flatness": 0.12,
            "rf_band_mhz": 868.0,
            "rf_bandwidth_mhz": 1.0,
        },
    },
}


def synthesize_spectrum_bins(features: AcousticFeatures, num_bins: int = 48) -> List[float]:
    """Generate a visual 0..1 normalized FFT spectrum (0..2400 Hz) illustrating BPF & harmonics."""
    bins: List[float] = []
    max_hz = 2400.0
    bpf = max(35.0, features.bpf_hz)
    harmonics = [
        (bpf, 1.0),
        (bpf * 2.0, features.h2_ratio),
        (bpf * 3.0, features.h3_ratio),
        (bpf * 4.0, features.h3_ratio * 0.55),
    ]
    noise_floor = min(0.35, features.spectral_flatness * 0.45)
    for i in range(num_bins):
        freq = (i + 0.5) * (max_hz / num_bins)
        val = noise_floor * (0.6 + 0.4 * abs(math.sin(i * 1.7 + bpf * 0.03)))
        for h_freq, h_amp in harmonics:
            bw = 32.0
            val += h_amp * math.exp(-0.5 * ((freq - h_freq) / bw) ** 2)
        bins.append(round(min(1.0, val), 3))
    return bins


class DroneSignatureClassifier:
    """Zero-dependency online few-shot prototype classifier for acoustic + RF drone signatures."""

    def __init__(self, store_path: Optional[Path] = None) -> None:
        self._store_path = store_path or (Path.cwd() / "data" / "drone_signatures.json")
        self._profiles: Dict[str, dict] = {}
        self._auto_counter: int = 1
        self._load_profiles()

    def _load_profiles(self) -> None:
        self._profiles = {
            k: {"samples": v["samples"], "custom": v["custom"], "mean": dict(v["mean"])}
            for k, v in _SEED_PROFILES.items()
        }
        if self._store_path.exists():
            try:
                saved = json.loads(self._store_path.read_text(encoding="utf-8"))
                if isinstance(saved, dict):
                    for k, v in saved.items():
                        if isinstance(v, dict) and "mean" in v:
                            self._profiles[k] = v
            except Exception:
                pass

    def _save_profiles(self) -> None:
        try:
            self._store_path.parent.mkdir(parents=True, exist_ok=True)
            self._store_path.write_text(json.dumps(self._profiles, indent=2), encoding="utf-8")
        except OSError:
            pass

    @staticmethod
    def _distance(f: AcousticFeatures, mean: dict) -> float:
        f_dict = f.model_dump()
        sq = 0.0
        for key, scale in _FEATURE_SCALES.items():
            diff = (float(f_dict[key]) - float(mean[key])) / scale
            sq += diff * diff
        # Strong penalty separating RF-silent (0 MHz) vs active RF (> 0 MHz)
        f_silent = f.rf_band_mhz <= 1.0
        m_silent = float(mean["rf_band_mhz"]) <= 1.0
        if f_silent != m_silent:
            sq += 3.2
        return math.sqrt(sq / len(_FEATURE_SCALES))

    def classify(
        self,
        features: AcousticFeatures,
        auto_learn: bool = False,
        novelty_threshold: float = 0.52,
    ) -> AcousticDetectionResult:
        best_label = "unknown_drone"
        best_dist = float("inf")
        for label, prof in self._profiles.items():
            d = self._distance(features, prof["mean"])
            if d < best_dist:
                best_dist = d
                best_label = label

        confidence = round(math.exp(-0.55 * (best_dist ** 2)), 3)
        is_novel = confidence < novelty_threshold

        if is_novel:
            # Guard against learning broadband noise/wind or overflowing auto-learned profiles
            auto_count = sum(1 for k in self._profiles if k.startswith("learned_uav_"))
            if auto_learn and features.spectral_flatness < 0.38 and auto_count < 20:
                new_label = f"learned_uav_{self._auto_counter:02d}"
                self._auto_counter += 1
                self.learn(new_label, features)
                best_label = new_label
                confidence = 0.85
            else:
                best_label = f"unknown_near_{best_label}"

        return AcousticDetectionResult(
            label=best_label,
            confidence=confidence,
            is_novel=is_novel,
            rf_silent=(features.rf_band_mhz <= 1.0),
            features=features,
            spectrum_bins=synthesize_spectrum_bins(features),
        )

    def learn(self, label: str, features: AcousticFeatures) -> DroneProfileSummary:
        clean_label = label.strip().lower().replace(" ", "_") or "custom_drone"
        f_dict = features.model_dump()
        if clean_label in self._profiles:
            prof = self._profiles[clean_label]
            n = int(prof["samples"])
            for k in _FEATURE_SCALES:
                prof["mean"][k] = round((float(prof["mean"][k]) * n + float(f_dict[k])) / (n + 1), 3)
            prof["samples"] = n + 1
            prof["custom"] = True
        else:
            self._profiles[clean_label] = {
                "samples": 1,
                "custom": True,
                "mean": {k: round(float(f_dict[k]), 3) for k in _FEATURE_SCALES},
            }
        self._save_profiles()
        p = self._profiles[clean_label]
        return DroneProfileSummary(
            label=clean_label,
            samples=int(p["samples"]),
            bpf_hz=round(float(p["mean"]["bpf_hz"]), 1),
            rf_band_mhz=round(float(p["mean"]["rf_band_mhz"]), 0),
            custom=bool(p["custom"]),
        )

    def delete_profile(self, label: str) -> bool:
        """Delete a custom/learned drone signature profile (seed profiles are protected)."""
        prof = self._profiles.get(label)
        if prof is None or not prof.get("custom", False):
            return False
        del self._profiles[label]
        self._save_profiles()
        return True

    def list_profiles(self) -> List[DroneProfileSummary]:
        out: List[DroneProfileSummary] = []
        for label, p in sorted(self._profiles.items()):
            out.append(
                DroneProfileSummary(
                    label=label,
                    samples=int(p["samples"]),
                    bpf_hz=round(float(p["mean"]["bpf_hz"]), 1),
                    rf_band_mhz=round(float(p["mean"]["rf_band_mhz"]), 0),
                    custom=bool(p.get("custom", False)),
                )
            )
        return out


def triangulate_bearings(rays: List[Tuple[float, float, float]]) -> Optional[Tuple[float, float]]:
    """Least-squares 2D intersection of bearing rays [(x_i, y_i, angle_rad_i), ...]."""
    if len(rays) < 2:
        return None
    # Each ray has unit normal n = (-sin(a), cos(a)) and line equation n . p = n . p_i
    a00 = a01 = a11 = b0 = b1 = 0.0
    for x, y, ang in rays:
        nx = -math.sin(ang)
        ny = math.cos(ang)
        rhs = nx * x + ny * y
        a00 += nx * nx
        a01 += nx * ny
        a11 += ny * ny
        b0 += nx * rhs
        b1 += ny * rhs

    det = a00 * a11 - a01 * a01
    if abs(det) < 1e-4:
        return None
    px = (a11 * b0 - a01 * b1) / det
    py = (-a01 * b0 + a00 * b1) / det

    # Reject backward intersections (behind the majority of sensor bearing rays)
    in_front = sum(
        1 for x, y, ang in rays if (px - x) * math.cos(ang) + (py - y) * math.sin(ang) > -5.0
    )
    if in_front < max(1, len(rays) // 2 + 1):
        return None
    return px, py


class AcousticRFFusionEngine:
    """Manages wireless acoustic+RF sensor nodes, triangulation, and live AI classification."""

    def __init__(self, store_path: Optional[Path] = None) -> None:
        self.classifier = DroneSignatureClassifier(store_path=store_path)
        self.enabled: bool = False
        self.auto_learn: bool = False
        self.nodes: Dict[str, AcousticNode] = {}
        self.latest_detection: Optional[AcousticDetectionResult] = None
        self._sim_phase: float = 0.0
        self._sim_intruders: List[dict] = []

    def enable_sim_network(self) -> None:
        self.enabled = True
        self.nodes = {
            "MIC-01": AcousticNode(node_id="MIC-01", x=-110.0, y=85.0, range_m=210.0),
            "MIC-02": AcousticNode(node_id="MIC-02", x=115.0, y=80.0, range_m=210.0),
            "MIC-03": AcousticNode(node_id="MIC-03", x=105.0, y=-95.0, range_m=210.0),
            "MIC-04": AcousticNode(node_id="MIC-04", x=-110.0, y=-90.0, range_m=210.0),
        }
        self._sim_intruders = [
            {
                "track_id": "ACOUSTIC-01",
                "x": -80.0,
                "y": 40.0,
                "vx": 5.5,
                "vy": -2.2,
                "features": AcousticFeatures(
                    bpf_hz=268.0,
                    h2_ratio=0.75,
                    h3_ratio=0.50,
                    spectral_centroid_hz=1190.0,
                    spectral_flatness=0.19,
                    rf_band_mhz=0.0,  # RF-silent fiber drone!
                    rf_bandwidth_mhz=0.0,
                ),
            },
            {
                "track_id": "ACOUSTIC-02",
                "x": 90.0,
                "y": -30.0,
                "vx": -4.2,
                "vy": 3.0,
                "features": AcousticFeatures(
                    bpf_hz=150.0,
                    h2_ratio=0.63,
                    h3_ratio=0.39,
                    spectral_centroid_hz=600.0,
                    spectral_flatness=0.14,
                    rf_band_mhz=5800.0,
                    rf_bandwidth_mhz=20.0,
                ),
            },
        ]

    def disable(self) -> None:
        self.enabled = False
        for n in self.nodes.values():
            n.detecting = False
            n.bearing_deg = None

    def upsert_node(self, node: AcousticNode) -> AcousticNode:
        self.nodes[node.node_id] = node
        self.enabled = True
        return node

    def classify_and_record(
        self,
        features: AcousticFeatures,
        node_id: Optional[str] = None,
        bearing_deg: Optional[float] = None,
    ) -> Tuple[AcousticDetectionResult, Optional[RadarTrack]]:
        res = self.classifier.classify(features, auto_learn=self.auto_learn)
        self.latest_detection = res
        if node_id and node_id in self.nodes:
            n = self.nodes[node_id]
            n.detecting = True
            n.bearing_deg = bearing_deg
            n.last_label = res.label
            n.last_confidence = res.confidence

        # Triangulate across real wireless edge nodes if 2+ nodes have active bearings
        tri_track: Optional[RadarTrack] = None
        if not self._sim_intruders:
            rays = [
                (n.x, n.y, math.radians(n.bearing_deg))
                for n in self.nodes.values()
                if n.detecting and n.bearing_deg is not None
            ]
            est = triangulate_bearings(rays)
            if est is not None:
                tri_track = RadarTrack(
                    track_id="ACOUSTIC-EDGE",
                    source="acoustic_rf",
                    classification=f"{res.label} ({int(res.confidence * 100)}%)",
                    position=Vec3(x=round(est[0], 2), y=round(est[1], 2), z=25.0),
                    velocity=Vec3(x=0.0, y=0.0, z=0.0),
                    confidence=res.confidence,
                )
        return res, tri_track

    def step_sim(self, dt: float) -> List[RadarTrack]:
        """Step simulated acoustic+RF intruders and triangulate from wireless sensor nodes."""
        if not self.enabled or not self._sim_intruders:
            return []

        self._sim_phase += dt
        for n in self.nodes.values():
            n.detecting = False
            n.bearing_deg = None

        fused_tracks: List[RadarTrack] = []
        for idx, intr in enumerate(self._sim_intruders):
            intr["x"] += intr["vx"] * dt
            intr["y"] += intr["vy"] * dt
            if abs(intr["x"]) > 155.0:
                intr["vx"] *= -1.0
            if abs(intr["y"]) > 135.0:
                intr["vy"] *= -1.0

            # Slight realistic acoustic jitter
            f_base: AcousticFeatures = intr["features"]
            jitter = 3.5 * math.sin(self._sim_phase * 2.1 + idx)
            noisy = f_base.model_copy(update={"bpf_hz": round(f_base.bpf_hz + jitter, 1)})
            det = self.classifier.classify(noisy, auto_learn=self.auto_learn)
            if idx == 0:
                self.latest_detection = det

            # Collect DOA rays from all nodes in acoustic range
            rays: List[Tuple[float, float, float]] = []
            for n in self.nodes.values():
                d = math.hypot(intr["x"] - n.x, intr["y"] - n.y)
                if d <= n.range_m:
                    ang = math.atan2(intr["y"] - n.y, intr["x"] - n.x)
                    rays.append((n.x, n.y, ang))
                    if idx == 0 or not n.detecting:
                        n.detecting = True
                        n.bearing_deg = round(math.degrees(ang), 1)
                        n.last_label = det.label
                        n.last_confidence = det.confidence

            est = triangulate_bearings(rays)
            if est is not None:
                ex, ey = est
                tag = f"{det.label} ({int(det.confidence * 100)}%)"
                fused_tracks.append(
                    RadarTrack(
                        track_id=intr["track_id"],
                        source="acoustic_rf",
                        classification=tag,
                        position=Vec3(x=round(ex, 2), y=round(ey, 2), z=28.0),
                        velocity=Vec3(x=intr["vx"], y=intr["vy"], z=0.0),
                        confidence=det.confidence,
                    )
                )
        return fused_tracks

    def get_state(self) -> AcousticSystemState:
        return AcousticSystemState(
            enabled=self.enabled,
            auto_learn=self.auto_learn,
            nodes=list(self.nodes.values()),
            latest_detection=self.latest_detection,
            profiles=self.classifier.list_profiles(),
        )
