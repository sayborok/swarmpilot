"""Unit & API tests for Acoustic+RF bearing triangulation and online self-learning AI classifier."""

from __future__ import annotations

import math
from pathlib import Path

from fastapi.testclient import TestClient

from swarmpilot.backends.simulator import SimFleetBackend
from swarmpilot.models import AcousticFeatures
from swarmpilot.sensors.acoustic_rf import DroneSignatureClassifier, triangulate_bearings
from swarmpilot.server import create_app


def test_bearing_triangulation_accuracy():
    true_x, true_y = 35.0, -25.0
    nodes = [(-100.0, 80.0), (110.0, 75.0), (90.0, -100.0)]
    rays = [(nx, ny, math.atan2(true_y - ny, true_x - nx)) for nx, ny in nodes]
    est = triangulate_bearings(rays)
    assert est is not None
    assert math.hypot(est[0] - true_x, est[1] - true_y) < 0.01


def test_online_self_learning_drone_classifier(tmp_path: Path):
    clf = DroneSignatureClassifier(store_path=tmp_path / "sigs.json")

    # 1. Recognize RF-silent fiber FPV drone
    fiber_feat = AcousticFeatures(
        bpf_hz=266.0,
        h2_ratio=0.75,
        h3_ratio=0.51,
        spectral_centroid_hz=1185.0,
        spectral_flatness=0.19,
        rf_band_mhz=0.0,
        rf_bandwidth_mhz=0.0,
    )
    det = clf.classify(fiber_feat)
    assert det.label == "fpv_fiber_silent"
    assert det.rf_silent is True
    assert det.confidence > 0.85

    # 2. Novel signature -> teach online -> immediately recognized on next sample
    novel_feat = AcousticFeatures(
        bpf_hz=375.0,
        h2_ratio=0.30,
        h3_ratio=0.15,
        spectral_centroid_hz=1750.0,
        spectral_flatness=0.35,
        rf_band_mhz=433.0,
        rf_bandwidth_mhz=1.0,
    )
    det_before = clf.classify(novel_feat, auto_learn=False)
    assert det_before.is_novel is True

    prof = clf.learn("custom_ducted_433", novel_feat)
    assert prof.label == "custom_ducted_433"
    assert prof.samples == 1

    det_after = clf.classify(novel_feat)
    assert det_after.label == "custom_ducted_433"
    assert det_after.confidence > 0.95


def test_acoustic_api_endpoints():
    app = create_app(backend=SimFleetBackend(count=6), tick_hz=20.0)
    with TestClient(app) as client:
        assert client.post("/api/acoustic/sim").json()["enabled"] is True
        res = client.post(
            "/api/acoustic/classify",
            json={
                "features": {
                    "bpf_hz": 265.0,
                    "h2_ratio": 0.76,
                    "h3_ratio": 0.52,
                    "spectral_centroid_hz": 1180.0,
                    "spectral_flatness": 0.19,
                    "rf_band_mhz": 0.0,
                    "rf_bandwidth_mhz": 0.0,
                }
            },
        )
        assert res.status_code == 200
        assert res.json()["label"] == "fpv_fiber_silent"
        assert client.post("/api/acoustic/learn", json={"label": "test_custom_uav"}).status_code == 200
        assert client.delete("/api/acoustic/profiles/test_custom_uav").status_code == 200
        assert client.post("/api/acoustic/autolearn", json={"enabled": True}).status_code == 200
