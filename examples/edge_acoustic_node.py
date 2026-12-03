"""Reference Wireless Acoustic + Passive RF Edge Node for SwarmPilot.

Run on a Raspberry Pi, Jetson, or Linux laptop equipped with a MEMS microphone array
(and optional RTL-SDR / Wi-Fi RF scanner). Streams live acoustic+RF feature detections
to a remote SwarmPilot GCS server over Wi-Fi / LoRa / Ethernet.

Usage:
    python examples/edge_acoustic_node.py --server http://127.0.0.1:8000 --node-id MIC-EDGE-01 --x 120 --y -40
"""

from __future__ import annotations

import argparse
import math
import time
import urllib.request
import json


def post_json(url: str, payload: dict) -> dict:
    data = json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(url, data=data, headers={"Content-Type": "application/json"}, method="POST")
    with urllib.request.urlopen(req, timeout=3.0) as resp:
        return json.loads(resp.read().decode("utf-8"))


def main() -> None:
    parser = argparse.ArgumentParser(description="SwarmPilot Wireless Acoustic+RF Edge Node")
    parser.add_argument("--server", default="http://127.0.0.1:8000", help="SwarmPilot GCS URL")
    parser.add_argument("--node-id", default="MIC-EDGE-01", help="Unique sensor node ID")
    parser.add_argument("--x", type=float, default=90.0, help="Node East offset (m)")
    parser.add_argument("--y", type=float, default=65.0, help="Node North offset (m)")
    parser.add_argument("--bpf", type=float, default=265.0, help="Detected Blade Passage Frequency (Hz)")
    parser.add_argument("--rf-mhz", type=float, default=0.0, help="Detected RF band (0=RF-silent/fiber, 915, 2400, 5800)")
    args = parser.parse_args()

    # 1. Register wireless sensor node on SwarmPilot map
    post_json(
        f"{args.server}/api/acoustic/nodes",
        {"node_id": args.node_id, "x": args.x, "y": args.y, "range_m": 200.0},
    )
    print(f"Registered node {args.node_id} at ({args.x}m, {args.y}m) -> {args.server}")

    # 2. Stream periodic acoustic+RF detections (replace with real FFT/I2S mic capture on hardware)
    t = 0.0
    try:
        while True:
            bearing = (45.0 + 15.0 * math.sin(t * 0.4)) % 360.0
            payload = {
                "node_id": args.node_id,
                "bearing_deg": round(bearing, 1),
                "features": {
                    "bpf_hz": round(args.bpf + 2.5 * math.sin(t), 1),
                    "h2_ratio": 0.74,
                    "h3_ratio": 0.49,
                    "spectral_centroid_hz": round(args.bpf * 4.3, 1),
                    "spectral_flatness": 0.18,
                    "rf_band_mhz": args.rf_mhz,
                    "rf_bandwidth_mhz": 0.0 if args.rf_mhz == 0 else 20.0,
                },
            }
            res = post_json(f"{args.server}/api/acoustic/classify", payload)
            print(
                f"[{args.node_id}] DOA={bearing:5.1f} deg | AI={res['label']} "
                f"({res['confidence'] * 100:.0f}%) | RF={'SILENT' if res['rf_silent'] else f'{args.rf_mhz:.0f}MHz'}"
            )
            t += 1.0
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("Edge node stopped.")


if __name__ == "__main__":
    main()
