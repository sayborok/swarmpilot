"""Command-line entry point for SwarmPilot."""

from __future__ import annotations

import argparse
import sys
from typing import List, Optional

import uvicorn

from swarmpilot.backends.mavlink import MavlinkFleetBackend
from swarmpilot.backends.simulator import SimFleetBackend
from swarmpilot.backends.udp_bridge import UniversalUDPBackend
from swarmpilot.models import FormationType, MissionMode, SwarmConfig
from swarmpilot.server import create_app


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="swarmpilot",
        description="SwarmPilot — Open-source autonomous UAV swarm guidance & tactical Web GCS.",
    )
    parser.add_argument(
        "--backend",
        choices=["sim", "mavlink", "udp"],
        default="sim",
        help="Fleet backend: 'sim' (built-in), 'mavlink' (ArduPilot/PX4/Fiber-MAVLink), or 'udp' (Universal JSON-UDP).",
    )
    parser.add_argument(
        "--uavs",
        type=int,
        default=8,
        help="Initial number of UAVs in simulator mode (2-40). Default: 8.",
    )
    parser.add_argument(
        "--vehicles",
        type=str,
        default="udp:127.0.0.1:14550,udp:127.0.0.1:14551,fiber:udp:127.0.0.1:14552",
        help="Comma-separated MAVLink endpoints (prefix with 'fiber:' for fiber-optic UAVs).",
    )
    parser.add_argument(
        "--udp-port",
        type=int,
        default=14600,
        help="UDP listen port when --backend udp is used. Default: 14600.",
    )
    parser.add_argument(
        "--formation",
        choices=[f.value for f in FormationType],
        default=FormationType.V_FORMATION.value,
        help="Initial swarm formation.",
    )
    parser.add_argument(
        "--mode",
        choices=[m.value for m in MissionMode],
        default=MissionMode.TRACK_TARGET.value,
        help="Initial mission mode.",
    )
    parser.add_argument(
        "--altitude-layering",
        action="store_true",
        help="Enable altitude layering (+3m per UAV) for safer real-world flights.",
    )
    parser.add_argument("--host", type=str, default="127.0.0.1", help="Server bind host.")
    parser.add_argument("--port", type=int, default=8000, help="Server bind port.")
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)

    if args.backend == "sim":
        backend = SimFleetBackend(count=args.uavs)
    elif args.backend == "mavlink":
        conns = [c.strip() for c in args.vehicles.split(",") if c.strip()]
        if not conns:
            print("Error: --vehicles must specify at least one MAVLink endpoint.", file=sys.stderr)
            return 1
        backend = MavlinkFleetBackend(connection_strings=conns)
    else:
        backend = UniversalUDPBackend(listen_port=args.udp_port)

    config = SwarmConfig(
        formation=FormationType(args.formation),
        mode=MissionMode(args.mode),
        altitude_layering=args.altitude_layering,
    )

    app = create_app(backend=backend, config=config)
    print(f"SwarmPilot GCS running at http://{args.host}:{args.port} (backend={args.backend})")
    uvicorn.run(app, host=args.host, port=args.port, log_level="info")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
