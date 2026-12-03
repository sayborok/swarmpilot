"""Allow running via `python -m swarmpilot`."""

from swarmpilot.cli import main

if __name__ == "__main__":
    raise SystemExit(main())
