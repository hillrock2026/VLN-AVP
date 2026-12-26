#!/usr/bin/env python3
"""CAP-SIM-LOOP-12-WP3-B Phase 1: build the WP3-A -> WP2-R2 geometry adapter.

Reads the real WP3-A live-ego evidence run, verifies source hashes, and writes
an independent adapter artifact that `_load_obstacle_probe` can consume
directly.  It never overwrites WP3-A evidence and never touches CARLA.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.loop12_offline_replay import _load_obstacle_probe  # noqa: E402
from vln.carla.wp3a_geometry_adapter import (  # noqa: E402
    write_wp3a_geometry_adapter,
)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Build a provenance-labelled WP3-A -> WP2-R2 geometry adapter "
            "from a real WP3-A live-ego evidence run. No CARLA access."
        )
    )
    parser.add_argument(
        "--run-dir",
        required=True,
        help="WP3-A evidence run directory (e.g. artifacts/.../run-...live-ego)",
    )
    parser.add_argument(
        "--output",
        required=True,
        help="New adapter output JSON path outside the WP3-A evidence run",
    )
    args = parser.parse_args(argv)

    summary = write_wp3a_geometry_adapter(
        args.run_dir,
        args.output,
        overwrite=False,
    )
    points, source, metadata = _load_obstacle_probe(args.output)
    summary.update(
        {
            "loader_point_count": len(points),
            "loader_status": metadata.get("status"),
            "loader_sha256": metadata.get("sha256"),
            "loader_probe_generated_utc": metadata.get("probe_generated_utc"),
            "loader_probe_carla_map": metadata.get("probe_carla_map"),
            "loader_source": source,
        }
    )
    print(json.dumps(summary, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
