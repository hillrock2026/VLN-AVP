#!/usr/bin/env python
"""AB-02-02-03: read-only capture of the w4 spawn footprint's north band.

The measured CAP-12-03-07 corridor grid ends at y=-5.5. The validated w4
spawn (-7.6,-7.6,-35 deg) puts two footprint corners at y=-5.39 and -5.49,
i.e. inside a cell row that the grid does not contain, so the joint planner
reports those connector poses as OUTSIDE_GRID.

This script measures only the missing row(s) with the existing production
ray-cast capture. It never spawns or moves a vehicle, ticks the world, changes
world settings or calls a model.

Usage::

    /home/gaosong/workspace/.venv-carla010/bin/python \
        scripts/ab02_02_03_capture_start_footprint.py \
        --output-dir docs/evidence/ab-02-02-03/w4-start-capture-01
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

import carla  # noqa: E402

from vln.carla.parking_verdict import PARKING_FOOTPRINT  # noqa: E402
from vln.carla.runtime_occupancy import (  # noqa: E402
    RuntimeOccupancySnapshot,
    snapshot_from_capture_result,
)
from vln.carla.target_region_capture import (  # noqa: E402
    build_target_region_spec,
    capture_target_region,
    target_region_plan,
)

# Lattice-aligned with the CAP-12-03-07 merged grid: origin (-15.6,-21.4),
# step 0.2. This polygon with margin 0 gives origin (-10.2,-5.4) and covers the
# two missing rows (centres y=-5.4 and -5.2) across the w4 spawn footprint.
TARGET_POLYGON = (
    (-10.2, -5.4),
    (-5.0, -5.4),
    (-5.0, -5.2),
    (-10.2, -5.2),
)
GROUND_TOP_M = 5.82
BODY_BOTTOM_M = 5.90
BODY_TOP_M = 7.40


def _write(path: Path, payload) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True, default=str) + "\n",
        encoding="utf-8",
    )


def _grid_payload(grid) -> dict:
    cells = []
    for iy in range(grid.ny):
        for ix in range(grid.nx):
            cells.append(
                {
                    "cell_id": f"x{ix}_y{iy}",
                    "ix": ix,
                    "iy": iy,
                    "x_m": grid.origin_x + ix * grid.step_m,
                    "y_m": grid.origin_y + iy * grid.step_m,
                    "status": grid.status(ix, iy),
                }
            )
    return {
        "grid": {
            "origin_xy_m": [grid.origin_x, grid.origin_y],
            "step_m": grid.step_m,
            "nx": grid.nx,
            "ny": grid.ny,
            "cell_count": grid.nx * grid.ny,
            "coverage_xy_m": list(grid.coverage_bounds),
        },
        "cells": cells,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=REPO_ROOT / "docs/evidence/ab-02-02-03/w4-start-capture-01",
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--resolution-m", type=float, default=0.2)
    parser.add_argument("--margin-m", type=float, default=0.0)
    parser.add_argument("--run-id", default="ab02-02-03-w4-start-capture-r1")
    args = parser.parse_args(argv)

    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)

    spec = build_target_region_spec(
        TARGET_POLYGON,
        scene_id="ab02-02-03-w4-start-footprint",
        ground_top_m=GROUND_TOP_M,
        body_bottom_m=BODY_BOTTOM_M,
        body_top_m=BODY_TOP_M,
        footprint=PARKING_FOOTPRINT,
        resolution_m=args.resolution_m,
        margin_m=args.margin_m,
        sample_step_m=0.10,
    )
    plan = target_region_plan(spec)
    _write(output / "capture_spec.json", spec.to_metadata())
    _write(output / "capture_plan.json", plan.manifest)

    client = carla.Client(args.host, args.port)
    client.set_timeout(20.0)
    world = client.get_world()
    result = capture_target_region(
        spec,
        world,
        carla,
        run_id=args.run_id,
        timestamp_utc=datetime.now(timezone.utc).isoformat(),
    )
    snapshot: RuntimeOccupancySnapshot = snapshot_from_capture_result(
        result,
        scene_id=spec.scene_id,
        template=spec.grid_template(),
        source="vln.carla.target_region_capture",
    )
    grid = snapshot.cells
    counts = snapshot.counts()
    grid_payload = _grid_payload(grid)
    payload = {
        "schema": "vln.skill.ab02.corridor_capture.v1",
        "run_id": result.run_id,
        "captured_at_utc": result.timestamp_utc,
        "scene_id": spec.scene_id,
        "read_only": True,
        "vehicle_spawn": False,
        "vehicle_motion": False,
        "world_tick": False,
        "taichu_call": False,
        "spec": spec.to_metadata(),
        "status_counts": counts,
        "snapshot": snapshot.to_metadata(),
        "grid": grid_payload["grid"],
        "cells": grid_payload["cells"],
        "environment_object_count": len(result.environment_objects),
        "untreated_cell_count": len(result.untreated_cell_ids),
    }
    _write(output / "capture_result.json", payload)
    print(
        json.dumps(
            {
                "output": str(output),
                "run_id": result.run_id,
                "status_counts": counts,
                "grid": {
                    "origin_xy_m": [grid.origin_x, grid.origin_y],
                    "nx": grid.nx,
                    "ny": grid.ny,
                    "step_m": grid.step_m,
                    "coverage_xy_m": list(grid.coverage_bounds),
                },
                "untreated_cell_count": len(result.untreated_cell_ids),
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
