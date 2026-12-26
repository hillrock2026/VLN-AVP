#!/usr/bin/env python3
"""CAP-SIM-LOOP-13-C1-R8-02: probe-level evidence for an arbitrary live ROI.

Used to obtain real probe evidence for cells whose route-grid status changed
between runs (for example 0.4 m merged occupancy cells that moved from
OCCUPIED to CLEAR).  It calls the same production capture as the scene runner
over a caller-supplied rectangle and persists the full per-cell records.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from vln.carla.parking_verdict import PARKING_FOOTPRINT  # noqa: E402
from vln.carla.target_region_capture import (  # noqa: E402
    build_target_region_spec,
    capture_target_region,
    target_region_plan,
)

FLOOR_Z_M = 5.785
GROUND_OFFSET_M = 0.035
BODY_BOTTOM_OFFSET_M = 0.115
BODY_TOP_OFFSET_M = 1.615


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--rect", required=True, help="xmin,ymin,xmax,ymax in CARLA world metres"
    )
    parser.add_argument("--resolution", type=float, default=0.4)
    parser.add_argument("--scene-id", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()

    xmin, ymin, xmax, ymax = (float(v) for v in args.rect.split(","))
    polygon = ((xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax))

    import carla  # noqa: PLC0415

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    spec = build_target_region_spec(
        polygon,
        scene_id=args.scene_id,
        ground_top_m=FLOOR_Z_M + GROUND_OFFSET_M,
        body_bottom_m=FLOOR_Z_M + BODY_BOTTOM_OFFSET_M,
        body_top_m=FLOOR_Z_M + BODY_TOP_OFFSET_M,
        footprint=PARKING_FOOTPRINT,
        resolution_m=args.resolution,
        margin_m=0.2,
        sample_step_m=0.10,
    )
    plan = target_region_plan(spec)
    run_id = f"R8-02-region-{int(time.time())}"
    timestamp = utc_now()
    frame_before = world.get_snapshot().frame
    result = capture_target_region(
        spec, world, carla, run_id=run_id, timestamp_utc=timestamp
    )
    frame_after = world.get_snapshot().frame

    payload = {
        "schema": "vln.cap_sim_loop_13_c1_r8_02.region_evidence.v1",
        "run_id": run_id,
        "scene_id": args.scene_id,
        "captured_at_utc": timestamp,
        "frames": {"before": frame_before, "after": frame_after},
        "plan": plan.to_metadata(),
        "runtime": dict(result.runtime),
        "object_attribution": list(result.object_attribution),
        "cells": list(result.cells),
    }
    out_path = Path(args.out).resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    counts: dict[str, int] = {}
    for cell in result.cells:
        key = str(cell.get("final_status"))
        counts[key] = counts.get(key, 0) + 1
    print(json.dumps({"out": str(out_path), "cells": len(result.cells), "counts": counts}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
