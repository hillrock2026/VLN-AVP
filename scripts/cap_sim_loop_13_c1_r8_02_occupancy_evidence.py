#!/usr/bin/env python3
"""CAP-SIM-LOOP-13-C1-R8-02: persist probe-level occupancy evidence.

The production scene runner (``scripts/cap18_03_06_scene_expansion.py``) writes
the occupancy grid and its per-cell metadata, but it drops the raw ``RayQuery``
records and the per-object targeted-probe attribution.  This read-only runner
calls the *same* production capture (``build_target_region_spec`` ->
``capture_target_region`` from ``vln.carla.target_region_capture``) over the
*same* ROI and persists:

- the capture plan,
- every targeted-object probe query (origin/endpoint/direction/hits),
- every reverse-origin retry query issued by the R8-01 horizontal fix,
- the full per-object targeted attribution (ray_confirmed / unresolved / hits),
- the complete per-cell records (already include targeted evidence + horizontal
  records), and
- a compact object-resolution summary.

It never spawns an actor, never applies control, never calls ``cast_ray``
outside production code and never creates a Kernel session.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from vln.carla.target_region_capture import (  # noqa: E402
    build_target_region_spec,
    capture_target_region,
    target_region_plan,
)

SCHEMA = "vln.cap_sim_loop_13_c1_r8_02.occupancy_evidence.v1"
_KEEP_QUERY_PURPOSES = {
    "targeted_object",
    "horizontal_cross_section_reverse_origin_retry",
}


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def load_scene_runner():
    path = REPO_ROOT / "scripts/cap18_03_06_scene_expansion.py"
    spec = importlib.util.spec_from_file_location("cap18_03_06_scene_expansion", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--scene-dir", required=True)
    parser.add_argument("--out", default="")
    args = parser.parse_args()

    scene_dir = Path(args.scene_dir).resolve()
    report = json.loads((scene_dir / "report.json").read_text(encoding="utf-8"))
    scene_id = report["scene_id"]
    floor_z_m = 5.785
    runner = load_scene_runner()

    import carla  # noqa: PLC0415

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    if world.get_map().name != report["map_name"]:
        raise SystemExit(
            f"map mismatch: live {world.get_map().name} != report {report['map_name']}"
        )

    spec = build_target_region_spec(
        runner.OCCUPANCY_ROI,
        scene_id=scene_id,
        ground_top_m=floor_z_m + runner.GROUND_OFFSET_M,
        body_bottom_m=floor_z_m + runner.BODY_BOTTOM_OFFSET_M,
        body_top_m=floor_z_m + runner.BODY_TOP_OFFSET_M,
        footprint=runner.PARKING_FOOTPRINT,
        resolution_m=float(runner.OCC_RESOLUTION_M),
        margin_m=runner.OCC_MARGIN_M,
        sample_step_m=runner.OCC_SAMPLE_STEP_M,
    )
    plan = target_region_plan(spec)
    run_id = f"R8-02-evidence-{int(time.time())}"
    timestamp = utc_now()
    frame_before = world.get_snapshot().frame
    result = capture_target_region(
        spec,
        world,
        carla,
        run_id=run_id,
        timestamp_utc=timestamp,
        max_cells=runner.MAX_CAPTURE_CELLS,
    )
    frame_after = world.get_snapshot().frame

    status_counts: dict[str, int] = {}
    for cell in result.cells:
        key = str(cell.get("final_status"))
        status_counts[key] = status_counts.get(key, 0) + 1

    targeted_queries = [
        query
        for query in result.queries
        if query.get("purpose") in _KEEP_QUERY_PURPOSES
    ]
    object_resolution = []
    for item in result.object_attribution:
        probe = item.get("targeted_probe")
        if probe is None:
            continue
        hits = probe.get("hits") or []
        object_resolution.append(
            {
                "object_id": item["object_id"],
                "name": item["name"],
                "body_z_overlap": item["body_z_overlap"],
                "ray_confirmed": item["ray_confirmed"],
                "unresolved": item["unresolved"],
                "query_ids": probe["query_ids"],
                "raw_hit_count": len(hits),
                "hits": hits,
                "world_bounding_box": item["world_bounding_box"],
            }
        )

    payload = {
        "schema": SCHEMA,
        "run_id": run_id,
        "scene_id": scene_id,
        "captured_at_utc": timestamp,
        "source": "vln.carla.target_region_capture:capture_target_region",
        "frames": {"before": frame_before, "after": frame_after},
        "safety": {
            "vehicle_motion": "NONE",
            "apply_control": False,
            "set_transform": False,
            "kernel_session": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
        "plan": plan.to_metadata(),
        "runtime": dict(result.runtime),
        "status_counts": status_counts,
        "untreated_cell_ids": list(result.untreated_cell_ids),
        "targeted_query_count": len(targeted_queries),
        "targeted_queries": targeted_queries,
        "object_resolution": object_resolution,
        "object_attribution": list(result.object_attribution),
        "cells": list(result.cells),
    }

    out_path = (
        Path(args.out).resolve()
        if args.out
        else scene_dir / "occupancy_evidence.json"
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    print(
        json.dumps(
            {
                "out": str(out_path),
                "run_id": run_id,
                "cell_count": len(result.cells),
                "status_counts": status_counts,
                "targeted_objects": len(object_resolution),
                "targeted_queries": len(targeted_queries),
            },
            indent=1,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
