#!/usr/bin/env python3
"""CAP-SIM-LOOP-13-C1-R9-02: per-cell causal evidence for deferred targets.

R9-01 found that the 0.4 m route grid's UNKNOWN cells under a deferred target
had no same-scene per-cell query/hit record.  This runner:

1. loads the fresh route occupancy and the in-run discovered inventory,
2. finds every VALID target whose footprint contains UNKNOWN cells
   (``TARGET_OCCUPANCY_UNKNOWN``-style deferral) -- no bay id is hardcoded,
3. aligns a production capture to the *exact* route grid cells covering those
   footprints (same 0.4 m step, same cell centres),
4. persists every cell record, every targeted-object probe query (origin /
   endpoint / direction / hits / attribution) and the per-object attribution,
5. cross-checks the fresh evidence status against the route occupancy status,
   and reports the unresolved object(s) per UNKNOWN cell.

It never spawns a vehicle, never applies control and never creates a Kernel
session.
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
MARGIN_M = 0.2
SCHEMA = "vln.cap_sim_loop_13_c1_r9_02.deferred_target_evidence.v1"


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _inside(px: float, py: float, polygon) -> bool:
    inside = False
    count = len(polygon)
    for index in range(count):
        x1, y1 = polygon[index]
        x2, y2 = polygon[(index + 1) % count]
        if (y1 > py) != (y2 > py):
            if px < (x2 - x1) * (py - y1) / (y2 - y1) + x1:
                inside = not inside
    return inside


def _load_grid(occupancy: dict):
    origin_x, origin_y = (float(v) for v in occupancy["origin_xy_m"])
    step = float(occupancy["step_m"])
    nx, ny = int(occupancy["nx"]), int(occupancy["ny"])
    statuses: dict[tuple[int, int], str] = {}
    for key, status in (
        ("clear_cells", "clear"),
        ("occupied_cells", "occupied"),
        ("unknown_cells", "unknown"),
    ):
        for cell in occupancy.get(key) or ():
            statuses[(int(cell["ix"]), int(cell["iy"]))] = status
    return origin_x, origin_y, step, nx, ny, statuses


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--route-dir", required=True)
    parser.add_argument("--resolution", type=float, default=0.4)
    parser.add_argument("--out", required=True)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()

    route_dir = Path(args.route_dir).resolve()
    occupancy = json.loads((route_dir / "occupancy.json").read_text("utf-8"))
    inventory = json.loads(
        (route_dir / "discovered_target_inventory.json").read_text("utf-8")
    )
    snapshot = json.loads((route_dir / "scene_snapshot.json").read_text("utf-8"))
    name_by_id = {
        str(item.get("object_id")): item.get("name")
        for item in snapshot.get("static_obstacles") or ()
    }

    origin_x, origin_y, step, nx, ny, statuses = _load_grid(occupancy)
    if abs(step - args.resolution) > 1e-9:
        raise SystemExit(
            f"route grid step {step} != requested evidence step {args.resolution}"
        )

    deferred = []
    for record in inventory.get("records") or ():
        if record.get("target_status") != "VALID":
            continue
        geometry = record.get("geometry") or {}
        polygon = geometry.get("polygon_xy_m") or ()
        if len(polygon) < 3:
            continue
        unknown_cells = []
        for (ix, iy), status in statuses.items():
            if status != "unknown":
                continue
            cx = origin_x + ix * step
            cy = origin_y + iy * step
            if _inside(cx, cy, polygon):
                unknown_cells.append({"ix": ix, "iy": iy, "x_m": cx, "y_m": cy,
                                      "status": status})
        if unknown_cells:
            deferred.append(
                {
                    "target_id": record["target_id"],
                    "center_xy_m": geometry.get("center_xy_m"),
                    "polygon_xy_m": polygon,
                    "unknown_cells": unknown_cells,
                }
            )

    summary = {
        "schema": SCHEMA,
        "created_at_utc": utc_now(),
        "route_dir": str(route_dir),
        "scene_id": occupancy.get("scene_id"),
        "route_grid": {
            "origin_xy_m": [origin_x, origin_y],
            "step_m": step,
            "nx": nx,
            "ny": ny,
            "status_counts": occupancy.get("status_counts"),
        },
        "deferred_targets": deferred,
        "target_count_with_unknown_footprint": len(deferred),
    }

    if not deferred:
        Path(args.out).write_text(
            json.dumps({**summary, "capture": None}, indent=1, ensure_ascii=False)
            + "\n",
            encoding="utf-8",
        )
        print(json.dumps(summary["target_count_with_unknown_footprint"]))
        return 0

    xs = [c["x_m"] for t in deferred for c in t["unknown_cells"]]
    ys = [c["y_m"] for t in deferred for c in t["unknown_cells"]]
    # TargetRegionSpec puts one 0.2 m margin cell row outside the rectangle, so
    # rect_min = first_capture_centre + margin to land exactly on route cells.
    rect_xmin = min(xs) + MARGIN_M
    rect_ymin = min(ys) + MARGIN_M
    rect_xmax = max(xs) + MARGIN_M
    rect_ymax = max(ys) + MARGIN_M
    polygon = (
        (rect_xmin, rect_ymin),
        (rect_xmax, rect_ymin),
        (rect_xmax, rect_ymax),
        (rect_xmin, rect_ymax),
    )

    import carla  # noqa: PLC0415

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    spec = build_target_region_spec(
        polygon,
        scene_id=str(occupancy.get("scene_id")),
        ground_top_m=FLOOR_Z_M + GROUND_OFFSET_M,
        body_bottom_m=FLOOR_Z_M + BODY_BOTTOM_OFFSET_M,
        body_top_m=FLOOR_Z_M + BODY_TOP_OFFSET_M,
        footprint=PARKING_FOOTPRINT,
        resolution_m=args.resolution,
        margin_m=MARGIN_M,
        sample_step_m=0.10,
    )
    plan = target_region_plan(spec)
    run_id = f"R9-02-deferred-{int(time.time())}"
    timestamp = utc_now()
    frame_before = world.get_snapshot().frame
    result = capture_target_region(
        spec, world, carla, run_id=run_id, timestamp_utc=timestamp
    )
    frame_after = world.get_snapshot().frame

    evidence_cells = {
        (round(c["x_m"], 3), round(c["y_m"], 3)): c for c in result.cells
    }
    queried = {q["query_id"]: q for q in result.queries}
    for target in deferred:
        for cell in target["unknown_cells"]:
            detail = evidence_cells.get((round(cell["x_m"], 3), round(cell["y_m"], 3)))
            if detail is None:
                cell["same_cell_evidence"] = None
                continue
            targeted = detail["targeted_evidence"]
            cell["same_cell_evidence"] = {
                "final_status": detail["final_status"],
                "final_cause": detail.get("final_cause"),
                "matches_route_status": (
                    (detail["final_status"] == "KNOWN_CLEAR_AT_TESTED_QUERY"
                     and cell["status"] == "clear")
                    or (detail["final_status"] == "KNOWN_OBSTACLE"
                        and cell["status"] == "occupied")
                    or (detail["final_status"] == "UNKNOWN"
                        and cell["status"] == "unknown")
                ),
                "horizontal": {
                    "status": detail["horizontal_evidence"]["status"],
                    "cause": detail["horizontal_evidence"]["cause"],
                    "query_count": detail["horizontal_evidence"]["query_count"],
                    "query_ids": detail["horizontal_evidence"]["query_ids"],
                },
                "vertical_status": detail["vertical_query"]["status"],
                "ground_status": detail["ground_query"]["status"],
                "targeted_confirmed_object_ids": targeted["confirmed_object_ids"],
                "targeted_unresolved_object_ids": targeted["unresolved_object_ids"],
                "targeted_unresolved_object_names": [
                    name_by_id.get(item, item)
                    for item in targeted["unresolved_object_ids"]
                ],
                "targeted_query_ids": targeted["query_ids"],
            }

    payload = {
        **summary,
        "run_id": run_id,
        "captured_at_utc": timestamp,
        "frames": {"before": frame_before, "after": frame_after},
        "capture_rect_xy_m": [rect_xmin, rect_ymin, rect_xmax, rect_ymax],
        "plan": plan.to_metadata(),
        "runtime": dict(result.runtime),
        "object_attribution": list(result.object_attribution),
        "cells": list(result.cells),
        "targeted_queries": [
            q for q in result.queries
            if q.get("purpose") in (
                "targeted_object",
                "horizontal_cross_section_reverse_origin_retry",
            )
        ],
        "all_queries_by_id": queried,
    }
    Path(args.out).write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    print(
        json.dumps(
            {
                "out": args.out,
                "run_id": run_id,
                "targets_with_unknown_footprint": len(deferred),
                "cells": len(result.cells),
                "deferred": [
                    {
                        "target_id": t["target_id"],
                        "unknown_cells": [
                            {
                                "ix": c["ix"],
                                "iy": c["iy"],
                                "ev": (c.get("same_cell_evidence") or {}).get(
                                    "final_cause"
                                ),
                                "unresolved": (c.get("same_cell_evidence") or {}).get(
                                    "targeted_unresolved_object_names"
                                ),
                            }
                            for c in t["unknown_cells"]
                        ],
                    }
                    for t in deferred
                ],
            },
            indent=1,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
