#!/usr/bin/env python3
"""CAP-SIM-LOOP-13-C1-R9-03: fresh targeted-probe evidence for the deferred cells.

Read-only.  This runner reuses the deferred-cell layout of the R9-02 route grid
as a *locator only* (which coarse cells to re-measure).  Every hit, attribution
and frame is produced fresh by the production capture path
(``build_target_region_spec`` -> ``capture_target_region`` ->
``capture_required_region`` -> ``_targeted_probe`` -> ``_safe_probe_placement``).

It never spawns or destroys an actor, never applies control, never calls
``cast_ray`` outside production code and never creates a Kernel session.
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
SCHEMA = "vln.cap_sim_loop_13_c1_r9_03.probe_evidence.v1"
TARGET_NAME = "StaticMeshActor_1649_SM_0"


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


def _distance(a, b) -> float:
    return round(
        ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2) ** 0.5, 6
    )


def _capture_once(world, carla, spec, *, run_id: str, timestamp: str) -> dict:
    frame_before = world.get_snapshot().frame
    result = capture_target_region(
        spec, world, carla, run_id=run_id, timestamp_utc=timestamp
    )
    frame_after = world.get_snapshot().frame
    return {
        "run_id": run_id,
        "captured_at_utc": timestamp,
        "frames": {"before": frame_before, "after": frame_after},
        "frame_advanced": frame_after != frame_before,
        "plan": target_region_plan(spec).to_metadata(),
        "runtime": dict(result.runtime),
        "cells": list(result.cells),
        "object_attribution": list(result.object_attribution),
        "targeted_queries": [
            q for q in result.queries if q.get("purpose") == "targeted_object"
        ],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--route-dir", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--repeats", type=int, default=2)
    parser.add_argument("--resolution", type=float, default=0.4)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()

    route_dir = Path(args.route_dir).resolve()
    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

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
        raise SystemExit(f"route grid step {step} != requested {args.resolution}")

    locator_targets = []
    for record in inventory.get("records") or ():
        if record.get("target_status") != "VALID":
            continue
        polygon = (record.get("geometry") or {}).get("polygon_xy_m") or ()
        if len(polygon) < 3:
            continue
        cells = []
        for (ix, iy), status in statuses.items():
            if status != "unknown":
                continue
            cx = origin_x + ix * step
            cy = origin_y + iy * step
            if _inside(cx, cy, polygon):
                cells.append(
                    {"ix": ix, "iy": iy, "x_m": cx, "y_m": cy, "locator_status": status}
                )
        if cells:
            locator_targets.append(
                {
                    "target_id": record["target_id"],
                    "center_xy_m": (record.get("geometry") or {}).get("center_xy_m"),
                    "polygon_xy_m": polygon,
                    "locator_cells": cells,
                }
            )
    if not locator_targets:
        raise SystemExit("no deferred cells in locator route grid")

    xs = [c["x_m"] for t in locator_targets for c in t["locator_cells"]]
    ys = [c["y_m"] for t in locator_targets for c in t["locator_cells"]]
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

    runs = []
    for repeat in range(args.repeats):
        if repeat:
            try:
                world.wait_for_tick(5.0)
            except Exception:  # noqa: BLE001 - wait is best effort only
                time.sleep(1.0)
        run_id = f"R9-03-probe-{int(time.time())}-r{repeat}"
        payload = _capture_once(
            world, carla, spec, run_id=run_id, timestamp=utc_now()
        )
        # Align each locator cell to the fresh evidence cell record.
        evidence = {
            (round(c["x_m"], 3), round(c["y_m"], 3)): c for c in payload["cells"]
        }
        for target in locator_targets:
            for cell in target["locator_cells"]:
                detail = evidence.get((round(cell["x_m"], 3), round(cell["y_m"], 3)))
                if detail is None:
                    cell.setdefault("observations", []).append(None)
                    continue
                targeted = detail["targeted_evidence"]
                cell.setdefault("observations", []).append(
                    {
                        "run_id": run_id,
                        "frames": payload["frames"],
                        "final_status": detail["final_status"],
                        "final_cause": detail.get("final_cause"),
                        "horizontal_status": detail["horizontal_evidence"]["status"],
                        "horizontal_cause": detail["horizontal_evidence"]["cause"],
                        "vertical_status": detail["vertical_query"]["status"],
                        "ground_status": detail["ground_query"]["status"],
                        "confirmed_object_ids": targeted["confirmed_object_ids"],
                        "unresolved_object_ids": targeted["unresolved_object_ids"],
                        "unresolved_names": [
                            name_by_id.get(item, item)
                            for item in targeted["unresolved_object_ids"]
                        ],
                        "targeted_query_ids": targeted["query_ids"],
                    }
                )
        # Persist the full target object record (fresh) for the binder.
        target_object = None
        for item in payload["object_attribution"]:
            if str(item.get("object_id")) == "4430700345881188715" or (
                item.get("name") == TARGET_NAME
            ):
                target_object = item
                break
        payload["binder_1649"] = target_object
        (out_dir / f"run-{repeat}.json").write_text(
            json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
            encoding="utf-8",
        )
        runs.append(
            {
                "run_id": run_id,
                "frames": payload["frames"],
                "frame_advanced": payload["frame_advanced"],
                "cell_count": len(payload["cells"]),
                "object_count": len(payload["object_attribution"]),
                "binder_1649": {
                    "present": target_object is not None,
                    "object_id": (target_object or {}).get("object_id"),
                    "name": (target_object or {}).get("name"),
                    "unresolved": (target_object or {}).get("unresolved"),
                    "ray_confirmed": (target_object or {}).get("ray_confirmed"),
                    "targeted_probe": (target_object or {}).get("targeted_probe"),
                },
            }
        )
        print(
            json.dumps(
                {
                    "run": run_id,
                    "frames": payload["frames"],
                    "binder_1649_unresolved": (target_object or {}).get("unresolved"),
                    "binder_1649_confirmed": (target_object or {}).get("ray_confirmed"),
                }
            )
        )

    # Fresh per-cell status summary (unique cells after all repeats).
    cell_summary = []
    for target in locator_targets:
        for cell in target["locator_cells"]:
            observations = [obs for obs in cell.get("observations") or () if obs]
            cell_summary.append(
                {
                    "target_id": target["target_id"],
                    "ix": cell["ix"],
                    "iy": cell["iy"],
                    "x_m": cell["x_m"],
                    "y_m": cell["y_m"],
                    "locator_status": cell["locator_status"],
                    "fresh_statuses": [obs["final_status"] for obs in observations],
                    "fresh_causes": [obs["final_cause"] for obs in observations],
                    "unresolved_names": [
                        name
                        for obs in observations
                        for name in obs["unresolved_names"]
                    ],
                }
            )

    summary = {
        "schema": SCHEMA,
        "created_at_utc": utc_now(),
        "locator_route_dir": str(route_dir),
        "scene_id": occupancy.get("scene_id"),
        "capture_rect_xy_m": [rect_xmin, rect_ymin, rect_xmax, rect_ymax],
        "plan": target_region_plan(spec).to_metadata(),
        "repeats": args.repeats,
        "runs": runs,
        "cell_summary": cell_summary,
        "safety": {
            "actor_spawned": False,
            "actor_destroyed": False,
            "vehicle_control": "NONE",
            "vehicle_motion": "NONE",
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
    }
    (out_dir / "summary.json").write_text(
        json.dumps(summary, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    print(json.dumps({"out_dir": str(out_dir), "cells": len(cell_summary)}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
