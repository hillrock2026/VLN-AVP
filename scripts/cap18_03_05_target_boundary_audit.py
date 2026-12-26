#!/usr/bin/env python3
"""CAP-18.03-05 Task A: read-only physical-boundary audit of scene candidates.

Reuses the production ``verify_boundary_support`` gate on every scene-derived
candidate that has at least two physical supports. No ego spawn, no motion, no
occupancy modification. The audit answers one question only: can any candidate
satisfy the strict "all non-entry edges have body-height physical support"
gate?

Run with the CARLA 0.10 interpreter:

    PYTHONPATH=src /home/gaosong/workspace/.venv-carla010/bin/python \
        scripts/cap18_03_05_target_boundary_audit.py
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import carla  # noqa: E402

from vln.carla.boundary_verification import verify_boundary_support  # noqa: E402


def _edge_midpoint(a, b):
    return ((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5)


def _entry_from_approach(polygon, approach_polygon):
    """The open edge is the bay edge shared with the approach corridor."""

    ax = sum(point[0] for point in approach_polygon) / len(approach_polygon)
    ay = sum(point[1] for point in approach_polygon) / len(approach_polygon)
    best = None
    for index in range(len(polygon)):
        a = polygon[index]
        b = polygon[(index + 1) % len(polygon)]
        mid = _edge_midpoint(a, b)
        distance = math.hypot(mid[0] - ax, mid[1] - ay)
        if best is None or distance < best[0]:
            best = (distance, mid)
    return best[1]


def _physical_sides(candidate):
    return [
        support.get("side")
        for support in candidate.get("supported_sides") or ()
        if support.get("support_kind") == "PHYSICAL_STRUCTURE"
        and support.get("validation") == "VALID"
    ]


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--model",
        default=str(
            REPO_ROOT / "artifacts/cap-18-03-02-01/scene_geometry_model.json"
        ),
    )
    parser.add_argument(
        "--out",
        default=str(REPO_ROOT / "artifacts/cap-18-03-05/boundary_audit.json"),
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--min-physical-sides", type=int, default=2)
    args = parser.parse_args(argv)

    model = json.loads(Path(args.model).read_text(encoding="utf-8"))
    candidates = [
        candidate
        for candidate in model.get("candidates") or ()
        if len(_physical_sides(candidate)) >= args.min_physical_sides
    ]

    client = carla.Client(args.host, args.port)
    client.set_timeout(30.0)
    world = client.get_world()
    frame = world.get_snapshot().frame
    captured_at = datetime.now(timezone.utc).isoformat()

    records = []
    for candidate in candidates:
        polygon = [tuple(point) for point in candidate["polygon_xy_m"]]
        approach = [
            tuple(point)
            for point in (candidate.get("approach") or {}).get(
                "polygon_xy_m", ()
            )
        ]
        if len(approach) < 3:
            records.append(
                {
                    "candidate_id": candidate["candidate_id"],
                    "status": "NO_APPROACH_CORRIDOR",
                }
            )
            continue
        entry = _entry_from_approach(polygon, approach)
        result = verify_boundary_support(
            world,
            carla,
            bay_id=candidate["candidate_id"],
            slot_node_id="audit_slot",
            polygon=polygon,
            entry_xy=entry,
            floor_z_m=float(candidate["center_world_m"][2]),
            timestamp_utc=captured_at,
            frame=frame,
        )
        metadata = result.to_metadata()
        records.append(
            {
                "candidate_id": candidate["candidate_id"],
                "scene_candidate_status": candidate.get("status"),
                "open_side": candidate.get("open_side"),
                "physical_sides": _physical_sides(candidate),
                "center_xy_m": candidate["center_world_m"][:2],
                "length_m": candidate.get("length_m"),
                "width_m": candidate.get("width_m"),
                "entry_xy_m": [round(value, 6) for value in entry],
                "status": result.status,
                "boundary_verified": result.boundary_verified,
                "required_edge_count": sum(
                    1 for edge in result.edges if edge.required
                ),
                "verified_required_edge_count": sum(
                    1
                    for edge in result.edges
                    if edge.required and edge.verified
                ),
                "verification": metadata,
            }
        )

    payload = {
        "task_id": "CAP-18.03-05-01",
        "schema": "vln.cap18_03_05.boundary_audit.v1",
        "source_model": str(Path(args.model).resolve()),
        "scene_id": model.get("scene_id") or model.get("model_id"),
        "scene_snapshot_id": model.get("snapshot_id"),
        "map_name": "Carla/Maps/UndergroundCarPark",
        "frame": frame,
        "captured_at_utc": captured_at,
        "selection_rule": (
            f"scene candidates with >= {args.min_physical_sides} validated "
            "PHYSICAL_STRUCTURE supports"
        ),
        "candidate_count": len(records),
        "verified_target_count": sum(
            1 for item in records if item.get("boundary_verified") is True
        ),
        "safety": {
            "vehicle_spawn": "NONE",
            "vehicle_motion": "NONE",
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
        "records": records,
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=1) + "\n", encoding="utf-8")

    for item in records:
        print(
            item["candidate_id"],
            item.get("status"),
            "required",
            item.get("verified_required_edge_count"),
            "/",
            item.get("required_edge_count"),
            "physical",
            item.get("physical_sides"),
        )
    print("verified targets:", payload["verified_target_count"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())