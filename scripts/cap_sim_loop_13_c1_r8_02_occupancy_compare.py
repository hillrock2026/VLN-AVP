#!/usr/bin/env python3
"""CAP-SIM-LOOP-13-C1-R8-02: compare fresh occupancy against the R7 capture.

Reads only saved artifacts (no CARLA calls) and writes a JSON comparison:

- cell-level status transitions between R7 and the fresh R8-02 capture,
- UNKNOWN-cause histogram for both,
- per-object targeted resolution for StaticMeshActor_93/1649/972,
- probe placement + raw hits for those three objects,
- proof for every recovered cell (horizontal clear, targeted confirmed,
  vertical clear, ground valid),
- the bay09 footprint status under the discovered candidate polygon, and
- the list of cells that remain UNKNOWN and which object keeps them so.
"""

from __future__ import annotations

import argparse
import collections
import json
import re
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
R7_CAPTURE = (
    REPO_ROOT / "artifacts/cap-sim-loop-13-c1-r7/scene-01/occupancy_capture.json"
)
R8_DIR = REPO_ROOT / "artifacts/cap-sim-loop-13-c1-r8-02"
R8_CAPTURE = R8_DIR / "scene-01/occupancy_capture.json"
R8_EVIDENCE = R8_DIR / "scene-01/occupancy_evidence.json"
BAY09_POLYGON = (
    (3.723172, -22.19),
    (3.723172, -19.81),
    (-1.682828, -19.81),
    (-1.682828, -22.19),
)
FOCUS_NAMES = (
    "StaticMeshActor_93_SM_0",
    "StaticMeshActor_1649_SM_0",
    "StaticMeshActor_972_SM_0",
)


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


def _cell_xy(grid: dict, cell: dict) -> tuple[float, float]:
    return (
        grid["origin_xy_m"][0] + cell["ix"] * grid["step_m"],
        grid["origin_xy_m"][1] + cell["iy"] * grid["step_m"],
    )


def _target_ids(query_ids) -> set[str]:
    found = set()
    for query_id in query_ids or ():
        match = re.search(
            r"_target_(.+)_(?:x|y)_(?:minus_to_plus|plus_to_minus)$", query_id
        )
        if match:
            found.add(match.group(1))
    return found


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default=str(R8_DIR / "occupancy_comparison.json"))
    args = parser.parse_args()

    r7 = json.loads(R7_CAPTURE.read_text(encoding="utf-8"))
    fresh = json.loads(R8_CAPTURE.read_text(encoding="utf-8"))
    evidence = json.loads(R8_EVIDENCE.read_text(encoding="utf-8"))

    grid_same = (
        r7["grid"]["origin_xy_m"] == fresh["grid"]["origin_xy_m"]
        and r7["grid"]["step_m"] == fresh["grid"]["step_m"]
        and len(r7["cell_evidence"]) == len(fresh["cell_evidence"])
    )
    r7_cells = {(c["ix"], c["iy"]): c for c in r7["cell_evidence"]}
    fresh_cells = {(c["ix"], c["iy"]): c for c in fresh["cell_evidence"]}
    full_cells = {(c["ix"], c["iy"]): c for c in evidence["cells"]}

    transitions = collections.Counter()
    recovered = []
    for key, old in r7_cells.items():
        new = fresh_cells[key]
        if old["status"] != new["status"]:
            transitions[f"{old['status']}->{new['status']}"] += 1
            if old["status"] == "UNKNOWN" and new["status"] != "UNKNOWN":
                detail = full_cells[key]
                x, y = _cell_xy(fresh["grid"], new)
                recovered.append(
                    {
                        "cell": {"ix": key[0], "iy": key[1], "x_m": x, "y_m": y},
                        "r7_cause": old.get("cause"),
                        "fresh_status": new["status"],
                        "horizontal": {
                            "status": detail["horizontal_evidence"]["status"],
                            "cause": detail["horizontal_evidence"]["cause"],
                            "query_count": detail["horizontal_evidence"]["query_count"],
                            "unresolved": detail["horizontal_evidence"]["unresolved"],
                        },
                        "vertical_status": detail["vertical_query"]["status"],
                        "ground_status": detail["ground_query"]["status"],
                        "targeted_confirmed": detail["targeted_evidence"][
                            "confirmed_object_ids"
                        ],
                        "targeted_unresolved": detail["targeted_evidence"][
                            "unresolved_object_ids"
                        ],
                        "dynamic_overlap_ids": detail["dynamic_actor_overlap_ids"],
                        "raw_query_ids": detail["raw_query_ids"],
                    }
                )

    def cause_hist(capture):
        return dict(
            sorted(
                collections.Counter(
                    str(cell.get("cause")) for cell in capture["cell_evidence"]
                ).items(),
                key=lambda item: -item[1],
            )
        )

    object_ids = {
        item["name"]: item["object_id"]
        for item in evidence["object_resolution"]
        if item["name"] in FOCUS_NAMES
    }
    by_query = {q["query_id"]: q for q in evidence["targeted_queries"]}
    focus_objects = []
    for item in evidence["object_resolution"]:
        if item["name"] not in FOCUS_NAMES:
            continue
        probes = []
        for query_id in item["query_ids"]:
            query = by_query.get(query_id)
            if query is None:
                continue
            probes.append(
                {
                    "query_id": query_id,
                    "purpose": query["purpose"],
                    "origin_m": query["origin_m"],
                    "endpoint_m": query["endpoint_m"],
                    "direction": query["direction"],
                    "z_m": query["height_m"]["z_m"],
                    "origin_inside_geometry": query["origin_inside_geometry"],
                    "hits": [
                        {
                            "location_m": hit["location_m"],
                            "attribution": hit["attribution"],
                            "candidate_object_ids": hit["candidate_object_ids"],
                        }
                        for hit in query["hits"]
                    ],
                }
            )
        unattributed_in_bbox = [
            hit
            for hit in item["hits"]
            if hit["attribution"] in ("NONE", "AMBIGUOUS")
            and hit["inside_target_bbox"]
        ]
        unique_in_bbox = [
            hit
            for hit in item["hits"]
            if hit["attribution"] == "UNIQUE" and hit["inside_target_bbox"]
        ]
        focus_objects.append(
            {
                "name": item["name"],
                "object_id": item["object_id"],
                "ray_confirmed": item["ray_confirmed"],
                "unresolved": item["unresolved"],
                "world_bounding_box": item["world_bounding_box"],
                "unique_hits_inside_bbox": len(unique_in_bbox),
                "unattributed_or_ambiguous_hits_inside_bbox": len(
                    unattributed_in_bbox
                ),
                "unresolved_reason": (
                    None
                    if not item["unresolved"]
                    else (
                        "UNATTRIBUTED_HIT_INSIDE_BBOX_TOLERANCE"
                        if unattributed_in_bbox
                        else "NO_UNIQUE_TARGET_FACE_HIT"
                    )
                ),
                "probes": probes,
                "hits": item["hits"],
            }
        )

    remaining = []
    for key, cell in fresh_cells.items():
        if cell["status"] != "UNKNOWN":
            continue
        if cell.get("cause") != (
            "HORIZONTAL_EVIDENCE_UNKNOWN:TARGETED_OBJECT_MESH_UNRESOLVED"
        ):
            continue
        detail = full_cells[key]
        x, y = _cell_xy(fresh["grid"], cell)
        remaining.append(
            {
                "cell": {"ix": key[0], "iy": key[1], "x_m": x, "y_m": y},
                "unresolved_object_ids": detail["targeted_evidence"][
                    "unresolved_object_ids"
                ],
                "confirmed_object_ids": detail["targeted_evidence"][
                    "confirmed_object_ids"
                ],
                "in_bay09_footprint": _inside(x, y, BAY09_POLYGON),
            }
        )

    def bay09(capture):
        counts = collections.Counter()
        cells = []
        for cell in capture["cell_evidence"]:
            x, y = _cell_xy(capture["grid"], cell)
            if _inside(x, y, BAY09_POLYGON):
                counts[cell["status"]] += 1
                if cell["status"] == "UNKNOWN":
                    cells.append(
                        {
                            "ix": cell["ix"],
                            "iy": cell["iy"],
                            "x_m": x,
                            "y_m": y,
                            "cause": cell.get("cause"),
                        }
                    )
        return {"counts": dict(counts), "unknown_cells": cells}

    payload = {
        "schema": "vln.cap_sim_loop_13_c1_r8_02.occupancy_comparison.v1",
        "grid_identical": grid_same,
        "r7_run_id": r7["run_id"],
        "fresh_run_id": fresh["run_id"],
        "evidence_run_id": evidence["run_id"],
        "status_counts": {
            "r7": r7["status_counts"],
            "fresh": fresh["status_counts"],
        },
        "cause_histogram": {
            "r7": cause_hist(r7),
            "fresh": cause_hist(fresh),
        },
        "transitions": dict(transitions),
        "recovered_cells": recovered,
        "recovered_count": len(recovered),
        "focus_objects": focus_objects,
        "focus_object_ids": object_ids,
        "remaining_targeted_unresolved": remaining,
        "remaining_targeted_unresolved_count": len(remaining),
        "bay09_footprint_polygon": list(BAY09_POLYGON),
        "bay09": {"r7": bay09(r7), "fresh": bay09(fresh)},
        "horizontal_reverse_origin_retry_queries": sum(
            1
            for query in evidence["targeted_queries"]
            if query["purpose"] == "horizontal_cross_section_reverse_origin_retry"
        ),
        "targeted_object_probe_queries": sum(
            1
            for query in evidence["targeted_queries"]
            if query["purpose"] == "targeted_object"
        ),
        "safety": {
            "source": "saved real CARLA capture artifacts only",
            "aabb_replay_used_as_hit_evidence": False,
            "thresholds_changed": False,
        },
    }

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    print(
        json.dumps(
            {
                "out": str(out_path),
                "transitions": payload["transitions"],
                "recovered_count": payload["recovered_count"],
                "remaining_targeted_unresolved_count": payload[
                    "remaining_targeted_unresolved_count"
                ],
                "focus": [
                    {
                        "name": item["name"],
                        "confirmed": item["ray_confirmed"],
                        "unresolved": item["unresolved"],
                        "reason": item["unresolved_reason"],
                    }
                    for item in focus_objects
                ],
                "bay09": {
                    "r7": payload["bay09"]["r7"]["counts"],
                    "fresh": payload["bay09"]["fresh"]["counts"],
                },
            },
            indent=1,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
