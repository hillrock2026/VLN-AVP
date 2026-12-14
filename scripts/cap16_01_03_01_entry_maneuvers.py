#!/usr/bin/env python3
"""CAP-16-01-03-01: real-scene Entry candidate evidence (read-only).

Consumes the CAP-16-01-02A run-04 Alignment poses and the measured bay-03
obstacle probe, runs the fixed production route builder and the new
multi-candidate selector, and writes the complete candidate list (statuses,
rejection reasons, selected route) plus an explicit Alignment replanning
requirement example.

No CARLA, Kernel, motion or threshold change is involved.
"""

from __future__ import annotations

import hashlib
import json
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.alignment_scene import bay03_alignment_target  # noqa: E402
from vln.carla.entry_maneuvers import select_entry_route  # noqa: E402
from vln.carla.entry_scene import build_bay03_entry_route  # noqa: E402
from vln.carla.parking_verdict import (  # noqa: E402
    BAY03_POLYGON,
    PARKING_FOOTPRINT,
)
from vln.carla.underground_carpark_parking import (  # noqa: E402
    PARKING_ENTRY_XY,
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_XY,
)
from vln.parking.entry import EntryBudget, EntryTolerances  # noqa: E402

RUN = REPO_ROOT / "docs/evidence/cap-16-01-02a/carla/run-04-live-pipeline"
PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"
OUT = REPO_ROOT / "docs/evidence/cap-16-01-03-01/run-01"


def _pose(path: Path) -> tuple[float, float, float]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    state = payload["state"]
    return (
        float(state["x"]),
        float(state["y"]),
        math.radians(float(state["yaw_deg"])),
    )


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _evaluate(
    label: str,
    pose: tuple[float, float, float],
    obstacles: tuple[tuple[float, float], ...],
    *,
    replan: bool = True,
) -> dict:
    fixed_route, fixed_audit = build_bay03_entry_route(
        task_id="cap16-01-03-01-evidence",
        actual_pose=pose,
        obstacle_points=obstacles,
    )
    target = bay03_alignment_target(
        task_id="cap16-01-03-01-evidence", obstacle_points=obstacles
    )
    selection = select_entry_route(
        task_id="cap16-01-03-01-evidence",
        start_pose=pose,
        production_route=fixed_route,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        alignment_target=target if replan else None,
        include_alignment_replan=replan,
    )
    selected = selection.selected
    return {
        "label": label,
        "start_pose": {
            "x": round(pose[0], 6),
            "y": round(pose[1], 6),
            "yaw_deg": round(math.degrees(pose[2]), 6),
        },
        "obstacle_point_count": len(obstacles),
        "fixed_profile_route": {
            "route_hash": fixed_route.route_hash,
            "route_length_m": round(fixed_route.length_m, 4),
            "audit_ok": fixed_audit["ok"],
            "reasons": list(fixed_audit["reasons"]),
            "required_steer_deg": fixed_audit["turn"]["max_required_steer_deg"],
            "min_radius_m": fixed_audit["turn"]["min_radius_m"],
            "min_obstacle_clearance_m": fixed_audit["min_obstacle_clearance_m"],
            "terminal_footprint_inside_bay": fixed_audit[
                "terminal_footprint_inside_bay"
            ],
        },
        "selection": selection.to_metadata(),
        "selected_route": (
            None
            if selected is None or selected.route is None
            else {
                "route_id": selected.route.route_id,
                "route_hash": selected.route.route_hash,
                "source": selected.route.source,
                "length_m": round(selected.route.length_m, 4),
                "segments": len(selected.route.segments),
                "points": [
                    [round(point[0], 6), round(point[1], 6)]
                    for point in selected.route.points
                ],
            }
        ),
    }


def main() -> int:
    if not RUN.is_dir() or not PROBE.is_file():
        print("missing run-04 or geometry-probe evidence", file=sys.stderr)
        return 2
    obstacles = tuple(
        (float(point[0]), float(point[1]))
        for point in json.loads(PROBE.read_text(encoding="utf-8"))[
            "obstacle_points"
        ]
    )
    initial = _pose(RUN / "alignment/alignment_state_initial.json")
    final = _pose(RUN / "alignment/alignment_state_final.json")
    cases = [
        _evaluate("alignment_initial", initial, obstacles),
        _evaluate("alignment_final_run04", final, obstacles),
        _evaluate("synthetic_infeasible", (-4.7, -17.2, -math.pi / 2), obstacles),
        _evaluate(
            "alignment_final_no_obstacle_evidence", final, (), replan=False
        ),
    ]
    payload = {
        "schema": "vln.cap16_01_03_01.entry_candidate_evidence.v1",
        "read_only": True,
        "source_evidence": {
            "run04_alignment_initial": str(
                RUN / "alignment/alignment_state_initial.json"
            ),
            "run04_alignment_final": str(
                RUN / "alignment/alignment_state_final.json"
            ),
            "run04_element_sha256": {
                "alignment_state_initial": _sha(
                    RUN / "alignment/alignment_state_initial.json"
                ),
                "alignment_state_final": _sha(
                    RUN / "alignment/alignment_state_final.json"
                ),
                "entry_feasibility": _sha(
                    RUN / "alignment/entry_feasibility.json"
                ),
            },
            "geometry_probe": str(PROBE),
            "geometry_probe_sha256": _sha(PROBE),
        },
        "cases": cases,
    }
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "candidates.json").write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    summary = {
        "schema": "vln.cap16_01_03_01.entry_candidate_summary.v1",
        "read_only": True,
        "cases": [
            {
                "label": case["label"],
                "fixed_profile_audit_ok": case["fixed_profile_route"]["audit_ok"],
                "fixed_profile_required_steer_deg": case["fixed_profile_route"][
                    "required_steer_deg"
                ],
                "selection_status": case["selection"]["status"],
                "counts": case["selection"]["counts"],
                "selected_candidate_id": case["selection"][
                    "selected_candidate_id"
                ],
                "selected_required_steer_deg": (
                    None
                    if not case["selection"]["selected"]
                    else case["selection"]["selected"]["required_steer_deg"]
                ),
                "selected_min_clearance_m": (
                    None
                    if not case["selection"]["selected"]
                    else case["selection"]["selected"]["min_obstacle_clearance_m"]
                ),
                "alignment_replan_reason": (
                    None
                    if case["selection"]["alignment_replan_required"] is None
                    else case["selection"]["alignment_replan_required"].get(
                        "reason"
                    )
                ),
            }
            for case in cases
        ],
    }
    (OUT / "summary.json").write_text(
        json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())