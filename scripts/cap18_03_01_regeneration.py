#!/usr/bin/env python3
"""CAP-18.03-01: rejection-driven regeneration with canonical multi-view
evidence.

Runs the unchanged production planner/regeneration with the CAP-18.03-01
connector evidence context (reconciliation + real sensor coverage).  It does
not move a vehicle or create a Kernel session/permit.
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

from cap18_03_01_reevaluate import (  # noqa: E402
    SOURCE,
    EVIDENCE,
    _boundary_records,
    _cell_evidence,
    _load_ego,
    _load_occupancy,
    _physical_objects,
    _reconciled_cells,
    _sensor_maps,
    _target_for,
)
from vln.carla.connector_assessment import ConnectorEvidenceContext  # noqa: E402
from vln.carla.rejection_regeneration import (  # noqa: E402
    plan_rejection_driven_regeneration,
)

OUT = REPO_ROOT / "artifacts/cap-18-03-01/regeneration"


def _write_json(path: Path, payload: object) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    return path


def run_scene(scene_key: str, *, max_rounds: int, max_candidates: int) -> dict:
    source_scene = SOURCE / "evidence" / scene_key
    new_scene = EVIDENCE / scene_key
    occupancy, _ = _load_occupancy(source_scene / "occupancy.json")
    ego = _load_ego(source_scene / "ego_state.json")
    target = _target_for(scene_key)
    observed, occluded = _sensor_maps(new_scene / "view_coverage.json")
    context = ConnectorEvidenceContext(
        scene_id=str(occupancy.scene_id),
        observation_id=str(occupancy.source_run_id),
        frame=int(occupancy.frame_after),
        captured_at_utc=str(occupancy.captured_at_utc),
        source=(
            "CAP-18.03-01 canonical multi-view evidence over CAP-18.02-07 "
            "occupancy"
        ),
        freshness="FRESH",
        target_identity={
            "bay_id": getattr(target, "bay_id", ""),
            "slot_node_id": getattr(target, "slot_node_id", ""),
        },
        boundary_records=_boundary_records(
            source_scene / "boundary_verification.json",
            observation_id=f"{occupancy.scene_id}:boundary",
        ),
        boundary_verified=False,
        target_verified_boundary=False,
        cell_evidence=_cell_evidence(source_scene / "occupancy_capture.json"),
        physical_objects=_physical_objects(new_scene / "static_geometry.json"),
        reconciled_cells=_reconciled_cells(new_scene / "reconciliation.json"),
        sensor_observed_cells=observed,
        sensor_occluded_cells=occluded,
    )
    regeneration = plan_rejection_driven_regeneration(
        target,
        ego,
        occupancy,
        scene_id=str(occupancy.scene_id),
        task_id=f"CAP-18.03-01-{scene_key}",
        max_rounds=max_rounds,
        round1_max_endpoints=5,
        max_candidates=max_candidates,
        assessment_now_utc=datetime.fromisoformat(ego.captured_at_utc),
        connector_evidence=context,
    )
    regeneration.save(
        OUT / scene_key / "regeneration.json", include_candidates=True
    )
    summary = regeneration.summary()
    previous_path = SOURCE / "evaluation" / scene_key / "regeneration.json"
    previous = (
        json.loads(previous_path.read_text(encoding="utf-8"))
        if previous_path.is_file()
        else {}
    )
    comparison = {
        "scene_key": scene_key,
        "scene_id": str(occupancy.scene_id),
        "max_rounds": max_rounds,
        "max_candidates": max_candidates,
        "with_new_evidence": summary,
        "previous_cap180207": {
            key: previous.get(key)
            for key in (
                "termination",
                "round_count",
                "final_round",
                "final_candidate_id",
                "final_is_feasible",
                "required_evidence",
                "regeneration_limit_reached",
                "geometry_change_count",
                "changed_candidate_count",
            )
        },
        "previous_strategy": (previous.get("strategy") or {}).get("strategy_id"),
        "with_new_evidence_strategy": (
            None
            if regeneration.strategy is None
            else regeneration.strategy.strategy_id
        ),
        "safety": {
            "vehicle_motion": "NONE",
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
    }
    _write_json(OUT / scene_key / "comparison.json", comparison)
    return comparison


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scene",
        action="append",
        choices=("east11", "bay03", "bay11"),
    )
    parser.add_argument("--max-rounds", type=int, default=1, choices=(1, 2))
    parser.add_argument("--max-candidates", type=int, default=40)
    args = parser.parse_args(argv)
    scenes = args.scene or ["east11", "bay03", "bay11"]
    summaries = {}
    for scene_key in scenes:
        try:
            summaries[scene_key] = run_scene(
                scene_key,
                max_rounds=args.max_rounds,
                max_candidates=args.max_candidates,
            )
        except Exception as error:  # noqa: BLE001
            summaries[scene_key] = {
                "status": "FAILED",
                "error": f"{type(error).__name__}: {error}",
            }
    _write_json(OUT / "summary.json", summaries)
    print(json.dumps(summaries, indent=1, ensure_ascii=False, default=str))
    return 0 if all("error" not in item for item in summaries.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())