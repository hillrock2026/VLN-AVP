#!/usr/bin/env python
"""AB-02: joint start -> connector -> staging -> Entry planning evidence.

This script is offline: no CARLA client, no session and no motion. It reads the
AB-02 read-only corridor capture, runs the production joint planner from three
recorded scenario starts, and feeds every complete candidate (or the exact
refusal) into the AB-01 composer/validator.

Usage::

    python scripts/ab02_joint_planning.py \
        --capture-dir docs/evidence/ab-02/corridor-capture-02 \
        --attribution docs/evidence/cap-12-03-07-03-03-03c/03i-03-02-capture-01/raw_capture/object_attribution.json \
        --output-dir docs/evidence/ab-02/joint-planning
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from vln.carla.joint_parking import (  # noqa: E402
    VehicleStartPose,
    obstacles_from_object_attribution,
    plan_joint_parking,
)
from vln.carla.north_w6_connector_search import CellGrid, load_cell_grid  # noqa: E402
from vln.skills import (  # noqa: E402
    CompositionRequest,
    JointCandidateEvidence,
    ParkingTaskSpec,
    PlanVerdict,
    PlanningEvidence,
    SceneFacts,
    SkillComposer,
    SkillGraphValidator,
    TaskConstraints,
    build_default_registry,
)
from vln.skills.production_stages import (  # noqa: E402
    resolve_measured_alignment_target,
)

TASK = ParkingTaskSpec(
    task_id="ab02-joint-planning",
    target_id="bay03",
    slot_node_id="park_slot",
)
STARTS = {
    "w7_yaw90": (-4.2, -11.7, -90.0),
    "w7_yaw75": (-4.2, -11.7, -75.0),
    "w6_yaw75": (-5.1, -9.9, -75.0),
    "w4_yaw35": (-7.6, -7.6, -35.0),
}
SYNTHETIC_STARTS = {
    "w7_yaw90": (-4.2, -11.7, -90.0),
    "w7_yaw75": (-4.2, -11.7, -75.0),
    "w6_yaw75": (-5.1, -9.9, -75.0),
    "w4_yaw35": (-7.6, -7.6, -35.0),
    "w4_yaw90": (-7.6, -7.6, -90.0),
}


def _write(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True, default=str) + "\n",
        encoding="utf-8",
    )


def _evidence(candidate) -> JointCandidateEvidence:
    meta = candidate.to_metadata()
    return JointCandidateEvidence(
        candidate_id=meta["candidate_id"],
        feasible=meta["feasible"],
        start_pose=meta["start_pose"],
        connector=meta["connector"],
        staging_pose=meta["staging_pose"],
        approach=meta["approach"],
        alignment=meta["alignment"],
        entry=meta["entry"],
        rejection_reasons=tuple(meta["rejection_reasons"]),
        soft_costs=meta["soft_costs"],
        connector_planner=meta["connector_planner"],
        source="ab02 joint planner",
    )


def _scene_facts(grid, obstacles) -> SceneFacts:
    unknown_cells = sum(1 for status in grid.statuses if status == "UNKNOWN")
    return SceneFacts(
        scene_id="ab02-joint-corridor",
        target_identity_verified=True,
        occupancy_grid_available=True,
        alignment_target_available=True,
        measured_bay_geometry_available=True,
        geometry_complete=True,
        geometry_production_ready=True,
        boundary_unverified=False,
        entry_direction_ambiguous=False,
        direct_entry_approach=False,
        obstacle_count=len(obstacles),
        unknown_cell_count=unknown_cells,
        aisle_width_m=None,
    )


def _connector_verdict(plan) -> PlanVerdict | None:
    feasible = [item for item in plan.candidates if item.feasible]
    if not feasible:
        return None
    planners = {item.connector_planner for item in feasible}
    planner = sorted(planners)[0]
    selected = [item for item in feasible if item.connector_planner == planner]
    return PlanVerdict(
        planner=planner,
        status="FEASIBLE",
        candidate_count=len(plan.candidates),
        feasible_count=len(feasible),
        feasible_ids=tuple(item.candidate_id for item in feasible[:12]),
        selected_id=plan.selected.candidate_id if plan.selected else None,
        source="ab02 joint planner",
    )


def _compose(plan, grid, obstacles, registry) -> dict:
    facts = _scene_facts(grid, obstacles)
    if plan.selected is not None:
        joint = _evidence(plan.selected)
        verdict = _connector_verdict(plan)
        planning = PlanningEvidence(
            joint=joint,
            connectors={} if verdict is None else {verdict.planner: verdict},
        )
    else:
        first = plan.candidates[0] if plan.candidates else None
        joint = (
            _evidence(first)
            if first is not None
            else JointCandidateEvidence(
                candidate_id="I_none",
                feasible=False,
                start_pose=plan.start_pose.to_metadata(),
                connector={"candidates": 0},
                staging_pose={"endpoint_id": None},
                approach={"status": "NOT_EVALUATED"},
                alignment={"status": "NOT_EVALUATED"},
                entry={"status": "NOT_EVALUATED"},
                rejection_reasons=tuple(plan.reasons) or ("no candidates",),
                connector_planner="vln.connector.analytic",
            )
        )
        planning = PlanningEvidence(joint=joint)

    composition = SkillComposer().compose(
        CompositionRequest(
            task=TASK,
            scene=facts,
            constraints=TaskConstraints(require_refinement=True),
            planning=planning,
        ),
        registry,
    )
    validation = None
    if composition.graph is not None:
        validation = SkillGraphValidator(
            registry,
            context_types=composition.context_types,
            facts=composition.facts,
            planning=planning,
        ).validate(composition.graph)
    return {
        "scene_facts": {
            "occupancy_grid_available": facts.occupancy_grid_available,
            "measured_bay_geometry_available": facts.measured_bay_geometry_available,
            "direct_entry_approach": facts.direct_entry_approach,
            "obstacle_count": facts.obstacle_count,
            "unknown_cell_count": facts.unknown_cell_count,
        },
        "composition": composition.to_dict(),
        "validation": None if validation is None else validation.to_dict(),
        "graph_metadata": (
            None if composition.graph is None else dict(composition.graph.metadata)
        ),
    }


def _synthetic_verification(target, registry, output: Path) -> dict:
    """Mechanism check on an explicitly synthetic, fully clear corridor.

    This is not a measured scene and must never be read as live evidence. It
    proves that the same production chain returns complete feasible candidates
    when the measured occupancy is actually complete.
    """

    nx, ny, step = 48, 80, 0.2
    grid = CellGrid(
        origin_x=-9.0,
        origin_y=-20.0,
        step_m=step,
        nx=nx,
        ny=ny,
        statuses=("KNOWN_CLEAR_AT_TESTED_QUERY",) * (nx * ny),
    )
    now = datetime.now(timezone.utc).isoformat()
    results: dict[str, Any] = {}
    for name, (x, y, yaw_deg) in SYNTHETIC_STARTS.items():
        start = VehicleStartPose(
            x=x,
            y=y,
            z=6.7,
            yaw_rad=math.radians(yaw_deg),
            speed_mps=0.0,
            source=f"synthetic verification start {name}",
            captured_at_utc=now,
        )
        plan = plan_joint_parking(
            target,
            start,
            grid,
            evidence_dir="synthetic-clear-corridor",
            scene_id=f"ab02-synthetic-{name}",
            max_endpoints=5,
            max_candidates=40,
        )
        composed = _compose(plan, grid, (), registry)
        results[name] = {
            "start_pose": start.to_metadata(),
            "status": plan.status,
            "candidate_count": len(plan.candidates),
            "feasible_count": sum(1 for item in plan.candidates if item.feasible),
            "selected_candidate": (
                None if plan.selected is None else plan.selected.candidate_id
            ),
            "selected_soft_costs": (
                None if plan.selected is None else dict(plan.selected.soft_costs)
            ),
            "reasons": list(plan.reasons),
            "composition_status": composed["composition"]["status"],
            "validation_ok": (
                None
                if composed["validation"] is None
                else composed["validation"]["ok"]
            ),
            "validation_issue_codes": (
                []
                if composed["validation"] is None
                else [item["code"] for item in composed["validation"]["issues"]]
            ),
        }
    payload = {
        "evidence_kind": "SYNTHETIC_VERIFICATION_NOT_MEASURED",
        "grid": {
            "origin_xy_m": [-9.0, -20.0],
            "step_m": step,
            "nx": nx,
            "ny": ny,
            "all_cells": "KNOWN_CLEAR_AT_TESTED_QUERY",
        },
        "starts": results,
        "feasible_starts": [
            name for name, item in results.items() if item["status"] == "FEASIBLE"
        ],
        "infeasible_starts": [
            name for name, item in results.items() if item["status"] != "FEASIBLE"
        ],
    }
    _write(output / "synthetic-verification.json", payload)
    return payload


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--capture-dir",
        type=Path,
        default=REPO_ROOT / "docs/evidence/ab-02/corridor-capture-02",
    )
    parser.add_argument(
        "--attribution",
        type=Path,
        default=(
            REPO_ROOT
            / "docs/evidence/cap-12-03-07-03-03-03c"
            / "03i-03-02-capture-01/raw_capture/object_attribution.json"
        ),
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=REPO_ROOT / "docs/evidence/ab-02/joint-planning",
    )
    parser.add_argument("--max-endpoints", type=int, default=5)
    parser.add_argument("--max-candidates", type=int, default=40)
    args = parser.parse_args(argv)

    capture_path = (args.capture_dir / "capture_result.json").resolve()
    attribution_path = args.attribution.resolve()
    grid = load_cell_grid(capture_path)
    capture = json.loads(capture_path.read_text(encoding="utf-8"))
    attribution = json.loads(attribution_path.read_text(encoding="utf-8"))
    obstacles = obstacles_from_object_attribution(
        attribution, source_path=str(attribution_path)
    )
    target = resolve_measured_alignment_target(
        "bay03", "park_slot", task_id=TASK.task_id
    )
    if target is None:
        raise SystemExit("no measured bay03 target")
    captured_at = str(capture.get("captured_at_utc") or datetime.now(timezone.utc).isoformat())
    registry = build_default_registry()

    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    scenes: dict[str, Any] = {}
    for name, (x, y, yaw_deg) in STARTS.items():
        start = VehicleStartPose(
            x=x,
            y=y,
            z=6.7,
            yaw_rad=math.radians(yaw_deg),
            speed_mps=0.0,
            source=f"recorded scenario start {name}",
            captured_at_utc=captured_at,
        )
        plan = plan_joint_parking(
            target,
            start,
            grid,
            known_obstacles=obstacles,
            evidence_dir=str(args.capture_dir),
            scene_id=f"ab02-joint-{name}",
            max_endpoints=args.max_endpoints,
            max_candidates=args.max_candidates,
        )
        composed = _compose(plan, grid, obstacles, registry)
        payload = {
            "start_name": name,
            "start_pose": start.to_metadata(),
            "plan": plan.to_metadata(),
            "composition": composed,
            "summary": {
                "status": plan.status,
                "candidate_count": len(plan.candidates),
                "feasible_count": sum(1 for item in plan.candidates if item.feasible),
                "selected_candidate": (
                    None if plan.selected is None else plan.selected.candidate_id
                ),
                "selected_staging_pose": (
                    None if plan.selected is None else dict(plan.selected.staging_pose)
                ),
                "selected_soft_costs": (
                    None if plan.selected is None else dict(plan.selected.soft_costs)
                ),
                "reasons": list(plan.reasons),
                "composition_status": composed["composition"]["status"],
                "validation_ok": (
                    None
                    if composed["validation"] is None
                    else composed["validation"]["ok"]
                ),
                "validation_execution_ready": (
                    None
                    if composed["validation"] is None
                    else composed["validation"]["execution_ready"]
                ),
            },
        }
        scenes[name] = payload
        _write(output / f"{name}.json", payload)

    synthetic = _synthetic_verification(target, registry, output)

    summary = {
        "schema": "vln.skill.ab02.joint_planning.v1",
        "task": {
            "task_id": TASK.task_id,
            "target_id": TASK.target_id,
            "slot_node_id": TASK.slot_node_id,
        },
        "capture": {
            "path": str(capture_path.relative_to(REPO_ROOT)),
            "run_id": capture.get("run_id"),
            "captured_at_utc": capture.get("captured_at_utc"),
            "status_counts": capture.get("status_counts"),
        },
        "attribution": str(args.attribution.relative_to(REPO_ROOT)),
        "obstacle_count": len(obstacles),
        "starts": {
            name: scene["summary"] for name, scene in scenes.items()
        },
        "feasible_starts": [
            name for name, scene in scenes.items() if scene["summary"]["status"] == "FEASIBLE"
        ],
        "infeasible_starts": [
            name for name, scene in scenes.items() if scene["summary"]["status"] != "FEASIBLE"
        ],
        "synthetic_verification": synthetic,
        "candidate_differences": {
            name: {
                "candidate_count": scene["summary"]["candidate_count"],
                "selected_candidate": scene["summary"]["selected_candidate"],
                "path_length_m": (
                    None
                    if scene["summary"]["selected_soft_costs"] is None
                    else scene["summary"]["selected_soft_costs"].get("path_length_m")
                ),
                "steering_margin_deg": (
                    None
                    if scene["summary"]["selected_soft_costs"] is None
                    else scene["summary"]["selected_soft_costs"].get(
                        "steering_margin_deg"
                    )
                ),
            }
            for name, scene in scenes.items()
        },
    }
    _write(output / "summary.json", summary)
    print(json.dumps(summary, indent=2)[:12000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())