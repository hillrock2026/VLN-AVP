#!/usr/bin/env python3
"""CAP-18.03-08-29 offline replay against the real CAP-18.03-08-27 run-01.

Reads the recorded Alignment final pose, Entry recovery candidate rows,
steering-evidence metadata and geometry probe. Rebuilds every Entry route and
Restaging plan through the production functions for:

* all original nominal candidates (baseline reproduction), and
* conservative execution-error-compensated candidates.

No CARLA connection, Taichu call, Agent-Kernel session, permit or motion is
created. Results are planning evidence only.
"""

from __future__ import annotations

import argparse
import json
import math
import multiprocessing
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping

from vln.carla import joint_staging_feasibility as joint
from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.entry_maneuvers import qualify_production_entry_route
from vln.carla.entry_reachability import (
    ClosedLoopEvidence,
    SteeringEvidenceExpectation,
    evaluate_steering_evidence_validity,
)
from vln.carla.entry_scene import ENTRY_ROUTE_SELECTORS
from vln.carla.reposition_maneuvers import plan_reposition
from vln.parking.entry import EntryBudget, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[1]

_WORKER: dict[str, Any] = {}


def _build_evidence(meta: Mapping[str, Any]) -> ClosedLoopEvidence:
    low = float(meta["response_ratio_low"])
    return ClosedLoopEvidence(
        source_id=str(meta.get("source_id") or "paired_telemetry_analysis"),
        provenance=("cap-18-03-08-27-run-01",),
        quality="REAL_CARLA_INFERRED_FROM_YAW",
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.10, 0.15),
        sample_count=int(meta["sample_count"]),
        high_command_sample_count=int(meta["high_command_sample_count"]),
        response_ratio_low=low,
        response_ratio_median=low,
        response_ratio_high=low,
        max_observed_command=float(meta["max_observed_command"]),
        notes="CAP-18.03-08-29 offline replay of run-01 telemetry",
        scope_notes="offline replay only; no motion",
        captured_at=datetime.now(timezone.utc).isoformat(),
        source_episode_id="run-01",
        source_telemetry_ref="alignment/kernel_bridge_transactions.live.jsonl",
        measurement_method="delta_eff = atan(wheelbase * yaw_rate / speed)",
        support_envelope_deg=float(meta["support_envelope_deg"]),
        phase_qualification=meta.get("phase_qualification"),
    )


def _init_worker(config: dict[str, Any]) -> None:
    obstacles = tuple((float(p[0]), float(p[1])) for p in config["obstacles"])
    target = bay03_alignment_target(
        task_id="cap18-03-08-29-replay", obstacle_points=obstacles
    )
    evidence = _build_evidence(config["evidence_meta"])
    expectation = SteeringEvidenceExpectation(
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
    )
    validity = evaluate_steering_evidence_validity(
        evidence, mode="live", expectation=expectation
    )
    selector_builder = ENTRY_ROUTE_SELECTORS[
        (target.bay_id, target.slot_node_id)
    ]
    cache: dict[tuple, Any] = {}

    def selector(**kwargs):
        pose = tuple(float(v) for v in kwargs["actual_pose"])
        key = (round(pose[0], 6), round(pose[1], 6), round(pose[2], 9))
        if key not in cache:
            cache[key] = selector_builder(**kwargs)
        return cache[key]

    _WORKER.update(
        {
            "target": target,
            "obstacles": obstacles,
            "evidence": evidence,
            "expectation": expectation,
            "validity": validity,
            "selector": selector,
            "current_pose": tuple(config["current_pose"]),
            "endpoint_scenarios": tuple(config["endpoint_scenarios"]),
            "telemetry": dict(config["telemetry"]),
        }
    )


def _evaluate_task(task: dict[str, Any]) -> dict[str, Any]:
    started = time.monotonic()
    target = _WORKER["target"]
    obstacles = _WORKER["obstacles"]
    evidence = _WORKER["evidence"]
    expectation = _WORKER["expectation"]
    validity = _WORKER["validity"]
    selector = _WORKER["selector"]
    current_pose = _WORKER["current_pose"]
    endpoint_scenarios = _WORKER["endpoint_scenarios"]
    telemetry = _WORKER["telemetry"]
    tolerances = EntryTolerances()
    budget = EntryBudget()
    pose = tuple(task["pose"])
    source = task["kind"]
    compensation = task.get("compensation")
    result: dict[str, Any] = {
        "index": task["index"],
        "kind": source,
        "label": task.get("label"),
        "pose": {
            "x": round(pose[0], 6),
            "y": round(pose[1], 6),
            "yaw_deg": round(math.degrees(pose[2]), 6),
        },
        "compensation": compensation,
        "nominal_requalified": False,
        "plan_feasible": False,
        "joint_status": None,
        "robust": False,
        "reasons": [],
        "endpoints": [],
        "elapsed_s": None,
    }
    q = qualify_production_entry_route(
        task_id="cap18-03-08-29-replay",
        start_pose=pose,
        entry_route_selector=selector,
        obstacle_points=obstacles,
        closed_loop_evidence=evidence,
        evidence_expectation=expectation,
        tolerances=tolerances,
        budget=budget,
        require_tracking_preview=True,
        include_alignment_replan=False,
        selector_source="cap29_replay",
    )
    result["nominal_requalified"] = bool(q.ok and q.execution_ready)
    result["nominal_candidate_id"] = q.candidate_id
    result["nominal_reasons"] = list(q.reasons)[:8]
    if not (q.ok and q.execution_ready):
        result["joint_status"] = joint.JOINT_STATUS_ENTRY_INFEASIBLE_AT_STAGING
        result["reasons"] = ["nominal_entry_rejected"] + list(q.reasons)[:6]
        result["elapsed_s"] = round(time.monotonic() - started, 3)
        return result

    nominal = joint.nominal_from_qualification(
        q,
        pose=pose,
        source=("execution_error_compensated" if source == "compensated" else "nominal"),
        compensation=compensation,
    )
    plan = plan_reposition(
        start_pose=current_pose,
        goal_pose=pose,
        footprint=target.footprint,
        obstacle_points=obstacles,
        bay_polygon=target.bay_polygon,
        entry_route_length_m=q.route_length_m,
        total_budget_m=float(EntryBudget().max_total_distance_m),
        alignment_budget_m=float(
            joint.DEFAULT_ALIGNMENT_BUDGET_M
        ),
        required_clearance_m=tolerances.obstacle_clearance_m,
        boundary_clearance_m=float(target.tolerances.boundary_clearance_m),
        telemetry=telemetry,
        prefer_topologies=("FORWARD_S_CURVE",),
    )
    if not plan.ok:
        plan = plan_reposition(
            start_pose=current_pose,
            goal_pose=pose,
            footprint=target.footprint,
            obstacle_points=obstacles,
            bay_polygon=target.bay_polygon,
            entry_route_length_m=q.route_length_m,
            total_budget_m=float(EntryBudget().max_total_distance_m),
            alignment_budget_m=float(
                joint.DEFAULT_ALIGNMENT_BUDGET_M
            ),
            required_clearance_m=tolerances.obstacle_clearance_m,
            boundary_clearance_m=float(target.tolerances.boundary_clearance_m),
            telemetry=telemetry,
        )
    restaging = joint.restaging_qualification_from_plan(plan)
    result["plan_feasible"] = bool(restaging.ok)
    result["plan"] = restaging.to_metadata()
    evaluation = joint.evaluate_joint_candidate(
        task_id="cap18-03-08-29-replay",
        nominal=nominal,
        current_pose=current_pose,
        footprint=target.footprint,
        obstacle_points=obstacles,
        bay_polygon=target.bay_polygon,
        entry_route_selector=selector,
        closed_loop_evidence=evidence,
        evidence_expectation=expectation,
        evidence_validity=validity,
        tolerances=tolerances,
        budget=budget,
        telemetry=telemetry,
        total_budget_m=float(EntryBudget().max_total_distance_m),
        endpoint_scenarios=endpoint_scenarios,
        require_tracking_preview=True,
        include_alignment_replan=False,
        restaging_qualification=restaging,
        fail_fast_endpoints=True,
    )
    result["joint_status"] = evaluation.status
    result["robust"] = bool(evaluation.robust)
    result["reasons"] = list(evaluation.reasons)[:10]
    result["metrics"] = dict(evaluation.metrics)
    result["endpoints"] = [
        {
            "label": item.scenario.label,
            "ok": bool(item.ok),
            "steer_deg": item.required_steer_deg,
            "preview_clearance_m": item.preview_clearance_m,
            "reasons": list(item.reasons)[:5],
        }
        for item in evaluation.endpoints
    ]
    result["elapsed_s"] = round(time.monotonic() - started, 3)
    return result


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--run-dir",
        default="artifacts/cap-18-03-08-27/runs/run-01",
    )
    parser.add_argument(
        "--geometry-probe",
        default="docs/evidence/carla-07a/geometry_probe.json",
    )
    parser.add_argument(
        "--output",
        default="artifacts/cap-18-03-08-29/run01_replay.json",
    )
    parser.add_argument("--workers", type=int, default=12)
    parser.add_argument("--max-compensated", type=int, default=16)
    args = parser.parse_args()

    run_dir = (REPO_ROOT / args.run_dir).resolve()
    alignment = json.loads((run_dir / "alignment/result.json").read_text())
    recovery = json.loads((run_dir / "alignment/entry_recovery.json").read_text())
    probe = json.loads((REPO_ROOT / args.geometry_probe).read_text())
    obstacles = tuple(tuple(point) for point in probe["obstacle_points"])
    rows = list(recovery["staging_search"]["candidates"])
    final_state = alignment["final_state"]
    current_pose = (
        float(final_state["x"]),
        float(final_state["y"]),
        float(final_state["yaw_rad"]),
    )
    evidence_meta = alignment["entry_steering_evidence"]
    endpoint_scenarios = joint.production_endpoint_scenarios()
    telemetry = {
        "evidence_valid": True,
        "support_envelope_deg": float(evidence_meta["support_envelope_deg"]),
        "forward_support_status": "MEASURED_AND_SUPPORTED",
        "reverse_support_status": "UNMEASURED_BY_RECORDER_CONTRACT",
        "reverse_support_envelope_deg": None,
        "source_id": evidence_meta.get("source_id"),
        "captured_at": evidence_meta.get("captured_at"),
    }
    specs = joint.generate_error_aware_staging_candidates(
        rows,
        endpoint_scenarios=endpoint_scenarios,
        max_candidates=int(args.max_compensated),
    )
    tasks: list[dict[str, Any]] = []
    for index, row in enumerate(rows):
        pose_meta = row["pose"]
        tasks.append(
            {
                "index": len(tasks),
                "kind": "nominal",
                "label": f"nominal:{row.get('candidate_id')}",
                "pose": (
                    float(pose_meta["x"]),
                    float(pose_meta["y"]),
                    math.radians(float(pose_meta["yaw_deg"])),
                ),
                "compensation": None,
                "_source_index": index,
            }
        )
    for spec in specs:
        tasks.append(
            {
                "index": len(tasks),
                "kind": "compensated",
                "label": spec.label,
                "pose": spec.pose,
                "compensation": spec.to_metadata(),
            }
        )
    config = {
        "obstacles": obstacles,
        "evidence_meta": evidence_meta,
        "current_pose": current_pose,
        "endpoint_scenarios": endpoint_scenarios,
        "telemetry": telemetry,
    }
    started = time.monotonic()
    workers = max(1, min(int(args.workers), len(tasks)))
    with multiprocessing.get_context("fork").Pool(
        workers,
        initializer=_init_worker,
        initargs=(config,),
    ) as pool:
        results = list(pool.imap_unordered(_evaluate_task, tasks))
    results.sort(key=lambda item: item["index"])
    nominal = [item for item in results if item["kind"] == "nominal"]
    compensated = [item for item in results if item["kind"] == "compensated"]
    recorded = recovery.get("joint_staging_selection", {}).get("evaluations") or []

    def status_counts(items):
        counts: dict[str, int] = {}
        for item in items:
            key = str(item["joint_status"])
            counts[key] = counts.get(key, 0) + 1
        return counts

    recorded_statuses = [item.get("status") for item in recorded]
    recorded_by_pose: dict[tuple[float, float, float], str] = {}
    for item in recorded:
        pose_meta = (item.get("nominal") or {}).get("pose") or {}
        key = (
            float(pose_meta.get("x", 0.0)),
            float(pose_meta.get("y", 0.0)),
            float(pose_meta.get("yaw_deg", 0.0)),
        )
        recorded_by_pose[key] = str(item.get("status"))
    nominal_statuses = [item["joint_status"] for item in nominal]
    compared: list[dict[str, Any]] = []
    for item in nominal:
        pose_meta = item["pose"]
        key = (
            float(pose_meta["x"]),
            float(pose_meta["y"]),
            float(pose_meta["yaw_deg"]),
        )
        if key in recorded_by_pose:
            compared.append(
                {
                    "pose": key,
                    "recorded": recorded_by_pose[key],
                    "replayed": item["joint_status"],
                    "match": recorded_by_pose[key] == item["joint_status"],
                }
            )
    baseline_match_count = sum(1 for item in compared if item["match"])
    robust_candidates = [
        {
            "kind": item["kind"],
            "pose": item["pose"],
            "candidate_id": item.get("nominal_candidate_id"),
            "compensation": item.get("compensation"),
            "joint_status": item["joint_status"],
            "plan": item.get("plan"),
            "endpoints": item.get("endpoints"),
        }
        for item in results
        if item["robust"]
    ]
    payload = {
        "schema": "vln.cap18_03_08_29.run01_replay.v1",
        "source_run": str(run_dir),
        "replay_utc": datetime.now(timezone.utc).isoformat(),
        "offline_only": True,
        "no_motion": True,
        "inputs": {
            "current_pose": {
                "x": current_pose[0],
                "y": current_pose[1],
                "yaw_deg": round(math.degrees(current_pose[2]), 6),
            },
            "nominal_candidate_rows": len(rows),
            "compensated_candidate_rows": len(specs),
            "execution_error_model": {
                "recorded": joint.RECORDED_RESTAGING_ENDPOINT_ERROR.to_metadata(),
                "endpoint_scenarios": [
                    item.to_metadata() for item in endpoint_scenarios
                ],
                "compensation_hypotheses": [
                    item.to_metadata()
                    for item in joint.execution_error_hypotheses(
                        endpoint_scenarios=endpoint_scenarios
                    )
                ],
            },
        },
        "baseline_candidate_statuses_recorded": recorded_statuses,
        "baseline_candidate_statuses_replayed": nominal_statuses,
        "baseline_comparison": {
            "recorded_evaluated_count": len(recorded),
            "compared_count": len(compared),
            "match_count": baseline_match_count,
            "all_recorded_match": bool(compared)
            and baseline_match_count == len(compared),
            "rows": compared,
            "recorded_unassessed_row_count": max(0, len(rows) - len(recorded)),
            "replay_evaluated_nominal_count": len(nominal),
        },
        "nominals": nominal,
        "compensated": compensated,
        "summary": {
            "elapsed_s": round(time.monotonic() - started, 3),
            "nominal_count": len(nominal),
            "nominal_status_counts": status_counts(nominal),
            "nominal_robust_count": sum(1 for item in nominal if item["robust"]),
            "compensated_count": len(compensated),
            "compensated_status_counts": status_counts(compensated),
            "compensated_robust_count": sum(
                1 for item in compensated if item["robust"]
            ),
            "robust_candidate_count": len(robust_candidates),
            "robust_candidates": robust_candidates,
        },
    }
    output = (REPO_ROOT / args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(payload, ensure_ascii=False, indent=2))
    print(
        json.dumps(
            {
                "output": str(output),
                "nominal_status_counts": payload["summary"]["nominal_status_counts"],
                "compensated_status_counts": payload["summary"]["compensated_status_counts"],
                "robust_candidate_count": payload["summary"]["robust_candidate_count"],
                "baseline_comparison": payload["baseline_comparison"],
                "elapsed_s": payload["summary"]["elapsed_s"],
            },
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
