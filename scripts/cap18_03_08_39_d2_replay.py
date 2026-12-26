#!/usr/bin/env python3
"""CAP-18.03-08-39-D2 WP6: offline replay of the CAP-39-D1 staging search.

This script replays the CAP-39-D1 entry-recovery planning phase from archived
artifacts only:

* historical steering telemetry (``kernel_bridge_transactions.live.jsonl``)
* historical pose/target/geometry inputs from the CAP-39-D1 run-01 directory
* pure production planning functions (no CARLA, no Kernel, no Taichu client)

It never touches CARLA, never creates an Agent-Kernel session/permit and never
produces motion.  Historical telemetry is used offline only; it is never
presented as a fresh live observation.

Variants:
``baseline``                  no instrumentation, no explicit deadline, no cache
``instrumentation``           performance recorder only
``deadline_aware``            recorder + explicit evidence deadline propagation
``cache_enabled``             recorder + deadline + deterministic cache
``cache_disabled_control``    deadline-aware with cache scope explicitly off
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = REPO_ROOT / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

from vln.carla import steering_response_analysis  # noqa: E402
from vln.carla.deterministic_cache import deterministic_cache_scope  # noqa: E402
from vln.carla.entry_maneuvers import find_executable_entry_staging_pose  # noqa: E402
from vln.carla.entry_reachability import (  # noqa: E402
    EVIDENCE_MODE_LIVE,
    SteeringEvidenceExpectation,
    closed_loop_evidence_from_analysis,
    evaluate_steering_evidence_validity,
)
from vln.carla.entry_scene import ENTRY_ROUTE_SELECTORS  # noqa: E402
from vln.carla.evidence_deadline import (  # noqa: E402
    build_evidence_deadline,
    deadline_snapshot,
)
from vln.carla.joint_staging_feasibility import (  # noqa: E402
    production_endpoint_scenarios,
    select_robust_staging,
)
from vln.carla.performance_instrumentation import (  # noqa: E402
    PerformanceRecorder,
    fingerprint_payload,
    performance_scope,
    traced_operation,
)
from vln.carla.reposition_maneuvers import (  # noqa: E402
    DEFAULT_ALIGNMENT_BUDGET_M,
    plan_reposition,
    staging_pose_preference,
)
from vln.carla.target_profiles import require_target_profile  # noqa: E402
from vln.parking.entry import EntryBudget, EntryTolerances  # noqa: E402
from vln.parking.entry_restaging import (  # noqa: E402
    ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG,
    ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
    ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
    ENTRY_STAGING_SEARCH_MAX_POSES,
    ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS,
)

VARIANTS = (
    "baseline",
    "instrumentation",
    "deadline_aware",
    "cache_enabled",
    "cache_disabled_control",
)


def _load_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def _write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )


def _staging_row_key(row: dict) -> tuple:
    pose = row.get("pose") or {}
    goal = (
        float(pose.get("x")),
        float(pose.get("y")),
        math.radians(float(pose.get("yaw_deg"))),
    )
    _priority, distance = staging_pose_preference(CURRENT_POSE, goal)
    heading_delta = abs(float(row.get("heading_delta_deg") or 0.0))
    margins = row.get("margins") or {}

    def margin(key: str) -> float:
        value = margins.get(key)
        return -1e9 if value is None else float(value)

    safety_key = (
        -margin("preview_clearance_margin_m"),
        -margin("preview_cross_track_margin_m"),
        -margin("route_clearance_margin_m"),
        -margin("start_heading_margin_deg"),
        -margin("start_offset_margin_m"),
        -margin("steer_margin_deg"),
        0 if heading_delta <= 0.5 else 1,
    )
    return safety_key + (
        distance,
        float(row.get("required_steer_deg") or 1e9),
    )


CURRENT_POSE = (-4.0343, -17.2351, -1.552627)


def _load_d1_inputs(run_root: Path) -> dict:
    alignment_dir = run_root / "alignment"
    recovery = _load_json(alignment_dir / "entry_recovery.json")
    final_state = _load_json(alignment_dir / "alignment_state_final.json")["state"]
    current_pose = (
        float(final_state["x"]),
        float(final_state["y"]),
        float(final_state["yaw_rad"]),
    )
    assert current_pose == CURRENT_POSE, (
        f"unexpected D1 final pose {current_pose}"
    )
    anchor = datetime.fromisoformat(
        recovery["steering_evidence"]["phase_qualification"]["now_utc"]
    )
    telemetry_path = alignment_dir / "kernel_bridge_transactions.live.jsonl"
    report = steering_response_analysis.analyze_paths([telemetry_path])
    evidence = closed_loop_evidence_from_analysis(
        report,
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        source_episode_id="run-01",
        source_telemetry_ref=str(run_root),
        require_forward_phases=True,
        max_phase_age_s=1800.0,
        now_utc=anchor,
    )
    recorded = recovery["steering_evidence"]
    assert evidence.captured_at == recorded["captured_at"]
    assert evidence.sample_count == recorded["sample_count"]
    assert evidence.high_command_sample_count == recorded["high_command_sample_count"]
    assert abs(evidence.support_envelope_deg - recorded["support_envelope_deg"]) < 1e-9
    probe = _load_json(
        REPO_ROOT / "docs" / "evidence" / "carla-07a" / "geometry_probe.json"
    )
    obstacles = tuple(
        (float(point[0]), float(point[1]))
        for point in probe["obstacle_points"]
    )
    profile = require_target_profile("bay03", "park_slot")
    target = profile.alignment_target(
        task_id="cap07b-03", obstacle_points=obstacles
    )
    expectation = SteeringEvidenceExpectation(
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
    )
    entry_validity = evaluate_steering_evidence_validity(
        evidence,
        mode=EVIDENCE_MODE_LIVE,
        expectation=expectation,
        now_utc=anchor,
    )
    deadline = build_evidence_deadline(validity=entry_validity, evidence=evidence)
    return {
        "alignment_dir": alignment_dir,
        "recovery": recovery,
        "current_pose": current_pose,
        "anchor": anchor,
        "evidence": evidence,
        "expectation": expectation,
        "target": target,
        "obstacles": obstacles,
        "entry_validity": entry_validity,
        "deadline": deadline,
        "telemetry_path": telemetry_path,
    }


def _serialize_staging(staging: dict) -> dict:
    return {
        "status": staging.get("status"),
        "termination_reason": staging.get("termination_reason"),
        "completeness_claim": staging.get("completeness_claim"),
        "poses_checked": staging.get("poses_checked"),
        "executable_pose_count": staging.get("executable_pose_count"),
        "candidates_returned": staging.get("candidates_returned"),
        "candidates_truncated": staging.get("candidates_truncated"),
        "selector_invocations": staging.get("selector_invocations"),
        "rejected_pose_count": staging.get("rejected_pose_count"),
        "disposition_counts": staging.get("disposition_counts"),
        "search_bounds": staging.get("search_bounds"),
        "selected": staging.get("selected"),
        "evidence_deadline": staging.get("evidence_deadline"),
        "candidate_poses": [
            {
                "candidate_id": row.get("candidate_id"),
                "pose": row.get("pose"),
                "production_route_hash": row.get("production_route_hash"),
            }
            for row in (staging.get("candidates") or ())
        ],
    }


def _serialize_selection(selection) -> dict:
    meta = selection.to_metadata()
    return {
        "status": selection.status,
        "robust": bool(selection.robust),
        "termination_reason": selection.termination_reason,
        "selected": (
            None
            if selection.selected is None
            else {
                "candidate_id": selection.selected.row.get("candidate_id"),
                "pose": {
                    "x": round(selection.selected.pose[0], 6),
                    "y": round(selection.selected.pose[1], 6),
                    "yaw_deg": round(
                        math.degrees(selection.selected.pose[2]), 6
                    ),
                },
                "source": selection.selected.joint.nominal.source,
                "status": selection.selected.joint.status,
            }
        ),
        "robust_candidates": len(selection.robust_candidates),
        "evaluations": [
            {
                "status": item.status,
                "reasons": list(item.reasons),
                "selector_calls": item.selector_calls,
                "elapsed_s": round(item.elapsed_s, 3),
                "endpoints_evaluated": len(item.endpoints),
                "endpoint_scenarios_planned": item.metrics.get(
                    "endpoint_scenarios_planned"
                ),
                "nominal_source": item.nominal.source,
                "nominal_candidate_id": item.nominal.candidate_id,
            }
            for item in selection.evaluations
        ],
        "compensated_evaluations": [
            {
                "status": item.status,
                "reasons": list(item.reasons),
                "selector_calls": item.selector_calls,
                "elapsed_s": round(item.elapsed_s, 3),
                "endpoints_evaluated": len(item.endpoints),
                "endpoint_scenarios_planned": item.metrics.get(
                    "endpoint_scenarios_planned"
                ),
                "nominal_source": item.nominal.source,
                "nominal_candidate_id": item.nominal.candidate_id,
            }
            for item in selection.compensated_evaluations
        ],
        "stats": dict(selection.stats),
        "evidence_gate": dict(selection.evidence_gate),
        "metadata_keys": sorted(meta.keys()),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--variant", choices=VARIANTS, required=True)
    parser.add_argument(
        "--run-root",
        default=str(
            REPO_ROOT / "artifacts" / "cap-18-03-08-39" / "run-01"
        ),
    )
    parser.add_argument("--output-dir", required=True)
    args = parser.parse_args()

    variant = args.variant
    run_root = Path(args.run_root).resolve()
    out_dir = Path(args.output_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    instrument = variant != "baseline"
    enforce_deadline = variant in (
        "deadline_aware",
        "cache_enabled",
        "cache_disabled_control",
    )
    cache_enabled = variant == "cache_enabled"
    cache_explicit_control = variant == "cache_disabled_control"

    inputs = _load_d1_inputs(run_root)
    current_pose = inputs["current_pose"]
    evidence = inputs["evidence"]
    expectation = inputs["expectation"]
    target = inputs["target"]
    obstacles = inputs["obstacles"]
    entry_validity = inputs["entry_validity"]
    deadline = inputs["deadline"]
    anchor = inputs["anchor"]

    started_mono = time.monotonic_ns()
    started_wall = datetime.now(timezone.utc)

    def clock() -> datetime:
        elapsed = (time.monotonic_ns() - started_mono) / 1e9
        return anchor + timedelta(seconds=elapsed)

    recorder = None
    if instrument:
        recorder = PerformanceRecorder(
            episode_id=f"cap39-d1-replay:{variant}",
            evidence_deadline=deadline,
            clock=clock,
        )

    result = {
        "schema": "cap18_03_08_39_d2.replay_result.v1",
        "variant": variant,
        "historical_offline_replay": True,
        "no_carla_motion": True,
        "no_kernel_session_or_permit": True,
        "historical_telemetry_offline_only": True,
        "flags": {
            "instrumentation": instrument,
            "explicit_deadline_enforcement": enforce_deadline,
            "cache_enabled": cache_enabled,
            "cache_explicit_disabled_control": cache_explicit_control,
        },
        "inputs": {
            "run_root": str(run_root),
            "telemetry_path": str(inputs["telemetry_path"]),
            "anchor_utc": anchor.isoformat(),
            "current_pose": list(current_pose),
            "evidence_captured_at": evidence.captured_at,
            "evidence_sample_count": evidence.sample_count,
            "evidence_high_command_sample_count": evidence.high_command_sample_count,
            "evidence_support_envelope_deg": evidence.support_envelope_deg,
            "entry_validity": entry_validity.to_metadata(),
            "deadline": deadline.to_metadata(anchor),
            "obstacle_point_count": len(obstacles),
            "recorded_d1": {
                "staging_status": inputs["recovery"]["staging_search"].get("status"),
                "staging_selector_invocations": inputs["recovery"][
                    "staging_search"
                ].get("selector_invocations"),
                "staging_poses_checked": inputs["recovery"]["staging_search"].get(
                    "poses_checked"
                ),
                "joint_status": inputs["recovery"][
                    "joint_staging_selection"
                ].get("status"),
                "joint_elapsed_s": inputs["recovery"][
                    "joint_staging_selection"
                ]
                .get("stats", {})
                .get("elapsed_s"),
                "joint_evidence_age_entry_s": inputs["recovery"][
                    "joint_staging_selection"
                ]
                .get("stats", {})
                .get("evidence_age_entry_s"),
                "joint_evidence_age_exit_s": inputs["recovery"][
                    "joint_staging_selection"
                ]
                .get("stats", {})
                .get("evidence_age_exit_s"),
                "selection_exit_age_s": inputs["recovery"][
                    "steering_evidence_validity_at_selection_exit"
                ].get("age_s"),
                "reason": inputs["recovery"].get("reason"),
            },
        },
        "phases": {},
    }

    deadline_trace = []

    def _snapshot(label: str) -> dict:
        snapshot = deadline_snapshot(deadline, clock())
        entry = {
            "label": label,
            "elapsed_s": round((time.monotonic_ns() - started_mono) / 1e9, 3),
            "clock_utc": clock().isoformat(),
            "deadline_eligible": snapshot.get("eligible"),
            "deadline_expired": snapshot.get("expired"),
            "evidence_age_s": snapshot.get("age_s"),
            "evidence_remaining_s": snapshot.get("remaining_s"),
            "deadline_at": snapshot.get("deadline_at"),
        }
        deadline_trace.append(entry)
        return entry

    def _run(cache_scope):
        nonlocal recorder
        raw_builder = ENTRY_ROUTE_SELECTORS[(target.bay_id, target.slot_node_id)]

        def builder(**kwargs):
            # Historical replay runs with a logical clock anchored at the D1
            # evidence time; production uses the real wall clock here.
            if kwargs.get("recovery_evidence_now_utc") is None:
                kwargs["recovery_evidence_now_utc"] = clock()
            return raw_builder(**kwargs)

        def _body():
            # 1. production route builder
            builder_ctx_kwargs = {
                "task_id": "cap07b-03",
                "actual_pose": current_pose,
                "obstacle_points": obstacles,
                "recover_from_rejection": True,
                "recovery_closed_loop_evidence": evidence,
                "recovery_evidence_expectation": expectation,
                "include_alignment_replan": False,
            }
            build_started = time.monotonic_ns()
            with traced_operation(
                "production_route_builder",
                candidate_id="d1_final_pose",
                input_fingerprint=fingerprint_payload(
                    {
                        "task_id": "cap07b-03",
                        "current_pose": list(current_pose),
                        "target": [target.bay_id, target.slot_node_id],
                    }
                ),
            ) as ctx:
                production_route, production_audit = builder(**builder_ctx_kwargs)
                ctx.result = "selected" if production_route is not None else "missing"
            result["phases"]["production_route_builder"] = {
                "elapsed_s": round(
                    (time.monotonic_ns() - build_started) / 1e9, 3
                ),
                "route_hash": (
                    None
                    if production_route is None
                    else production_route.route_hash
                ),
                "audit_ok": bool((production_audit or {}).get("ok")),
            }
            _snapshot("after_production_route_builder")
            print(
                f"[{variant}] builder done "
                f"{result['phases']['production_route_builder']['elapsed_s']}s",
                flush=True,
            )

            # 2. staging search
            search_started = time.monotonic_ns()
            stage_kwargs = dict(
                task_id="cap07b-03",
                current_pose=current_pose,
                production_route=production_route,
                entry_xy=target.entry_xy,
                target_pose=production_route.target_pose,
                target_heading_rad=production_route.target_heading_rad,
                bay_polygon=production_route.bay_polygon,
                footprint=production_route.footprint,
                obstacle_points=target.obstacle_points,
                tolerances=EntryTolerances(),
                budget=EntryBudget(),
                alignment_reference_xy=target.reference_xy,
                alignment_reference_heading_rad=target.reference_heading_rad,
                closed_loop_evidence=evidence,
                entry_route_selector=builder,
                evidence_expectation=expectation,
                evidence_validity=entry_validity,
                entry_route_selector_source="ENTRY_ROUTE_SELECTORS",
                lateral_offsets=tuple(ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M),
                longitudinal_offsets=tuple(
                    ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M
                ),
                heading_offsets_deg=tuple(
                    ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG
                ),
                max_poses=ENTRY_STAGING_SEARCH_MAX_POSES,
                max_selector_invocations=(
                    ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS
                ),
                max_scene_maneuvers=0,
                max_reachable_maneuvers=0,
                require_tracking_preview=True,
                stop_on_first=False,
                max_candidates=None,
            )
            if enforce_deadline:
                stage_kwargs["evidence_deadline"] = deadline
                stage_kwargs["evidence_clock"] = clock
            if recorder is not None:
                stage_kwargs["performance_recorder"] = recorder
            staging = find_executable_entry_staging_pose(**stage_kwargs)
            result["phases"]["staging_search"] = {
                "elapsed_s": round(
                    (time.monotonic_ns() - search_started) / 1e9, 3
                ),
                "result": _serialize_staging(staging),
                "deadline_snapshot": _snapshot("after_staging_search"),
            }
            print(
                f"[{variant}] staging done "
                f"{result['phases']['staging_search']['elapsed_s']}s "
                f"status={staging.get('status')}",
                flush=True,
            )
            _snapshot("after_staging_search_2")
            if staging.get("status") != "EXECUTABLE_STAGING_FOUND":
                reason = "telemetry_evidence_expired_during_search"
                if not _snapshot("staging_failure").get("deadline_expired"):
                    reason = f"staging_not_executable:{staging.get('status')}"
                return {"ok": False, "reason": reason}

            # 3. revalidate validity at selection entry (as D1 production did)
            entry_now = clock()
            entry_check = evaluate_steering_evidence_validity(
                evidence,
                mode=EVIDENCE_MODE_LIVE,
                expectation=expectation,
                now_utc=entry_now,
            )
            result["phases"]["selection_entry_validity"] = {
                "elapsed_s": round(
                    (time.monotonic_ns() - started_mono) / 1e9, 3
                ),
                "validity": entry_check.to_metadata(),
                "deadline_snapshot": _snapshot("selection_entry_validity"),
            }
            if not getattr(entry_check, "live_eligible", False) or (
                enforce_deadline and deadline.expired(entry_now)
            ):
                return {
                    "ok": False,
                    "reason": "telemetry_evidence_expired_during_search",
                }

            staging_rows = list(staging.get("candidates") or ())
            staging_rows.sort(key=_staging_row_key)
            ordered_staging = dict(staging)
            ordered_staging["candidates"] = staging_rows
            telemetry = {
                "evidence_valid": True,
                "support_envelope_deg": getattr(
                    evidence, "support_envelope_deg", None
                ),
                "forward_support_status": "MEASURED_AND_SUPPORTED",
                "reverse_support_status": "UNMEASURED_BY_RECORDER_CONTRACT",
                "reverse_support_envelope_deg": None,
                "source_id": getattr(evidence, "source_id", None),
                "captured_at": getattr(evidence, "captured_at", None),
            }
            selection_started = time.monotonic_ns()
            selection_kwargs = dict(
                task_id="cap07b-03",
                staging_result=ordered_staging,
                current_pose=current_pose,
                footprint=target.footprint,
                obstacle_points=target.obstacle_points,
                bay_polygon=target.bay_polygon,
                entry_route_selector=builder,
                closed_loop_evidence=evidence,
                evidence_expectation=expectation,
                evidence_validity=entry_check,
                tolerances=EntryTolerances(),
                budget=EntryBudget(),
                telemetry=telemetry,
                total_budget_m=float(EntryBudget().max_total_distance_m),
                alignment_budget_m=float(DEFAULT_ALIGNMENT_BUDGET_M),
                boundary_clearance_m=float(
                    target.tolerances.boundary_clearance_m
                ),
                endpoint_scenarios=production_endpoint_scenarios(),
                restaging_planner=plan_reposition,
                include_alignment_replan=False,
                require_tracking_preview=True,
                max_candidates=None,
                max_endpoint_selector_calls=32,
                max_compensated_candidates=16,
                error_aware_candidates=True,
                evidence_clock=clock,
            )
            if enforce_deadline:
                selection_kwargs["evidence_deadline"] = deadline
            if recorder is not None:
                selection_kwargs["performance_recorder"] = recorder
            selection = select_robust_staging(**selection_kwargs)
            exit_snapshot = _snapshot("after_joint_selection")
            result["phases"]["joint_selection"] = {
                "elapsed_s": round(
                    (time.monotonic_ns() - selection_started) / 1e9, 3
                ),
                "result": _serialize_selection(selection),
                "deadline_snapshot": exit_snapshot,
            }
            print(
                f"[{variant}] selection done "
                f"{result['phases']['joint_selection']['elapsed_s']}s "
                f"status={selection.status}",
                flush=True,
            )
            exit_now = clock()
            exit_validity = evaluate_steering_evidence_validity(
                evidence,
                mode=EVIDENCE_MODE_LIVE,
                expectation=expectation,
                now_utc=exit_now,
            )
            result["phases"]["selection_exit_validity"] = {
                "validity": exit_validity.to_metadata(),
                "deadline_snapshot": _snapshot("selection_exit_validity"),
            }
            if (
                selection.status
                != "ROBUST_EXECUTABLE"
                or not getattr(exit_validity, "live_eligible", False)
                or (enforce_deadline and deadline.expired(exit_now))
            ):
                reason = selection.termination_reason or selection.status
                if not getattr(exit_validity, "live_eligible", False):
                    reason = "telemetry_evidence_expired_during_selection"
                return {
                    "ok": bool(selection.robust)
                    and getattr(exit_validity, "live_eligible", False)
                    and not deadline.expired(exit_now),
                    "reason": reason,
                    "selected_candidate": (
                        None
                        if selection.selected is None
                        else selection.selected.row.get("candidate_id")
                    ),
                }
            return {
                "ok": True,
                "reason": "robust_executable",
                "selected_candidate": selection.selected.row.get("candidate_id"),
            }

        scope_kwargs = {}
        if cache_enabled:
            scope_kwargs["enabled"] = True
        elif cache_explicit_control:
            scope_kwargs["enabled"] = False
        if recorder is not None:
            with performance_scope(
                recorder,
                deadline=deadline if enforce_deadline else None,
                clock=clock if enforce_deadline else None,
            ):
                if cache_enabled or cache_explicit_control:
                    with deterministic_cache_scope(
                        f"cap39-d1-replay:{variant}", **scope_kwargs
                    ) as cache_obj:
                        outcome = _body()
                        result["cache"] = (
                            None
                            if cache_obj is None
                            else cache_obj.to_metadata()
                        )
                        return outcome
                return _body()
        if cache_enabled or cache_explicit_control:
            with deterministic_cache_scope(
                f"cap39-d1-replay:{variant}", **scope_kwargs
            ) as cache_obj:
                outcome = _body()
                result["cache"] = (
                    None if cache_obj is None else cache_obj.to_metadata()
                )
                return outcome
        return _body()

    outcome = _run(None)
    result["outcome"] = outcome
    result["deadline_trace"] = deadline_trace
    result["elapsed_s"] = round(
        (time.monotonic_ns() - started_mono) / 1e9, 3
    )
    result["finished_wall_utc"] = datetime.now(timezone.utc).isoformat()
    result["deadline_final"] = deadline.to_metadata(clock())
    if recorder is not None:
        result["performance"] = recorder.to_metadata(include_records=False)
        with (out_dir / "performance_records.jsonl").open(
            "w", encoding="utf-8"
        ) as handle:
            for record in recorder.records:
                handle.write(
                    json.dumps(record, ensure_ascii=False) + "\n"
                )
    _write_json(out_dir / "result.json", result)
    print(
        json.dumps(
            {
                "variant": variant,
                "outcome": outcome,
                "elapsed_s": result["elapsed_s"],
                "cache": (
                    None
                    if result.get("cache") is None
                    else {
                        "hits": result["cache"]["hits"],
                        "misses": result["cache"]["misses"],
                        "saved_ms": result["cache"]["saved_ms"],
                    }
                ),
            },
            ensure_ascii=False,
        ),
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
