"""Derive experiment stage results from the real production run artifacts.

The production entry (``scripts/cap130102_graph_parking.py``) already writes
``result.json`` (on every early return and in its ``finally`` block) plus the
stage artifacts. This module never re-runs a stage and never upgrades a status:
it reads what the production chain recorded and labels the experiment.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field, replace
from datetime import datetime
from pathlib import Path
from typing import Any, Iterable, Mapping

from .archive import artifact_ref, load_json
from .stages import (
    STAGE_ORDER,
    StageName,
    StageRecord,
    StageStatus,
    TerminalState,
    last_completed_stage,
)

__all__ = ["Classification", "classify_run", "scan_token_usage"]

_UNAVAILABLE = "unavailable"
_FAILURE_STATUSES = frozenset(
    {
        StageStatus.SCENE_FAILED,
        StageStatus.TASK_FAILED,
        StageStatus.NOT_READY,
        StageStatus.CONFLICT,
        StageStatus.INFEASIBLE,
        StageStatus.PLANNING_FAILED,
        StageStatus.GENERATION_FAILED,
        StageStatus.VALIDATION_FAILED,
        StageStatus.AUTHORIZATION_FAILED,
        StageStatus.EXECUTION_FAILED,
        StageStatus.SAFE_STOP,
        StageStatus.VERIFICATION_FAILED,
        StageStatus.NOT_COMPLETED,
    }
)
_GROUNDING_READY = "READY_FOR_PLANNER_ADAPTER"
_GROUNDING_GROUNDED = "GROUNDED"
_EXTERNAL_MARKERS = (
    "model_call_failed",
    "connectionerror",
    "connection refused",
    "failed to connect",
    "no route to host",
    "planner bridge",
    "bridge not ready",
    "server unavailable",
    "service unavailable",
    "timed out while contacting",
)
_AUTH_MARKERS = (
    "session.create failed",
    "authorization",
    "not authorized",
    "permission denied",
    "permit",
    "token invalid",
    "context revision",
)


@dataclass(frozen=True)
class Classification:
    stages: Mapping[str, StageRecord]
    terminal_state: str
    termination: Mapping[str, Any]
    last_completed_stage: str | None
    motion: Mapping[str, Any]
    model: Mapping[str, Any]
    planning: Mapping[str, Any]
    skill_graph: Mapping[str, Any]
    execution: Mapping[str, Any]
    final_verification: Mapping[str, Any]
    completion: Mapping[str, Any]
    limitations: tuple[str, ...] = field(default_factory=tuple)

    def stage(self, name: str) -> StageRecord:
        return self.stages[name]

    def to_dict(self) -> dict:
        return {
            "stages": {name: record.to_dict() for name, record in self.stages.items()},
            "terminal_state": self.terminal_state,
            "termination": dict(self.termination),
            "last_completed_stage": self.last_completed_stage,
            "motion": dict(self.motion),
            "model": dict(self.model),
            "planning": dict(self.planning),
            "skill_graph": dict(self.skill_graph),
            "execution": dict(self.execution),
            "final_verification": dict(self.final_verification),
            "completion": dict(self.completion),
            "limitations": list(self.limitations),
        }


def classify_run(
    *,
    result: Mapping[str, Any] | None,
    experiment_root: Path,
    production_dir: Path,
    exit_code: int | None,
    timed_out: bool,
    cancelled: bool,
    process_error: str | None = None,
    preflight_problems: tuple[str, ...] = (),
    wall_duration_s: float,
    timeout_s: float,
) -> Classification:
    result_map: Mapping[str, Any] = result if isinstance(result, Mapping) else {}
    session = _map(result_map.get("session"))
    session_create = _map(session.get("create"))
    session_created = session_create.get("accepted") is True
    kernel_records = tuple(
        item for item in _seq(result_map.get("kernel_authorizations")) if isinstance(item, Mapping)
    )
    run_state = _map(result_map.get("run_state"))
    nodes = _node_records(run_state.get("nodes"))
    final = _map(result_map.get("final"))
    verifier = _map(final.get("verifier"))
    gate = _map(final.get("gate"))
    inner_status = _text(result_map.get("status"))
    inner_error = _text(result_map.get("error"))
    run_status = _text(run_state.get("status"))
    node_error = next(
        (
            _text(node.get("failure_reason"))
            for node in nodes
            if _text(node.get("failure_reason"))
        ),
        None,
    )
    combined_error = " | ".join(
        item for item in (inner_error, node_error) if item
    )

    stages: dict[str, StageRecord] = {}
    stages[StageName.SCENE] = _scene_stage(
        result_map, production_dir, experiment_root, inner_status, inner_error
    )
    stages[StageName.TASK] = _task_stage(
        result_map, production_dir, experiment_root
    )
    stages[StageName.GROUNDING] = _grounding_stage(
        result_map, production_dir, experiment_root, stages[StageName.TASK]
    )
    stages[StageName.PLANNING] = _planning_stage(
        result_map, production_dir, experiment_root, stages[StageName.GROUNDING]
    )
    stages[StageName.SKILL_GRAPH] = _graph_stage(
        result_map, production_dir, experiment_root, stages[StageName.PLANNING]
    )
    auth_failure = _authorization_failed(
        result_map, run_state, nodes, inner_status, combined_error
    )
    stages[StageName.KERNEL] = _kernel_stage(
        session_created, auth_failure, result_map, experiment_root, production_dir
    )
    stages[StageName.EXECUTION] = _execution_stage(
        result_map, run_state, nodes, session_created, inner_status, inner_error,
        experiment_root, production_dir,
    )
    stages[StageName.FINAL_VERIFICATION] = _final_verification_stage(
        final, verifier, experiment_root, production_dir, stages[StageName.EXECUTION], combined_error
    )
    stages[StageName.COMPLETION] = _completion_stage(
        final, gate, result_map, experiment_root, production_dir
    )
    if (cancelled or timed_out or process_error) and (
        stages[StageName.COMPLETION].status == StageStatus.PARKING_COMPLETED
    ):
        previous = stages[StageName.COMPLETION]
        stages[StageName.COMPLETION] = replace(
            previous,
            status=StageStatus.NOT_COMPLETED,
            detail={
                **dict(previous.detail),
                "gate_result_before_abnormal_exit": True,
            },
            error=(
                "the run did not terminate normally; a completion gate result "
                "recorded before the abnormal exit is not treated as success"
            ),
        )

    motion = _motion_record(kernel_records, nodes, verifier, run_state, session_created)
    model = _model_record(result_map, production_dir, wall_duration_s, experiment_root)
    planning = _planning_record(stages, result_map, production_dir)
    skill_graph = _skill_graph_record(result_map, stages[StageName.SKILL_GRAPH])
    execution = _execution_record(
        run_state, nodes, kernel_records, session, experiment_root, production_dir
    )
    final_verification = _final_verification_record(
        stages[StageName.FINAL_VERIFICATION], verifier, experiment_root
    )
    completion = _completion_record(stages[StageName.COMPLETION], gate, experiment_root)

    terminal_state, termination = _terminal(
        stages=stages,
        result=result_map,
        result_available=isinstance(result, Mapping),
        inner_status=inner_status,
        inner_error=combined_error,
        exit_code=exit_code,
        timed_out=timed_out,
        cancelled=cancelled,
        process_error=process_error,
        timeout_s=timeout_s,
    )
    if preflight_problems:
        terminal_state = TerminalState.FAILED
        termination = {
            "stage": "preflight",
            "reason": inner_join(preflight_problems),
            "code": "PREFLIGHT_FAILED",
            "inner_status": inner_status,
            "exit_code": exit_code,
            "timed_out": False,
            "timeout_s": None,
            "cancelled": False,
        }
    preflight_limitations = (
        (
            "preflight failed before the production entry was launched: "
            + inner_join(preflight_problems),
        )
        if preflight_problems
        else ()
    )
    limitations = preflight_limitations + _limitations(
        stages=stages,
        result=result_map,
        result_available=isinstance(result, Mapping),
        final=final,
        verifier=verifier,
        gate=gate,
        model=model,
        motion=motion,
        timed_out=timed_out,
        cancelled=cancelled,
        process_error=process_error,
    )
    return Classification(
        stages=stages,
        terminal_state=terminal_state,
        termination=termination,
        last_completed_stage=last_completed_stage(stages),
        motion=motion,
        model=model,
        planning=planning,
        skill_graph=skill_graph,
        execution=execution,
        final_verification=final_verification,
        completion=completion,
        limitations=limitations,
    )


# ----------------------------------------------------------------------
# Stage builders
# ----------------------------------------------------------------------


def _scene_stage(
    result: Mapping[str, Any],
    production_dir: Path,
    root: Path,
    inner_status: str | None,
    inner_error: str | None,
) -> StageRecord:
    snapshot_path = production_dir / "live_scene_snapshot.json"
    initial_state = result.get("initial_state")
    snapshot = load_json(snapshot_path, default=None)
    evidence = _refs(
        root,
        snapshot_path,
        production_dir / "live_occupancy.json",
        production_dir / "graph" / "live_scene_geometry_model.json",
        production_dir / "graph" / "live_scene_constraints.json",
        production_dir / "graph" / "live_runtime_state.json",
    )
    if isinstance(snapshot, Mapping) or isinstance(initial_state, Mapping):
        world = _map(snapshot.get("world_identity")) if isinstance(snapshot, Mapping) else {}
        occupancy = _map(result.get("live_occupancy"))
        runtime_state = _map(result.get("live_runtime_state"))
        identities = _seq(result.get("live_identities"))
        return StageRecord(
            name=StageName.SCENE,
            status=StageStatus.SCENE_READY,
            reached=True,
            detail={
                "snapshot_available": isinstance(snapshot, Mapping),
                "snapshot_id": snapshot.get("snapshot_id") if isinstance(snapshot, Mapping) else None,
                "map_name": world.get("map_name"),
                "server_version": world.get("server_version"),
                "client_version": world.get("client_version"),
                "ego": initial_state,
                "runtime_state": runtime_state or None,
                "registered_identity_count": len(identities),
                "occupancy_evidence": {
                    "scene_id": _map(occupancy.get("spec")).get("scene_id"),
                    "resolution_m": _map(occupancy.get("spec")).get("resolution_m"),
                    "status_counts": dict(_map(occupancy.get("status_counts"))),
                    "original_status_counts": dict(
                        _map(occupancy.get("original_status_counts"))
                    ),
                    "frame_before": occupancy.get("frame_before"),
                    "frame_after": occupancy.get("frame_after"),
                }
                if occupancy
                else None,
            },
            evidence_refs=evidence,
        )
    if inner_status in ("SCENE_TARGET_UNAVAILABLE", "SCENE_FAILED"):
        return StageRecord(
            name=StageName.SCENE,
            status=StageStatus.SCENE_FAILED,
            reached=True,
            detail={"inner_status": inner_status},
            error=inner_error or inner_status,
            reason_codes=(inner_status,),
        )
    return StageRecord(
        name=StageName.SCENE,
        status=StageStatus.NOT_REACHED,
        reached=False,
    )


def _task_stage(result: Mapping[str, Any], production_dir: Path, root: Path) -> StageRecord:
    live_task = _map(result.get("live_task"))
    if not live_task:
        return StageRecord(name=StageName.TASK, status=StageStatus.NOT_REACHED, reached=False)
    artifact_path = production_dir / "live_parking_task.json"
    artifact = _map(load_json(artifact_path, default={}))
    understanding = _text(live_task.get("understanding_status"))
    passed = understanding == "COMPLETE"
    reasons = tuple(str(item) for item in _seq(artifact.get("reasons")))
    return StageRecord(
        name=StageName.TASK,
        status=StageStatus.TASK_UNDERSTOOD if passed else StageStatus.TASK_FAILED,
        reached=True,
        detail={
            "task_id": live_task.get("task_id"),
            "understanding_status": understanding,
            "grounding_status": live_task.get("grounding_status"),
            "planning_readiness": live_task.get("planning_readiness"),
            "target_selection": live_task.get("target_selection"),
            "target_bay_id": live_task.get("target_bay_id"),
            "eligible_candidate_count": live_task.get("eligible_candidate_count"),
            "instruction": artifact.get("instruction"),
            "goal": artifact.get("parking_goal"),
            "model_duration_ms": artifact.get("model_duration_ms"),
            "taichu_called": artifact.get("taichu_called"),
        },
        error=None if passed else (inner_join(reasons) or understanding),
        evidence_refs=_refs(root, artifact_path),
        reason_codes=tuple(item for item in (understanding,) if item),
    )


def _grounding_stage(
    result: Mapping[str, Any],
    production_dir: Path,
    root: Path,
    task_stage: StageRecord,
) -> StageRecord:
    after = _map(result.get("live_grounding_after_reobserve"))
    baseline = _map(result.get("live_grounding"))
    grounding = after or baseline
    if not grounding:
        binding = _map(result.get("live_binding"))
        if binding and binding.get("ok") is False:
            return StageRecord(
                name=StageName.GROUNDING,
                status=StageStatus.NOT_READY,
                reached=True,
                detail={"source": "live_binding", "binding": binding},
                error=_text(binding.get("reason")),
            )
        return StageRecord(
            name=StageName.GROUNDING, status=StageStatus.NOT_REACHED, reached=False
        )
    status = _text(grounding.get("grounding_status"))
    readiness = _text(grounding.get("planning_readiness"))
    reasons = tuple(str(item) for item in _seq(grounding.get("blocking_reasons")))
    ready = status == _GROUNDING_GROUNDED and readiness == _GROUNDING_READY
    conflict = status in ("AMBIGUOUS", "CONFLICT") or any(
        "CONFLICT" in reason.upper() or "AMBIGUOUS" in reason.upper() for reason in reasons
    )
    if ready:
        stage_status = StageStatus.READY
    elif conflict:
        stage_status = StageStatus.CONFLICT
    else:
        stage_status = StageStatus.NOT_READY
    return StageRecord(
        name=StageName.GROUNDING,
        status=stage_status,
        reached=True,
        detail={
            "source": "after_reobserve" if after else "baseline",
            "grounding_status": status,
            "planning_readiness": readiness,
            "selected_candidate_key": grounding.get("selected_candidate_key"),
            "selected_bay_id": grounding.get("selected_bay_id"),
            "selected_slot_node_id": grounding.get("selected_slot_node_id"),
            "occupancy_counts": dict(_map(grounding.get("occupancy_counts"))),
            "blocking_reasons": list(reasons),
            "active_observation_acquisitions": list(
                _seq(result.get("active_observation_acquisitions"))
            ),
            "preceding_task_status": task_stage.status,
        },
        error=None if ready else (inner_join(reasons) or status or readiness),
        evidence_refs=_refs(
            root,
            production_dir / "live_grounding.json",
            production_dir / "live_grounding_after_reobserve.json",
            production_dir / "target_binding" / "binding.json",
            production_dir / "target_binding" / "recovery.json",
            production_dir / "target_binding" / "live_grounding" / "evidence_assessment.json",
            production_dir / "target_binding" / "live_grounding" / "recovery_summary.json",
            production_dir / "target_binding" / "active_observation" / "acquisitions.json",
        ),
        reason_codes=tuple(item for item in (status, readiness) if item),
    )


def _planning_stage(
    result: Mapping[str, Any],
    production_dir: Path,
    root: Path,
    grounding_stage: StageRecord,
) -> StageRecord:
    live_planner = _map(result.get("live_planner"))
    joint_plan = _map(result.get("joint_plan"))
    adapter = _map(result.get("planner_adapter_result"))
    if not (live_planner or joint_plan or adapter):
        return StageRecord(
            name=StageName.PLANNING, status=StageStatus.NOT_REACHED, reached=False
        )
    reasons: list[str] = []
    for key in ("blocking_reasons", "reasons"):
        reasons.extend(str(item) for item in _seq(
            (live_planner or joint_plan or adapter).get(key)
        ))
    status = _text(live_planner.get("status") or joint_plan.get("status") or adapter.get("status"))
    planner_status = _text(
        live_planner.get("planner_status") or adapter.get("planner_status") or joint_plan.get("status")
    )
    passed = status == "PLANNED"
    if passed:
        stage_status = StageStatus.PLANNED
    elif _mentions_infeasible(reasons, status, planner_status):
        stage_status = StageStatus.INFEASIBLE
    else:
        stage_status = StageStatus.PLANNING_FAILED
    planner_artifact = production_dir / "live_planner_result.json"
    planner_payload = _map(load_json(planner_artifact, default={}))
    gate = _map(planner_payload.get("gate"))
    return StageRecord(
        name=StageName.PLANNING,
        status=stage_status,
        reached=True,
        detail={
            "source": (
                "live_planner" if live_planner else "joint_plan" if joint_plan else "planner_adapter_result"
            ),
            "status": status,
            "planner_status": planner_status,
            "gate_status": live_planner.get("gate_status") or gate.get("status"),
            "planner_call_count": live_planner.get("planner_call_count")
            or planner_payload.get("planner_call_count"),
            "selected_plan_candidate_id": live_planner.get("selected_plan_candidate_id")
            or planner_payload.get("selected_plan_candidate_id"),
            "gate_checks": dict(_map(gate.get("checks"))),
            "blocking_reasons": reasons,
            "grounding_status": grounding_stage.status,
            "planner_duration_ms": _UNAVAILABLE,
        },
        error=None if passed else (inner_join(reasons) or status or planner_status),
        evidence_refs=_refs(root, planner_artifact, production_dir / "graph" / "joint_plan.json"),
        reason_codes=tuple(item for item in (status, planner_status) if item),
    )


def _graph_stage(
    result: Mapping[str, Any],
    production_dir: Path,
    root: Path,
    planning_stage: StageRecord,
) -> StageRecord:
    composition = _map(result.get("composition"))
    validation = _map(result.get("validation"))
    declared_only = _map(result.get("validation_declared_only"))
    if not validation:
        planner_graph = _map(result.get("planner_graph"))
        if planner_graph and planner_graph.get("graph_validated") is not True:
            return StageRecord(
                name=StageName.SKILL_GRAPH,
                status=StageStatus.GENERATION_FAILED,
                reached=True,
                detail={
                    "planner_graph_status": planner_graph.get("status"),
                    "composition_succeeded": planner_graph.get(
                        "composition_succeeded"
                    ),
                    "graph_validated": planner_graph.get("graph_validated"),
                    "blocking_reasons": list(
                        _seq(planner_graph.get("blocking_reasons"))
                    ),
                },
                error=inner_join(
                    [str(item) for item in _seq(planner_graph.get("blocking_reasons"))]
                )
                or _text(planner_graph.get("status")),
                reason_codes=(
                    tuple(
                        item
                        for item in (_text(planner_graph.get("status")),)
                        if item
                    )
                ),
            )
        # A declared-only validation is the pre-session contract check, not
        # the production graph validation. A blocked live run never reaches
        # the real skill-graph stage, so it must stay NOT_REACHED.
        if (
            composition
            and not _map(result.get("live_planner"))
            and not _map(result.get("live_grounding"))
            and _text(composition.get("status"))
            in ("INFEASIBLE", "NO_CANDIDATE_SKILL", "PENDING_EVIDENCE")
        ):
            return StageRecord(
                name=StageName.SKILL_GRAPH,
                status=StageStatus.GENERATION_FAILED,
                reached=True,
                detail={
                    "composition_status": _text(composition.get("status")),
                    "declared_only_validation_available": bool(declared_only),
                    "unresolved_constraints": list(
                        _seq(composition.get("unresolved_constraints"))
                    ),
                    "evidence_gaps": list(_seq(composition.get("evidence_gaps"))),
                },
                error=inner_join(
                    [
                        str(item)
                        for item in _seq(composition.get("unresolved_constraints"))
                        + _seq(composition.get("evidence_gaps"))
                    ]
                )
                or _text(composition.get("status")),
            )
        return StageRecord(
            name=StageName.SKILL_GRAPH,
            status=StageStatus.NOT_REACHED,
            reached=False,
            detail={
                "declared_only_validation_available": bool(declared_only),
            },
        )
    composition_status = _text(composition.get("status"))
    graph = composition.get("graph") or result.get("graph")
    graph_map = _map(graph)
    unresolved = tuple(str(item) for item in _seq(composition.get("unresolved_constraints")))
    gaps = tuple(str(item) for item in _seq(composition.get("evidence_gaps")))
    error_codes = tuple(
        str(_map(issue).get("code"))
        for issue in _seq(validation.get("issues"))
        if _map(issue).get("severity") == "error"
    )
    if not isinstance(graph, Mapping):
        status = StageStatus.GENERATION_FAILED
        error = inner_join(unresolved + gaps) or composition_status or "no graph generated"
    elif validation.get("execution_ready") is True and validation.get("ok") is True:
        # The production composer can produce an executable graph from
        # PENDING_EVIDENCE when the validator confirms the graph contract; the
        # recorded composition status stays visible in the detail.
        status = StageStatus.GENERATED
        error = None
    else:
        status = StageStatus.VALIDATION_FAILED
        error = inner_join(error_codes) or "graph validation did not reach execution_ready"
    nodes = _seq(graph_map.get("nodes"))
    return StageRecord(
        name=StageName.SKILL_GRAPH,
        status=status,
        reached=True,
        detail={
            "composition_status": composition_status,
            "graph_id": graph_map.get("graph_id"),
            "graph_sha256": validation.get("graph_fingerprint"),
            "node_count": len(nodes),
            "node_ids": [
                _map(node).get("node_id") for node in nodes if _map(node).get("node_id")
            ],
            "selected_skills": dict(_map(composition.get("selected_skills"))),
            "validation_ok": validation.get("ok"),
            "validation_execution_ready": validation.get("execution_ready"),
            "validation_error_codes": list(error_codes),
            "unresolved_constraints": list(unresolved),
            "evidence_gaps": list(gaps),
            "planning_status": planning_stage.status,
        },
        error=error,
        evidence_refs=_refs(
            root,
            production_dir / "graph" / "graph.json",
            production_dir / "graph" / "composition.json",
            production_dir / "graph" / "validation.json",
        ),
        reason_codes=tuple(item for item in (composition_status, *error_codes) if item),
    )


def _authorization_failed(
    result: Mapping[str, Any],
    run_state: Mapping[str, Any],
    nodes: tuple[Mapping[str, Any], ...],
    inner_status: str | None,
    error: str,
) -> bool:
    if inner_status in ("RUNTIME_NOT_ACCEPTED", "AUTHORIZATION_FAILED"):
        return True
    if inner_status == "PLANNER_NOT_READY":
        return False
    lowered = error.lower()
    session_create = _map(_map(result.get("session")).get("create"))
    if any(marker in lowered for marker in _AUTH_MARKERS) and not session_create.get(
        "accepted"
    ):
        return True
    for node in nodes:
        value = (_text(node.get("failure_reason")) or "").lower()
        if any(marker in value for marker in _AUTH_MARKERS):
            return True
    run_error = (_text(run_state.get("error")) or "").lower()
    return any(marker in run_error for marker in _AUTH_MARKERS)


def _kernel_stage(
    session_created: bool,
    auth_failure: bool,
    result: Mapping[str, Any],
    root: Path,
    production_dir: Path,
) -> StageRecord:
    session = _map(result.get("session"))
    if auth_failure:
        return StageRecord(
            name=StageName.KERNEL,
            status=StageStatus.AUTHORIZATION_FAILED,
            reached=True,
            detail={
                "session_created": session_created,
                "create": dict(_map(session.get("create"))),
                "error": _text(result.get("error")),
            },
            error=_text(result.get("error")) or "Agent-Kernel authorization failed",
            evidence_refs=_refs(root, production_dir / "graph" / "motion_ledger.json"),
            reason_codes=(_text(result.get("status")) or "AUTHORIZATION_FAILED",),
        )
    if session_created:
        create = _map(session.get("create"))
        return StageRecord(
            name=StageName.KERNEL,
            status=StageStatus.SESSION_CREATED,
            reached=True,
            detail={
                "session_created": True,
                "session_id": create.get("output", {}).get("session_id")
                if isinstance(create.get("output"), Mapping)
                else None,
                "context_revision": create.get("context_revision"),
                "capability_id": create.get("capability_id"),
                "session_state": _map(create.get("output")).get("session_state"),
            },
            evidence_refs=_refs(root, production_dir / "graph" / "motion_ledger.json"),
            reason_codes=(_text(result.get("status")) or "SESSION_CREATED",),
        )
    return StageRecord(
        name=StageName.KERNEL, status=StageStatus.NOT_REACHED, reached=False
    )


def _execution_stage(
    result: Mapping[str, Any],
    run_state: Mapping[str, Any],
    nodes: tuple[Mapping[str, Any], ...],
    session_created: bool,
    inner_status: str | None,
    inner_error: str | None,
    root: Path,
    production_dir: Path,
) -> StageRecord:
    run_status = _text(run_state.get("status"))
    if run_status == "EXECUTED":
        status = StageStatus.EXECUTED
    elif run_status == "SAFE_STOP":
        status = StageStatus.SAFE_STOP
    elif run_status in ("FAILED", "BLOCKED", "INVALID_GRAPH", "AWAITING_KERNEL_AUTHORIZATION"):
        status = StageStatus.EXECUTION_FAILED
    elif session_created and inner_status == "FAIL":
        status = StageStatus.EXECUTION_FAILED
    else:
        return StageRecord(
            name=StageName.EXECUTION, status=StageStatus.NOT_REACHED, reached=False
        )
    node_error = next(
        (
            _text(node.get("failure_reason"))
            for node in nodes
            if _text(node.get("failure_reason"))
        ),
        None,
    )
    recovery = _seq(run_state.get("recovery_events"))
    return StageRecord(
        name=StageName.EXECUTION,
        status=status,
        reached=True,
        detail={
            "run_status": run_status,
            "task_outcome": run_state.get("task_outcome"),
            "error": _text(run_state.get("error")),
            "node_count": len(nodes),
            "node_failures": [
                {
                    "node_id": node.get("node_id"),
                    "skill_id": node.get("skill_id"),
                    "failure_reason": node.get("failure_reason"),
                }
                for node in nodes
                if _text(node.get("failure_reason"))
            ],
            "recovery_event_count": len(recovery),
            "session_close": dict(_map(_map(result.get("session")).get("closure"))),
        },
        error=None
        if status in (StageStatus.EXECUTED,)
        else (_text(run_state.get("error")) or node_error or inner_error or run_status),
        evidence_refs=_refs(
            root,
            production_dir / "graph" / "graph_run_state.json",
            production_dir / "graph" / "motion_ledger.json",
            production_dir / "graph_updates.json",
        ),
        reason_codes=tuple(item for item in (run_status,) if item),
    )


def _final_verification_stage(
    final: Mapping[str, Any],
    verifier: Mapping[str, Any],
    root: Path,
    production_dir: Path,
    execution_stage: StageRecord,
    combined_error: str,
) -> StageRecord:
    if verifier:
        passed = verifier.get("verification_passed") is True or _text(
            verifier.get("decision")
        ) == "FINAL_PARKING_VERIFIED"
        failed = tuple(str(item) for item in _seq(verifier.get("failed_checks")))
        return StageRecord(
            name=StageName.FINAL_VERIFICATION,
            status=StageStatus.VERIFIED if passed else StageStatus.VERIFICATION_FAILED,
            reached=True,
            detail={
                "decision": verifier.get("decision"),
                "verification_passed": verifier.get("verification_passed"),
                "failed_checks": list(failed),
                "checks": {
                    "total": len(_map(verifier.get("checks"))),
                    "passed": sum(
                        1 for value in _map(verifier.get("checks")).values() if value is True
                    ),
                },
                "measurement": _verification_measurement(verifier),
                "collision": _collision_summary(verifier),
                "limitations": list(_seq(verifier.get("limitations"))),
            },
            error=None if passed else (inner_join(failed) or "final verification did not pass"),
            evidence_refs=_refs(
                root,
                production_dir / "final" / "final_verification_result.json",
                production_dir / "final" / "collision_evidence.json",
                production_dir / "final" / "artifact_chain.json",
            ),
            reason_codes=tuple(item for item in (_text(verifier.get("decision")),) if item),
        )
    if (
        execution_stage.status != StageStatus.NOT_REACHED
        and "final verification" in combined_error.lower()
    ):
        return StageRecord(
            name=StageName.FINAL_VERIFICATION,
            status=StageStatus.VERIFICATION_FAILED,
            reached=True,
            detail={"decision": final.get("decision"), "verifier_available": False},
            error=combined_error or "final verification result unavailable",
            evidence_refs=_refs(root, production_dir / "final"),
            reason_codes=(_text(final.get("decision")) or "VERIFICATION_FAILED",),
        )
    return StageRecord(
        name=StageName.FINAL_VERIFICATION, status=StageStatus.NOT_REACHED, reached=False
    )


def _completion_stage(
    final: Mapping[str, Any],
    gate: Mapping[str, Any],
    result: Mapping[str, Any],
    root: Path,
    production_dir: Path,
) -> StageRecord:
    if gate:
        completed = (
            gate.get("parking_completed") is True
            and _text(gate.get("decision")) == "PARKING_COMPLETED"
        )
        failed = tuple(str(item) for item in _seq(gate.get("failed_checks")))
        reasons = tuple(str(item) for item in _seq(gate.get("reasons")))
        return StageRecord(
            name=StageName.COMPLETION,
            status=StageStatus.PARKING_COMPLETED if completed else StageStatus.NOT_COMPLETED,
            reached=True,
            detail={
                "decision": gate.get("decision"),
                "parking_completed": gate.get("parking_completed"),
                "failed_checks": list(failed),
                "reasons": list(reasons),
                "gate_version": gate.get("gate_version"),
                "idempotent_replay": gate.get("idempotent_replay"),
            },
            error=None if completed else (inner_join(reasons) or inner_join(failed)),
            evidence_refs=_refs(root, production_dir / "final" / "completion_gate_decision.json"),
            reason_codes=tuple(item for item in (_text(gate.get("decision")),) if item),
        )
    if result.get("parking_completed") is True:
        return StageRecord(
            name=StageName.COMPLETION,
            status=StageStatus.NOT_COMPLETED,
            reached=True,
            detail={
                "decision": None,
                "parking_completed": True,
                "gate_available": False,
            },
            error=(
                "parking_completed was reported without a ParkingCompletionGate "
                "result and is treated as not completed"
            ),
            reason_codes=("MISSING_COMPLETION_GATE",),
        )
    return StageRecord(
        name=StageName.COMPLETION, status=StageStatus.NOT_REACHED, reached=False
    )


# ----------------------------------------------------------------------
# Records
# ----------------------------------------------------------------------


def _motion_record(
    kernel_records: tuple[Mapping[str, Any], ...],
    nodes: tuple[Mapping[str, Any], ...],
    verifier: Mapping[str, Any],
    run_state: Mapping[str, Any],
    session_created: bool,
) -> dict:
    motion_nodes = [
        node for node in nodes if _text(node.get("execution_mode")) == "motion"
    ]
    executed_motion_nodes = [
        node
        for node in motion_nodes
        if _text(node.get("outcome")) in ("OK", "SUCCEEDED")
    ]
    moved_values = [
        float(record["moved_m"])
        for record in kernel_records
        if isinstance(record.get("moved_m"), (int, float))
    ]
    collision = _collision_summary(verifier)
    return {
        "session_created": session_created,
        "authorization_count": len(kernel_records),
        "authorized_request_ids": [
            record.get("request_id") for record in kernel_records if record.get("request_id")
        ],
        "motion_node_count": len(motion_nodes),
        "motion_nodes_executed": [node.get("node_id") for node in executed_motion_nodes],
        "motion_executed": bool(executed_motion_nodes) or any(
            value > 1e-9 for value in moved_values
        ),
        "executed_motion_count": len(executed_motion_nodes),
        "movement_distance_m": (
            round(sum(moved_values), 6) if moved_values else _UNAVAILABLE
        ),
        "collision_count": collision.get("count"),
        "collision_evidence": collision.get("source"),
        "safe_stop": _text(run_state.get("status")) == "SAFE_STOP",
        "safe_stop_reason": _text(run_state.get("error")),
    }


def _model_record(
    result: Mapping[str, Any],
    production_dir: Path,
    wall_duration_s: float,
    experiment_root: Path,
) -> dict:
    task = _map(load_json(production_dir / "live_parking_task.json", default={}))
    binding = _map(result.get("live_binding"))
    planner = _map(result.get("live_planner"))
    token = scan_token_usage(production_dir)
    call_counts = _count_model_calls(production_dir, task, binding, planner)
    skill_duration = _skill_duration_total(production_dir)
    return {
        "wall_duration_s": round(wall_duration_s, 3),
        "task_understanding": {
            "taichu_called": task.get("taichu_called"),
            "model_duration_ms": task.get("model_duration_ms"),
            "understanding_status": task.get("understanding_status"),
            "raw_model_output_available": bool(task.get("raw_model_output")),
        },
        "binding": {
            "evidence_count": binding.get("evidence_count"),
            "identity_observation_count": binding.get("identity_observation_count"),
            "assessment": binding.get("assessment"),
            "active_observation_acquisitions": len(
                _seq(result.get("active_observation_acquisitions"))
            ),
        },
        "planner": {
            "planner_call_count": planner.get("planner_call_count"),
            "status": planner.get("status"),
        },
        "call_counts": call_counts,
        "token_usage": token,
        "planner_duration_ms": _UNAVAILABLE,
        "skill_execution_duration_ms": skill_duration,
        "artifact_refs": _refs(
            experiment_root,
            production_dir / "live_parking_task.json",
            production_dir / "live_planner_result.json",
            production_dir / "target_binding" / "binding.json",
            production_dir / "target_binding" / "recovery.json",
            production_dir / "target_verification" / "result.json",
        ),
        "availability": {
            "token_usage": token["status"],
            "planner_duration_ms": _UNAVAILABLE,
            "skill_execution_duration_ms": (
                _UNAVAILABLE if skill_duration == _UNAVAILABLE else "AVAILABLE"
            ),
        },
    }


def _planning_record(
    stages: Mapping[str, StageRecord],
    result: Mapping[str, Any],
    production_dir: Path,
) -> dict:
    task_stage = stages[StageName.TASK]
    grounding_stage = stages[StageName.GROUNDING]
    planning_stage = stages[StageName.PLANNING]
    joint_plan = _map(load_json(production_dir / "graph" / "joint_plan.json", default={}))
    return {
        "task_understanding": dict(task_stage.detail),
        "grounding": dict(grounding_stage.detail),
        "planner": dict(planning_stage.detail),
        "joint_plan": {
            "status": joint_plan.get("status"),
            "selected": joint_plan.get("selected"),
            "reasons": list(_seq(joint_plan.get("reasons"))),
        }
        if joint_plan
        else None,
        "planner_call_count": planning_stage.detail.get("planner_call_count"),
        "planner_duration_ms": _UNAVAILABLE,
        "infeasible_reasons": list(
            _seq(planning_stage.detail.get("blocking_reasons"))
        )
        if planning_stage.status == StageStatus.INFEASIBLE
        else [],
    }


def _skill_graph_record(result: Mapping[str, Any], stage: StageRecord) -> dict:
    composition = _map(result.get("composition"))
    return {
        "status": stage.status,
        "graph": dict(_map(composition.get("graph"))),
        "selected_skills": dict(_map(composition.get("selected_skills"))),
        "validation": _map(result.get("validation") or result.get("validation_declared_only")),
        "detail": dict(stage.detail),
    }


def _execution_record(
    run_state: Mapping[str, Any],
    nodes: tuple[Mapping[str, Any], ...],
    kernel_records: tuple[Mapping[str, Any], ...],
    session: Mapping[str, Any],
    root: Path,
    production_dir: Path,
) -> dict:
    node_records = []
    total_ms = 0.0
    have_total = False
    for node in nodes:
        duration = _duration_ms(node.get("started_at"), node.get("finished_at"))
        if duration is not None:
            total_ms += duration
            have_total = True
        node_records.append(
            {
                "node_id": node.get("node_id"),
                "skill_id": node.get("skill_id"),
                "execution_mode": node.get("execution_mode"),
                "outcome": node.get("outcome"),
                "failure_reason": node.get("failure_reason"),
                "attempts": node.get("attempts"),
                "duration_ms": duration,
                "inputs_summary": dict(_map(node.get("inputs_summary"))),
                "output_summary": dict(_map(node.get("output_summary"))),
                "state": node.get("state"),
                "note": node.get("note"),
                "recovery_action": node.get("recovery_action"),
                "kernel_authorization_ref": node.get("kernel_authorization_ref")
                or _map(node.get("kernel")).get("request_id"),
                "artifact_refs": [
                    artifact_ref(root, ref)
                    for ref in _seq(node.get("artifact_refs"))
                    if isinstance(ref, str)
                ],
            }
        )
    create_output = _map(_map(session.get("create")).get("output"))
    return {
        "run_status": run_state.get("status"),
        "task_outcome": run_state.get("task_outcome"),
        "error": run_state.get("error"),
        "session_id": run_state.get("session_id") or create_output.get("session_id"),
        "session_close": dict(_map(session.get("closure"))),
        "nodes": node_records,
        "recovery_events": list(_seq(run_state.get("recovery_events"))),
        "kernel_authorizations": [dict(record) for record in kernel_records],
        "skill_execution_duration_ms": round(total_ms, 3) if have_total else _UNAVAILABLE,
        "evidence_refs": _refs(
            root,
            production_dir / "graph" / "graph_run_state.json",
            production_dir / "graph" / "motion_ledger.json",
        ),
    }


def _final_verification_record(
    stage: StageRecord, verifier: Mapping[str, Any], root: Path
) -> dict:
    checks = dict(_map(verifier.get("checks")))
    return {
        "status": stage.status,
        "decision": verifier.get("decision"),
        "verification_passed": verifier.get("verification_passed"),
        "measurement": _verification_measurement(verifier) if verifier else None,
        "collision": _collision_summary(verifier) if verifier else None,
        "checks": {
            "total": len(checks),
            "passed": sum(1 for value in checks.values() if value is True),
            "failed_checks": list(_seq(verifier.get("failed_checks"))),
            "values": checks,
        }
        if verifier
        else None,
        "limitations": list(_seq(verifier.get("limitations"))),
        "detail": dict(stage.detail),
    }


def _completion_record(stage: StageRecord, gate: Mapping[str, Any], root: Path) -> dict:
    return {
        "status": stage.status,
        "decision": gate.get("decision"),
        "parking_completed": gate.get("parking_completed"),
        "failed_checks": list(_seq(gate.get("failed_checks"))),
        "reasons": list(_seq(gate.get("reasons"))),
        "checks": dict(_map(gate.get("checks"))),
        "gate_version": gate.get("gate_version"),
        "idempotent_replay": gate.get("idempotent_replay"),
        "detail": dict(stage.detail),
    }


# ----------------------------------------------------------------------
# Terminal classification
# ----------------------------------------------------------------------


def _terminal(
    *,
    stages: Mapping[str, StageRecord],
    result: Mapping[str, Any],
    result_available: bool,
    inner_status: str | None,
    inner_error: str | None,
    exit_code: int | None,
    timed_out: bool,
    cancelled: bool,
    process_error: str | None,
    timeout_s: float,
) -> tuple[str, dict]:
    completion = stages[StageName.COMPLETION]
    execution = stages[StageName.EXECUTION]
    grounding = stages[StageName.GROUNDING]
    planning = stages[StageName.PLANNING]
    graph = stages[StageName.SKILL_GRAPH]
    kernel = stages[StageName.KERNEL]

    if cancelled:
        terminal = TerminalState.CANCELLED
    elif timed_out:
        terminal = TerminalState.TIMEOUT
    elif process_error is not None or not result_available:
        terminal = TerminalState.PROCESS_ERROR
    elif completion.status == StageStatus.PARKING_COMPLETED:
        terminal = TerminalState.COMPLETED
    elif execution.status == StageStatus.SAFE_STOP:
        terminal = TerminalState.SAFE_STOP
    elif _external_failure(stages, result, inner_error):
        terminal = TerminalState.EXTERNAL_UNAVAILABLE
    elif grounding.status in (StageStatus.NOT_READY, StageStatus.CONFLICT):
        terminal = TerminalState.BLOCKED
    elif planning.status == StageStatus.INFEASIBLE:
        terminal = TerminalState.BLOCKED
    elif _composition_blocked(result):
        terminal = TerminalState.BLOCKED
    elif any(
        stage.status in _FAILURE_STATUSES
        for stage in (kernel, graph, execution, stages[StageName.FINAL_VERIFICATION])
    ) or inner_status == "FAIL":
        terminal = TerminalState.FAILED
    elif completion.status == StageStatus.NOT_COMPLETED:
        terminal = TerminalState.NOT_COMPLETED
    elif inner_status == "NOT_RUN":
        terminal = TerminalState.NOT_RUN
    elif inner_status == "COMPOSED_ONLY":
        terminal = TerminalState.NOT_COMPLETED
    else:
        terminal = TerminalState.FAILED

    termination_stage = _termination_stage(stages, terminal)
    if terminal == TerminalState.COMPLETED:
        reason = None
    elif cancelled:
        reason = "cancelled by the experiment operator"
    elif timed_out:
        reason = f"experiment wall-clock timeout after {timeout_s} s"
    elif process_error is not None:
        reason = process_error
    elif termination_stage in stages and stages[termination_stage].error:
        reason = stages[termination_stage].error
    else:
        reason = inner_error or next(
            (
                stages[name].error
                for name in STAGE_ORDER
                if stages[name].status in _FAILURE_STATUSES and stages[name].error
            ),
            None,
        )
    return terminal, {
        "stage": termination_stage,
        "reason": reason,
        "code": process_error or inner_status or terminal,
        "inner_status": inner_status,
        "exit_code": exit_code,
        "timed_out": timed_out,
        "timeout_s": timeout_s if timed_out else None,
        "cancelled": cancelled,
    }


def _termination_stage(stages: Mapping[str, StageRecord], terminal: str) -> str | None:
    if terminal == TerminalState.COMPLETED:
        return StageName.COMPLETION
    if terminal == TerminalState.SAFE_STOP:
        return StageName.EXECUTION
    if terminal == TerminalState.BLOCKED:
        for name in STAGE_ORDER:
            if stages[name].status in (
                StageStatus.NOT_READY,
                StageStatus.CONFLICT,
                StageStatus.INFEASIBLE,
                StageStatus.GENERATION_FAILED,
            ):
                return name
    if terminal in (TerminalState.FAILED, TerminalState.EXTERNAL_UNAVAILABLE):
        for name in STAGE_ORDER:
            if stages[name].status in _FAILURE_STATUSES:
                return name
    if terminal == TerminalState.NOT_COMPLETED:
        return StageName.COMPLETION
    reached = [name for name in STAGE_ORDER if stages[name].reached]
    return reached[-1] if reached else None


def _composition_blocked(result: Mapping[str, Any]) -> bool:
    composition = _map(result.get("composition"))
    return _text(composition.get("status")) in ("INFEASIBLE", "PENDING_EVIDENCE", "NO_CANDIDATE_SKILL")


def _external_failure(
    stages: Mapping[str, StageRecord], result: Mapping[str, Any], error: str | None
) -> bool:
    lowered = (error or "").lower()
    texts = [lowered]
    binding = _map(result.get("live_binding"))
    if _text(binding.get("reason")):
        texts.append(str(binding["reason"]).lower())
    for item in _seq(_map(result.get("live_grounding")).get("blocking_reasons")):
        texts.append(str(item).lower())
    if any(marker in text for text in texts for marker in _EXTERNAL_MARKERS):
        return True
    task_detail = stages[StageName.TASK].detail
    if _text(task_detail.get("understanding_status")) == "MODEL_CALL_FAILED":
        return True
    grounding_codes = stages[StageName.GROUNDING].reason_codes
    return any("MODEL_CALL_FAILED" in code for code in grounding_codes)


# ----------------------------------------------------------------------
# Measurement / token helpers
# ----------------------------------------------------------------------


def _verification_measurement(verifier: Mapping[str, Any]) -> dict:
    measurement = _map(verifier.get("measurement"))
    keys = (
        "distance_to_center_m",
        "longitudinal_error_m",
        "lateral_error_m",
        "heading_error_deg",
        "boundary_clearance_m",
        "bbox_center_boundary_clearance_m",
        "obstacle_clearance_m",
        "speed_mps",
        "x",
        "y",
        "yaw_deg",
        "footprint_inside_bay",
        "bbox_center_footprint_inside_bay",
    )
    return {key: measurement.get(key, _UNAVAILABLE) for key in keys}


def _collision_summary(verifier: Mapping[str, Any]) -> dict:
    collision = _map(verifier.get("collision"))
    if not collision:
        return {"count": None, "source": _UNAVAILABLE}
    task_count = collision.get("task_event_count")
    verification_count = collision.get("verification_event_count")
    if isinstance(task_count, int) and isinstance(verification_count, int):
        count = task_count + verification_count
    else:
        count = None
    return {
        "count": count,
        "task_event_count": task_count,
        "verification_event_count": verification_count,
        "sensor_available": collision.get("sensor_available"),
        "evidence_gap": collision.get("evidence_gap"),
        "source": "FinalParkingVerifier.collision",
    }


def _skill_duration_total(production_dir: Path) -> float | str:
    payload = load_json(production_dir / "graph" / "graph_run_state.json", default=None)
    nodes = _node_records(_map(payload).get("nodes")) if isinstance(payload, Mapping) else ()
    durations = [
        _duration_ms(node.get("started_at"), node.get("finished_at")) for node in nodes
    ]
    values = [value for value in durations if value is not None]
    return round(sum(values), 3) if values else _UNAVAILABLE


def _count_model_calls(
    production_dir: Path,
    task: Mapping[str, Any],
    binding: Mapping[str, Any],
    planner: Mapping[str, Any],
) -> dict:
    task_calls = 1 if task.get("taichu_called") is True else 0
    binding_calls = 0
    binding_dir = production_dir / "target_binding"
    if binding_dir.is_dir():
        for path in sorted(binding_dir.rglob("*.json")):
            if "active_observation" in path.parts:
                continue
            if not (path.name.startswith("round_") or path.name.startswith("recovery_")):
                continue
            payload = load_json(path, default=None)
            if isinstance(payload, Mapping) and _text(payload.get("model_text")):
                binding_calls += 1
    active_calls = 0
    acquisitions = _map(
        load_json(binding_dir / "active_observation" / "acquisitions.json", default={})
    )
    for item in _seq(acquisitions.get("acquisitions")):
        capture = _map(_map(item).get("capture"))
        if _text(capture.get("model_text")) or _text(_map(item).get("status")) == "ACQUIRED":
            active_calls += 1
    verification_calls = 0
    verification = load_json(production_dir / "target_verification" / "result.json", default=None)
    if isinstance(verification, Mapping):
        verification_calls = _count_true(verification, "model_called")
    planner_calls = planner.get("planner_call_count")
    if not isinstance(planner_calls, int):
        planner_calls = None
    known = [task_calls, binding_calls, active_calls, verification_calls]
    total = sum(known) + (planner_calls or 0)
    return {
        "task_understanding": task_calls,
        "binding_views": binding_calls,
        "active_observation_views": active_calls,
        "target_verification_requests": verification_calls,
        "planner": planner_calls,
        "observed_total": total,
        "counting_method": (
            "task taichu_called + target_binding round/recovery model_text + "
            "active acquisitions + target_verification model_called + live planner "
            "planner_call_count; post-approach/replan calls are not double-counted"
        ),
        "binding_evidence_count": binding.get("evidence_count"),
    }


def _count_true(node: Any, key: str) -> int:
    if isinstance(node, Mapping):
        own = 1 if node.get(key) is True else 0
        return own + sum(_count_true(value, key) for value in node.values())
    if isinstance(node, (list, tuple)):
        return sum(_count_true(value, key) for value in node)
    return 0


def scan_token_usage(production_dir: Path) -> dict:
    """Collect usage payloads that the model clients actually recorded.

    Identical usage payloads are counted once (the same response can be echoed
    in a result and its nested server response). No value is estimated.
    """

    if not Path(production_dir).is_dir():
        return {
            "status": "UNAVAILABLE",
            "prompt_tokens": _UNAVAILABLE,
            "completion_tokens": _UNAVAILABLE,
            "total_tokens": _UNAVAILABLE,
            "usage_records": 0,
            "files_scanned": 0,
            "files_skipped_over_64mb": 0,
            "deduplication": "no production directory",
        }
    seen: set[tuple[int | None, int | None, int | None]] = set()
    prompt = 0
    completion = 0
    total = 0
    files_scanned = 0
    files_skipped = 0
    found = 0
    for path in sorted(Path(production_dir).rglob("*.json")):
        try:
            if path.stat().st_size > 64 * 1024 * 1024:
                files_skipped += 1
                continue
            payload = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        files_scanned += 1
        for usage in _iter_usage(payload):
            key = (
                usage.get("prompt_tokens") if isinstance(usage.get("prompt_tokens"), int) else None,
                usage.get("completion_tokens")
                if isinstance(usage.get("completion_tokens"), int)
                else None,
                usage.get("total_tokens") if isinstance(usage.get("total_tokens"), int) else None,
            )
            if key in seen or key == (None, None, None):
                continue
            seen.add(key)
            found += 1
            prompt += key[0] or 0
            completion += key[1] or 0
            total += key[2] or ((key[0] or 0) + (key[1] or 0))
    return {
        "status": "AVAILABLE" if found else "UNAVAILABLE",
        "prompt_tokens": prompt if found else _UNAVAILABLE,
        "completion_tokens": completion if found else _UNAVAILABLE,
        "total_tokens": total if found else _UNAVAILABLE,
        "usage_records": found,
        "files_scanned": files_scanned,
        "files_skipped_over_64mb": files_skipped,
        "deduplication": "identical usage payloads counted once",
    }


def _iter_usage(node: Any, *, owned: bool = False) -> Iterable[Mapping[str, Any]]:
    if isinstance(node, Mapping):
        usage = node.get("usage")
        next_owned = owned
        if isinstance(usage, Mapping) and not owned:
            yield usage
            next_owned = True
        for value in node.values():
            yield from _iter_usage(value, owned=next_owned)
    elif isinstance(node, (list, tuple)):
        for value in node:
            yield from _iter_usage(value, owned=owned)


def _limitations(
    *,
    stages: Mapping[str, StageRecord],
    result: Mapping[str, Any],
    result_available: bool,
    final: Mapping[str, Any],
    verifier: Mapping[str, Any],
    gate: Mapping[str, Any],
    model: Mapping[str, Any],
    motion: Mapping[str, Any],
    timed_out: bool,
    cancelled: bool,
    process_error: str | None,
) -> tuple[str, ...]:
    items: list[str] = []
    if not result_available:
        items.append(
            "the production entry left no result.json; stage details after the "
            "failure are unavailable"
        )
    if timed_out:
        items.append(
            "the experiment was stopped by its wall-clock timeout; the production "
            "entry may not have finished its own cleanup"
        )
    if cancelled:
        items.append("the experiment was cancelled; partial artifacts are retained")
    if process_error:
        items.append(f"wrapper-side process error: {process_error}")
    if result.get("parking_completed") is True and not gate:
        items.append(
            "a parking_completed flag without ParkingCompletionGate evidence is "
            "recorded as NOT_COMPLETED"
        )
    if motion.get("collision_count") is None:
        items.append(
            "collision count is unavailable because no verifier collision evidence "
            "was produced"
        )
    if model.get("token_usage", {}).get("status") != "AVAILABLE":
        items.append("model token usage is unavailable in the recorded artifacts")
    if model.get("planner_duration_ms") == _UNAVAILABLE:
        items.append("planner duration is not recorded by the current production entry")
    if stages[StageName.COMPLETION].status == StageStatus.NOT_REACHED and result_available:
        items.append("the completion stage was never reached")
    return tuple(items)


# ----------------------------------------------------------------------
# Small helpers
# ----------------------------------------------------------------------


def _map(value: Any) -> Mapping[str, Any]:
    return value if isinstance(value, Mapping) else {}


def _seq(value: Any) -> tuple[Any, ...]:
    if isinstance(value, (list, tuple)):
        return tuple(value)
    return ()


def _node_records(value: Any) -> tuple[Mapping[str, Any], ...]:
    if isinstance(value, Mapping):
        return tuple(item for item in value.values() if isinstance(item, Mapping))
    if isinstance(value, (list, tuple)):
        return tuple(item for item in value if isinstance(item, Mapping))
    return ()


def _text(value: Any) -> str | None:
    if isinstance(value, str) and value.strip():
        return value.strip()
    return None


def _mentions_infeasible(*values: Any) -> bool:
    for value in values:
        if isinstance(value, str) and "INFEASIBLE" in value.upper():
            return True
        if isinstance(value, (list, tuple)) and any(
            isinstance(item, str) and "INFEASIBLE" in item.upper() for item in value
        ):
            return True
    return False


def inner_join(values: Iterable[str]) -> str:
    return "; ".join(item for item in values if item)


def _refs(root: Path, *paths: Path) -> tuple[str, ...]:
    refs: list[str] = []
    for path in paths:
        if path.is_file():
            refs.append(artifact_ref(root, path))
    return tuple(refs)


def _duration_ms(started: Any, finished: Any) -> float | None:
    start = _parse_time(started)
    end = _parse_time(finished)
    if start is None or end is None or end < start:
        return None
    return round((end - start).total_seconds() * 1000.0, 3)


def _parse_time(value: Any) -> datetime | None:
    if not isinstance(value, str) or not value:
        return None
    try:
        return datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError:
        return None