#!/usr/bin/env python3
"""M1-VLN-AVP-CAP-08C-02: full live Session-centric parking.

One Agent-Kernel Session owns the whole task. The driver runs, in this process
and on the same Session:

    real Taichu task understanding
      -> live target binding (real CARLA image + real Taichu)
      -> live approach navigation (real Taichu planning + Kernel execution)
      -> live target verification (two real Taichu views)
      -> live alignment (real Kernel execution)
      -> live Entry / Pose Refinement / Final Verification / Completion Gate

Parking-domain progress is written into the Session Context under
``domain.parking`` via planner/execution domains and
``session.context.update``. There is no separate task lifecycle.
"""

from __future__ import annotations

import argparse
import atexit
import json
import math
import os
import subprocess
import sys
import threading
import time
import traceback
from dataclasses import replace
from datetime import datetime, timezone
from types import SimpleNamespace
from pathlib import Path
from typing import Mapping, Optional, Sequence, cast

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import carla  # noqa: E402

import carla_cap07b03_align as align03  # noqa: E402
import carla_cap07b04_entry as entry04  # noqa: E402
import carla_cap07b05_refine as refine05  # noqa: E402
import carla_cap07b06_final_verify as final06  # noqa: E402
import carla_cap08b01_planner_navigation as bridge_runner  # noqa: E402
import carla_cap08c01_session_parking as session01  # noqa: E402
import carla_parking_nav as nav01b  # noqa: E402
import carla_vln_bind_target as binder  # noqa: E402
import carla_vln_navigate as nav01e  # noqa: E402
from vln.carla import steering_response_analysis  # noqa: E402
from vln.carla import calibration_start_pose as cal_start  # noqa: E402
from vln.carla import steering_calibration as steering_cal  # noqa: E402
from vln.carla.entry_maneuvers import (  # noqa: E402
    qualify_production_entry_route,
)
from vln.carla.entry_reachability import (  # noqa: E402
    DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
    EVIDENCE_MODE_LIVE,
    closed_loop_evidence_from_analysis,
    evaluate_steering_evidence_validity,
)
from vln.carla.entry_scene import ENTRY_ROUTE_SELECTORS  # noqa: E402
from vln.carla.kernel_bridge import CarlaExecutionBridge  # noqa: E402
from vln.carla.mid_obstacle import mid_obstacle_argv  # noqa: E402
from vln.carla.binding_preflight import (  # noqa: E402
    PREFLIGHT_PASS,
    BindingPreflightResult,
    preflight_binding_views,
)
from vln.carla.parking_entities import EgoPose2D  # noqa: E402
from vln.carla.target_view_selection import CameraCandidate  # noqa: E402
from vln.carla.approach_feasibility import (  # noqa: E402
    APPROACH_AREA_RADIUS_M,
    ApproachEndpoint,
    ApproachEndpointPlan,
    ApproachPlanStatus,
    endpoint_from_pose,
    evaluate_approach_endpoint,
    forced_approach_plan_metadata,
    plan_approach_endpoint,
    resolve_approach_terminal_reference,
)
from vln.carla.continuous_parking import (  # noqa: E402
    plan_continuous_parking,
)
from vln.carla.joint_execution import (  # noqa: E402
    approach_stop_pose,
    load_joint_connector_plan,
)
from vln.carla.terminal_approach import (  # noqa: E402
    joint_terminal_offset_for_length,
    joint_terminal_stage_required,
)
from vln.carla.alignment_reachability import (  # noqa: E402
    MAX_LATERAL_WORSENING_M,
    alignment_region_margin_for_terminal,
)
from vln.carla.target_profiles import (  # noqa: E402
    require_target_profile,
)
from vln.carla.dynamic_target_bridge import (  # noqa: E402
    BridgeRejected,
    bridge_discovery_target,
    joint_plan_identity_matches,
    register_bridged_target,
)
from vln.carla.approach_endpoint_execution import (  # noqa: E402
    APPROACH_TERMINAL_HEADING_TOLERANCE_DEG,
    APPROACH_TERMINAL_POSITION_TOLERANCE_M,
    ApproachExecutionTarget,
    TerminalFailureCode,
    classify_terminal_failure,
    terminal_pose_errors,
    terminal_pose_reached,
)
from vln.carla.parking_scenarios import ParkingScenario  # noqa: E402
from vln.skills.task_continuation import (  # noqa: E402
    TaskContinuationController,
    TaskContinuationState,
    TaskDeferredError,
    TaskRecoveryBudget,
    extract_safety_facts,
)
from vln.skills.task_run_state import (  # noqa: E402
    TaskRunStateError,
    append_state_transition,
    build_task_run_state,
    load_task_run_state,
    resume_eligibility,
    save_task_run_state,
)
from vln.carla.target_approach import approach_node_for_slot  # noqa: E402
from vln.carla.target_staging import (  # noqa: E402
    StagingEndpointError,
    plan_staging_endpoint,
)
from vln.carla.underground_carpark_parking import (  # noqa: E402
    underground_carpark_parking_graph,
)
from vln.carla.parking_verdict import (  # noqa: E402
    BAY03_POLYGON,
    BAY11_POLYGON,
    PARKING_FOOTPRINT,
)
from vln.carla.parking_geometry import (  # noqa: E402
    footprint_polygon_clearance,
)
from vln.carla.route_arbitration import (  # noqa: E402
    ApproachContinuationMode,
)
from vln.carla.session import cleanup_session, leftover_actors  # noqa: E402
from vln.carla.authorization import (  # noqa: E402
    authorization_config_environment,
    resolve_local_authorization_config,
)
from vln.carla.experiment_integration import (  # noqa: E402
    ExperimentIntegrationError,
    select_experiment_host,
    validate_experiment_lifecycle,
)
from vln.carla.steering_experiment import load_spec  # noqa: E402
from vln.carla.operator_abort import (  # noqa: E402
    OperatorAbortChannel,
    OperatorInputListener,
    read_operator_abort,
)
from vln.client import HostClient  # noqa: E402
from vln.memory import (  # noqa: E402
    AgentKernelMemoryClient,
    ParkingSceneQuery,
    retrieve_and_inject_experience,
)
from vln.nav.binding_recovery import (  # noqa: E402
    RECOVERY_OCCUPIED,
    RECOVERY_VACANT,
    assess_target_occupancy,
    assessment_diagnostics,
    build_recovery_binding,
)
from vln.nav.binding_runtime import (  # noqa: E402
    BindingRuntimeError,
    load_binding_artifact_document,
    validate_prebound_binding,
)
from vln.nav.parking_request import ParkingInstruction  # noqa: E402
from vln.nav.target_binding import (  # noqa: E402
    CandidateObservation,
    assert_binding_matches_target,
)
from vln.observability.trace import (  # noqa: E402
    TraceRecorder,
    configure_recorder,
    span,
)
from vln.session_closure import close_kernel_session, determine_session_close_reason  # noqa: E402
from vln.runtime_mode import (  # noqa: E402
    DeploymentAuthorizationRequired,
    RunMode,
    RunModeError,
    require_production_authorization,
    runtime_policy_for_mode,
    verify_signer_capable_host,
)
from vln.parking.autonomous import (  # noqa: E402
    authorize_entry,
    approach_state_from_result,
    post_alignment_reobservation_reasons,
    reobservation_frame_evidence,
)
from vln.parking.entry_recovery import (  # noqa: E402
    defer_post_approach_feasibility,
)
from vln.parking.entry_restaging import (  # noqa: E402
    ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG,
    ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
    ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
    ENTRY_RESTAGING_TASK_ID,
    ENTRY_STAGING_SEARCH_MAX_POSES,
    merge_transaction_files,
    restaging_eligibility,
    restaging_failure_class,
)
from vln.carla.wp2_live_integration import (  # noqa: E402
    WP2_ENTRY_FAILURE_RECOVERY_SCHEMA,
    WP2_RECOVERY_DEFAULT_TIME_BUDGET_S,
    restaging_offsets_to_world_pose,
    run_wp2_entry_failure_recovery,
    world_pose_to_restaging_offsets,
)
from vln.parking.goal_understanding import (  # noqa: E402
    SOURCE_DETERMINISTIC,
    GoalUnderstandingResult,
    ParkingGoal,
    binding_instruction_for_goal,
    goal_from_parking_instruction,
    resolve_goal_understanding,
    taichu_goal_result,
)
from vln.parking.session_decision import (  # noqa: E402
    TaskUnderstandingAction,
    evaluate_task_understanding,
    parse_task_understanding,
    build_task_understanding_prompt,
)
from vln.vlm.host_planner_client import (  # noqa: E402
    HostPlannerError,
    HostPlannerModelClient,
)
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402

TASK_ID = "cap08c-02"

# R10-IMPLEMENT-01: bounded task-level recovery budget shared across
# resumes. Exceeding it keeps the deferred state for external handling;
# it never fabricates completion and never triggers vehicle motion.
TASK_RECOVERY_MAX_CYCLES = 3
INSTRUCTION = "请将车辆停入左侧靠近出口的空闲车位"
OUTPUT = REPO_ROOT / "docs/evidence/vln-avp-cap-08c-02"
KERNEL_HOST = Path(
    "/home/gaosong/workspace/Agentic_Program/cap18-03-08-43-r3a-build/kernel_host"
)
GEOMETRY_PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"
BINDING_SPAWN = (-5.1, -9.9, 6.7, -75.0)
STOP_SPEED_MPS = 0.25


class _StagingApproachPlan:
    """Plan-shaped wrapper around a declared per-target staging endpoint."""

    def __init__(self, endpoint, *, metadata: dict, reason: str) -> None:
        self.status = "selected"
        self.selected = SimpleNamespace(endpoint=endpoint)
        self.reason = reason
        self._metadata = metadata

    def to_metadata(self) -> dict:
        return dict(self._metadata)


class _RefusedStagingPlan:
    def __init__(self, *, metadata: dict, reason: str) -> None:
        self.status = "no_feasible_endpoint"
        self.selected = None
        self.reason = reason
        self._metadata = metadata

    def to_metadata(self) -> dict:
        return dict(self._metadata)


class _ValidationApproachPlan:
    """Validation-only wrapper forcing one terminal endpoint.

    The pre-Approach feasibility planner is bypassed for this endpoint, but
    the emitted metadata keeps the real Entry verdict (``ok`` and
    ``forced_infeasible``) so a forced endpoint can never be read as a
    feasible plan. Post-Approach Entry audit, Alignment recovery, Kernel
    authorization and every Execution/Completion gate remain unchanged.
    """

    def __init__(self, endpoint, evaluation) -> None:
        self.status = ApproachPlanStatus.SELECTED
        self.selected = SimpleNamespace(endpoint=endpoint)
        self.reason = "validation-only forced approach endpoint"
        self._metadata = forced_approach_plan_metadata(
            evaluation,
            reason=(
                "validation-only forced endpoint; the post-Approach Entry "
                "audit is the authority and Alignment recovery must establish "
                "feasibility before Entry"
            ),
        )

    def to_metadata(self) -> dict:
        return dict(self._metadata)

class _JointApproachPlan:
    """Plan-shaped wrapper around one evaluated JointCandidate connector.

    The JointCandidate already selected the staging endpoint and evaluated
    the exact connector through the production executor. This wrapper only
    exposes that selected endpoint to the existing Approach/Alignment
    bookkeeping; it never re-plans or substitutes another endpoint.
    """

    def __init__(self, joint_plan, endpoint, *, metadata: dict) -> None:
        self.status = ApproachPlanStatus.SELECTED
        self.selected = SimpleNamespace(endpoint=endpoint)
        self.reason = "evaluated joint candidate connector"
        self._metadata = metadata

    def to_metadata(self) -> dict:
        return dict(self._metadata)


DEFAULT_SCENARIO = ParkingScenario(
    scenario_id="cap08c02_reference_w6",
    start_node="w6",
    start_previous_node="w5",
    start_yaw_deg=-75.0,
    spawn={
        "x": BINDING_SPAWN[0],
        "y": BINDING_SPAWN[1],
        "z": BINDING_SPAWN[2],
        "yaw_deg": BINDING_SPAWN[3],
    },
    target_bay="bay03",
    target_slot_node="park_slot",
    parked_obstacle_bay="bay11",
    instruction=INSTRUCTION,
    expected_navigable_approach=("w6", "w7", "w8", "park_entry", "park_slot"),
    success_conditions=(
        "PARKING_COMPLETED",
        "FinalParkingVerifier 30/30",
        "zero collisions",
        "Kernel-authorized motion only",
        "leftover_vln_actors=0",
    ),
    description="CAP-08C-02 reference scene",
)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


class _StopAfterVerification(Exception):
    """Internal control flow: verification passed; do not run later stages."""


class _StopAfterCalibration(Exception):
    """Internal control flow: verified CALIBRATION_COMPLETE terminal."""


class _StopAfterAlignment(Exception):
    """Internal control flow: Alignment completed; stop before Entry."""


# R10-IMPLEMENT-01: restaging record failure_class -> task failure class.
_RESTAGING_FAILURE_CLASS_MAP = {
    "STAGING": "LOCAL_MOTION",
    "ALIGNMENT": "LOCAL_MOTION",
    "EVIDENCE": "EVIDENCE",
    "REOBSERVATION": "EVIDENCE",
    "ENTRY_PLANNING": "PLANNING",
    "AUTHORIZATION": "AUTHORIZATION",
    "HARD_SAFETY": "HARD_SAFETY",
}


def _extract_failed_candidates(*payloads) -> list[dict]:
    """Collect failed planner candidate records from stage payloads.

    Recognizes ``plan_candidates`` / ``candidates`` keys anywhere in the
    (possibly nested) payload so the task-level candidate ledger records
    the candidates that actually failed, with their rejection reasons.
    Purely defensive: returns whatever structured candidate records exist.
    """
    collected: list[dict] = []
    seen: set[int] = set()

    def _walk(node) -> None:
        if isinstance(node, dict):
            for key in ("plan_candidates", "candidates"):
                value = node.get(key)
                if isinstance(value, list):
                    for item in value:
                        if not isinstance(item, dict) or id(item) in seen:
                            continue
                        if (
                            item.get("candidate_id")
                            or item.get("id")
                            or item.get("joint_candidate_id")
                        ):
                            seen.add(id(item))
                            collected.append(item)
            for value in node.values():
                if isinstance(value, (dict, list)):
                    _walk(value)
        elif isinstance(node, list):
            for item in node:
                _walk(item)

    for payload in payloads:
        _walk(payload)
    return collected[:16]


def _entry_failure_stage_payloads(
    entry_restaging,
    run_state_entry,
    entry_result,
    *,
    entry_executed: bool,
) -> tuple:
    """Stage payloads for the Entry-failure task-continuation boundary.

    R10-IMPLEMENT-03: the ORIGINAL ``result["entry_result"]`` is passed as
    an independent safety-classification payload. The restaging record's
    ``source_entry`` whitelist and ``run_state["entry"]`` are kept for
    their own consumers, but safety classification must not depend on
    either: the original Entry result carries ``rounds[].kernel`` (real
    Kernel request/execution failures) and ``final_verification`` (the
    verifier verdict) that no whitelist reproduces.

    Fail-closed guard: when the Entry stage already executed and failed,
    a missing original result means its safety facts cannot be classified
    — that is an explicit internal-integrity error, never a silent
    fallback into a recoverable class.
    """
    if entry_executed and entry_result is None:
        raise ValueError(
            "entry safety payload missing: the Entry stage executed and "
            "failed but its original result is unavailable; safety "
            "classification cannot proceed (fail-closed)"
        )
    payloads = [entry_restaging]
    if run_state_entry:
        payloads.append(run_state_entry)
    if entry_result is not None:
        payloads.append(entry_result)
    return tuple(payloads)


def _close_kernel_session(
    host_client,
    session_id: str,
    task_id: str,
    close_reason: str,
    run_state: dict,
) -> dict:
    """Close a Kernel session idempotently and record structured evidence.

    Wrapper around close_kernel_session that passes session01._session_control.
    """

    return close_kernel_session(
        host_client,
        session01._session_control,
        session_id,
        task_id,
        close_reason,
        run_state,
    )


def _state(session, ego) -> dict:
    return entry04._state(session, ego)


def _bridge_unresolved_reason(bridge) -> str | None:
    if bridge is None:
        return None
    getter = getattr(bridge, "unresolved_execution_reason", None)
    if not callable(getter):
        return None
    try:
        return getter()
    except Exception as error:  # noqa: BLE001 - fail closed
        return (
            f"unresolved_state_query_failed:{type(error).__name__}: {error}"
        )


def _load_obstacles(path: Path) -> tuple[tuple[float, float], ...]:
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
        return tuple(
            (float(point[0]), float(point[1]))
            for point in payload["obstacle_points"]
        )
    except (OSError, ValueError, KeyError, TypeError):
        return ()


def _parse_validation_endpoint(value: str) -> tuple[float, float, float]:
    parts = [part.strip() for part in str(value).split(",")]
    if len(parts) != 3:
        raise SystemExit(
            "--validation-approach-endpoint must be 'x,y,yaw_deg'"
        )
    try:
        x, y, yaw_deg = (float(part) for part in parts)
    except ValueError as error:
        raise SystemExit(
            "--validation-approach-endpoint values must be numbers"
        ) from error
    if not all(math.isfinite(item) for item in (x, y, yaw_deg)):
        raise SystemExit(
            "--validation-approach-endpoint values must be finite"
        )
    return x, y, yaw_deg


def _compare_selected_endpoint(
    approach_plan,
    final_state: dict,
    *,
    position_tolerance_m: float = APPROACH_TERMINAL_POSITION_TOLERANCE_M,
    heading_tolerance_deg: float = APPROACH_TERMINAL_HEADING_TOLERANCE_DEG,
) -> dict:
    """Compare the real CARLA stop with the endpoint the planner selected."""

    selected = approach_plan.selected.endpoint
    target = ApproachExecutionTarget(
        endpoint_id=selected.endpoint_id,
        x=selected.x,
        y=selected.y,
        yaw_rad=selected.yaw_rad,
        source=selected.source,
    )
    errors = terminal_pose_errors(
        final_state["x"],
        final_state["y"],
        math.radians(final_state["yaw"]),
        target,
    )
    reached = terminal_pose_reached(
        errors,
        position_tolerance_m=float(position_tolerance_m),
        heading_tolerance_deg=float(heading_tolerance_deg),
    )
    code = (
        None
        if reached
        else classify_terminal_failure(
            errors,
            position_tolerance_m=float(position_tolerance_m),
            heading_tolerance_deg=float(heading_tolerance_deg),
        )
    )
    return {
        "selected_endpoint": target.to_metadata(),
        "commanded_goal": {
            "x": target.x,
            "y": target.y,
            "yaw_rad": target.yaw_rad,
            "yaw_deg": round(math.degrees(target.yaw_rad), 4),
        },
        "actual_pose": {
            "x": round(float(final_state["x"]), 4),
            "y": round(float(final_state["y"]), 4),
            "yaw_deg": round(float(final_state["yaw"]), 4),
            "speed_mps": round(float(final_state.get("speed", 0.0)), 4),
        },
        "terminal_tolerances": {
            "position_m": APPROACH_TERMINAL_POSITION_TOLERANCE_M,
            "heading_deg": APPROACH_TERMINAL_HEADING_TOLERANCE_DEG,
        },
        "errors": errors,
        "terminal_pose_reached": reached,
        "terminal_failure_code": code,
    }


def _session_get(host_client, session_id: str, request_id: str) -> dict:
    response = session01._session_control(
        host_client,
        "session.get",
        {"session_id": session_id},
        request_id,
        session_id=session_id,
    )
    context_revision = response.get("context_revision")
    if isinstance(context_revision, int):
        entry04.CONTEXT_REVISION = context_revision
    return response


def _connection_snapshot(session, ego, label: str) -> dict:
    state = _state(session, ego)
    return {
        "label": label,
        "frame": state.get("frame"),
        "x": state.get("x"),
        "y": state.get("y"),
        "yaw_deg": state.get("yaw_deg"),
        "speed": state.get("speed"),
        "utc": _utc_now(),
    }


def _constraints_text_for_goal(goal: ParkingGoal) -> str:
    return (
        f"target_selection={goal.target_selection}; "
        f"target_bay_id={goal.target_bay_id or 'none'}; "
        f"occupancy={goal.occupancy}; side={goal.side}; "
        f"landmark={goal.landmark or 'none'}"
    )


def _fast_path_enabled_for_memory(expected_ids) -> bool:
    """A Memory experiment validates the first Taichu prompt, not the fast path."""

    return not bool(tuple(expected_ids or ()))


def _expected_injected_ids(memory_enabled: bool, injection) -> tuple:
    """Only ids that were ACTUALLY injected may drive the fast-path decision
    and the first-prompt check. Retrieval candidates alone are diagnostics,
    never an injection claim (CAP-LEARN-05-WP1-R1)."""

    if memory_enabled and injection is not None and injection.injected:
        return tuple(injection.experience_ids or ())
    return ()


def _apply_memory_stage_result(
    args,
    *,
    retrieval,
    injection,
    result: dict,
    run_state: dict,
    memory_record: dict,
    state: dict,
) -> bool:
    """Apply the parking main line's policy to one memory stage outcome.

    A run started with ``--memory-strict-experiment`` IS a memory
    validation experiment and keeps the original semantics: a failed
    retrieval/injection marks ``INVALID_EXPERIMENT_SETUP`` and stops the
    run (RuntimeError).

    Any other run is an ordinary parking task: memory is an optional
    historical-experience reference, never execution eligibility
    (CAP-LEARN-05-WP1-R1). A failure is recorded on the memory record
    alone — no execution status is touched, no historical experience is
    fabricated, the context revision stays unchanged — and the main line
    continues without experience.
    """

    failed = retrieval.status != "matched" or not injection.injected
    if failed and getattr(args, "memory_strict_experiment", False):
        result["experiment_status"] = "INVALID_EXPERIMENT_SETUP"
        run_state["failure"] = (
            "INVALID_EXPERIMENT_SETUP: memory retrieval/injection did "
            f"not produce a matched experience "
            f"(status={retrieval.status}, error={injection.error})"
        )
        raise RuntimeError(run_state["failure"])
    if failed:
        memory_record["degraded_reason"] = (
            f"retrieval_status={retrieval.status}"
            + (
                f"; injection_error={injection.error}"
                if injection.error
                else ""
            )
        )
        return True
    entry04.CONTEXT_REVISION = injection.context_revision_after
    if result.get("experiment") is not None:
        result["experiment"]["context_revision"] = entry04.CONTEXT_REVISION
    if isinstance(injection.historical_experience, dict):
        state["historical_experience"] = injection.historical_experience
    return True


def _apply_first_prompt_experience_check(
    args,
    *,
    contains: bool,
    result: dict,
    run_state: dict,
) -> None:
    """Escalate a failed first-prompt experience check only for a strict
    memory validation experiment. An ordinary parking task records the
    outcome (already stored on the memory record) and continues."""

    if contains or not getattr(args, "memory_strict_experiment", False):
        return
    result["experiment_status"] = "INVALID_EXPERIMENT_SETUP"
    run_state["failure"] = (
        "INVALID_EXPERIMENT_SETUP: the first planning input did "
        "not contain the injected historical experience"
    )
    raise RuntimeError(run_state["failure"])


def _run_taichu_task_understanding(
    *,
    session,
    ego,
    host_client,
    session_id: str,
    state: dict,
    out_dir: Path,
    instruction: str,
    fallback_state: dict,
) -> GoalUnderstandingResult:
    """The existing multi-view Taichu task-understanding path."""

    attempts = fallback_state["attempts"]
    try:
        parsed = binder.parse_parking_instruction(instruction)
        constraints = (
            f"target_kind={parsed.target_kind}; occupancy={parsed.occupancy}; "
            f"side={parsed.side}; landmark={parsed.landmark or 'none'}"
        )
        parsed_error = ""
    except Exception as error:
        # The deterministic constraint parser is a hard gate in the old chain.
        # The fast-path prefix lets this instruction reach Taichu; the binding
        # hand-off stays unavailable unless that parser produced an object.
        parsed = None
        constraints = (
            "unresolved: the deterministic constraint parser did not accept "
            "this instruction"
        )
        parsed_error = f"{type(error).__name__}: {error}"
    fallback_state["parsed_constraints"] = constraints
    fallback_state["binding_instruction"] = parsed
    fallback_state["binding_instruction_error"] = (
        ""
        if parsed is not None
        else f"parking_instruction_unavailable: {parsed_error}"
    )

    vehicle = _state(session, ego)
    vehicle_text = (
        f"x={vehicle['x']:.3f}, y={vehicle['y']:.3f}, "
        f"yaw={vehicle['yaw_deg']:.3f} deg, speed={vehicle['speed']:.3f} m/s"
    )
    last_understanding = None
    last_evaluated = None
    last_decision = None
    last_error = None
    last_model_request_id = None
    last_model_duration_ms = None

    for attempt_index, (name, offset, pitch, yaw, fov) in enumerate(
        session01.GOAL_VIEWS, start=1
    ):
        observation_id = f"task_{attempt_index:02d}_{name}"
        record = session01._capture_view(
            session,
            ego,
            out_dir,
            observation_id=observation_id,
            view_name=name,
            offset=offset,
            pitch=pitch,
            yaw=yaw,
            fov=fov,
            overlay=False,
        )
        prompt = build_task_understanding_prompt(
            instruction=instruction,
            parsed_constraints=constraints,
            vehicle_state=vehicle_text,
        )
        client = HostPlannerModelClient(
            host_client,
            session_id=session_id,
            context_revision=entry04.CONTEXT_REVISION,
            request_id_prefix=f"cap08c02-task-a{attempt_index}",
            domain={
                "capability": "planner.plan",
                "stage": "GOAL_UNDERSTANDING",
                "skill": "vln.parking.task_understanding",
                "attempt": attempt_index,
                "observation_id": observation_id,
                "frame_id": record["frame_id"],
                "image_sha256": record["raw_image_sha256"],
                "parking": session01._context_payload(state),
            },
        )
        request_record = {
            "observation_id": observation_id,
            "prompt": prompt,
            "raw_image": record["raw_image"],
            "raw_image_sha256": record["raw_image_sha256"],
        }
        try:
            raw = client.generate(record["raw_image"], prompt)
            understanding = parse_task_understanding(raw)
            evaluated = evaluate_task_understanding(understanding)
            if isinstance(client.context_revision_after, int):
                entry04.CONTEXT_REVISION = client.context_revision_after
            exchange = client.last_exchange
            server_response_id = None
            model_duration_ms = None
            if exchange is not None:
                output = exchange.output or {}
                server = output.get("server_response") or {}
                server_response_id = server.get("server_response_id")
                bridge_latency_ms = output.get("bridge_latency_ms")
                if isinstance(bridge_latency_ms, (int, float)) and not isinstance(
                    bridge_latency_ms, bool
                ):
                    model_duration_ms = float(bridge_latency_ms)
                request_record.update(
                    {
                        "request_id": exchange.request_id,
                        "planner_request_id": exchange.planner_request_id,
                        "context_revision": exchange.context_revision,
                        "final_prompt": output.get("prompt"),
                        "final_prompt_sha256": output.get("prompt_sha256"),
                        "context_selection": output.get("context_selection"),
                        "server_response": server,
                        "model": output.get("model"),
                        "bridge_latency_ms": bridge_latency_ms,
                    }
                )
            last_understanding = understanding.to_metadata()
            last_evaluated = evaluated
            last_decision = understanding.decision
            last_model_request_id = server_response_id
            last_model_duration_ms = model_duration_ms
            attempt = {
                "attempt": attempt_index,
                "observation": record,
                "request": request_record,
                "raw_output": raw,
                "server_response_id": server_response_id,
                "model_duration_ms": model_duration_ms,
                "parsed": last_understanding,
                "evaluated": evaluated,
            }
            attempts.append(attempt)
            if evaluated.get("start_task"):
                fallback_state.update(
                    understanding=last_understanding,
                    evaluated=evaluated,
                    server_response_id=server_response_id,
                    reasons=[],
                )
                goal = (
                    goal_from_parking_instruction(instruction, parsed)
                    if parsed is not None
                    else ParkingGoal(raw_instruction=instruction)
                )
                return taichu_goal_result(
                    instruction=instruction,
                    decision=TaskUnderstandingAction.START_TASK,
                    goal=goal,
                    model_request_id=server_response_id,
                    model_duration_ms=model_duration_ms,
                    session_id=session_id,
                )
            if evaluated.get("safe_stop"):
                fallback_state.update(
                    understanding=last_understanding,
                    evaluated=evaluated,
                    server_response_id=server_response_id,
                    reasons=["task_understanding_safe_stop"],
                )
                return taichu_goal_result(
                    instruction=instruction,
                    decision=TaskUnderstandingAction.SAFE_STOP,
                    goal=None,
                    model_request_id=server_response_id,
                    model_duration_ms=model_duration_ms,
                    session_id=session_id,
                )
        except HostPlannerError as error:
            last_error = f"HostPlannerError: {error}"
            request_record["model_error"] = str(error)
            attempts.append(
                {
                    "attempt": attempt_index,
                    "observation": record,
                    "request": request_record,
                    "error": last_error,
                }
            )
        except Exception as error:
            last_error = f"{type(error).__name__}: {error}"
            request_record["error"] = last_error
            attempts.append(
                {
                    "attempt": attempt_index,
                    "observation": record,
                    "request": request_record,
                    "error": last_error,
                    "traceback": traceback.format_exc(),
                }
            )
    fallback_state.update(
        understanding=last_understanding,
        evaluated=last_evaluated,
        server_response_id=last_model_request_id,
        reasons=["task_understanding_not_started"],
    )
    return taichu_goal_result(
        instruction=instruction,
        decision=last_decision,
        goal=None,
        error=last_error or "task_understanding_not_started",
        model_request_id=last_model_request_id,
        model_duration_ms=last_model_duration_ms,
        session_id=session_id,
    )


def _run_task_understanding(
    *,
    session,
    ego,
    host_client,
    session_id: str,
    state: dict,
    out_dir: Path,
    instruction: str,
    fast_path_enabled: bool = True,
    supported_explicit_bay_ids: frozenset[str] | set[str] | tuple[str, ...] = (),
) -> dict:
    """Resolve Goal Understanding through the fast path or the Taichu path.

    Both paths return this one dict contract.  The deterministic path performs
    no image capture, no host call and no Taichu request; it only constructs
    the Binding input when the current driver can execute the selected target.
    """

    fallback_state: dict[str, object] = {
        "attempts": [],
        "understanding": None,
        "evaluated": None,
        "parsed_constraints": None,
        "server_response_id": None,
        "binding_instruction": None,
        "binding_instruction_error": "",
        "reasons": [],
    }

    def _taichu_fallback() -> GoalUnderstandingResult:
        return _run_taichu_task_understanding(
            session=session,
            ego=ego,
            host_client=host_client,
            session_id=session_id,
            state=state,
            out_dir=out_dir,
            instruction=instruction,
            fallback_state=fallback_state,
        )

    result = resolve_goal_understanding(
        instruction,
        taichu_fallback=_taichu_fallback,
        fast_path_enabled=fast_path_enabled,
        session_id=session_id,
    )

    binding_instruction = None
    binding_error: str = cast(
        str, fallback_state.get("binding_instruction_error") or ""
    )
    if result.complete and result.goal is not None:
        gated, gate_reason = binding_instruction_for_goal(
            result.goal,
            supported_explicit_bay_ids=supported_explicit_bay_ids,
        )
        if gated is None:
            binding_error = gate_reason
        else:
            candidate = fallback_state.get("binding_instruction")
            binding_instruction = (
                cast(ParkingInstruction, candidate)
                if candidate is not None
                else gated
            )
            binding_error = ""
    elif not binding_error:
        binding_error = "goal_incomplete"

    if result.source == SOURCE_DETERMINISTIC:
        fallback_state["understanding"] = result.to_metadata()
        fallback_state["evaluated"] = {
            "valid": result.complete,
            "start_task": result.complete,
            "request_observation": False,
            "safe_stop": False,
            "checks": {"goal_complete": result.complete},
            "reasons": [] if result.complete else list(result.unresolved_fields),
            "decision": result.decision,
        }
        if result.goal is not None:
            fallback_state["parsed_constraints"] = _constraints_text_for_goal(
                result.goal
            )
    elif fallback_state.get("understanding") is None:
        fallback_state["understanding"] = result.to_metadata()

    reasons = list(
        cast(tuple[str, ...], fallback_state.get("reasons") or ())
    )
    if result.error and not reasons:
        reasons.append(result.error)
    if (
        not reasons
        and binding_error
        and result.complete
        and result.decision == TaskUnderstandingAction.START_TASK
    ):
        reasons.append(binding_error)

    return {
        "ok": (
            result.complete
            and result.decision == TaskUnderstandingAction.START_TASK
            and result.error is None
        ),
        "source": result.source,
        "complete": result.complete,
        "goal": None if result.goal is None else result.goal.to_metadata(),
        "goal_understanding": result.to_metadata(),
        "fallback_reason": result.fallback_reason,
        "duration_ms": result.duration_ms,
        "taichu_called": result.taichu_called,
        "trace_metadata": result.to_trace_metadata(),
        "fast_path_enabled": fast_path_enabled,
        "attempts": fallback_state["attempts"],
        "understanding": fallback_state["understanding"],
        "evaluated": fallback_state["evaluated"],
        "parsed_constraints": fallback_state["parsed_constraints"],
        "server_response_id": fallback_state.get("server_response_id"),
        "reasons": reasons,
        "binding_instruction_error": binding_error,
        "binding_instruction_metadata": (
            None
            if binding_instruction is None
            else binding_instruction.to_metadata()
        ),
        "_binding_instruction": binding_instruction,
    }


# The former (0, 0, 3.6) overhead view sits above this low car-park ceiling:
# it was rejected as NEAR_BLACK/LOW_VALID_PIXELS and its bay corners fell out of
# frame, so it could never contribute identity or occupancy evidence.  The
# high recovery view below stays under the ceiling, is geometrically
# independent from the normal high views (>0.5 m and >8 deg), and was measured
# at 0.03 critical LOS occlusion with all four bay corners in frame.
RECOVERY_VIEWS = (
    ("v1_volume", (2.4, 0.0, 1.6), -20.0, -55.0, 110.0),
    ("v_high_recovery", (2.4, 1.0, 2.8), -22.0, -50.0, 110.0),
    ("left_volume", (1.0, 2.0, 2.0), -20.0, -60.0, 110.0),
)
RECOVERY_MAX_VIEWS = 3
RECOVERY_MIN_AGREEING_VACANT = 2

#: Planned live Binding views. The pre-Session LOS preflight evaluates exactly
#: this table plus ``RECOVERY_VIEWS`` before a Kernel Session is created.
NORMAL_BINDING_VIEWS = (
    ("v_high", (2.4, 0.0, 2.8), -25.0, -55.0, 100.0),
    ("v_high_oblique", (2.4, 2.0, 2.8), -25.0, -55.0, 100.0),
    ("v1", (2.4, 0.0, 1.6), -20.0, -55.0, 110.0),
    ("v_left", (1.0, 2.0, 2.0), -20.0, -60.0, 110.0),
    ("v_left2", (0.0, 3.0, 2.0), -15.0, -55.0, 100.0),
)

#: The relative bearing the static tables were aimed at (reference scene:
#: target ahead-right of the ego). Dynamic re-aiming preserves each view's
#: measured offset/pitch/fov and the inter-view diversity around this aim.
_STATIC_VIEW_AIM_DEG = -55.0


def _bearing_aimed_views(
    views, *, ego_xy, ego_yaw_deg: float, target_xy
):
    """Re-aim a static binding view table at a dynamically bridged target.

    The static tables were measured for the reference scene where the target
    sat at roughly -55 deg relative bearing. For a dynamically discovered
    bay (``dyn-*``) the camera must instead aim at the target's actual
    bearing so the bay is in frame; offsets, pitches and FOVs stay exactly
    as measured, and the pre-Session LOS preflight remains the authority on
    whether the aimed view is actually usable (fail-closed unchanged).
    """

    bearing = math.degrees(
        math.atan2(target_xy[1] - ego_xy[1], target_xy[0] - ego_xy[0])
    )
    relative = bearing - ego_yaw_deg
    while relative > 180.0:
        relative -= 360.0
    while relative < -180.0:
        relative += 360.0
    shift = relative - _STATIC_VIEW_AIM_DEG
    return tuple(
        (name, offset, pitch, yaw + shift, fov)
        for name, offset, pitch, yaw, fov in views
    )


def _binding_views_for_target(views, *, ego_xy, ego_yaw_deg, target_bay_id):
    """The binding view table for one target: re-aimed for dynamic bays,
    unchanged for the static scene."""

    if not str(target_bay_id).startswith("dyn-"):
        return views
    entity = binder.bay_entity(target_bay_id)
    return _bearing_aimed_views(
        views,
        ego_xy=ego_xy,
        ego_yaw_deg=float(ego_yaw_deg),
        target_xy=entity.center,
    )


def _binding_preflight(
    *,
    session,
    ego,
    target_bay_id: str,
    target_slot_node_id: str,
) -> BindingPreflightResult:
    """Run the production LOS preflight on the planned Binding views.

    It uses the real ego pose, the measured bay entity and the measured
    occluder cuboids from the current scene. No image is captured, no model is
    called and no Kernel Session exists yet.
    """

    state = _state(session, ego)
    ego_pose = EgoPose2D(
        float(state["x"]), float(state["y"]), float(state["yaw_deg"])
    )
    entity = binder.bay_entity(target_bay_id)
    boxes, occluder_unknown = binder._occluder_boxes(session, ego, entity)
    view_table = _binding_views_for_target(
        (*NORMAL_BINDING_VIEWS, *RECOVERY_VIEWS),
        ego_xy=(float(state["x"]), float(state["y"])),
        ego_yaw_deg=float(state["yaw_deg"]),
        target_bay_id=target_bay_id,
    )
    candidates = tuple(
        CameraCandidate(name, offset, pitch, yaw, fov)
        for name, offset, pitch, yaw, fov in view_table
    )
    scene_frame_id = int(state["frame"])
    return preflight_binding_views(
        target_bay_id=target_bay_id,
        target_slot_node_id=target_slot_node_id,
        ego=ego_pose,
        ego_z=float(state["z"]),
        floor_z=float(binder.FLOOR_Z),
        candidates=candidates,
        occluders=boxes,
        occluder_unknown=occluder_unknown,
        width=int(binder.CAM_W),
        height=int(binder.CAM_H),
        ego_pitch=float(state["pitch"]),
        ego_roll=float(state["roll"]),
        scene_frame_id=scene_frame_id,
        occluder_frame_id=scene_frame_id,
    )


def _run_binding_recovery(
    *,
    session,
    ego,
    out_dir: Path,
    parsed_instruction,
    target_bay_id: str,
    target_slot_node_id: str,
    normal_attempts: list,
    normal_evidence: list,
    normal_identities: list,
    max_views: int = RECOVERY_MAX_VIEWS,
    min_agreeing_vacant: int = RECOVERY_MIN_AGREEING_VACANT,
    max_new_tokens: int = 1024,
    enable_thinking: bool = True,
    allowed_views: Optional[Sequence[str]] = None,
) -> dict:
    """Bounded target-only re-observation under one unified assessment.

    Ordinary multi-bay evidence is never discarded: every recovery view is
    added to the same evidence set, and the assessment applies the same
    identity, quality, visibility and conflict rules to both sources.
    Camera-only observation performs no vehicle motion.
    """

    backend = ZDTaichuServerBackend(
        max_new_tokens=max_new_tokens,
        timeout=240.0,
        temperature=0.0,
        enable_thinking=enable_thinking,
    )
    recovery_evidence = []
    recovery_identities = []
    observation_records = []
    attempts = []
    assessment = None
    recovery_view_state = _state(session, ego)
    recovery_views = _binding_views_for_target(
        RECOVERY_VIEWS,
        ego_xy=(float(recovery_view_state["x"]), float(recovery_view_state["y"])),
        ego_yaw_deg=float(recovery_view_state["yaw_deg"]),
        target_bay_id=target_bay_id,
    )
    for index, (viewpoint, offset, pitch, yaw, fov) in enumerate(recovery_views):
        if index >= max_views:
            break
        if allowed_views is not None and viewpoint not in allowed_views:
            continue
        name = f"recovery_{index:02d}_{viewpoint}"
        item, identity, record = binder.run_target_occupancy_observation(
            session,
            ego,
            target_bay_id=target_bay_id,
            request=parsed_instruction,
            backend=backend,
            out_dir=out_dir,
            name=name,
            viewpoint=viewpoint,
            fov=fov,
            camera_offset=offset,
            camera_pitch=pitch,
            camera_yaw=yaw,
        )
        recovery_evidence.append(item)
        recovery_identities.append(identity)
        observation_records.append(record)
        combined = list(normal_evidence) + recovery_evidence
        combined_identities = list(normal_identities) + recovery_identities
        current_frame = max(entry.frame_id for entry in combined)
        with span(
            "binding.assessment",
            metadata={
                "phase": "recovery",
                "evidence_count": len(combined),
                "min_views": min_agreeing_vacant,
            },
        ) as assessment_span:
            assessment = assess_target_occupancy(
                combined,
                target_bay_id=target_bay_id,
                target_slot_node_id=target_slot_node_id,
                identity_observations=combined_identities,
                current_frame=current_frame,
                min_views=min_agreeing_vacant,
                max_frame_age=300,
            )
            assessment_span.set(
                occupancy=assessment.occupancy,
                sufficient=assessment.sufficient,
                decision_code=assessment.decision_code,
                accepted=assessment.accepted_count,
                excluded=assessment.excluded_count,
            )
        attempts.append(
            {
                "attempt": len(normal_attempts) + index + 1,
                "view": viewpoint,
                "stage": "TARGET_ONLY_VOLUME",
                "frame_id": item.frame_id,
                "image_ref": item.image_ref,
                "image_sha256": item.image_sha256,
                "target_visibility": item.target_visibility,
                "occupancy": item.occupancy,
                "acceptance_status": item.acceptance_status,
                "exclusion_reasons": list(item.exclusion_reasons),
                "occlusion_verified": bool(
                    (item.occlusion_metrics or {}).get("verified")
                ),
                "critical_occluded_ratio": (
                    (item.occlusion_metrics or {}).get(
                        "critical_occluded_ratio"
                    )
                ),
                "boundary_occluded_ratio": (
                    (item.occlusion_metrics or {}).get(
                        "boundary_occluded_ratio"
                    )
                ),
                "identity": identity.to_metadata(),
                "evidence": item.to_metadata(),
                "assessment": assessment.to_metadata(),
            }
        )
    if assessment is None:
        with span(
            "binding.assessment",
            metadata={
                "phase": "recovery_fallback",
                "evidence_count": len(normal_evidence),
                "min_views": min_agreeing_vacant,
            },
        ) as assessment_span:
            assessment = assess_target_occupancy(
                list(normal_evidence),
                target_bay_id=target_bay_id,
                target_slot_node_id=target_slot_node_id,
                identity_observations=list(normal_identities),
                min_views=min_agreeing_vacant,
            )
            assessment_span.set(
                occupancy=assessment.occupancy,
                sufficient=assessment.sufficient,
                decision_code=assessment.decision_code,
                accepted=assessment.accepted_count,
                excluded=assessment.excluded_count,
            )

    chosen_identity = next(
        (
            identity
            for identity in recovery_identities
            if identity.all_corners_in_frame
            and math.isfinite(identity.bearing_deg)
            and math.isfinite(identity.distance_m)
        ),
        None,
    )
    if chosen_identity is None:
        chosen_identity = next(
            (
                identity
                for identity in normal_identities
                if identity.all_corners_in_frame
                and math.isfinite(identity.bearing_deg)
                and math.isfinite(identity.distance_m)
            ),
            None,
        )
    candidate = CandidateObservation(
        label="A",
        bay_id=target_bay_id,
        slot_node_id=target_slot_node_id,
        occupancy=(
            "vacant"
            if assessment.occupancy == RECOVERY_VACANT
            else "unknown"
        ),
        visible=True,
        side=chosen_identity.side if chosen_identity is not None else "LEFT",
        bearing_deg=(
            chosen_identity.bearing_deg if chosen_identity is not None else 0.0
        ),
        distance_m=(
            chosen_identity.distance_m if chosen_identity is not None else 0.0
        ),
        image_bbox=chosen_identity.image_bbox if chosen_identity is not None else None,
    )
    all_identities = list(normal_identities) + recovery_identities
    all_evidence = list(normal_evidence) + recovery_evidence
    recovery_evidence_payload = {
        "schema": "vln.cap10b01b.binding_recovery.v1",
        "target_bay_id": target_bay_id,
        "target_slot_node_id": target_slot_node_id,
        "recovery_budget": max_views,
        "views_attempted": len(attempts),
        "normal_binding_attempts": len(normal_attempts),
        "normal_evidence_count": len(normal_evidence),
        "recovery_evidence_count": len(recovery_evidence),
        "identity_observations": [
            identity.to_metadata() for identity in all_identities
        ],
        "observations": [item.to_metadata() for item in all_evidence],
        "assessment": assessment.to_metadata(),
        "observation_records": observation_records,
    }
    binding = build_recovery_binding(
        parsed_instruction,
        target_bay_id=target_bay_id,
        target_slot_node_id=target_slot_node_id,
        assessment=assessment,
        candidate=candidate,
        round_index=len(normal_attempts),
        evidence=recovery_evidence_payload,
    )
    status = (
        "RECOVERED"
        if binding.executable
        else "REFUSED_OCCUPIED"
        if assessment.occupancy == RECOVERY_OCCUPIED
        else "SAFE_STOP"
    )
    diagnostics = assessment_diagnostics(assessment)
    summary = {
        "schema": "vln.cap10b01b.binding_recovery_summary.v1",
        "status": status,
        "decision_code": assessment.decision_code,
        "reason_codes": list(diagnostics["reason_codes"]),
        "diagnostics": diagnostics,
        "target_bay_id": target_bay_id,
        "target_slot_node_id": target_slot_node_id,
        "budget": max_views,
        "normal_binding_attempts": len(normal_attempts),
        "normal_evidence_count": len(normal_evidence),
        "recovery_evidence_count": len(recovery_evidence),
        "normal_binding_results": [
            {
                "attempt": attempt.get("attempt"),
                "view": attempt.get("view"),
                "status": (attempt.get("binding") or {}).get("status"),
                "bay_id": (attempt.get("binding") or {}).get("bay_id"),
            }
            for attempt in normal_attempts
        ],
        "attempts": [
            {
                key: attempt[key]
                for key in (
                    "attempt",
                    "view",
                    "stage",
                    "frame_id",
                    "image_ref",
                    "image_sha256",
                    "target_visibility",
                    "occupancy",
                    "acceptance_status",
                    "exclusion_reasons",
                    "occlusion_verified",
                    "critical_occluded_ratio",
                    "boundary_occluded_ratio",
                )
            }
            for attempt in attempts
        ],
        "identity": [identity.to_metadata() for identity in all_identities],
        "assessment": assessment.to_metadata(),
        "binding": binding.to_metadata(),
        "reasons": list(assessment.reasons),
    }
    context_summary = {
        "schema": "vln.cap10b01b.binding_recovery_context.v1",
        "status": status,
        "decision_code": assessment.decision_code,
        "target_bay_id": target_bay_id,
        "target_slot_node_id": target_slot_node_id,
        "budget": max_views,
        "normal_binding_attempts": len(normal_attempts),
        "normal_evidence_count": len(normal_evidence),
        "recovery_evidence_count": len(recovery_evidence),
        "attempts": [
            {
                key: attempt[key]
                for key in (
                    "attempt",
                    "view",
                    "frame_id",
                    "occupancy",
                    "acceptance_status",
                    "target_visibility",
                )
            }
            for attempt in attempts
        ],
        "assessment": assessment.to_summary(),
        "diagnostics": diagnostics,
        "binding": {
            "status": binding.status,
            "bay_id": binding.bay_id,
            "slot_node_id": binding.slot_node_id,
            "reason": binding.reason,
        },
        "reasons": list(assessment.reasons),
        "evidence_assessment_path": str(
            out_dir / "evidence_assessment.json"
        ),
    }
    session01._write_json(out_dir / "recovery.json", recovery_evidence_payload)
    session01._write_json(
        out_dir / "evidence_assessment.json", assessment.to_metadata()
    )
    session01._write_json(
        out_dir / "all_evidence.json",
        {
            "schema": "vln.cap10b01b.all_evidence.v1",
            "target_bay_id": target_bay_id,
            "target_slot_node_id": target_slot_node_id,
            "normal_evidence": [
                item.to_metadata() for item in normal_evidence
            ],
            "recovery_evidence": [
                item.to_metadata() for item in recovery_evidence
            ],
            "identity_observations": [
                identity.to_metadata() for identity in all_identities
            ],
        },
    )
    session01._write_json(
        out_dir / "recovery_assessment.json", assessment.to_metadata()
    )
    session01._write_json(out_dir / "recovery_summary.json", summary)
    record = {
        "round_index": len(normal_attempts),
        "timestamp": _utc_now(),
        "instruction": parsed_instruction.raw,
        "request": parsed_instruction.to_metadata(),
        "binding": binding.to_metadata(),
        "model_text": (
            recovery_evidence[-1].model_text if recovery_evidence else ""
        ),
        "recovery": summary,
        "assessment": assessment.to_metadata(),
        "recovery_observations": observation_records,
    }
    binding_path = None
    if binding.executable:
        binding_path = out_dir / "binding.json"
        session01._write_json(binding_path, binding.to_metadata())
        session01._write_json(out_dir / "binding_round.json", record)
    return {
        "ok": binding.executable,
        "binding": binding,
        "binding_metadata": binding.to_metadata(),
        "binding_path": str(binding_path) if binding_path else None,
        "record": record,
        "attempts": attempts,
        "summary": summary,
        "context_summary": context_summary,
        "assessment": assessment,
        # Raw real evidence for downstream grounding; the JSON artifacts keep
        # the serialised copies.
        "evidence": all_evidence,
        "identities": all_identities,
        "reason": (
            "unified evidence recovery bound "
            f"{target_bay_id}/{target_slot_node_id}"
            if binding.executable
            else (
                "unified evidence recovery did not bind "
                f"{target_bay_id}/{target_slot_node_id}: "
                f"decision_code={assessment.decision_code}; "
                f"reason_codes={','.join(diagnostics['reason_codes'][:12])}"
            )
        ),
        "diagnostics": diagnostics,
    }


def _unique_evidence(items):
    """One record per evidence id; recovery already re-lists normal evidence."""

    seen = set()
    unique = []
    for item in items:
        key = getattr(item, "evidence_id", "") or id(item)
        if key in seen:
            continue
        seen.add(key)
        unique.append(item)
    return unique


def _binding_evidence_metadata(items, *, field: str) -> list[dict]:
    """JSON-safe metadata projection for raw binding evidence objects.

    The in-memory evidence keeps the real observation objects; the result
    artifact only ever stores their declared metadata projection (source,
    identity, freshness, acceptance and decision fields).  There is no
    ``str()``/``repr()`` fallback: an object without a metadata projection is
    a programming error and fails closed instead of silently hiding evidence.
    """

    projected: list[dict] = []
    for item in items or ():
        to_metadata = getattr(item, "to_metadata", None)
        if callable(to_metadata):
            metadata = to_metadata()
        elif isinstance(item, dict):
            metadata = dict(item)
        else:
            raise TypeError(
                f"{field} entry {type(item).__name__} has no metadata "
                "projection; refusing to serialise a raw evidence object"
            )
        if not isinstance(metadata, dict):
            raise TypeError(
                f"{field} entry {type(item).__name__}.to_metadata() must "
                "return a dict"
            )
        projected.append(metadata)
    return projected


def _run_post_alignment_reobservation(
    *,
    session,
    ego,
    out_dir: Path,
    binding,
    approach_live,
    host_client,
    session_id: str,
    state: dict,
    collision_count: int,
    alignment_final_state: dict,
) -> dict:
    """Mandatory fresh RGB/Taichu verification after real Alignment.

    This re-runs the production two-view Target Verification from the measured
    post-Alignment pose. The evidence frames must be newer than the Alignment
    final frame, the grounded target must be the same binding, and Entry is
    authorized only from the resulting TARGET_CONFIRMED verdict.
    """

    out_dir.mkdir(parents=True, exist_ok=True)
    nav01e.PARKING_CONTEXT = session01._context_payload(state)
    verification = session01._run_verification_attempts(
        session=session,
        ego=ego,
        out_dir=out_dir,
        binding=binding,
        approach_live=approach_live,
        host_client=host_client,
        session_id=session_id,
        state=state,
        collision_count=collision_count,
    )
    result_object = verification.pop("result_object", None)
    session01._write_json(out_dir / "result.json", verification)
    frames: list[int] = []
    observation_ids: list[str] = []
    measured_frames, measured_observations = reobservation_frame_evidence(
        verification.get("attempts") or ()
    )
    frames.extend(measured_frames)
    observation_ids.extend(measured_observations)
    alignment_frame = alignment_final_state.get("frame")
    reasons: list[str] = []
    if not verification.get("ok"):
        reasons.extend(
            str(reason) for reason in verification.get("reasons") or ()
        )
    authorization = None
    if result_object is not None:
        authorization = authorize_entry(
            result_object, stopped=True, collision_count=collision_count
        )
    reasons.extend(
        post_alignment_reobservation_reasons(
            verification=result_object,
            frame_ids=frames,
            alignment_final_frame=(
                alignment_frame if isinstance(alignment_frame, int) else None
            ),
            bay_id=getattr(binding, "bay_id", ""),
            slot_node_id=getattr(binding, "slot_node_id", ""),
            authorization=authorization,
        )
    )
    metadata = (
        None if result_object is None else result_object.to_metadata()
    )
    authorization_metadata = (
        None if authorization is None else authorization.to_metadata()
    )
    if metadata is not None:
        session01._write_json(out_dir / "verification.json", metadata)
    if authorization_metadata is not None:
        session01._write_json(
            out_dir / "entry_authorization.json", authorization_metadata
        )
    return {
        "ok": not reasons,
        "status": (
            "POST_ALIGNMENT_REOBSERVED"
            if not reasons
            else "SAFE_STOP"
        ),
        "reasons": list(dict.fromkeys(reasons)),
        "frame_ids": frames,
        "alignment_final_frame": alignment_frame,
        "observation_ids": list(dict.fromkeys(observation_ids)),
        "verification": metadata,
        "authorization": authorization_metadata,
        "attempts": len(verification.get("attempts") or ()),
    }


def _run_restaging_reobservation(
    *,
    session,
    ego,
    out_dir: Path,
    binding,
    approach_live,
    host_client,
    session_id: str,
    state: dict,
    collision_count: int,
    restaging_final_state: dict,
) -> dict:
    """Fresh two-view verification after a real Entry restaging motion."""

    out_dir.mkdir(parents=True, exist_ok=True)
    nav01e.PARKING_CONTEXT = session01._context_payload(state)
    verification = session01._run_verification_attempts(
        session=session,
        ego=ego,
        out_dir=out_dir,
        binding=binding,
        approach_live=approach_live,
        host_client=host_client,
        session_id=session_id,
        state=state,
        collision_count=collision_count,
    )
    result_object = verification.pop("result_object", None)
    session01._write_json(out_dir / "result.json", verification)
    frames, observation_ids = reobservation_frame_evidence(
        verification.get("attempts") or ()
    )
    alignment_frame = restaging_final_state.get("frame")
    reasons: list[str] = []
    if not verification.get("ok"):
        reasons.extend(
            str(reason) for reason in verification.get("reasons") or ()
        )
    authorization = None
    if result_object is not None:
        authorization = authorize_entry(
            result_object, stopped=True, collision_count=collision_count
        )
    reasons.extend(
        post_alignment_reobservation_reasons(
            verification=result_object,
            frame_ids=frames,
            alignment_final_frame=(
                alignment_frame if isinstance(alignment_frame, int) else None
            ),
            bay_id=getattr(binding, "bay_id", ""),
            slot_node_id=getattr(binding, "slot_node_id", ""),
            authorization=authorization,
        )
    )
    metadata = (
        None if result_object is None else result_object.to_metadata()
    )
    authorization_metadata = (
        None if authorization is None else authorization.to_metadata()
    )
    if metadata is not None:
        session01._write_json(out_dir / "verification.json", metadata)
    if authorization_metadata is not None:
        session01._write_json(
            out_dir / "entry_authorization.json", authorization_metadata
        )
    return {
        "ok": not reasons,
        "status": (
            "RESTAGING_REOBSERVED" if not reasons else "SAFE_STOP"
        ),
        "reasons": list(dict.fromkeys(reasons)),
        "frame_ids": list(frames),
        "observation_ids": list(dict.fromkeys(observation_ids)),
        "alignment_final_frame": alignment_frame,
        "verification": metadata,
        "authorization": authorization_metadata,
        "attempts": len(verification.get("attempts") or ()),
        "verification_object": result_object,
        "authorization_object": authorization,
    }


def _build_restaged_entry_evidence(
    *,
    session,
    ego,
    paths: Sequence[Path],
    out_path: Path,
    source_episode_id: str,
    calibration_experiment_id: str | None = None,
    require_calibration_only: bool = False,
    session_id: str | None = None,
) -> tuple[object, dict]:
    """Fresh, phase-qualified Entry evidence after a real restage."""

    merged = merge_transaction_files(paths, out_path)
    if merged is None:
        return None, {
            "source": "unavailable",
            "error": "no same-episode transactions to merge",
            "inputs": [str(path) for path in paths],
        }
    try:
        if require_calibration_only:
            if (
                not isinstance(calibration_experiment_id, str)
                or not calibration_experiment_id.strip()
            ):
                return None, {
                    "source": "unavailable",
                    "error": "calibration_experiment_id_missing",
                    "inputs": [str(path) for path in paths],
                    "merged": str(merged),
                }
            loaded = steering_response_analysis.load_transactions([merged])
            evidence, meta = steering_cal.evidence_from_transactions(
                loaded["transactions"],
                vehicle_id=ego.type_id,
                map_name=session.world.get_map().name,
                source_episode_id=source_episode_id,
                source_telemetry_ref=str(merged),
                session_id=session_id or getattr(align03, "SESSION_ID", None),
                calibration_experiment_ids=[calibration_experiment_id],
                calibration_only=True,
                now_utc=datetime.now(timezone.utc),
                source_files=[str(merged)],
            )
            if evidence is not None:
                validity = evaluate_steering_evidence_validity(
                    evidence,
                    mode=EVIDENCE_MODE_LIVE,
                    expectation=align03._entry_expectation(session, ego),
                )
                meta["validity"] = validity.to_metadata()
                if not getattr(validity, "live_eligible", False):
                    meta.update(
                        {
                            "source": "unavailable",
                            "error": "calibration_evidence_not_live_eligible:"
                            + ",".join(
                                getattr(validity, "reasons", ()) or ()
                            ),
                        }
                    )
                    meta["inputs"] = [str(path) for path in paths]
                    meta["merged"] = str(merged)
                    return None, meta
                meta["source"] = "restaging_merged_transactions"
            else:
                meta["source"] = "unavailable"
            meta["inputs"] = [str(path) for path in paths]
            meta["merged"] = str(merged)
            meta["population_scope"] = meta.get("population_scope")
            return evidence, meta
        report = steering_response_analysis.analyze_paths([merged])
        evidence = closed_loop_evidence_from_analysis(
            report,
            vehicle_id=ego.type_id,
            map_name=session.world.get_map().name,
            source_episode_id=source_episode_id,
            source_telemetry_ref=str(merged),
            require_forward_phases=True,
            max_phase_age_s=(
                DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY.max_age_s
            ),
            now_utc=datetime.now(timezone.utc),
        )
        return evidence, {
            "source": "restaging_merged_transactions",
            "captured_at": evidence.captured_at,
            "sample_count": evidence.sample_count,
            "high_command_sample_count": evidence.high_command_sample_count,
            "max_observed_command": evidence.max_observed_command,
            "support_envelope_deg": evidence.support_envelope_deg,
            "response_ratio_low": evidence.response_ratio_low,
            "phase_qualification": evidence.phase_qualification,
            "inputs": [str(path) for path in paths],
            "merged": str(merged),
        }
    except Exception as error:  # noqa: BLE001 - fail closed
        return None, {
            "source": "unavailable",
            "error": f"{type(error).__name__}: {error}",
            "merged": str(merged),
        }


def _entry_restaging_authorization_from_metadata(
    authorization_metadata,
    target,
    *,
    host_session_id,
):
    """Convert and validate alignment authorization metadata for restaging.

    The production alignment result stores authorization as JSON. Restaging
    must not carry a raw dict/None into the recovery authorization gate.
    """

    if type(host_session_id) is not str or not host_session_id.strip():
        raise ValueError("entry restaging host session id is missing")
    authorization = align03.alignment_authorization_from_metadata(
        authorization_metadata
    )
    if not isinstance(authorization, align03.AlignmentAuthorization):
        raise ValueError(
            "alignment authorization conversion did not return an "
            "AlignmentAuthorization"
        )
    identity = {
        "task_id": ENTRY_RESTAGING_TASK_ID,
        "target_id": getattr(target, "target_id", None),
        "bay_id": getattr(target, "bay_id", None),
        "slot_node_id": getattr(target, "slot_node_id", None),
        "approach_node_id": getattr(target, "approach_node_id", None),
    }
    if any(
        type(value) is not str or not value.strip()
        for value in identity.values()
    ):
        raise ValueError("entry restaging target identity is incomplete")
    target_definition = getattr(authorization, "target_definition", None)
    if not isinstance(target_definition, Mapping):
        raise ValueError("alignment authorization has no target_definition")
    for key, expected in identity.items():
        if target_definition.get(key) != expected:
            raise ValueError(
                "alignment authorization target identity mismatch: " + key
            )
    try:
        active = authorization.is_active(**identity)
    except Exception as error:  # noqa: BLE001 - fail closed
        raise ValueError(
            "alignment authorization status unavailable: "
            f"{type(error).__name__}: {error}"
        ) from error
    if active is not True:
        raise ValueError(
            "alignment authorization is not active for the current "
            "restaging task/target"
        )
    return authorization


_WP2_RECOVERY_NON_BLOCKING_VERDICTS = frozenset(
    {
        "RECOVERY_CANDIDATES_READY",
        "NO_FEASIBLE_CANDIDATE",
        "DISABLED_BY_FLAG",
        "SKIPPED_INSUFFICIENT_PRESCREEN_INPUTS",
    }
)


def _wp2_recovery_disposition_gate(
    wp2_recovery: Optional[Mapping],
) -> Optional[tuple[str, Optional[str], str]]:
    """Map a WP2 recovery verdict onto the online restaging control flow.

    R1-5 + R2-1: SAFE_STOP, DEFERRED_REOBSERVE and internal errors
    control the online flow, and every other outcome is handled
    deterministically fail-closed — a missing / non-Mapping /
    unknown-verdict record BLOCKS and may never fall through to a
    silent continue. Returns ``(status, failure_class, reason)`` when
    the restaging lifecycle must stop, or ``None`` only for the
    explicitly non-blocking verdicts.
    """

    if not isinstance(wp2_recovery, Mapping):
        return (
            "SAFE_STOP",
            None,
            "wp2_entry_failure_recovery_record_invalid:record is not a "
            "mapping; refusing to continue the recovery execution path",
        )
    verdict = str(wp2_recovery.get("verdict") or "")
    reasons = "; ".join(str(item) for item in wp2_recovery.get("reasons") or [])
    if verdict == "SAFE_STOP":
        production_class = "UNKNOWN"
        chain = wp2_recovery.get("chain") or []
        if isinstance(chain, list) and chain and isinstance(chain[0], Mapping):
            production_class = str(
                chain[0].get("production_failure_class") or "UNKNOWN"
            )
        # R2-1: HARD_SAFETY stays HARD_SAFETY and AUTHORIZATION stays
        # AUTHORIZATION (both block). UNKNOWN keeps no class hint so the
        # production classifier fail-closes on the payload facts.
        failure_class = (
            "AUTHORIZATION"
            if production_class == "AUTHORIZATION"
            else "HARD_SAFETY"
            if production_class == "HARD_SAFETY"
            else None
        )
        return (
            "SAFE_STOP",
            failure_class,
            f"wp2_entry_failure_recovery_safe_stop:{production_class}:{reasons}",
        )
    if verdict == "DEFERRED_REOBSERVE":
        return (
            "DEFERRED_REOBSERVE",
            "EVIDENCE",
            f"wp2_entry_failure_recovery_deferred_reobserve:{reasons}",
        )
    if verdict == "ERROR_FAIL_CLOSED":
        return (
            "SAFE_STOP",
            None,
            f"wp2_entry_failure_recovery_internal_error:{reasons}",
        )
    if verdict in _WP2_RECOVERY_NON_BLOCKING_VERDICTS:
        return None
    return (
        "SAFE_STOP",
        None,
        f"wp2_entry_failure_recovery_unknown_verdict:"
        f"{verdict or '<missing>'}; refusing to continue the recovery "
        "execution path",
    )


def _run_wp2_experience_recovery(
    *,
    args,
    task_id: str,
    session_id,
    run_identity,
    entry_result: dict,
    current_state: dict,
    target,
    user_instruction,
) -> dict:
    """WP2 experience-guided Entry failure recovery on live evidence.

    Pre-screened planning evidence only: fail-closed, time-bounded,
    never authorized. Any internal error is recorded as
    ``ERROR_FAIL_CLOSED``; the caller's disposition gate then blocks the
    current recovery execution path instead of silently continuing the
    baseline recovery.
    """

    if getattr(args, "wp2_recovery_disabled", False):
        return {
            "schema": WP2_ENTRY_FAILURE_RECOVERY_SCHEMA,
            "task_id": task_id,
            "verdict": "DISABLED_BY_FLAG",
            "planning_feasible": False,
            "execution_authorized": False,
            "parking_completed": False,
            "reasons": ["--wp2-recovery-disabled"],
            "restaging_candidate_handoff": {},
        }
    library = []
    source = getattr(args, "wp2_recovery_library", None)
    if source:
        from vln.memory.episode_retrieval import load_episode_library

        for path in (part.strip() for part in str(source).split(",")):
            if not path:
                continue
            episodes, _skipped = load_episode_library([Path(path)])
            library.extend(episodes)
    raw_budget = getattr(args, "wp2_recovery_max_selector_invocations", None)
    selector_budget = 6 if raw_budget is None else int(raw_budget)
    selector_budget_source = (
        "online_default" if raw_budget is None else "explicit"
    )
    raw_time_budget = getattr(args, "wp2_recovery_time_budget_s", None)
    time_budget_s = (
        WP2_RECOVERY_DEFAULT_TIME_BUDGET_S
        if raw_time_budget is None
        else float(raw_time_budget)
    )
    try:
        return run_wp2_entry_failure_recovery(
            task_id=task_id,
            entry_result=entry_result,
            current_state=current_state,
            obstacle_points=entry_result.get("obstacles") or (),
            target=target,
            session_id=session_id,
            run_identity=run_identity,
            user_instruction=user_instruction,
            episode_library=library,
            episode_library_source=source,
            max_selector_invocations=selector_budget,
            selector_budget_source=selector_budget_source,
            time_budget_s=time_budget_s,
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return {
            "schema": WP2_ENTRY_FAILURE_RECOVERY_SCHEMA,
            "task_id": task_id,
            "verdict": "ERROR_FAIL_CLOSED",
            "planning_feasible": False,
            "execution_authorized": False,
            "parking_completed": False,
            "reasons": [f"wp2_recovery_error:{type(error).__name__}:{error}"],
            "restaging_candidate_handoff": {},
        }


def _wp2_recovery_moved_vehicle(
    recovery, initial_state=None
) -> tuple[bool, dict]:
    """Detect ANY actual vehicle motion during the baseline recovery.

    R2-2: never trusts ``record["executed"]`` alone. Calibration
    execution, reposition attempts, endpoint displacement and recorded
    collision events are independent motion/state signals; any one of
    them invalidates the pre-recovery measurement/ego/obstacle state.
    """

    record = (recovery or {}).get("record") or {}
    if not isinstance(record, Mapping):
        record = {}
    executed = bool(record.get("executed"))
    total_moved = record.get("total_moved_m")
    moved_distance = (
        isinstance(total_moved, (int, float)) and float(total_moved) > 1e-3
    )
    attempts = record.get("attempts")
    attempt_motion = False
    if isinstance(attempts, list):
        for attempt in attempts:
            if isinstance(attempt, Mapping) and (
                attempt.get("executed") or attempt.get("motion_executed")
            ):
                attempt_motion = True
                break
    calibration = record.get("steering_calibration")
    calibration_executed = False
    if isinstance(calibration, Mapping):
        execution = calibration.get("execution")
        calibration_executed = (
            calibration.get("calibration_executed") is True
            or (
                isinstance(execution, Mapping)
                and execution.get("ok") is True
            )
        )
    endpoint = record.get("endpoint")
    endpoint_moved = False
    if (
        isinstance(endpoint, Mapping)
        and isinstance(endpoint.get("pose"), Mapping)
        and isinstance(initial_state, Mapping)
    ):
        try:
            endpoint_moved = (
                abs(
                    float(endpoint["pose"].get("x", 0.0))
                    - float(initial_state.get("x", 0.0))
                )
                > 0.05
                or abs(
                    float(endpoint["pose"].get("y", 0.0))
                    - float(initial_state.get("y", 0.0))
                )
                > 0.05
            )
        except (TypeError, ValueError):
            endpoint_moved = False
    signals = {
        "reposition_executed": executed,
        "total_moved_m": total_moved,
        "attempt_motion": attempt_motion,
        "calibration_executed": calibration_executed,
        "endpoint_displacement": endpoint_moved,
        "collision_events": len(record.get("collision_events") or []),
    }
    moved = bool(
        executed
        or moved_distance
        or attempt_motion
        or calibration_executed
        or endpoint_moved
        or signals["collision_events"]
    )
    return moved, {"moved": moved, **signals}


#: R2-3: phase-2 may ONLY run on a genuine baseline candidate-search
#: failure — the bounded search completed its domain and found no
#: executable staging pose. Authorization, evidence, deadline, budget,
#: route and post-reposition failures are NOT candidate-search failures.
_WP2_PHASE2_ELIGIBLE_BASELINE_REASONS = frozenset(
    {
        "no_executable_entry_staging_pose",
        "no_forward_feasible_staging",
    }
)


def _wp2_phase2_trigger_eligible(recovery) -> tuple[bool, str, dict]:
    """Classify the baseline recovery failure for phase-2 eligibility."""

    record = (recovery or {}).get("record") or {}
    if not isinstance(record, Mapping):
        record = {}
    reason = str((recovery or {}).get("reason") or record.get("reason") or "")
    info = {
        "baseline_reason": reason,
        "deadline_aborted": bool(
            record.get("deadline_aborted")
            or record.get("staging_deadline_aborted")
        ),
        "budget_aborted": bool(record.get("budget_aborted")),
        "collision_events": len(record.get("collision_events") or []),
    }
    if info["collision_events"]:
        return False, "baseline_collision", info
    if info["deadline_aborted"] or "telemetry_evidence_expired" in reason:
        return False, "baseline_deadline_or_evidence_expired", info
    if info["budget_aborted"] or "search_budget" in reason:
        return False, "baseline_budget_exhausted", info
    if "authorization_inactive" in reason:
        return False, "baseline_authorization_inactive", info
    if (
        "evidence_expired" in reason
        or "evidence_insufficient" in reason
        or "telemetry_evidence_unavailable" in reason
    ):
        return False, "baseline_evidence_invalid", info
    if "production_route_error" in reason or "no_entry_route_selector" in reason:
        return False, "baseline_production_route_failure", info
    if reason not in _WP2_PHASE2_ELIGIBLE_BASELINE_REASONS:
        return False, "baseline_failure_not_a_candidate_search_failure", info
    return True, "baseline_candidate_search_failure", info


def _wp2_pose_matches(pose_meta, world_pose, *, tolerance=1e-3) -> bool:
    if not isinstance(pose_meta, Mapping):
        return False
    try:
        return (
            abs(float(pose_meta.get("x")) - float(world_pose[0])) <= tolerance
            and abs(float(pose_meta.get("y")) - float(world_pose[1]))
            <= tolerance
        )
    except (TypeError, ValueError):
        return False


def _wp2_phase2_plan(wp2_recovery, target) -> dict:
    """Pure planning of the second-phase experience search (R1-2/R1-3).

    Converts the WP2 handoff's pre-screened candidate WORLD poses into
    production restaging offsets against the alignment reference the
    search uses, verifying ``candidate world pose == reconstructed
    world pose`` per candidate. Returns an executable plan (grid +
    explicit pose budget) or the recorded reason it must not run. Pure:
    no CARLA, no selector, no motion.
    """

    handoff = (wp2_recovery or {}).get("restaging_candidate_handoff") or {}
    candidates = handoff.get("candidates") or []
    if str((wp2_recovery or {}).get("verdict")) != "RECOVERY_CANDIDATES_READY":
        return {"invoked": False, "reason": "no_recovery_candidates"}
    if not candidates:
        return {"invoked": False, "reason": "empty_handoff"}
    target_meta = (
        target.to_metadata()
        if hasattr(target, "to_metadata")
        else dict(target) if isinstance(target, Mapping) else {}
    )
    reference_xy = target_meta.get("reference_xy")
    reference_heading = target_meta.get("reference_heading_rad")
    if (
        not isinstance(reference_xy, (list, tuple))
        or len(reference_xy) < 2
        or not isinstance(reference_heading, (int, float))
    ):
        return {"invoked": False, "reason": "reference_unavailable"}
    rows = []
    for candidate in candidates:
        world_pose = candidate.get("world_pose") or []
        if not isinstance(world_pose, (list, tuple)) or len(world_pose) < 3:
            return {
                "invoked": False,
                "reason": "handoff_world_pose_identity_verification_failed",
            }
        offsets = world_pose_to_restaging_offsets(
            world_pose,
            reference_xy=reference_xy,
            reference_heading_rad=float(reference_heading),
        )
        reconstructed = restaging_offsets_to_world_pose(
            offsets,
            reference_xy=reference_xy,
            reference_heading_rad=float(reference_heading),
        )
        position_match = all(
            abs(a - b) <= 1e-6
            for a, b in zip(world_pose[:2], reconstructed[:2])
        )
        heading_delta = abs(float(world_pose[2]) - float(reconstructed[2])) % (
            2 * math.pi
        )
        heading_match = (
            min(heading_delta, 2 * math.pi - heading_delta) <= 1e-6
        )
        rows.append(
            {
                "candidate_id": candidate.get("candidate_id"),
                "world_pose": list(world_pose),
                "restaging_offsets": {
                    "lateral_m": offsets[0],
                    "longitudinal_m": offsets[1],
                    "heading_deg": offsets[2],
                },
                "reconstructed_world_pose": [
                    round(value, 9) for value in reconstructed
                ],
                "world_pose_identity": bool(position_match and heading_match),
            }
        )
        if not (position_match and heading_match):
            return {
                "invoked": False,
                "reason": "handoff_world_pose_identity_verification_failed",
                "candidate_offset_mapping": rows,
            }
    lateral = tuple(
        sorted({round(row["restaging_offsets"]["lateral_m"], 6) for row in rows})
    )
    longitudinal = tuple(
        sorted(
            {
                round(row["restaging_offsets"]["longitudinal_m"], 6)
                for row in rows
            }
        )
    )
    heading = tuple(
        sorted({round(row["restaging_offsets"]["heading_deg"], 6) for row in rows})
    )
    pose_budget = len(lateral) * len(longitudinal) * len(heading)
    return {
        "invoked": True,
        "candidate_offset_mapping": rows,
        "grid": {
            "lateral_offsets_m": list(lateral),
            "longitudinal_offsets_m": list(longitudinal),
            "heading_offsets_deg": list(heading),
            "pose_count": pose_budget,
        },
        "max_poses": pose_budget,
    }


def _run_entry_restaging(
    *,
    session,
    ego,
    host_client,
    bridge,
    binding,
    binding_path: str,
    target,
    entry_result: dict,
    entry_dir: Path,
    host_session_id: str,
    host_context_revision,
    collision_events: list[dict],
    state: dict,
    approach_live,
    out_dir: Path,
    authorization_metadata,
    args,
    kernel_host,
    after_entry,
    operator_abort=None,
    calibration_experiment_id: str | None = None,
    require_calibration_only: bool = False,
    user_instruction: str | None = None,
) -> dict:
    """Production Entry restaging: staging discovery -> Kernel reposition ->
    fresh reobservation -> relocated Alignment completion -> Entry retry.

    The reposition search and executor are the existing Alignment recovery
    components; this function only connects the Entry lifecycle to them.  Each
    phase is still an Agent-Kernel ``parking.move`` permit.
    """

    record: dict = {
        "schema": "vln.cap18_03_08_17.entry_restaging.v1",
        "ok": False,
        "status": "NOT_RUN",
        "failure_class": None,
        "reason": None,
        "stages": [],
        "entry_motion": False,
    }
    # R10-IMPLEMENT-02-R1 (S1-A): carry the source Entry safety facts into
    # the restaging record BEFORE any early return, so a collided /
    # kernel-denied Entry keeps its hard-safety semantics even when the
    # restaging lifecycle classifies the refusal as ENTRY_PLANNING. The
    # task-continuation boundary extracts these facts and forces HARD_STOP.
    record["source_entry"] = {
        key: entry_result.get(key)
        for key in (
            "status",
            "decision",
            "entry_completed",
            "kernel_executions",
            "collision_events",
            "collision_count",
            "collision_event_count",
            "safety_failures",
            "safety_stop",
            "stop_reason",
            "operator_abort",
        )
        if entry_result.get(key) is not None
    }
    eligible, ineligible_reason, ineligible_class = restaging_eligibility(
        entry_result
    )
    if not eligible:
        record.update(
            reason=ineligible_reason, failure_class=ineligible_class
        )
        return record
    record["stages"].append("AUTHORIZATION_VALIDATION")
    try:
        authorization = _entry_restaging_authorization_from_metadata(
            authorization_metadata,
            target,
            host_session_id=host_session_id,
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        record.update(
            status="SAFE_STOP",
            reason=(
                "entry_restaging_authorization_invalid:"
                f"{type(error).__name__}:{error}"
            ),
            failure_class="AUTHORIZATION",
        )
        return record
    record["authorization"] = {
        "object_type": type(authorization).__name__,
        "authorization_id": authorization.authorization_id,
        "task_id": authorization.task_id,
        "target_id": authorization.target_id,
        "bay_id": authorization.bay_id,
        "slot_node_id": authorization.slot_node_id,
        "approach_node_id": authorization.approach_node_id,
        "decision": authorization.decision,
        "expires_at": authorization.expires_at,
        "revoked": bool(authorization.revoked),
    }
    suggestion = entry_result["entry_staging_suggestion"]

    out_dir.mkdir(parents=True, exist_ok=True)
    record["suggestion"] = {
        "pose": (suggestion.get("selected") or {}).get("pose"),
        "candidate_id": (suggestion.get("selected") or {}).get("candidate_id"),
        "route_length_m": (suggestion.get("selected") or {}).get("route_length_m"),
        "required_steer_deg": (suggestion.get("selected") or {}).get(
            "required_steer_deg"
        ),
        "evidence": suggestion.get("evidence"),
    }
    record["stages"].append("ENTRY_STAGING_DISCOVERY")

    collision_bp = session.world.get_blueprint_library().find(
        "sensor.other.collision"
    )
    collision_bp.set_attribute("role_name", "vln_cap08c02_restaging_collision")
    collision_sensor = session.world.spawn_actor(
        collision_bp, carla.Transform(), attach_to=ego
    )
    session.actors.append(collision_sensor)
    collision_lock = threading.Lock()

    def _on_collision(event):
        try:
            item = {
                "frame": int(session.world.get_snapshot().frame),
                "other_actor_id": int(event.other_actor.id),
                "other_actor_type": event.other_actor.type_id,
                "normal_impulse": {
                    "x": round(float(event.normal_impulse.x), 4),
                    "y": round(float(event.normal_impulse.y), 4),
                    "z": round(float(event.normal_impulse.z), 4),
                },
            }
        except Exception as error:  # noqa: BLE001 - diagnostic fail-closed
            item = {"error": f"{type(error).__name__}: {error}"}
        with collision_lock:
            collision_events.append(item)

    collision_sensor.listen(_on_collision)
    try:
        align03.SESSION_ID = host_session_id
        align03.CONTEXT_REVISION = host_context_revision
        align03.PARKING_CONTEXT = session01._context_payload(state)
        measurement, current_state, samples = align03._measure(
            session, ego, target
        )
        record["initial"] = {
            "measurement": measurement.to_metadata(),
            "state": {
                "x": current_state["x"],
                "y": current_state["y"],
                "yaw_deg": current_state["yaw_deg"],
                "speed": current_state["speed"],
                "frame": current_state.get("frame"),
            },
        }
        # CAP-SIM-LOOP-15-WP1 (+R1): experience-guided Entry failure
        # recovery on the live measurement. Pre-screened planning
        # evidence only: the verdict CONTROLS the flow below (SAFE_STOP
        # / DEFERRED_REOBSERVE / internal error block the current
        # recovery execution path), and pre-screened candidate world
        # poses are handed to a separate second-phase search AFTER the
        # unchanged baseline search — never merged into the baseline
        # grid, so the 105 baseline candidates keep their search
        # opportunity.
        record["stages"].append("WP2_EXPERIENCE_RECOVERY")
        wp2_recovery = _run_wp2_experience_recovery(
            args=args,
            task_id=TASK_ID,
            session_id=host_session_id,
            run_identity=str(out_dir),
            entry_result=entry_result,
            current_state=current_state,
            target=target,
            user_instruction=user_instruction,
        )
        record["wp2_recovery"] = wp2_recovery
        try:
            session01._write_json(out_dir / "wp2_recovery.json", wp2_recovery)
        except Exception as write_error:  # noqa: BLE001 - evidence write only
            record["wp2_recovery_write_error"] = (
                f"{type(write_error).__name__}: {write_error}"
            )
        wp2_block = _wp2_recovery_disposition_gate(wp2_recovery)
        if wp2_block is not None:
            block_status, block_class, block_reason = wp2_block
            record.update(
                status=block_status,
                reason=block_reason,
                failure_class=block_class,
            )
            return record
        record["stages"].append("STAGING_FEASIBILITY_VALIDATION")
        recovery = align03._execute_wide_reposition_recovery(
            session=session,
            ego=ego,
            target=target,
            binding=binding,
            authorization=authorization,
            out_dir=out_dir,
            measurement=measurement,
            state=current_state,
            samples=samples,
            collision_events=collision_events,
            round_records=[],
            all_trace_poses=[],
            host_client=host_client,
            bridge=bridge,
            alignment_handler=align03.make_alignment_handler(
                session=session, ego=ego, out_dir=out_dir
            ),
            max_attempts=2,
            region_margin_m=0.0,
            max_lateral_worsening_m=None,
            # Baseline search grid: the unchanged production fine grid
            # (R1-3). Experience candidates are NEVER merged into this
            # grid; they run in a separate second phase below.
            lateral_offsets=ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
            longitudinal_offsets=ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
            heading_offsets_deg=ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG,
            require_tracking_preview=True,
            max_poses=ENTRY_STAGING_SEARCH_MAX_POSES,
            max_reachable_maneuvers=0,
            operator_abort=operator_abort,
        )
        restaging_calibration_record = (
            recovery.get("record") or {}
        ).get("steering_calibration")
        if isinstance(restaging_calibration_record, Mapping) and (
            restaging_calibration_record
        ):
            execution = restaging_calibration_record.get("execution")
            if (
                restaging_calibration_record.get("calibration_executed") is True
                or (
                    isinstance(execution, Mapping)
                    and execution.get("ok") is True
                )
            ):
                require_calibration_only = True
                calibration_experiment_id = (
                    restaging_calibration_record.get("experiment_id")
                    or calibration_experiment_id
                )
        # CAP-SIM-LOOP-15-WP1-R1 (R1-3): second-phase experience search.
        # Runs only when the UNCHANGED baseline search found nothing and
        # the WP2 verdict handed over pre-screened candidate world
        # poses. The baseline 105-candidate grid keeps its full search
        # opportunity; experience candidates are an explicit incremental
        # phase with its own bounded pose budget, converted to restaging
        # offsets against the SAME alignment reference the search uses
        # (world-pose identity verified per candidate before searching).
        wp2_phase2: dict = {"invoked": False, "reason": None}
        record["wp2_phase2_search"] = wp2_phase2
        if recovery.get("ok"):
            wp2_phase2["reason"] = "baseline_search_succeeded"
        else:
            # R2-2: ANY actual motion (reposition, calibration, endpoint
            # displacement, collision) invalidates the pre-recovery
            # measurement/ego/obstacle state — phase-2 on that old state
            # is forbidden until a fresh re-observation exists.
            moved, motion_signals = _wp2_recovery_moved_vehicle(
                recovery, current_state
            )
            # R2-3: phase-2 only on a genuine baseline candidate-search
            # failure; authorization/evidence/deadline/budget/collision/
            # route failures never trigger it.
            trigger_eligible, trigger_reason, trigger_info = (
                _wp2_phase2_trigger_eligible(recovery)
            )
            wp2_phase2["baseline"] = {
                "reason": trigger_info.get("baseline_reason"),
                "trigger_eligible": trigger_eligible,
                "trigger_reason": trigger_reason,
                "motion_state": motion_signals,
            }
            phase2_plan = _wp2_phase2_plan(wp2_recovery, target)
            if not trigger_eligible:
                wp2_phase2["reason"] = trigger_reason
            elif moved:
                wp2_phase2["reason"] = (
                    "baseline_motion_requires_reobservation_before_phase2"
                )
            elif not phase2_plan.get("invoked"):
                wp2_phase2["reason"] = phase2_plan.get("reason")
            else:
                phase2_lateral = tuple(
                    phase2_plan["grid"]["lateral_offsets_m"]
                )
                phase2_longitudinal = tuple(
                    phase2_plan["grid"]["longitudinal_offsets_m"]
                )
                phase2_heading = tuple(
                    phase2_plan["grid"]["heading_offsets_deg"]
                )
                phase2_pose_budget = int(phase2_plan["max_poses"])
                wp2_phase2.update(
                    {
                        "invoked": True,
                        "candidate_offset_mapping": phase2_plan[
                            "candidate_offset_mapping"
                        ],
                        "grid": phase2_plan["grid"],
                        "budgets": {
                            "max_poses": phase2_pose_budget,
                            "selector_invocations": (
                                "ENTRY_STAGING_SEARCH_MAX_SELECTOR_"
                                "INVOCATIONS (production, unchanged)"
                            ),
                        },
                        "baseline_preserved": {
                            "grid": (
                                "ENTRY_RESTAGING_FINE_* (unchanged 105-"
                                "candidate baseline searched first)"
                            ),
                            "baseline_result": {
                                "ok": bool(recovery.get("ok")),
                                "reason": recovery.get("reason"),
                            },
                        },
                    }
                )
                phase2_dir = out_dir / "wp2_phase2"
                phase2_dir.mkdir(parents=True, exist_ok=True)
                session01._write_json(
                    out_dir / "recovery_phase1.json",
                    recovery.get("record") or {},
                )
                recovery = align03._execute_wide_reposition_recovery(
                    session=session,
                    ego=ego,
                    target=target,
                    binding=binding,
                    authorization=authorization,
                    out_dir=phase2_dir,
                    measurement=measurement,
                    state=current_state,
                    samples=samples,
                    collision_events=collision_events,
                    round_records=[],
                    all_trace_poses=[],
                    host_client=host_client,
                    bridge=bridge,
                    alignment_handler=align03.make_alignment_handler(
                        session=session, ego=ego, out_dir=phase2_dir
                    ),
                    max_attempts=2,
                    region_margin_m=0.0,
                    max_lateral_worsening_m=None,
                    lateral_offsets=phase2_lateral,
                    longitudinal_offsets=phase2_longitudinal,
                    heading_offsets_deg=phase2_heading,
                    require_tracking_preview=True,
                    max_poses=phase2_pose_budget,
                    max_reachable_maneuvers=0,
                    operator_abort=operator_abort,
                )
                phase2_record = recovery.get("record") or {}
                evaluated = phase2_record.get("evaluated_candidates")
                unevaluated = phase2_record.get("unevaluated_candidates")
                selected_pose = (
                    (phase2_record.get("selected_staging") or {}).get("pose")
                    if isinstance(
                        phase2_record.get("selected_staging"), Mapping
                    )
                    else None
                )
                for row in phase2_plan["candidate_offset_mapping"]:
                    world_pose = row["world_pose"]
                    row["phase2_disposition"] = {
                        "audited_by_production_search": any(
                            _wp2_pose_matches(
                                (
                                    candidate.get("pose")
                                    if isinstance(candidate, Mapping)
                                    else None
                                ),
                                world_pose,
                            )
                            for candidate in (evaluated or [])
                            if isinstance(candidate, Mapping)
                        ),
                        "selected_by_production_search": _wp2_pose_matches(
                            selected_pose, world_pose
                        ),
                        "executable_claim": (
                            "only production-selector-audited and selected "
                            "candidates are executable; unaudited "
                            "candidates are recorded, never claimed"
                        ),
                    }
                wp2_phase2["outcome"] = {
                    "ok": bool(recovery.get("ok")),
                    "reason": recovery.get("reason"),
                    "executed": bool(
                        (recovery.get("record") or {}).get("executed")
                    ),
                }
                wp2_phase2["accounting"] = {
                    "generated_candidates": int(
                        phase2_plan["grid"]["pose_count"]
                    ),
                    "audited_by_production_selector": (
                        len(evaluated)
                        if isinstance(evaluated, list)
                        else None
                    ),
                    "not_audited": (
                        len(unevaluated)
                        if isinstance(unevaluated, list)
                        else None
                    ),
                    "note": (
                        "counts come from the production search record; "
                        "unaudited candidates are never presented as "
                        "executable"
                    ),
                }
        # Restaging phases spend Agent-Kernel permits and advance the Session
        # Context revision. Reobservation and the Entry retry must send the
        # Host's current revision, not the pre-restaging value.
        sync_request_id = f"{TASK_ID}-entry-restaging-session-get"
        sync_response = None
        if host_client is not None:
            try:
                sync_response = _session_get(
                    host_client, host_session_id, sync_request_id
                )
            except Exception as error:  # noqa: BLE001 - fail closed
                sync_response = {
                    "accepted": False,
                    "error": f"{type(error).__name__}: {error}",
                }
        if (
            isinstance(sync_response, Mapping)
            and sync_response.get("accepted") is True
            and sync_response.get("observation_status") == "success"
            and isinstance(sync_response.get("context_revision"), int)
        ):
            align03.CONTEXT_REVISION = entry04.CONTEXT_REVISION
            record["post_restaging_context_revision"] = {
                "context_revision": entry04.CONTEXT_REVISION,
                "request_id": sync_request_id,
            }
        elif recovery.get("ok"):
            detail = (
                "host_client_unavailable"
                if host_client is None
                else str(
                    (sync_response or {}).get("error")
                    or "session.get did not return a context revision"
                )
            )
            record.update(
                status="SAFE_STOP",
                reason=(
                    "entry_restaging_session_revision_sync_failed:"
                    f"{detail}"
                ),
                failure_class="EXECUTION",
            )
            return record
        recovery_record = recovery.get("record") or {}
        session01._write_json(out_dir / "recovery.json", recovery_record)
        record["recovery"] = {
            "ok": recovery.get("ok"),
            "reason": recovery.get("reason"),
            "executed": recovery_record.get("executed"),
            "total_moved_m": recovery_record.get("total_moved_m"),
            "selected_staging": recovery_record.get("selected_staging"),
            "endpoint": recovery_record.get("endpoint"),
            "entry_feasibility_after_reposition": recovery_record.get(
                "entry_feasibility_after_reposition"
            ),
            "steering_evidence": recovery_record.get("steering_evidence"),
        }
        record["relocated_alignment_target"] = (
            recovery.get("target").to_metadata()
            if recovery.get("target") is not None
            else None
        )
        if not recovery.get("ok"):
            record.update(
                status="SAFE_STOP",
                reason=str(recovery.get("reason")),
                failure_class=restaging_failure_class(
                    str(recovery.get("reason"))
                ),
            )
            return record
        relocated = recovery["target"]
        final_measurement = recovery["measurement"]
        final_state = recovery["state"]
        final_verification = align03.verify_alignment(
            relocated,
            binding=binding,
            measurement=final_measurement,
            collision_count=len(collision_events),
        )
        record["final_measurement"] = final_measurement.to_metadata()
        record["final_state"] = {
            "x": final_state["x"],
            "y": final_state["y"],
            "yaw_deg": final_state["yaw_deg"],
            "speed": final_state["speed"],
            "frame": final_state.get("frame"),
        }
        record["final_verification"] = final_verification.to_metadata()
        if not final_verification.completed:
            record.update(
                status="SAFE_STOP",
                reason=(
                    "restaged alignment verification failed: "
                    + ",".join(final_verification.reasons)
                ),
                failure_class="ALIGNMENT",
            )
            return record
        record["stages"].append("RESTAGING_COMPLETION_VERIFICATION")

        reobservation = _run_restaging_reobservation(
            session=session,
            ego=ego,
            out_dir=out_dir / "reobservation",
            binding=binding,
            approach_live=approach_live,
            host_client=host_client,
            session_id=host_session_id,
            state=state,
            collision_count=len(collision_events),
            restaging_final_state=final_state,
        )
        verification_object = reobservation.pop(
            "verification_object", None
        )
        authorization_object = reobservation.pop(
            "authorization_object", None
        )
        record["reobservation"] = reobservation
        record["stages"].append("FRESH_REOBSERVATION")
        if (
            not reobservation.get("ok")
            or verification_object is None
            or authorization_object is None
        ):
            record.update(
                status="SAFE_STOP",
                reason=(
                    "restaging reobservation did not authorize Entry: "
                    + ", ".join(reobservation.get("reasons") or ())
                ),
                failure_class="REOBSERVATION",
            )
            return record
        record["stages"].append("TARGET_OCCUPANCY_GEOMETRY_REVALIDATION")

        # Image capture advances the CARLA world by tens of frames, so the
        # pose measured before Reobservation is not guaranteed to be the
        # current stopped endpoint. Re-read and re-verify the actual vehicle
        # pose now; Entry must never be rebuilt from a stale or predicted
        # endpoint.
        (
            post_reobservation_measurement,
            post_reobservation_state,
            post_reobservation_samples,
        ) = align03._measure(session, ego, relocated)
        post_reobservation_verification = align03.verify_alignment(
            relocated,
            binding=binding,
            measurement=post_reobservation_measurement,
            collision_count=len(collision_events),
        )
        record["post_reobservation_measurement"] = (
            post_reobservation_measurement.to_metadata()
        )
        record["post_reobservation_state"] = {
            "x": post_reobservation_state["x"],
            "y": post_reobservation_state["y"],
            "yaw_deg": post_reobservation_state["yaw_deg"],
            "speed": post_reobservation_state["speed"],
            "frame": post_reobservation_state.get("frame"),
        }
        record["post_reobservation_verification"] = (
            post_reobservation_verification.to_metadata()
        )
        if not post_reobservation_verification.completed:
            record.update(
                status="SAFE_STOP",
                reason=(
                    "post-reobservation alignment verification failed: "
                    + ",".join(post_reobservation_verification.reasons)
                ),
                failure_class="ALIGNMENT",
            )
            return record
        final_measurement = post_reobservation_measurement
        final_state = post_reobservation_state
        final_verification = post_reobservation_verification
        record["final_measurement"] = final_measurement.to_metadata()
        record["final_state"] = {
            "x": final_state["x"],
            "y": final_state["y"],
            "yaw_deg": final_state["yaw_deg"],
            "yaw_rad": final_state["yaw_rad"],
            "speed": final_state["speed"],
            "frame": final_state.get("frame"),
        }
        record["final_verification"] = final_verification.to_metadata()
        record["stages"].append("POST_REOBSERVATION_ENDPOINT_REVALIDATION")

        # WP1/WP3 final gate: after fresh Reobservation and target/occupancy/
        # geometry revalidation, rebuild the production Entry route from the
        # measured stopped pose and run the same selector the Entry stage uses.
        # The nominal staging plan is never reused as the Entry start.
        align03._write_live_transaction_snapshot(bridge, out_dir)
        live_snapshot = out_dir / "kernel_bridge_transactions.live.jsonl"
        alignment_snapshot = (
            out_dir.parent / "alignment" / "kernel_bridge_transactions.jsonl"
        )
        entry_evidence_path = (
            out_dir / "alignment" / "kernel_bridge_transactions.jsonl"
        )
        gate_evidence, gate_evidence_meta = _build_restaged_entry_evidence(
            session=session,
            ego=ego,
            paths=[alignment_snapshot, live_snapshot],
            out_path=entry_evidence_path,
            source_episode_id=str(out_dir.parent.name),
            calibration_experiment_id=calibration_experiment_id,
            require_calibration_only=require_calibration_only,
            session_id=host_session_id,
        )
        record["final_entry_evidence"] = gate_evidence_meta
        measured_pose = (
            float(final_state["x"]),
            float(final_state["y"]),
            float(final_state["yaw_rad"]),
        )
        if gate_evidence is None:
            gate = {
                "schema": "vln.carla.production_entry_qualification.v1",
                "ok": False,
                "reasons": [
                    "telemetry_evidence_unavailable:"
                    + str(gate_evidence_meta.get("error"))
                ],
                "pose": {
                    "x": measured_pose[0],
                    "y": measured_pose[1],
                    "yaw_deg": math.degrees(measured_pose[2]),
                },
            }
        else:
            qualification = qualify_production_entry_route(
                task_id=TASK_ID,
                start_pose=measured_pose,
                entry_route_selector=ENTRY_ROUTE_SELECTORS[
                    (binding.bay_id, binding.slot_node_id)
                ],
                entry_route_selector_source="ENTRY_ROUTE_SELECTORS",
                obstacle_points=target.obstacle_points,
                closed_loop_evidence=gate_evidence,
                evidence_expectation=align03._entry_expectation(
                    session, ego
                ),
                tolerances=entry04.EntryTolerances(),
                budget=entry04.EntryBudget(),
                require_tracking_preview=True,
            )
            gate = qualification.to_metadata()
        gate_reasons = list(gate.get("reasons") or ())
        if float(final_state["speed"]) >= float(
            target.tolerances.stop_speed_mps
        ):
            gate_reasons.append(
                f"measured_pose_not_stopped:{final_state['speed']}"
            )
        if collision_events:
            gate_reasons.append(
                f"restaging_collisions:{len(collision_events)}"
            )
        gate["ok"] = bool(gate.get("ok")) and not gate_reasons
        gate["reasons"] = list(dict.fromkeys(gate_reasons))
        record["final_entry_gate"] = gate
        session01._write_json(out_dir / "final_entry_gate.json", gate)
        record["stages"].append("MEASURED_POSE_ENTRY_REBUILD")
        record["stages"].append("FINAL_ENTRY_GATE")
        if not gate["ok"]:
            record.update(
                status="SAFE_STOP",
                reason=(
                    "entry_not_executable_after_restaging:"
                    + ",".join(gate["reasons"])
                ),
                failure_class="ENTRY_PLANNING",
            )
            return record

        try:
            alignment_authorization = align03.authorize_alignment(
                authorization_object,
                relocated,
                binding=binding,
                verification_observation_hashes=(
                    verification_object.observation_image_hashes
                ),
                task_id=ENTRY_RESTAGING_TASK_ID,
                ttl_s=1800.0,
                budget=align03.AlignmentBudget(max_rounds=4),
            )
            alignment_authorization = (
                align03.consume_alignment_authorization(
                    alignment_authorization,
                    task_id=ENTRY_RESTAGING_TASK_ID,
                    target_id=relocated.target_id,
                    bay_id=relocated.bay_id,
                    slot_node_id=relocated.slot_node_id,
                    approach_node_id=relocated.approach_node_id,
                )
            )
        except Exception as error:  # noqa: BLE001 - fail closed
            record.update(
                status="SAFE_STOP",
                reason=(
                    "restaged alignment authorization failed: "
                    f"{type(error).__name__}: {error}"
                ),
                failure_class="AUTHORIZATION",
            )
            return record

        finished_utc = datetime.now(timezone.utc).isoformat()
        alignment_result_payload = {
            "schema": "vln.cap07b03.result.v1",
            "skill": "vln.parking.alignment",
            "task_id": ENTRY_RESTAGING_TASK_ID,
            "started_utc": finished_utc,
            "finished_utc": finished_utc,
            "status": "PASS",
            "decision": "ALIGNMENT_COMPLETED",
            "final_state": final_state,
            "final_measurement": final_measurement.to_metadata(),
            "final_verification": final_verification.to_metadata(),
            "collision_events": list(collision_events),
            "target": relocated.to_metadata(),
            "binding": (
                binding.to_metadata()
                if hasattr(binding, "to_metadata")
                else {}
            ),
            "alignment_authorization": alignment_authorization.to_metadata(),
            "source": (
                "Entry restaging completion at the relocated production "
                "staging target"
            ),
        }
        alignment_result_path = out_dir / "alignment_result.json"
        alignment_auth_path = out_dir / "alignment_authorization.json"
        session01._write_json(alignment_result_path, alignment_result_payload)
        session01._write_json(
            alignment_auth_path, alignment_authorization.to_metadata()
        )
        record["alignment_completion"] = {
            "result_path": str(alignment_result_path),
            "authorization_path": str(alignment_auth_path),
            "authorization_id": alignment_authorization.authorization_id,
            "relocated_target": relocated.to_metadata(),
        }
        record["stages"].append("ENTRY_REPLANNING")

        entry_retry_dir = out_dir / "entry_retry"
        entry_retry_dir.mkdir(parents=True, exist_ok=True)
        # The Entry stage resolves its fresh steering evidence relative to its
        # own run root. The final gate already published the deduplicated,
        # phase-qualified same-episode transactions there; never replace that
        # file with the (possibly partial) live snapshot.
        entry04.PARKING_CONTEXT = session01._context_payload(state)
        retry_args = [
            "--host", args.host,
            "--port", str(args.port),
            "--kernel-host", str(kernel_host),
            "--output-dir", str(entry_retry_dir),
            "--alignment-result", str(alignment_result_path),
            "--alignment-authorization", str(alignment_auth_path),
            "--binding-json", str(binding_path),
            "--geometry-probe", str(GEOMETRY_PROBE),
            "--kernel-exec-timeout-ms", str(args.kernel_exec_timeout_ms),
            "--ttl-s", "1800",
        ]
        retry_code = entry04.main(
            retry_args,
            runtime={
                "session": session,
                "ego": ego,
                "host_client": host_client,
                "bridge": bridge,
            },
            after_entry=after_entry,
        )
        retry_result = (
            json.loads(
                (entry_retry_dir / "result.json").read_text(encoding="utf-8")
            )
            if (entry_retry_dir / "result.json").is_file()
            else None
        )
        entry_motion = bool(
            retry_result
            and (
                int(retry_result.get("kernel_executions") or 0) > 0
                or (retry_result.get("entry_completed") is True)
            )
        )
        record["entry_retry"] = {
            "exit_code": retry_code,
            "entry_motion": entry_motion,
            "result": retry_result,
        }
        record["entry_motion"] = entry_motion
        record["stages"].append("ENTRY_EXECUTION")
        record["ok"] = bool(
            retry_code == 0
            and retry_result is not None
            and retry_result.get("entry_completed") is True
        )
        record["status"] = "ENTRY_COMPLETED" if record["ok"] else "SAFE_STOP"
        if not record["ok"]:
            record["failure_class"] = (
                "ENTRY_EXECUTION" if entry_motion else "ENTRY_PLANNING"
            )
            record["reason"] = "Entry retry rejected: " + str(
                (retry_result or {}).get("error")
                or (retry_result or {}).get("decision")
            )
        return record
    finally:
        try:
            collision_sensor.stop()
            collision_sensor.destroy()
        except Exception:
            pass
        try:
            session.actors.remove(collision_sensor)
        except ValueError:
            pass


def _run_binding(
    *,
    session,
    ego,
    out_dir: Path,
    parsed_instruction,
    target_bay_id: str,
    target_slot_node_id: str,
    recovery_max_views: int = RECOVERY_MAX_VIEWS,
    recovery_min_vacant: int = RECOVERY_MIN_AGREEING_VACANT,
    max_new_tokens: int = 1024,
    enable_thinking: bool = True,
    preflight: Optional[BindingPreflightResult] = None,
) -> dict:
    """Bounded real-image binding with one cross-source occupancy assessment.

    Every ordinary binding round becomes TargetOccupancyEvidence. A normal
    target binding is accepted only when the unified assessment has enough
    independent VACANT evidence. Otherwise bounded target-only recovery views
    are added to the same evidence set and the final assessment decides.

    When a Session preflight is supplied, only views it marked
    ``PREFLIGHT_VISIBLE`` are attempted. The preflight never decides occupancy
    and a generic refusal reason always keeps the formal decision code.
    """

    if preflight is not None and preflight.status != PREFLIGHT_PASS:
        raise RuntimeError(
            "binding preflight is blocking; no binding views may be captured"
        )

    # Clear high views run first.  A deep bay next to an occupied bay is
    # physically occluded from the low views; those views cannot prove VACANT
    # but can still veto with a model OCCUPIED answer.  The two high views are
    # 0.02-0.03 critical LOS occlusion at the valid w7 start and see the whole
    # bay, so the formal two-independent-VACANT contract can be met before the
    # occluded low views are asked for a judgement.  At w6 the high views are
    # still occluded and all views are excluded, preserving the safe refusal.
    _view_state = _state(session, ego)
    views = _binding_views_for_target(
        NORMAL_BINDING_VIEWS,
        ego_xy=(float(_view_state["x"]), float(_view_state["y"])),
        ego_yaw_deg=float(_view_state["yaw_deg"]),
        target_bay_id=target_bay_id,
    )
    attempts = []
    normal_evidence = []
    normal_identities = []
    normal_assessment = None
    selected = None
    target_candidate = None
    for index, (name, offset, pitch, yaw, fov) in enumerate(views):
        if preflight is not None and not preflight.allows(name):
            continue
        backend = ZDTaichuServerBackend(
            max_new_tokens=max_new_tokens,
            timeout=240.0,
            temperature=0.0,
            enable_thinking=enable_thinking,
        )
        binding, record = binder.run_binding_round(
            session,
            ego,
            request=parsed_instruction,
            round_index=0,
            prior=None,
            backend=backend,
            out_dir=out_dir,
            fov=fov,
            camera_offset=offset,
            camera_pitch=pitch,
            camera_yaw=yaw,
            label_order="near_to_far",
            name=f"round_{index:02d}_{name}",
        )
        attempt = {
            "attempt": index + 1,
            "view": name,
            "camera_offset": list(offset),
            "camera_pitch": pitch,
            "camera_yaw": yaw,
            "fov": fov,
            "binding": binding.to_metadata(),
            "model_text": record.get("model_text"),
            "overlay": record.get("overlay_png"),
            "raw_image": (record.get("camera") or {}).get("raw_png"),
            "frame_id": (record.get("camera") or {}).get("image_frame"),
            "timestamp": record.get("timestamp"),
            "image_sha256": record.get("overlay_png_sha256"),
            "raw_image_sha256": (record.get("camera") or {}).get(
                "raw_png_sha256"
            ),
            "candidate_quality": record.get("candidate_quality"),
        }
        built = binder.build_normal_binding_evidence(
            record,
            attempt_index=index + 1,
            view=name,
            target_bay_id=target_bay_id,
            target_slot_node_id=target_slot_node_id,
        )
        if built is not None:
            evidence, identity = built
            normal_evidence.append(evidence)
            normal_identities.append(identity)
            attempt["evidence"] = evidence.to_metadata()
            attempt["identity"] = identity.to_metadata()
        attempts.append(attempt)
        if (
            binding.status == "bound"
            and binding.executable
            and binding.bay_id == target_bay_id
            and binding.slot_node_id == target_slot_node_id
        ):
            target_candidate = (binding, record, attempt)
        if normal_evidence:
            with span(
                "binding.assessment",
                metadata={
                    "phase": "normal",
                    "evidence_count": len(normal_evidence),
                    "min_views": recovery_min_vacant,
                },
            ) as assessment_span:
                normal_assessment = assess_target_occupancy(
                    normal_evidence,
                    target_bay_id=target_bay_id,
                    target_slot_node_id=target_slot_node_id,
                    identity_observations=normal_identities,
                    current_frame=max(item.frame_id for item in normal_evidence),
                    min_views=recovery_min_vacant,
                    max_frame_age=300,
                )
                assessment_span.set(
                    occupancy=normal_assessment.occupancy,
                    sufficient=normal_assessment.sufficient,
                    decision_code=normal_assessment.decision_code,
                    accepted=normal_assessment.accepted_count,
                    excluded=normal_assessment.excluded_count,
                )
            attempt["assessment"] = normal_assessment.to_metadata()
            if (
                normal_assessment.occupancy == RECOVERY_VACANT
                and normal_assessment.sufficient
                and target_candidate is not None
            ):
                selected = target_candidate
                break
    recovery = None
    final_assessment = normal_assessment
    if selected is None:
        recovery = _run_binding_recovery(
            session=session,
            ego=ego,
            out_dir=out_dir,
            parsed_instruction=parsed_instruction,
            target_bay_id=target_bay_id,
            target_slot_node_id=target_slot_node_id,
            normal_attempts=attempts,
            normal_evidence=normal_evidence,
            normal_identities=normal_identities,
            max_views=recovery_max_views,
            min_agreeing_vacant=recovery_min_vacant,
            max_new_tokens=max_new_tokens,
            enable_thinking=enable_thinking,
            allowed_views=(
                None
                if preflight is None
                else tuple(
                    name
                    for name in preflight.selected_view_names
                    if name
                    not in {entry[0] for entry in NORMAL_BINDING_VIEWS}
                )
            ),
        )
        attempts.extend(recovery["attempts"])
        final_assessment = recovery["assessment"]
        if recovery["ok"]:
            selected = (
                recovery["binding"],
                recovery["record"],
                recovery["attempts"][-1],
            )
    session01._write_json(
        out_dir / "binding_attempts.json",
        {
            "attempts": attempts,
            "recovery": None if recovery is None else recovery["summary"],
            "normal_assessment": (
                None
                if normal_assessment is None
                else normal_assessment.to_metadata()
            ),
            "final_assessment": (
                None
                if final_assessment is None
                else final_assessment.to_metadata()
            ),
        },
    )
    if selected is None:
        refused = (
            final_assessment is not None
            and final_assessment.occupancy == RECOVERY_OCCUPIED
        )
        diagnostics = (
            None
            if final_assessment is None
            else assessment_diagnostics(final_assessment)
        )
        evidence = _unique_evidence(
            list(normal_evidence)
            + list(() if recovery is None else recovery.get("evidence", ()))
        )
        identities = _unique_evidence(
            list(normal_identities)
            + list(() if recovery is None else recovery.get("identities", ()))
        )
        detail = ""
        if final_assessment is not None and diagnostics is not None:
            detail = (
                f": decision_code={final_assessment.decision_code}; "
                f"reason_codes={','.join(diagnostics['reason_codes'][:12])}"
            )
        return {
            "ok": False,
            "occupancy_evidence": tuple(evidence),
            "identity_observations": tuple(identities),
            "binding": None,
            "binding_metadata": None,
            "binding_path": None,
            "record": None,
            "attempts": attempts,
            "recovery": None if recovery is None else recovery["summary"],
            "recovery_context": (
                None if recovery is None else recovery["context_summary"]
            ),
            "assessment": (
                None
                if final_assessment is None
                else final_assessment.to_metadata()
            ),
            "assessment_summary": (
                None
                if final_assessment is None
                else final_assessment.to_summary()
            ),
            "normal_assessment": (
                None
                if normal_assessment is None
                else normal_assessment.to_metadata()
            ),
            "normal_assessment_summary": (
                None
                if normal_assessment is None
                else normal_assessment.to_summary()
            ),
            "diagnostics": diagnostics,
            "reason": (
                "unified occupancy evidence refused "
                f"{target_bay_id}/{target_slot_node_id}{detail}"
                if refused
                else "unified occupancy evidence did not bind "
                f"{target_bay_id}/{target_slot_node_id}{detail}"
            ),
        }
    binding, record, attempt = selected
    assert_binding_matches_target(
        binding,
        target_bay_id=target_bay_id,
        target_slot_node_id=target_slot_node_id,
    )
    if recovery is None and final_assessment is not None:
        binding = replace(
            binding,
            evidence={
                **(binding.evidence or {}),
                "evidence_source": "NORMAL_BINDING",
                "target_occupancy_assessment": final_assessment.to_metadata(),
            },
        )
        attempt["binding"] = binding.to_metadata()
    binding_path = out_dir / "binding.json"
    session01._write_json(binding_path, binding.to_metadata())
    session01._write_json(out_dir / "binding_round.json", record)
    evidence = _unique_evidence(
        list(normal_evidence)
        + list(() if recovery is None else recovery.get("evidence", ()))
    )
    identities = _unique_evidence(
        list(normal_identities)
        + list(() if recovery is None else recovery.get("identities", ()))
    )
    return {
        "ok": True,
        "occupancy_evidence": tuple(evidence),
        "identity_observations": tuple(identities),
        "binding": binding,
        "binding_metadata": binding.to_metadata(),
        "binding_path": str(binding_path),
        "record": record,
        "attempts": attempts,
        "recovery": None if recovery is None else recovery["summary"],
        "recovery_context": (
            None if recovery is None else recovery["context_summary"]
        ),
        "assessment": (
            None if final_assessment is None else final_assessment.to_metadata()
        ),
        "assessment_summary": (
            None if final_assessment is None else final_assessment.to_summary()
        ),
        "normal_assessment": (
            None
            if normal_assessment is None
            else normal_assessment.to_metadata()
        ),
        "normal_assessment_summary": (
            None
            if normal_assessment is None
            else normal_assessment.to_summary()
        ),
        "selected_attempt": attempt.get("attempt"),
        "selected_view": attempt.get("view"),
    }


def _plan_target_staging(*, scenario, binding) -> object:
    """Plan the declared staging endpoint for a non-bay03 target."""

    graph = underground_carpark_parking_graph()
    approach_node = approach_node_for_slot(binding.slot_node_id)
    path, status = graph.astar(scenario.start_node, approach_node)
    if path is None:
        evidence = {
            "slot_node_id": binding.slot_node_id,
            "approach_node_id": approach_node,
            "start_node": scenario.start_node,
            "astar_status": status,
        }
        raise StagingEndpointError(
            {
                **evidence,
                "reasons": [f"route_unavailable:{status}"],
                "reason": "no graph route from the scenario start to the "
                "staging approach node",
            }
        )
    route_points = graph.points(path)
    obstacles = _load_obstacles(GEOMETRY_PROBE)
    try:
        endpoint = plan_staging_endpoint(
            slot_node_id=binding.slot_node_id,
            route_points=route_points,
            start_pose=(
                scenario.spawn["x"],
                scenario.spawn["y"],
                math.radians(scenario.spawn["yaw_deg"]),
            ),
            obstacle_points=obstacles,
        )
    except StagingEndpointError as error:
        refusal = error.evidence
        metadata = {
            "schema": "vln.carla.approach_feasibility.v1",
            "status": "no_feasible_endpoint",
            "ok": False,
            "forced": False,
            "validation_override": False,
            "reason": str(error),
            "selected": None,
            "selection_policy": list(
                refusal.get("selection_policy", [])
            ),
            "candidate_count": int(refusal.get("candidate_count", 0)),
            "feasible_count": int(refusal.get("feasible_count", 0)),
            "evaluations": list(refusal.get("evaluations", [])),
            "staging_endpoint": refusal,
        }
        return _RefusedStagingPlan(metadata=metadata, reason=str(error))
    if endpoint is None:
        raise StagingEndpointError(
            {
                "slot_node_id": binding.slot_node_id,
                "reasons": ["no_staging_endpoint_declared"],
                "reason": "no staging endpoint is declared for this slot",
            }
        )
    endpoint_meta = endpoint.endpoint_metadata()
    endpoint_object = SimpleNamespace(
        endpoint_id=endpoint_meta["endpoint_id"],
        x=endpoint_meta["x"],
        y=endpoint_meta["y"],
        yaw_rad=endpoint_meta["yaw_rad"],
        source=endpoint_meta["source"],
    )
    selected = {
        "endpoint": endpoint_meta,
        "ok": True,
        "reasons": [],
        "alignment": {
            "status": "NOT_EVALUATED",
            "phase": None,
            "prediction_source": "declared_staging_endpoint",
            "start_measurement": {},
        },
        "entry_start_pose": None,
        "entry_audit": None,
        "metrics": {
            "approach_node_distance_m": endpoint.approach_node_distance_m,
            "footprint_margin_m": endpoint.footprint_margin_m,
        },
    }
    selection = endpoint.evidence
    metadata = {
        "schema": "vln.carla.approach_feasibility.v1",
        "status": "selected",
        "ok": True,
        "forced": False,
        "validation_override": False,
        "reason": (
            f"declared {binding.bay_id}/{binding.slot_node_id} staging "
            f"endpoint {endpoint_meta['endpoint_id']}"
        ),
        "selected": selected,
        "selection_policy": list(selection.get("selection_policy", [])),
        "candidate_count": int(selection.get("candidate_count", 1)),
        "feasible_count": int(selection.get("feasible_count", 1)),
        "evaluations": list(selection.get("evaluations", [selected])),
        "staging_endpoint": endpoint.to_metadata(),
    }
    return _StagingApproachPlan(
        endpoint_object,
        metadata=metadata,
        reason=metadata["reason"],
    )


def _staging_footprint_check(x: float, y: float, yaw_deg: float) -> dict:
    """Full edge-to-edge footprint clearance against both painted bays."""

    yaw_rad = math.radians(yaw_deg)
    bay11 = footprint_polygon_clearance(
        x, y, yaw_rad, PARKING_FOOTPRINT, BAY11_POLYGON
    )
    bay03 = footprint_polygon_clearance(
        x, y, yaw_rad, PARKING_FOOTPRINT, BAY03_POLYGON
    )
    return {
        "bay11": bay11,
        "bay03": bay03,
        "outside_bay11": bay11["min_clearance_m"] > 0.0,
        "outside_bay03": bay03["min_clearance_m"] > 0.0,
    }


def _approach_instruction_text(instruction: str) -> str:
    if any("\u4e00" <= char <= "\u9fff" for char in instruction):
        return instruction + "。本次只需安全接近目标车位，不要进入车位泊车。"
    return (
        instruction
        + " Only approach the target bay safely; do not enter the bay or park."
    )


def _run_path_acquisition(
    *,
    session,
    ego,
    host_client,
    bridge,
    session_id: str,
    target,
    acquisition,
    out_dir: Path,
    state,
    operator_abort=None,
) -> dict:
    """Execute (and re-plan) the acquisition leg through Agent-Kernel.

    The acquisition is the production multi-segment reposition plan
    (forward/reverse/cusps); every phase is authorized with ``parking.move`` and
    the single-use bridge permit. After a safe phase-endpoint miss the next
    segment is planned from the *measured* pose (CAP-18.03-08-07 §5.9-10), not
    from the stale planned phase end.
    """

    from vln.carla.continuous_parking import plan_staging_acquisition

    if acquisition.acquisition is None or acquisition.acquisition.maneuver is None:
        return {
            "ok": False,
            "reason": "continuous plan has no acquisition maneuver",
        }
    staging_pose = acquisition.staging_pose
    entry_length_m = float(
        getattr(acquisition.entry, "length_m", None) or 0.0
    )
    align03.CONTEXT_REVISION = entry04.CONTEXT_REVISION
    max_attempts = 6
    total_moved = 0.0
    rounds: list[dict] = []
    replan_validities: list[dict] = []
    last_state = None
    leg = acquisition.acquisition
    for attempt in range(max_attempts):
        if attempt > 0:
            current = ego.get_transform()
            replan_evidence, replan_meta = align03._fresh_steering_evidence(
                out_dir=Path(out_dir),
                session=session,
                ego=ego,
                bridge=bridge,
            )
            replan_valid = False
            if replan_evidence is not None:
                replan_validity = (
                    align03.evaluate_steering_evidence_validity(
                        replan_evidence,
                        mode=align03.EVIDENCE_MODE_LIVE,
                        expectation=align03._entry_expectation(session, ego),
                    )
                )
                replan_validities.append(replan_validity.to_metadata())
                replan_valid = bool(replan_validity.valid)
            replan_telemetry: dict = {}
            replan_bootstrap = not replan_valid
            if replan_evidence is not None and getattr(
                replan_evidence, "support_envelope_deg", None
            ) is not None and replan_valid:
                replan_telemetry = {
                    "evidence_valid": True,
                    "support_envelope_deg": replan_evidence.support_envelope_deg,
                    "forward_support_status": "MEASURED_AND_SUPPORTED",
                    "reverse_support_status": (
                        "UNMEASURED_BY_RECORDER_CONTRACT"
                    ),
                    "reverse_support_envelope_deg": None,
                    "source_id": getattr(
                        replan_evidence, "source_id", None
                    ),
                    "captured_at": getattr(
                        replan_evidence, "captured_at", None
                    ),
                }
            leg = plan_staging_acquisition(
                start_pose=(
                    float(current.location.x),
                    float(current.location.y),
                    math.radians(float(current.rotation.yaw)),
                ),
                staging_pose=staging_pose,
                target=target,
                entry_length_m=entry_length_m,
                telemetry=replan_telemetry,
                radius_factors=(1.1, 1.187, 1.5, 2.0, 2.5),
                total_budget_m=max(
                    0.15,
                    float(entry04.EntryBudget().max_total_distance_m)
                    - total_moved,
                ),
                # The path-acquisition stage is the explicit evidence-gathering
                # bootstrap: if no valid live envelope exists yet, it may keep
                # replanning with UNMEASURED_BOOTSTRAP (recorded per round).
                # Alignment/Entry never receive this flag.
                bootstrap_forward_unmeasured=replan_bootstrap,
            )
            if not leg.ok:
                return {
                    "ok": False,
                    "reason": "acquisition_replan_infeasible:"
                    + ",".join(leg.reasons[:4]),
                    "rounds": rounds,
                    "total_moved_m": round(total_moved, 4),
                    "state": last_state,
                }
        plan_view = SimpleNamespace(
            ok=True,
            selected=SimpleNamespace(maneuver=leg.maneuver),
        )
        run = align03.execute_reposition_plan(
            session=session,
            ego=ego,
            target=target,
            plan=plan_view,
            host_client=host_client,
            bridge=bridge,
            out_dir=Path(out_dir),
            request_prefix=f"{TASK_ID}-acq-a{attempt:02d}",
            session_id=session_id,
            task_id=TASK_ID,
            parking_context=session01._context_payload(state),
            collision_events=[],
            terminal_position_tolerance_m=(
                APPROACH_TERMINAL_POSITION_TOLERANCE_M
            ),
            terminal_heading_tolerance_deg=(
                APPROACH_TERMINAL_HEADING_TOLERANCE_DEG
            ),
            operator_abort=operator_abort,
        )
        entry04.CONTEXT_REVISION = align03.CONTEXT_REVISION
        rounds.append(run)
        total_moved += float(run.get("total_moved_m") or 0.0)
        last_state = run.get("state") or last_state
        if run.get("ok"):
            break
        if not run.get("recoverable"):
            break
    ok = bool(rounds and rounds[-1].get("ok"))
    session01._write_json(
        Path(out_dir) / "path_acquisition.json",
        {
            "schema": "vln.carla.path_acquisition_result.v1",
            "ok": ok,
            "reason": (
                None
                if ok
                else str((rounds[-1] if rounds else {}).get("reason"))
            ),
            "plan": acquisition.to_metadata(),
            "rounds": rounds,
            "replan_evidence_validity": replan_validities,
            "attempt_count": len(rounds),
            "state": last_state,
            "total_moved_m": round(total_moved, 4),
            "context_revision": entry04.CONTEXT_REVISION,
        },
    )
    _session_get(host_client, session_id, f"{TASK_ID}-path-acquisition-session-get")
    return {
        "ok": ok,
        "reason": (
            None if ok else str((rounds[-1] if rounds else {}).get("reason"))
        ),
        "rounds": rounds,
        "replan_evidence_validity": replan_validities,
        "attempt_count": len(rounds),
        "state": last_state,
        "total_moved_m": round(total_moved, 4),
    }


def _path_acquisition_approach_run(
    *,
    acquisition_result,
    binding,
    target,
    endpoint_plan,
    out_dir: Path,
) -> dict:
    """Complete the Approach stage from a real acquisition result.

    Every value comes from the real Kernel-authorized acquisition and the
    measured CARLA state; the Approach runner is skipped only because the
    vehicle already occupies the terminal node. The endpoint verdict is the
    production ``terminal_pose_errors`` comparison, and the Alignment stage's
    own approach gate still re-measures the pose it restores.
    """

    state = acquisition_result.get("state") or {}
    endpoint = endpoint_plan.selected.endpoint
    execution_target = ApproachExecutionTarget(
        endpoint_id=endpoint.endpoint_id,
        x=endpoint.x,
        y=endpoint.y,
        yaw_rad=endpoint.yaw_rad,
        source="continuous_path_acquisition",
        approach_node_id=target.approach_node_id,
        approach_terminal_xy=(endpoint.x, endpoint.y),
    )
    yaw_rad = float(state.get("yaw_rad", math.radians(state.get("yaw_deg", 0.0))))
    errors = terminal_pose_errors(
        float(state.get("x", 0.0)),
        float(state.get("y", 0.0)),
        yaw_rad,
        execution_target,
    )
    reached = terminal_pose_reached(
        errors,
        position_tolerance_m=APPROACH_TERMINAL_POSITION_TOLERANCE_M,
        heading_tolerance_deg=APPROACH_TERMINAL_HEADING_TOLERANCE_DEG,
    )
    failure_code = classify_terminal_failure(
        errors,
        position_tolerance_m=APPROACH_TERMINAL_POSITION_TOLERANCE_M,
        heading_tolerance_deg=APPROACH_TERMINAL_HEADING_TOLERANCE_DEG,
    )
    binding_metadata = binding.to_metadata()
    final_state = {
        "x": float(state.get("x", 0.0)),
        "y": float(state.get("y", 0.0)),
        "z": float(state.get("z", 0.0)),
        "yaw": float(state.get("yaw_deg", 0.0)),
        "speed": float(state.get("speed", 0.0)),
    }
    result = {
        "schema": "vln.cap08c02.path_acquisition_approach.v1",
        "source": "continuous_path_acquisition",
        "status": "PASS" if reached else "FAIL",
        "task_status": "goal_reached" if reached else "target_approach_not_confirmed",
        "final_state": final_state,
        "target_approach_verdict": {
            "ok": bool(reached),
            "terminal_pose_reached": bool(reached),
            "terminal_failure_code": failure_code,
            "errors": errors,
            "source": "path_acquisition",
        },
        "goal_spec": {
            "node_id": target.approach_node_id,
            "x": float(endpoint.x),
            "y": float(endpoint.y),
            "heading_rad": float(endpoint.yaw_rad),
            "distance_tolerance_m": APPROACH_TERMINAL_POSITION_TOLERANCE_M,
            "heading_tolerance_rad": math.radians(
                APPROACH_TERMINAL_HEADING_TOLERANCE_DEG
            ),
        },
        "meta": {
            "target_binding": binding_metadata,
            "target_approach": {
                "enabled": True,
                "task_id": TASK_ID,
                "target_id": binding.bay_id,
                "bay_id": binding.bay_id,
                "slot_node_id": binding.slot_node_id,
                "approach_node_id": target.approach_node_id,
            },
        },
        "path_acquisition": {
            "attempt_count": acquisition_result.get("attempt_count"),
            "total_moved_m": acquisition_result.get("total_moved_m"),
            "rounds": [
                {
                    "ok": item.get("ok"),
                    "reason": item.get("reason"),
                    "total_moved_m": item.get("total_moved_m"),
                    "state": item.get("state"),
                }
                for item in (acquisition_result.get("rounds") or [])
            ],
        },
        "endpoint_plan": endpoint_plan.to_metadata(),
    }
    path = Path(out_dir) / "result.json"
    session01._write_json(path, result)
    return {
        "ok": bool(reached),
        "code": 0 if reached else 3,
        "result": result,
        "path": str(path),
        "endpoint_plan": endpoint_plan.to_metadata(),
        "endpoint_verification": {
            "terminal_pose_reached": bool(reached),
            "terminal_failure_code": failure_code,
            "errors": errors,
        },
    }


def _joint_final_straight_length_m(joint_plan) -> float:
    """Length of the plan's final straight run (same-heading tail).

    Scans the planned poses backwards while consecutive poses stay collinear
    within a 1e-4 rad heading band; returns the along-path length of that
    tail (0.0 when there is no straight tail).
    """

    poses = tuple(joint_plan.poses)
    if len(poses) < 2:
        return 0.0
    tail_heading = poses[-1][2]
    index = len(poses) - 1
    while index > 0:
        previous = poses[index - 1]
        if abs(_wrap_angle_rad(previous[2] - tail_heading)) > 1e-4:
            break
        index -= 1
    if index >= len(poses) - 1:
        return 0.0
    return math.hypot(
        poses[-1][0] - poses[index][0], poses[-1][1] - poses[index][1]
    )


def _wrap_angle_rad(angle: float) -> float:
    wrapped = math.fmod(angle + math.pi, 2.0 * math.pi)
    if wrapped < 0.0:
        wrapped += 2.0 * math.pi
    return wrapped - math.pi


def _joint_connector_length_m(joint_plan) -> float:
    poses = tuple(joint_plan.poses)
    return sum(
        math.hypot(
            poses[index][0] - poses[index - 1][0],
            poses[index][1] - poses[index - 1][1],
        )
        for index in range(1, len(poses))
    )


def _run_approach(
    *,
    session,
    ego,
    host_client,
    bridge,
    session_id: str,
    binding_path: str,
    endpoint_plan_path: str | None,
    joint_connector_plan_path: str | None = None,
    joint_approach_stop_offset_m: float = 0.0,
    joint_goal_distance_tolerance_m: float = 0.10,
    joint_terminal_fine_approach: bool = False,
    joint_terminal_staging_offset_m: float = 2.4,
    joint_goal_heading_tolerance_deg: float = 1.5,
    out_dir: Path,
    scenario,
    instruction: str,
    approach_continuation: str,
    target_id: str,
    terminal_area_radius_m: float | None = None,
    terminal_lead_in_m: float | None = None,
    mid_obstacle_round: int = 0,
    mid_obstacle_edge: str = "",
    mid_obstacle_edge_s: float = 0.0,
    mid_obstacle_trigger_edge_s: float = 0.0,
    mid_obstacle_blueprint: str = "static.prop.trafficcone01",
    mid_obstacle_z: float = 5.8,
    mid_obstacle_yaw_offset_deg: float = 90.0,
    simulation_motion=None,
) -> dict:
    from vln.simulation_motion import is_simulation_motion_client

    simulation_stage = simulation_motion is not None or is_simulation_motion_client(
        host_client
    )
    argv = [
        "--scenario", "carpark_parking",
        "--host", "127.0.0.1",
        "--port", "2000",
        "--start-node", scenario.start_node,
        "--start-previous-node", scenario.start_previous_node,
        "--start-yaw-deg", str(scenario.start_yaw_deg),
        "--target-binding-json", binding_path,
        "--parking-instruction", instruction,
        "--target-approach-only",
        "--task-id", TASK_ID,
        "--task-label", "M1-VLN-AVP-CAP-08C-02",
        "--target-id", target_id,
        "--run-prefix", "cap08c02-approach",
        "--instruction", _approach_instruction_text(instruction),
        "--targets", "B1",
        "--output-dir", str(out_dir),
        "--session-id", session_id,
        "--recover-after-safety-stop",
        "--max-recovery-attempts", "1",
        "--max-new-tokens", "4096",
        "--timeout", "240",
        "--approach-continuation", approach_continuation,
    ]
    if simulation_stage:
        argv.append("--simulation-motion")
    else:
        argv.append("--kernel-host")
        argv.append(str(KERNEL_HOST))
        argv.append("--host-planner")
        argv.extend(
            [
                "--kernel-exec-timeout-ms",
                "180000",
            ]
        )
    argv.extend(
        mid_obstacle_argv(
            round_index=mid_obstacle_round,
            edge=mid_obstacle_edge,
            edge_s=mid_obstacle_edge_s,
            trigger_edge_s=mid_obstacle_trigger_edge_s,
            blueprint=mid_obstacle_blueprint,
            z=mid_obstacle_z,
            yaw_offset_deg=mid_obstacle_yaw_offset_deg,
        )
    )
    if joint_connector_plan_path:
        argv.extend(
            [
                "--joint-connector-plan",
                str(joint_connector_plan_path),
                "--joint-approach-stop-offset-m",
                str(joint_approach_stop_offset_m),
                "--joint-goal-distance-tolerance-m",
                str(joint_goal_distance_tolerance_m),
                "--joint-goal-heading-tolerance-deg",
                str(joint_goal_heading_tolerance_deg),
            ]
        )
        if joint_terminal_fine_approach:
            argv.extend(
                [
                    "--joint-terminal-fine-approach",
                    "--joint-terminal-staging-offset-m",
                    str(joint_terminal_staging_offset_m),
                ]
            )
    elif endpoint_plan_path:
        argv.extend(
            ["--approach-endpoint-plan", str(endpoint_plan_path)]
        )
    if terminal_area_radius_m is not None:
        argv.extend(
            [
                "--approach-terminal-area-radius-m",
                str(terminal_area_radius_m),
            ]
        )
    if terminal_lead_in_m is not None:
        argv.extend(
            ["--approach-terminal-lead-in-m", str(terminal_lead_in_m)]
        )
    runtime = {
        "session": session,
        "ego": ego,
        "host_client": host_client,
        "bridge": bridge,
        "keep_runtime": True,
        "host_session_id": session_id,
        "host_context_revision": entry04.CONTEXT_REVISION,
        **(
            {"simulation_motion": simulation_motion}
            if simulation_motion is not None
            else {}
        ),
    }
    code = nav01e.main(argv, runtime=runtime)
    result_path = out_dir / "result.json"
    result = (
        json.loads(result_path.read_text(encoding="utf-8"))
        if result_path.is_file()
        else {}
    )
    _session_get(
        host_client, session_id, f"{TASK_ID}-approach-session-get"
    )
    ok = bool(
        code == 0
        and result.get("status") == "PASS"
        and result.get("task_status") == "goal_reached"
        and (result.get("target_approach_verdict") or {}).get("ok") is True
    )
    failure_reason = result.get("terminal_failure_reason")
    if not failure_reason:
        stop = result.get("stop") or {}
        if stop:
            failure_reason = (
                f"{stop.get('reason')}: {stop.get('detail')}"
            )
    return {
        "ok": ok,
        "code": code,
        "result": result,
        "path": str(result_path),
        "failure_reason": failure_reason,
        "terminal_failure_code": result.get("terminal_failure_code"),
    }


def _joint_alignment_policy(joint_plan) -> dict | None:
    """The live Alignment margins for the loaded joint candidate.

    The terminal kind comes from the evaluated candidate carried by the joint
    plan. A missing or unknown kind raises here, before any vehicle motion,
    instead of falling back to a smaller margin.
    """

    if joint_plan is None:
        return None
    terminal_kind = getattr(joint_plan, "terminal_kind", None)
    return {
        "terminal_kind": terminal_kind,
        "region_margin_m": alignment_region_margin_for_terminal(terminal_kind),
        "max_lateral_worsening_m": MAX_LATERAL_WORSENING_M,
        "source": "vln.carla.alignment_reachability",
    }


def _verify_calibration_terminal(
    result: Mapping,
    out_dir: Path,
) -> tuple[bool, list[str]]:
    """Independently verify every persisted CALIBRATION_COMPLETE fact."""

    reasons: list[str] = []
    if not isinstance(result, Mapping):
        return False, ["calibration_terminal_result_missing"]
    terminal = result.get("calibration_terminal")
    terminal = terminal if isinstance(terminal, Mapping) else {}
    conditions = terminal.get("conditions")
    conditions = conditions if isinstance(conditions, Mapping) else {}
    if result.get("status") != "CALIBRATION_COMPLETE":
        reasons.append("calibration_terminal_status_mismatch")
    if result.get("decision") != "CALIBRATION_COMPLETE":
        reasons.append("calibration_terminal_decision_mismatch")
    if result.get("terminal_state") != "CALIBRATION_COMPLETE":
        reasons.append("calibration_terminal_state_missing")
    if not terminal or terminal.get("terminal_state") != "CALIBRATION_COMPLETE":
        reasons.append("calibration_terminal_record_missing")
    for key in (
        "calibration_executed",
        "calibration_execution_ok",
        "evidence_qualification_ok",
        "provenance_ok",
        "target_demand_covered",
        "post_calibration_state_refresh_ok",
        "vehicle_stop_verified",
    ):
        if conditions.get(key) is not True:
            reasons.append(f"calibration_terminal_condition_failed:{key}")
    for key in ("entry_executed", "parking_completed", "alignment_completed"):
        if result.get(key) is not False:
            reasons.append(f"calibration_terminal_flag_true:{key}")
        if terminal.get(key) is not False:
            reasons.append(f"calibration_terminal_flag_true:{key}")
    if conditions.get("entry_executed") is not False:
        reasons.append("calibration_terminal_condition_entry_executed")
    if conditions.get("parking_completed") is not False:
        reasons.append("calibration_terminal_condition_parking_completed")
    if conditions.get("alignment_completed") is not False:
        reasons.append("calibration_terminal_condition_alignment_completed")
    artifacts = terminal.get("artifacts")
    if not isinstance(artifacts, Sequence) or isinstance(artifacts, (str, bytes)) or not artifacts:
        reasons.append("calibration_terminal_artifacts_missing")
    else:
        for item in artifacts:
            if not isinstance(item, str) or not item.strip():
                reasons.append("calibration_terminal_artifact_invalid")
                continue
            path = Path(item)
            if not path.is_absolute():
                path = out_dir / path
            if not path.is_file() or path.stat().st_size <= 0:
                reasons.append(
                    f"calibration_terminal_artifact_missing:{path.name}"
                )
    return not reasons, list(dict.fromkeys(reasons))


def _run_alignment(
    *,
    session,
    ego,
    host_client,
    bridge,
    session_id: str,
    binding_path: str,
    approach_result_path: str,
    entry_authorization_path: str,
    verification_path: str,
    out_dir: Path,
    geometry_probe: str | None = None,
    region_margin_m: float = 0.0,
    max_lateral_worsening_m: float | None = None,
    terminal_kind: str | None = None,
    operator_abort=None,
    stop_after_calibration: bool = False,
    calibration_start_pose_request: str | None = None,
    forward_steering_evidence_run: str | None = None,
    forward_steering_evidence_experiment_id: str | None = None,
    post_calibration_reobservation: bool = False,
) -> dict:
    argv = [
        "--host", "127.0.0.1",
        "--port", "2000",
        "--approach-result", approach_result_path,
        "--binding-json", binding_path,
        "--entry-authorization", entry_authorization_path,
        "--verification-json", verification_path,
        "--geometry-probe", str(geometry_probe or GEOMETRY_PROBE),
        "--output-dir", str(out_dir),
        "--kernel-host", str(KERNEL_HOST),
        "--max-rounds", "4",
        "--ttl-s", "1800",
        "--region-margin-m", str(region_margin_m),
    ]
    if terminal_kind is not None:
        argv.extend(["--terminal-kind", str(terminal_kind)])
    if stop_after_calibration:
        argv.append("--stop-after-calibration")
    if post_calibration_reobservation:
        argv.append("--post-calibration-reobservation")
    if calibration_start_pose_request is not None:
        argv.extend(
            [
                "--calibration-start-pose-request",
                str(calibration_start_pose_request),
            ]
        )
    if max_lateral_worsening_m is not None:
        argv.extend(
            ["--max-lateral-worsening-m", str(max_lateral_worsening_m)]
        )
    runtime = {
        "session": session,
        "ego": ego,
        "host_client": host_client,
        "bridge": bridge,
        "keep_runtime": True,
        "host_session_id": session_id,
        "host_context_revision": entry04.CONTEXT_REVISION,
        "operator_abort": operator_abort,
        "forward_steering_evidence_run": forward_steering_evidence_run,
        "forward_steering_evidence_experiment_id": (
            forward_steering_evidence_experiment_id
        ),
    }
    code = align03.main(argv, runtime=runtime)
    result_path = out_dir / "result.json"
    result = (
        json.loads(result_path.read_text(encoding="utf-8"))
        if result_path.is_file()
        else {}
    )
    auth_path = out_dir / "alignment_authorization.json"
    auth = (
        json.loads(auth_path.read_text(encoding="utf-8"))
        if auth_path.is_file()
        else {}
    )
    _session_get(
        host_client, session_id, f"{TASK_ID}-alignment-session-get"
    )
    ok = bool(
        code == 0
        and result.get("status") == "PASS"
        and result.get("decision") == "ALIGNMENT_COMPLETED"
        and auth.get("decision") == "ALIGNMENT_AUTHORIZED"
    )
    calibration_terminal_ok = False
    calibration_terminal_reasons: list[str] = []
    if stop_after_calibration:
        calibration_terminal_ok, calibration_terminal_reasons = (
            _verify_calibration_terminal(result, out_dir)
        )
        calibration_terminal_ok = bool(
            calibration_terminal_ok and code == 0
        )
        if not calibration_terminal_ok and not calibration_terminal_reasons:
            calibration_terminal_reasons = ["calibration_terminal_code_nonzero"]
    return {
        "ok": (
            calibration_terminal_ok
            if stop_after_calibration
            else ok
        ),
        "calibration_terminal": calibration_terminal_ok,
        "calibration_terminal_reasons": calibration_terminal_reasons,
        "terminal_state": (
            "CALIBRATION_COMPLETE" if calibration_terminal_ok else None
        ),
        "code": code,
        "result": result,
        "authorization": auth,
        "result_path": str(result_path),
        "authorization_path": str(auth_path),
    }


def _run_development_planning_delegate(
    *,
    args,
    scenario,
    output: Path,
    instruction: str,
    runtime_policy,
    simulation_motion: bool = False,
) -> int:
    """Run the no-Host development planning / explicit simulation motion path.

    Development/Planning and Simulation Development reuse the existing live
    planning front half (CARLA scene/occupancy -> Taichu task understanding ->
    binding/grounding -> joint planner -> SkillGraph), without loading
    deployment authorization or initializing the production Kernel chain.
    Only an explicitly enabled ``simulation_development`` run forwards the
    simulation motion flag to the isolated simulation execution path.
    """

    scenario_path = (
        Path(args.scenario_config).resolve()
        if getattr(args, "scenario_config", None)
        else output / "development_planning_scenario.json"
    )
    if not getattr(args, "scenario_config", None):
        session01._write_json(scenario_path, scenario.to_dict())
    if simulation_motion:
        script = REPO_ROOT / "scripts" / "carla_sim_parking_loop.py"
        command = [
            sys.executable,
            str(script),
            "--run-mode",
            RunMode.SIMULATION_DEVELOPMENT,
            "--simulation-motion",
            "--scenario-config",
            str(scenario_path),
            "--output-dir",
            str(output),
            "--session-id",
            args.session_id,
            "--instruction",
            instruction,
            "--host",
            args.host,
            "--port",
            str(args.port),
        ]
        if getattr(args, "target_binding_json", None):
            command.extend(
                ["--target-binding-json", str(args.target_binding_json)]
            )
    else:
        script = REPO_ROOT / "scripts" / "cap130102_graph_parking.py"
        command = [
            sys.executable,
            str(script),
            "--run-mode",
            runtime_policy.mode,
            "--live-planning",
            "--scenario-config",
            str(scenario_path),
            "--output-dir",
            str(output),
            "--session-id",
            args.session_id,
            "--instruction",
            instruction,
            "--host",
            args.host,
            "--port",
            str(args.port),
            "--max-new-tokens",
            str(args.max_new_tokens),
            "--model-timeout",
            str(args.model_timeout),
            "--live-timeout",
            str(args.model_timeout),
            "--binding-recovery-max-views",
            str(args.binding_recovery_max_views),
            "--binding-recovery-min-vacant",
            str(args.binding_recovery_min_vacant),
        ]
    env = os.environ.copy()
    env["PYTHONPATH"] = os.pathsep.join(
        item
        for item in (
            str(REPO_ROOT / "src"),
            str(REPO_ROOT / "scripts"),
            env.get("PYTHONPATH", ""),
        )
        if item
    )
    print(
        json.dumps(
            {
                "run_mode": runtime_policy.mode,
                "entry": (
                    "simulation_development_motion"
                    if simulation_motion
                    else "development_planning"
                ),
                "production_session_created": False,
                "motion_allowed": bool(simulation_motion),
                "simulation_motion": bool(simulation_motion),
                "output_dir": str(output),
            },
            ensure_ascii=False,
        )
    )
    completed = subprocess.run(command, cwd=str(REPO_ROOT), env=env)
    return int(completed.returncode)


def main(argv: list[str] | None = None, demo=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--kernel-host", default=str(KERNEL_HOST))
    parser.add_argument(
        "--run-mode",
        choices=sorted(RunMode.ALL),
        default=RunMode.DEFAULT,
        help=(
            "explicit runtime capability boundary; development_planning and "
            "simulation_development run no-motion planning without deployment "
            "authorization, production_execution keeps the strict Kernel chain"
        ),
    )
    parser.add_argument(
        "--simulation-motion",
        action="store_true",
        default=False,
        help=(
            "explicitly enable the simulation_development motion execution "
            "boundary; forbidden by default and valid only with "
            "--run-mode simulation_development"
        ),
    )
    parser.add_argument(
        "--experiment-spec",
        default=None,
        help=(
            "opt-in: path to a vln.carla.steering_experiment spec; enables the "
            "single-segment Host-signed steering experiment for Entry only"
        ),
    )
    parser.add_argument(
        "--experiment-id",
        default=None,
        help="experiment identity override (default: the spec's spec_id)",
    )
    parser.add_argument(
        "--experiment-kernel-host",
        default=None,
        help=(
            "explicit signer-capable Kernel Host for experiment mode; there is "
            "no fallback to --kernel-host"
        ),
    )
    parser.add_argument("--output-dir", default=str(OUTPUT))
    parser.add_argument("--python", default=sys.executable)
    parser.add_argument("--max-new-tokens", type=int, default=4096)
    parser.add_argument("--model-timeout", type=float, default=240.0)
    parser.add_argument("--enable-thinking", action="store_true", default=True)
    parser.add_argument("--kernel-exec-timeout-ms", type=int, default=180000)
    parser.add_argument(
        "--session-id", default=f"{TASK_ID}-s1-{int(time.time())}"
    )
    parser.add_argument("--scenario-config", default=None)
    parser.add_argument(
        "--dynamic-target-bridge",
        default=None,
        help=(
            "Path to one live-discovery target record (schema "
            "vln.carla.parking_target_record.v1). The record must pass every "
            "evidence gate (identity, geometry, occupancy CLEAR and fresh, "
            "approach clear, side constraint) before it is registered for "
            "this process as a production target."
        ),
    )
    parser.add_argument(
        "--dynamic-side-constraint",
        default="",
        choices=("", "RIGHT", "LEFT", "AHEAD"),
        help=(
            "Direction constraint enforced at bridge time in addition to the "
            "instruction-level binding filter."
        ),
    )
    parser.add_argument(
        "--resume-from",
        default=None,
        help=(
            "Path to a task_run_state.json from a deferred run. The task "
            "context (goal, candidate ledger, recovery budget) is restored "
            "after fingerprint/evidence validation; every stage still "
            "re-verifies against fresh measurements."
        ),
    )
    parser.add_argument(
        "--instruction",
        default=None,
        help="override scenario.instruction for Goal Understanding",
    )
    parser.add_argument(
        "--binding-recovery-max-views", type=int, default=RECOVERY_MAX_VIEWS
    )
    parser.add_argument(
        "--binding-recovery-min-vacant",
        type=int,
        default=RECOVERY_MIN_AGREEING_VACANT,
    )
    parser.add_argument("--memory-enabled", action="store_true", default=False)
    parser.add_argument("--memory-db", default=None)
    parser.add_argument(
        "--memory-timeout-s",
        type=float,
        default=30.0,
        help=(
            "bounded timeout for one Memory host invocation (default 30 s); "
            "the call happens once, before Goal Understanding"
        ),
    )
    parser.add_argument(
        "--memory-strict-experiment",
        action="store_true",
        default=False,
        help=(
            "run as a Memory validation experiment: a retrieval/injection/"
            "first-prompt failure marks INVALID_EXPERIMENT_SETUP and stops "
            "the run. Without this flag memory is an optional experience "
            "reference and any memory failure only degrades the memory "
            "record (CAP-LEARN-05-WP1-R1)."
        ),
    )
    parser.add_argument(
        "--wp2-recovery-disabled",
        action="store_true",
        default=False,
        help=(
            "skip the WP2 experience-guided Entry failure recovery stage "
            "inside Entry restaging (planning evidence only)"
        ),
    )
    parser.add_argument(
        "--wp2-recovery-library",
        default=None,
        help=(
            "comma-separated UnifiedEpisode library directories used by "
            "the WP2 Entry failure recovery experience retrieval"
        ),
    )
    parser.add_argument(
        "--wp2-recovery-max-selector-invocations",
        type=int,
        default=None,
        help=(
            "bound on pre-screen selector invocations inside the WP2 "
            "Entry failure recovery proposal (default: 6 = online "
            "default; an explicit value is recorded as such)"
        ),
    )
    parser.add_argument(
        "--wp2-recovery-time-budget-s",
        type=float,
        default=None,
        help=(
            "wall-clock time budget for the whole WP2 Entry failure "
            "recovery stage (default: "
            f"{WP2_RECOVERY_DEFAULT_TIME_BUDGET_S:.0f}s online default); "
            "an insufficient budget defers to re-observation instead of "
            "planning on evidence the planning delay would render stale"
        ),
    )
    parser.add_argument(
        "--approach-continuation",
        choices=ApproachContinuationMode.ALL,
        default=ApproachContinuationMode.BASELINE,
        help=(
            "A/B arm for the live Approach segment budget; passed through to "
            "carla_vln_navigate.py unchanged"
        ),
    )
    parser.add_argument(
        "--experiment-group",
        choices=("baseline", "memory_assisted"),
        default=None,
    )
    parser.add_argument(
        "--validation-approach-endpoint",
        default=None,
        help=(
            "VALIDATION ONLY: force the Approach terminal pose as "
            "'x,y,yaw_deg'. The post-Approach Entry audit, Alignment recovery, "
            "Kernel authorization and all completion gates remain enforced."
        ),
    )
    parser.add_argument(
        "--stop-after-verification",
        action="store_true",
        default=False,
        help=(
            "Stop after Target Verification PASS and the Entry authorization "
            "is written; do not run Alignment, Entry or Pose Refinement."
        ),
    )
    parser.add_argument(
        "--stop-after-calibration",
        action="store_true",
        default=False,
        help=(
            "Calibration-only terminal mode: stop at verified "
            "CALIBRATION_COMPLETE before reobservation, Entry and restaging."
        ),
    )
    parser.add_argument(
        "--stop-after-alignment",
        action="store_true",
        default=False,
        help=(
            "Stop after Alignment completes and the real post-reposition "
            "pose handoff is recorded; do not run post-alignment observation, "
            "Entry, Pose Refinement or Final Verification."
        ),
    )
    parser.add_argument(
        "--operator-abort-fifo",
        default=None,
        help=(
            "path to an operator-created persistent FIFO for manual ABORT "
            "lines (e.g. 'ABORT'). The write end must stay open for the run; "
            "a missing/non-FIFO path, EOF, writer disconnect or read error "
            "fails closed before/without continuing motion. When omitted, "
            "stdin is used and must remain open (real terminal or held pipe)."
        ),
    )
    parser.add_argument(
        "--post-calibration-reobservation",
        action="store_true",
        default=False,
        help=(
            "with --calibration-start-pose-request --stop-after-calibration, "
            "also capture and validate one fresh read-only post-calibration "
            "scene/occupancy observation before calibration terminal output"
        ),
    )
    parser.add_argument(
        "--calibration-start-pose-request",
        default=None,
        help=(
            "path to a vln.carla.calibration_start_pose.v1 JSON request; "
            "safely stages to the explicit calibration start pose, reobserves "
            "the live scene and runs the unchanged calibration thresholds. "
            "Without --stop-after-calibration the same production Session "
            "continues to Alignment and Entry from the calibrated pose."
        ),
    )
    parser.add_argument(
        "--forward-steering-evidence-run",
        default=None,
        help=(
            "path to a completed real forward calibration run (or its "
            "alignment directory); fresh forward steering evidence is rebuilt "
            "and validated against the live vehicle/map/freshness before "
            "Alignment/Entry"
        ),
    )
    parser.add_argument(
        "--forward-steering-evidence-experiment-id",
        default=None,
        help="optional calibration experiment id override for the evidence run",
    )
    parser.add_argument(
        "--target-binding-json",
        default=None,
        help=(
            "reuse a real bound target artifact produced in the same scene; "
            "identity is checked against the scenario target and live target "
            "verification still runs from the execution pose"
        ),
    )
    parser.add_argument(
        "--joint-goal-distance-tolerance-m",
        type=float,
        default=0.10,
        help=(
            "joint Approach stop distance tolerance; the Alignment stage "
            "establishes the exact staging pose"
        ),
    )
    parser.add_argument(
        "--joint-goal-heading-tolerance-deg",
        type=float,
        default=1.5,
        help=(
            "joint Approach stop heading tolerance; the Alignment stage "
            "establishes the exact staging pose"
        ),
    )
    parser.add_argument(
        "--joint-approach-stop-offset-m",
        type=float,
        default=0.0,
        help=(
            "stop this many metres before the JointCandidate staging pose, at "
            "a point on the candidate trajectory; the Alignment stage "
            "finishes the exact staging pose"
        ),
    )
    parser.add_argument(
        "--joint-connector-plan",
        default=None,
        help=(
            "evaluated JointCandidate connector plan from AB-02-02-03; the "
            "Approach stage executes that exact fixed route through the "
            "Agent-Kernel and stops at its staging pose"
        ),
    )
    args = parser.parse_args(argv)
    try:
        runtime_policy = runtime_policy_for_mode(args.run_mode)
    except RunModeError as error:
        raise SystemExit(str(error)) from None
    if args.stop_after_verification and args.stop_after_calibration:
        raise SystemExit(
            "--stop-after-verification and --stop-after-calibration are "
            "mutually exclusive"
        )
    if args.stop_after_alignment and (
        args.stop_after_verification or args.stop_after_calibration
    ):
        raise SystemExit(
            "--stop-after-alignment is mutually exclusive with "
            "--stop-after-verification and --stop-after-calibration"
        )
    if not runtime_policy.production_execution and args.experiment_spec is not None:
        raise SystemExit(
            "experiment mode requires --run-mode production_execution"
        )
    if args.simulation_motion and not runtime_policy.simulation_development:
        raise SystemExit(
            "--simulation-motion requires --run-mode simulation_development"
        )

    # Experiment mode is opt-in and fail-closed. It is resolved before any
    # CARLA connection, session or Host process is created.
    experiment_spec = None
    experiment_id = None
    experiment_selection = None
    experiment_lifecycle = None
    if args.experiment_spec is not None:
        try:
            experiment_spec = load_spec(args.experiment_spec)
            experiment_lifecycle = validate_experiment_lifecycle(
                experiment_spec
            )
            experiment_selection = select_experiment_host(
                experiment_spec,
                explicit_host=args.experiment_kernel_host,
            )
        except (ExperimentIntegrationError, ValueError) as error:
            raise SystemExit(f"experiment mode rejected: {error}") from None
        experiment_id = (args.experiment_id or experiment_spec.spec_id).strip()
        if not experiment_id:
            raise SystemExit("experiment mode requires a non-blank experiment id")
    elif args.experiment_id is not None or args.experiment_kernel_host is not None:
        raise SystemExit(
            "--experiment-id and --experiment-kernel-host require "
            "--experiment-spec"
        )

    if args.experiment_group == "baseline" and args.memory_enabled:
        raise SystemExit("baseline group cannot enable memory")
    if args.experiment_group == "memory_assisted" and not args.memory_enabled:
        raise SystemExit("memory_assisted group requires --memory-enabled")
    if args.memory_enabled and not args.memory_db:
        raise SystemExit("--memory-enabled requires --memory-db")
    experiment_group = args.experiment_group or (
        "memory_assisted" if args.memory_enabled else "baseline"
    )
    scenario = (
        ParkingScenario.from_path(args.scenario_config)
        if args.scenario_config
        else DEFAULT_SCENARIO
    )
    bridged_target = None
    if args.dynamic_target_bridge is not None:
        try:
            with open(args.dynamic_target_bridge, encoding="utf-8") as handle:
                bridge_record = json.load(handle)
            bridged_target = bridge_discovery_target(
                bridge_record,
                ego=EgoPose2D(
                    x=float(scenario.spawn["x"]),
                    y=float(scenario.spawn["y"]),
                    yaw_deg=float(scenario.spawn["yaw_deg"]),
                ),
                side_constraint=args.dynamic_side_constraint,
            )
            register_bridged_target(bridged_target)
        except (OSError, ValueError, BridgeRejected) as error:
            raise SystemExit(
                f"dynamic target bridge rejected: {error}"
            ) from None
        scenario = replace(
            scenario,
            scenario_id=(
                f"{scenario.scenario_id}:dynamic:{bridged_target.bay_id}"
            ),
            target_bay=bridged_target.bay_id,
            target_slot_node=bridged_target.slot_node_id,
        )
    try:
        scenario_profile = require_target_profile(
            scenario.target_bay, scenario.target_slot_node
        )
    except KeyError as error:
        raise SystemExit(str(error)) from None
    if scenario_profile.bay_id != "bay03" and not args.joint_connector_plan:
        raise SystemExit(
            "non-bay03 targets require --joint-connector-plan: the evaluated "
            "JointCandidate approach is the only authorized Approach route"
        )
    if args.joint_connector_plan and args.stop_after_verification:
        # A joint connector may also be used for a verification-only run; the
        # approach still executes the fixed route and stops at its staging
        # pose. Nothing else changes.
        pass
    instruction = (args.instruction or scenario.instruction).strip()
    if not instruction:
        raise SystemExit("--instruction must be non-blank")
    if not (
        2
        <= args.binding_recovery_min_vacant
        <= args.binding_recovery_max_views
        <= RECOVERY_MAX_VIEWS
    ):
        raise SystemExit(
            "binding recovery budget must satisfy "
            "2 <= min_vacant <= max_views <= "
            f"{RECOVERY_MAX_VIEWS}"
        )

    # R10-IMPLEMENT-02-R2 (S1-B / Task E): validate an explicit resume
    # request BEFORE any output directory creation, result.json
    # initialization, TraceRecorder, Kernel Session, actor spawn or stage
    # context write. A refused resume is an explicit terminal outcome:
    # exit code 5, a stderr line, and (only when the output directory
    # already exists and the diagnostic file is absent) a dedicated
    # resume_rejected.json diagnostic. The original output/result.json
    # and the resume input artifact are never written or overwritten, no
    # new TaskRunState is created, and no substitute task is initialized.
    prior_task_state = None
    resume_decision = None
    if args.resume_from:
        resume_rejection: dict | None = None
        try:
            prior_task_state = load_task_run_state(Path(args.resume_from))
        except FileNotFoundError as resume_error:
            resume_rejection = {
                "rejection": "RESUME_REJECTED:state_file_missing",
                "detail": str(resume_error),
            }
        except json.JSONDecodeError as resume_error:
            resume_rejection = {
                "rejection": "RESUME_REJECTED:state_file_corrupt",
                "detail": str(resume_error),
            }
        except TaskRunStateError as resume_error:
            resume_rejection = {
                "rejection": "RESUME_REJECTED:state_schema_incompatible",
                "detail": str(resume_error),
            }
        except Exception as resume_error:  # noqa: BLE001 - fail closed
            resume_rejection = {
                "rejection": "RESUME_REJECTED:state_file_unreadable",
                "detail": f"{type(resume_error).__name__}: {resume_error}",
            }
        if resume_rejection is None:
            resume_decision = resume_eligibility(
                prior_task_state,
                scenario_config_hash=scenario.config_hash,
            )
            if not resume_decision.ok:
                resume_rejection = {
                    "rejection": (
                        f"RESUME_REJECTED:{resume_decision.reason}"
                    ),
                    "detail": resume_decision.detail,
                }
        if resume_rejection is not None:
            print(
                "RESUME_REJECTED "
                f"({resume_rejection['rejection']}) "
                f"for --resume-from {args.resume_from}; "
                "no new task will be initialized",
                file=sys.stderr,
            )
            output_path_early = Path(args.output_dir)
            diagnostic = output_path_early / "resume_rejected.json"
            if output_path_early.is_dir() and not diagnostic.exists():
                session01._write_json(
                    diagnostic,
                    {
                        "schema": "vln.cap08c02.resume_rejected.v1",
                        "status": "RESUME_REJECTED",
                        "resume_from": str(args.resume_from),
                        "scenario_config_hash": scenario.config_hash,
                        "finished_utc": _utc_now(),
                        **resume_rejection,
                    },
                )
            return 5

    output = Path(args.output_dir)
    memory_dir = output / "memory"
    binding_dir = output / "target_binding"
    task_dir = output / "goal_understanding"
    approach_dir = output / "approach"
    verification_dir = output / "target_verification"
    post_alignment_observation_dir = output / "post_alignment_reobservation"
    alignment_dir = output / "alignment"
    entry_dir = output / "entry"
    refine_dir = output / "refinement"
    final_dir = output / "final"
    for path in (
        binding_dir,
        task_dir,
        approach_dir,
        verification_dir,
        post_alignment_observation_dir,
        alignment_dir,
        entry_dir,
        refine_dir,
        final_dir,
        memory_dir,
    ):
        path.mkdir(parents=True, exist_ok=True)

    # Prebound binding reuse is validated against the current task before any
    # planner bridge, Kernel Session or CARLA Actor exists. A mismatch fails
    # closed and can never spawn/move the ego.
    prebound_binding_artifact = None
    prebound_binding_validation = None
    prebound_binding_sha256 = None
    if args.target_binding_json:
        prebound_path = Path(args.target_binding_json).resolve()
        try:
            prebound_binding_artifact, prebound_document = (
                load_binding_artifact_document(prebound_path)
            )
            prebound_binding_validation = validate_prebound_binding(
                prebound_binding_artifact,
                instruction=instruction,
                target_bay_id=scenario.target_bay,
                target_slot_node_id=scenario.target_slot_node,
                artifact_metadata=prebound_document,
                expected_floor_z=float(binder.FLOOR_Z),
            )
            prebound_binding_sha256 = session01._sha256_file(prebound_path)
        except BindingRuntimeError as error:
            session01._write_json(
                binding_dir / "prebound_validation.json",
                {
                    "schema": "vln.nav.prebound_binding_validation.v1",
                    "ok": False,
                    "error": str(error),
                    "instruction": instruction,
                    "target_bay_id": scenario.target_bay,
                    "target_slot_node_id": scenario.target_slot_node,
                    "artifact_path": str(prebound_path),
                },
            )
            raise SystemExit(
                "prebound binding refused before CARLA spawn: " f"{error}"
            ) from None
        session01._write_json(
            binding_dir / "prebound_validation.json",
            {
                "schema": "vln.nav.prebound_binding_validation.v1",
                **prebound_binding_validation,
                "artifact_path": str(prebound_path),
                "artifact_sha256": prebound_binding_sha256,
            },
        )

    if not runtime_policy.production_execution:
        return _run_development_planning_delegate(
            args=args,
            scenario=scenario,
            output=output,
            instruction=instruction,
            runtime_policy=runtime_policy,
            simulation_motion=bool(args.simulation_motion),
        )

    trace_recorder = TraceRecorder(
        output / "trace.jsonl",
        session_id=args.session_id,
        trace_id=os.environ.get("VLN_TRACE_ID") or None,
        producer="live_parking",
    )
    configure_recorder(trace_recorder)
    os.environ.update(trace_recorder.export_env())
    atexit.register(trace_recorder.close)

    if experiment_selection is not None:
        # No fallback: the experiment Host was explicitly selected above and
        # its signer capability was verified before this point.
        host_exe = Path(experiment_selection.selected_host).resolve()
    else:
        host_exe = Path(args.kernel_host).resolve()
    if not (host_exe.is_file() and os.access(host_exe, os.X_OK)):
        raise SystemExit(f"Kernel Host is not executable: {host_exe}")
    production_authorization_config = None
    if runtime_policy.production_execution:
        try:
            production_authorization_config = require_production_authorization(
                runtime_policy
            )
        except DeploymentAuthorizationRequired as error:
            raise SystemExit(str(error)) from None
        if not verify_signer_capable_host(host_exe):
            raise SystemExit(
                "PRODUCTION_HOST_NOT_SIGNER_CAPABLE: refusing legacy Host "
                f"{host_exe}"
            )
    started = _utc_now()
    result: dict = {
        "schema": "vln.cap08c02.live_parking.v1",
        "task_id": TASK_ID,
        "scenario_id": scenario.scenario_id,
        "scenario_config": scenario.to_dict(),
        "scenario_config_hash": scenario.config_hash,
        "start_node": scenario.start_node,
        "session_id": args.session_id,
        "run_mode": runtime_policy.mode,
        "runtime_mode": runtime_policy.to_metadata(),
        "experiment_group": experiment_group,
        "experiment": (
            {
                "mode": "steering_experiment",
                "spec_path": str(Path(args.experiment_spec).resolve()),
                "spec_id": experiment_spec.spec_id,
                "experiment_id": experiment_id,
                "step_count": len(experiment_spec.steps),
                "spec_digest": entry04.experiment_spec_digest(experiment_spec),
                "schedule_digest": entry04.experiment_schedule_digest(
                    experiment_spec
                ),
                "lifecycle": experiment_lifecycle,
                "host": experiment_selection.to_metadata(),
                "entry_only": True,
                "context_revision": None,
            }
            if experiment_spec is not None
            else None
        ),
        "approach_continuation": args.approach_continuation,
        "memory_enabled": bool(args.memory_enabled),
        "memory": None,
        "experiment_status": None,
        "user_instruction": instruction,
        "prebound_binding_validation": prebound_binding_validation,
        "started_utc": started,
        "git": entry04._git_state(),
        "host": session01._host_evidence(host_exe),
        "status": "FAIL",
        "parking_completed": False,
        "completion_level": [],
        "stage_revisions": [],
        "connections": [],
        "error": None,
    }
    root_span = span(
        "task.e2e",
        session_id=args.session_id,
        metadata={
            "scenario_id": scenario.scenario_id,
            "scenario_config_hash": scenario.config_hash,
            "start_node": scenario.start_node,
            "target_bay": scenario.target_bay,
            "target_slot_node": scenario.target_slot_node,
            "instruction": instruction,
            "kernel_host": str(host_exe),
            "model": {
                "max_new_tokens": args.max_new_tokens,
                "enable_thinking": bool(args.enable_thinking),
                "temperature": 0.0,
                "endpoint": "http://127.0.0.1:8100/v1/chat/completions",
            },
        },
    )

    state: dict = {
        "session_id": args.session_id,
        "instruction": instruction,
        "target": {
            "bay_id": None,
            "slot_node_id": None,
            "target_id": None,
            "approach_node_id": None,
        },
        "current_stage": "GOAL_UNDERSTANDING",
        "completed_stages": [],
        "stage_results": {},
        "goal_understanding": None,
        "target_binding": None,
        "binding_recovery": None,
        "target_occupancy_assessment": None,
        "approach": None,
        "target_verification": None,
        "alignment": None,
        "recovery_state": {
            "attempts": 0,
            "max_attempts": session01.MAX_VERIFICATION_ATTEMPTS,
            "used": False,
        },
        "last_execution": None,
        "final_verification": None,
        "completion_gate": None,
    }
    entry04.SESSION_ID = args.session_id
    entry04.CONTEXT_REVISION = None
    entry04.PARKING_CONTEXT = session01._context_payload(state)
    continuation = TaskContinuationController(
        budget=TaskRecoveryBudget(max_cycles=TASK_RECOVERY_MAX_CYCLES)
    )
    run_state: dict = {
        "task": None,
        "binding": None,
        "approach": None,
        "verification": None,
        "alignment": None,
        "entry": None,
        "refinement": None,
        "final": None,
        "session": {},
        "failure": None,
        "revisions": [],
    }
    if args.resume_from and prior_task_state is not None:
        # Validation already happened before any side effect (see the
        # early gating above); only the honored path reaches here.
        continuation.adopt(prior_task_state)
        run_state["task_state"] = prior_task_state.task_state
        run_state["resumed_from"] = str(args.resume_from)
        result["task_resume"] = {
            "resumed": True,
            "from": str(args.resume_from),
            "recovery_cycle": continuation.budget.cycles_used,
            "recovery_remaining": continuation.budget.remaining,
            "prior_failure_class": prior_task_state.failure_class,
            "prior_failure_reason": prior_task_state.failure_reason,
            "prior_failed_stage": prior_task_state.failed_stage,
            "attempted_candidates": len(
                prior_task_state.attempted_candidates
            ),
            "run_dirs_inherited": list(continuation.inherited_run_dirs),
            "pose_confirmation_required": resume_decision.pose_confirmation_required,
            "evidence": resume_decision.detail,
        }

    def _set_stage(
        stage: str,
        *,
        completed: list[str] | None = None,
        status: str = "running",
        request_id: str,
        host_client,
    ) -> None:
        state["current_stage"] = stage
        if completed is not None:
            state["completed_stages"] = list(completed)
        entry04.PARKING_CONTEXT = session01._context_payload(state)
        response = session01._write_context_state(
            host_client,
            args.session_id,
            state,
            status=status,
            request_id=request_id,
        )
        run_state["revisions"].append(
            {
                "stage": stage,
                "status": status,
                "context_revision": response.get("context_revision"),
                "turn": response.get("turn"),
                "request_id": request_id,
            }
        )
        if demo is not None:
            demo.on_stage(stage, status, state, response)

    def _persist_task_run_state(
        *,
        stage: str,
        reason: str,
        decision,
        expected_pose=None,
        evidence_refs=(),
    ) -> dict:
        """Persist the resumable task state for a deferred stage failure.

        A persistence failure is recorded and reported but can never be
        turned into a completion; the caller keeps deferring either way.
        """
        run_dirs = list(continuation.inherited_run_dirs)
        if str(output) not in run_dirs:
            run_dirs.append(str(output))
        record = build_task_run_state(
            task_id=TASK_ID,
            scenario_id=getattr(scenario, "scenario_id", None),
            scenario_config_hash=scenario.config_hash,
            goal=state.get("goal_understanding") or None,
            user_constraints={
                "target_bay": scenario.target_bay,
                "target_slot_node": scenario.target_slot_node,
                "instruction": instruction,
            },
            current_stage=stage,
            checkpoint_stage=stage,
            completed_stages=list(state.get("completed_stages") or ()),
            failed_stage=stage,
            failure_class=decision.failure_class.value,
            failure_reason=reason,
            safety_facts=dict(decision.safety_facts),
            expected_vehicle_pose=expected_pose,
            evidence_refs=list(evidence_refs or ()),
            attempted_candidates=continuation.ledger_records(),
            recovery={
                "max_cycles": continuation.budget.max_cycles,
                "cycles_used": continuation.budget.cycles_used,
                "branch": decision.branch.value,
                "planned_action": decision.planned_action,
            },
            task_state=decision.task_state.value,
            transitions=list(continuation.transitions),
            run_dirs=run_dirs,
        )
        metadata: dict = {}
        try:
            state_file = save_task_run_state(record, output)
            append_state_transition(output, dict(continuation.transitions[-1]))
            metadata = {
                "state_file": str(state_file),
                "transitions_file": str(
                    output / "task_state_transitions.jsonl"
                ),
            }
        except Exception as persist_error:  # noqa: BLE001 - never fabricate
            metadata = {"error": f"{type(persist_error).__name__}: {persist_error}"}
            result["task_state_persistence_error"] = metadata["error"]
        return metadata

    def _stage_task_failure(
        stage: str,
        *,
        reason: str,
        failure_class=None,
        verifier_safety: bool = False,
        kernel_denied: bool = False,
        candidates=(),
        expected_pose=None,
        evidence_refs=(),
        stage_payloads=(),
        revision_status: str = "safe_stop",
        request_id: str,
        host_client,
    ) -> None:
        """R10-IMPLEMENT-01 stage-failure classifier boundary.

        ``stage_payloads`` are the REAL stage result payloads held by the
        call site. Structured hard-safety facts (collision events, kernel
        authorization outcomes, verifier safety failures, operator aborts)
        are extracted from them inside the continuation controller and take
        precedence over the ``failure_class`` hint, so a collision can
        never be re-labelled into a recoverable class (R10-IMPLEMENT-02-R1
        / S1-A).

        HARD_STOP-class failures keep the existing fatal path unchanged
        (revision ``safe_stop`` + RuntimeError). Recoverable failures stop
        the vehicle through the normal Kernel path, persist a resumable
        TaskRunState and raise TaskDeferredError instead of terminating
        the whole autonomous task.
        """
        decision = continuation.handle_stage_failure(
            stage,
            reason,
            failure_class=failure_class,
            verifier_safety=verifier_safety,
            kernel_denied=kernel_denied,
            stage_payloads=stage_payloads,
            candidates=candidates,
            expected_pose=expected_pose,
        )
        run_state["failure"] = reason
        if decision.task_state is TaskContinuationState.HARD_STOP:
            # R10-IMPLEMENT-02-R2 (Task D): persist the HARD_STOP task
            # state BEFORE the fatal exception propagates, so the hard
            # safety facts, source paths and failure context survive the
            # process. A persistence failure is recorded (never silently
            # continued, never faked as success) but must not soften the
            # fail-closed raise below.
            _persist_task_run_state(
                stage=stage,
                reason=reason,
                decision=decision,
            )
            _set_stage(
                stage,
                status=revision_status,
                request_id=request_id,
                host_client=host_client,
            )
            raise RuntimeError(reason)
        run_state["task_state"] = decision.task_state.value
        run_state["task_deferred"] = True
        _set_stage(
            stage,
            status="deferred",
            request_id=request_id,
            host_client=host_client,
        )
        persisted = _persist_task_run_state(
            stage=stage,
            reason=reason,
            decision=decision,
            expected_pose=expected_pose,
            evidence_refs=evidence_refs,
        )
        raise TaskDeferredError(
            task_state=decision.task_state,
            stage=stage,
            reason=reason,
            decision=decision,
            state_file=persisted.get("state_file"),
        )

    def _after_entry(**kwargs):
        session = kwargs["session"]
        ego = kwargs["ego"]
        host_client = kwargs["host_client"]
        final_verification = kwargs["final_verification"]
        collision_events = kwargs["collision_events"]
        entry_kernel = tuple(
            {
                "request_id": (record.get("kernel") or {}).get("request_id"),
                "intent_id": (record.get("kernel") or {}).get("intent_id"),
                "execution_status": (record.get("kernel") or {}).get(
                    "execution_status"
                ),
                "session_id": (record.get("kernel") or {}).get("session_id"),
                "context_revision": (record.get("kernel") or {}).get(
                    "context_revision"
                ),
            }
            for record in kwargs.get("round_records") or ()
            if (record.get("kernel") or {}).get("request_id")
        )
        run_state["entry"] = {
            "decision": final_verification.stage,
            "completed": final_verification.completed,
            "final_state": kwargs["final_state"],
            "final_measurement": kwargs["final_measurement"].to_metadata(),
            "final_verification": final_verification.to_metadata(),
            "kernel_correlations": list(entry_kernel),
        }
        result["connections"].append(
            _connection_snapshot(session, ego, "ENTRY_COMPLETED")
        )
        if not final_verification.completed:
            run_state["failure"] = "Entry did not complete"
            state["stage_results"]["ENTRY"] = {
                "ok": False,
                "verification": final_verification.to_metadata(),
            }
            _set_stage(
                "ENTRY",
                status="safe_stop",
                request_id=f"{TASK_ID}-stage-entry-failed",
                host_client=host_client,
            )
            return
        state["stage_results"]["ENTRY"] = {
            "ok": True,
            "final_state": kwargs["final_state"],
            "final_measurement": kwargs["final_measurement"].to_metadata(),
            "kernel_correlations": list(entry_kernel),
        }
        state["last_execution"] = {
            "stage": "ENTRY",
            "final_state": kwargs["final_state"],
            "kernel_correlations": list(entry_kernel),
        }
        _set_stage(
            "POSE_REFINEMENT",
            completed=[
                "GOAL_UNDERSTANDING",
                "TARGET_BINDING",
                "APPROACH",
                "TARGET_VERIFICATION",
                "ALIGNMENT",
                "ENTRY",
            ],
            status="running",
            request_id=f"{TASK_ID}-stage-pose-refinement",
            host_client=host_client,
        )

        refine_kwargs = dict(kwargs)
        refine_kwargs.pop("out_dir", None)
        refine_kwargs["geometry_probe"] = str(GEOMETRY_PROBE)
        with span(
            "stage.POSE_REFINEMENT",
            metadata={"entry_completed": True},
        ) as stage_span:
            outcome = refine05._callback(out_dir=refine_dir, **refine_kwargs)
            refine_result = outcome.get("result") or {}
            refine_ok = bool(
                outcome.get("status") == "PASS"
                and refine_result.get("parking_pose_ready") is True
            )
            stage_span.set(
                status=outcome.get("status"),
                decision=outcome.get("decision"),
                parking_pose_ready=refine_result.get("parking_pose_ready"),
                kernel_executions=refine_result.get("kernel_executions"),
                rounds=len(refine_result.get("rounds") or ()),
            )
            stage_span.set_status("ok" if refine_ok else "error")
        run_state["refinement"] = outcome
        state["stage_results"]["POSE_REFINEMENT"] = {
            "ok": refine_ok,
            "decision": outcome.get("decision"),
            "status": outcome.get("status"),
            "final_measurement": refine_result.get("final_measurement"),
            "rounds": refine_result.get("rounds"),
        }
        result["connections"].append(
            _connection_snapshot(session, ego, "PARKING_POSE_READY")
        )
        if not refine_ok:
            run_state["failure"] = (
                "refinement did not reach PARKING_POSE_READY"
            )
            _set_stage(
                "POSE_REFINEMENT",
                status=(
                    "safe_stop"
                    if outcome.get("decision") == "SAFE_STOP"
                    else "failed"
                ),
                request_id=f"{TASK_ID}-stage-pose-refinement-failed",
                host_client=host_client,
            )
            return
        state["last_execution"] = {
            "stage": "POSE_REFINEMENT",
            "final_state": refine_result.get("final_state"),
            "rounds": refine_result.get("rounds"),
        }
        _set_stage(
            "FINAL_VERIFICATION",
            completed=[
                "GOAL_UNDERSTANDING",
                "TARGET_BINDING",
                "APPROACH",
                "TARGET_VERIFICATION",
                "ALIGNMENT",
                "ENTRY",
                "POSE_REFINEMENT",
            ],
            status="running",
            request_id=f"{TASK_ID}-stage-final-verification",
            host_client=host_client,
        )

        with span(
            "stage.FINAL_VERIFICATION",
            metadata={"parking_pose_ready": refine_ok},
        ) as stage_span:
            final = final06._run_final_verification(kwargs, outcome, final_dir)
            stage_span.set(
                verifier_decision=(final.get("verifier") or {}).get("decision"),
                gate_decision=(final.get("gate") or {}).get("decision"),
                final_parking_verified=final.get("final_parking_verified"),
                parking_completed=(final.get("gate") or {}).get(
                    "parking_completed"
                ),
            )
            stage_span.set_status(
                "ok" if final.get("final_parking_verified") else "error"
            )
        run_state["final"] = final
        session01._write_json(final_dir / "session_final.json", final)
        verifier = final.get("verifier") or {}
        checks = verifier.get("checks") or {}
        state["final_verification"] = {
            "decision": verifier.get("decision"),
            "verification_passed": verifier.get("verification_passed"),
            "checks_passed": sum(
                1 for value in checks.values() if value is True
            ),
            "checks_total": len(checks),
            "reasons": verifier.get("reasons"),
        }
        state["stage_results"]["FINAL_VERIFICATION"] = {
            "ok": bool(final.get("final_parking_verified")),
            "verifier": state["final_verification"],
        }
        with span(
            "stage.COMPLETION",
            metadata={"source": "final_parking_verifier"},
        ) as stage_span:
            composite = session01._composite_completion_decision(final)
            stage_span.set(
                composite=composite,
                parking_completed=(
                    None if composite is None else composite.get("parking_completed")
                ),
            )
            stage_span.set_status("ok" if composite is not None else "error")
        state["completion_gate"] = composite
        state["stage_results"]["COMPLETION"] = {
            "ok": composite is not None,
            "gate": final.get("gate"),
        }
        result["connections"].append(
            _connection_snapshot(session, ego, "FINAL_VERIFICATION")
        )
        if composite is not None:
            state["completed_stages"] = [
                "GOAL_UNDERSTANDING",
                "TARGET_BINDING",
                "APPROACH",
                "TARGET_VERIFICATION",
                "ALIGNMENT",
                "ENTRY",
                "POSE_REFINEMENT",
                "FINAL_VERIFICATION",
                "COMPLETION",
            ]
            state["current_stage"] = "COMPLETED"
            _set_stage(
                "COMPLETED",
                completed=state["completed_stages"],
                status="completed",
                request_id=f"{TASK_ID}-stage-completed",
                host_client=host_client,
            )
        else:
            run_state["failure"] = (
                "final verification or completion gate did not complete"
            )
            _set_stage(
                "FINAL_VERIFICATION",
                status="failed",
                request_id=f"{TASK_ID}-stage-final-verification-failed",
                host_client=host_client,
            )

        if not run_state.get("_session_closed"):
            if state.get("current_stage") == "COMPLETED" and (
                (state.get("completion_gate") or {}).get("parking_completed") is True
            ):
                success_reason = "SUCCESS"
            elif run_state.get("failure"):
                last_stage = state.get("current_stage")
                stage_result = (state.get("stage_results") or {}).get(last_stage) or {}
                stage_status = stage_result.get("status")
                if stage_status in ("safe_stop", "blocked"):
                    success_reason = "SAFETY_STOP"
                else:
                    success_reason = "FAILURE"
            else:
                success_reason = "FAILURE"
            closure = _close_kernel_session(
                host_client,
                args.session_id,
                TASK_ID,
                success_reason,
                run_state,
            )
            run_state["session_closure"] = closure
            run_state["_session_closed"] = True

    bridge_state = None
    bridge = None
    host_client = None
    session = None
    ego = None
    entry_started = False
    lifecycle_span = None
    old_env = {}
    operator_abort_channel = None
    operator_abort_listener = None
    try:
        # Production operator cancellation: independent listener thread over
        # an operator-created persistent FIFO or stdin (real terminal / held
        # pipe); lifetime covers the whole live_parking task including
        # synchronous Kernel requests for Alignment/Recovery/calibration.
        operator_abort_fifo = getattr(args, "operator_abort_fifo", None)
        operator_abort_channel = OperatorAbortChannel(
            source=(
                "live_parking_operator_fifo"
                if operator_abort_fifo
                else "live_parking_operator_stdin"
            )
        )
        operator_abort_listener = OperatorInputListener(
            operator_abort_channel,
            input_fifo=operator_abort_fifo,
        )
        result["operator_abort_channel"] = operator_abort_listener.start()
        startup_abort_state = read_operator_abort(operator_abort_channel)
        result["operator_abort_startup_check"] = startup_abort_state
        if not startup_abort_state.get("available"):
            run_state["failure"] = (
                "operator_abort_channel_unavailable:"
                + str(startup_abort_state.get("reason") or "unavailable")
            )
            raise RuntimeError(run_state["failure"])
        if startup_abort_state.get("abort_requested"):
            run_state["failure"] = "operator_abort_requested_before_start"
            raise RuntimeError(run_state["failure"])
        with span("planner_bridge.start") as item:
            bridge_state = bridge_runner._start_planner_bridge(
                args.python,
                max_new_tokens=args.max_new_tokens,
                model_timeout=args.model_timeout,
                enable_thinking=bool(args.enable_thinking),
                log_path=output / "planner_bridge_stderr.log",
                cwd=REPO_ROOT,
            )
            item.set(
                endpoint=bridge_state["endpoint"],
                ready=bridge_state["ready"],
                log_path=bridge_state["log_path"],
            )
        result["planner_bridge"] = {
            "endpoint": bridge_state["endpoint"],
            "ready": bridge_state["ready"],
            "command_without_token": bridge_state["command_without_token"],
            "token_recorded": False,
            "stderr_log": bridge_state["log_path"],
        }
        env = bridge_runner._planner_env(bridge_state)
        old_env = {
            key: os.environ.get(key)
            for key in (
                "VLN_TAICHU_PLANNER_BRIDGE",
                "VLN_TAICHU_PLANNER_TOKEN",
                "VLN_TAICHU_PLANNER_TIMEOUT_MS",
                "PYTHONPATH",
            )
        }
        os.environ.update(env)

        with span(
            "carla.session_setup",
            metadata={"scenario_id": scenario.scenario_id},
        ) as setup_span:
            session = nav01b.Session(
                args.host, args.port, str(output), map_name="UndergroundCarPark"
            )
            leftovers = leftover_actors(session.world)
            if leftovers:
                raise RuntimeError(
                    "world already contains vln_ actors; refusing to run the live "
                    "parking task on an unknown scene"
                )
            ego = session.spawn_vehicle(
                nav01e.EGO_ROLE,
                scenario.spawn["x"],
                scenario.spawn["y"],
                scenario.spawn["z"],
                scenario.spawn["yaw_deg"],
            )
            parked = None
            if scenario.parked_obstacle_bay:
                parked = binder.spawn_parked_vehicle(
                    session, scenario.parked_obstacle_bay
                )
            session.tick(40)
            ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
            session.tick(10)
            result["parked_obstacle"] = (
                {
                    "actor_id": int(parked.id),
                    "type_id": parked.type_id,
                    "role_name": parked.attributes.get("role_name"),
                    "purpose": (
                        "scenario obstruction in "
                        f"{scenario.parked_obstacle_bay}"
                    ),
                }
                if parked is not None
                else None
            )
            setup_span.set(
                map=session.world.get_map().name,
                server_version=session.client.get_server_version(),
                ego_actor_id=int(ego.id),
                ego_type_id=ego.type_id,
                parked_obstacle_id=(
                    None if parked is None else int(parked.id)
                ),
                spawn=dict(scenario.spawn),
            )
        spawn_label = (
            f"SPAWN_{scenario.start_node.upper()}_WITH_"
            f"{(scenario.parked_obstacle_bay or 'NO_OBSTACLE').upper()}"
        )
        result["connections"].append(
            _connection_snapshot(session, ego, spawn_label)
        )
        if demo is not None:
            demo.on_ego(session, ego, parked, output)
            demo.on_stage("GOAL_UNDERSTANDING", "running", state, None)

        # CAP-18.01C-03: the LOS preflight runs on the real scene before the
        # Kernel Session exists. A live-binding run with no view that can see
        # the occupancy-critical region is refused here, not after a Session
        # and several model calls.
        binding_preflight = None
        if not args.target_binding_json:
            with span(
                "binding.preflight",
                metadata={
                    "target_bay": scenario.target_bay,
                    "target_slot_node": scenario.target_slot_node,
                    "candidate_count": len(NORMAL_BINDING_VIEWS)
                    + len(RECOVERY_VIEWS),
                },
            ) as preflight_span:
                binding_preflight = _binding_preflight(
                    session=session,
                    ego=ego,
                    target_bay_id=scenario.target_bay,
                    target_slot_node_id=scenario.target_slot_node,
                )
                preflight_span.set(
                    status=binding_preflight.status,
                    visible_count=len(binding_preflight.selected_view_names),
                    reason_codes=list(binding_preflight.reason_codes),
                    occluder_unknown=binding_preflight.occluder_unknown,
                )
                preflight_span.set_status(
                    "ok"
                    if binding_preflight.status == PREFLIGHT_PASS
                    else "error"
                )
            run_state["binding_preflight"] = binding_preflight
            result["binding_preflight"] = binding_preflight.to_metadata()
            session01._write_json(
                binding_dir / "binding_preflight.json",
                binding_preflight.to_metadata(),
            )
            state["binding_preflight"] = binding_preflight.to_metadata()
            if binding_preflight.status != PREFLIGHT_PASS:
                state["current_stage"] = "BINDING_PREFLIGHT"
                state["stage_results"]["BINDING_PREFLIGHT"] = {
                    "ok": False,
                    "status": binding_preflight.status,
                    "reason_codes": list(binding_preflight.reason_codes),
                    "selected_view_names": list(
                        binding_preflight.selected_view_names
                    ),
                }
                run_state["failure"] = (
                    "binding LOS preflight blocked before Kernel Session: "
                    f"status={binding_preflight.status}; "
                    f"reason_codes={','.join(binding_preflight.reason_codes)}"
                )
                preflight_decision = continuation.handle_stage_failure(
                    "BINDING_PREFLIGHT",
                    run_state["failure"],
                    failure_class="EVIDENCE",
                    stage_payloads=(binding_preflight.to_metadata(),),
                )
                if (
                    preflight_decision.task_state
                    is TaskContinuationState.HARD_STOP
                ):
                    # R10-IMPLEMENT-02-R2 (Task D): persist before raise.
                    _persist_task_run_state(
                        stage="BINDING_PREFLIGHT",
                        reason=run_state["failure"],
                        decision=preflight_decision,
                    )
                    raise RuntimeError(run_state["failure"])
                run_state["task_state"] = preflight_decision.task_state.value
                run_state["task_deferred"] = True
                preflight_persisted = _persist_task_run_state(
                    stage="BINDING_PREFLIGHT",
                    reason=run_state["failure"],
                    decision=preflight_decision,
                )
                raise TaskDeferredError(
                    task_state=preflight_decision.task_state,
                    stage="BINDING_PREFLIGHT",
                    reason=run_state["failure"],
                    decision=preflight_decision,
                    state_file=preflight_persisted.get("state_file"),
                )

        def _no_stage(permit):
            return {
                "status": "rejected",
                "stop_reason": "no_stage_handler_configured",
                "pre_state": _state(session, ego),
                "post_state": _state(session, ego),
                "stopped": True,
                "segment_success": False,
            }

        def _verify_fresh_stop(_permit):
            state = _state(session, ego)
            return {
                "stopped": bool(state["speed"] < entry04.STOP_SPEED_MPS),
                "speed_mps": state["speed"],
                "x": state["x"],
                "y": state["y"],
                "frame": state.get("frame"),
                "source": "fresh_carla_state_read",
            }

        with span("carla.execution_bridge.start") as item:
            authorization_key, authorization_key_id = (
                production_authorization_config
                if production_authorization_config is not None
                else resolve_local_authorization_config()
            )
            bridge = CarlaExecutionBridge(
                _no_stage,
                authorization_key=authorization_key,
                authorization_key_id=authorization_key_id,
                stop_verifier=_verify_fresh_stop,
            )
            bridge.start()
            item.set(endpoint=bridge.endpoint)
        host_env = {
            **os.environ.copy(),
            **authorization_config_environment(
                authorization_key, authorization_key_id
            ),
            "VLN_CARLA_EXEC_BRIDGE": bridge.endpoint,
            "VLN_CARLA_EXEC_TOKEN": bridge.token,
            "VLN_CARLA_EXEC_TIMEOUT_MS": str(args.kernel_exec_timeout_ms),
        }
        with span("kernel.host.start") as item:
            host_client = HostClient([str(host_exe)], env=host_env)
            item.set(host_exe=str(host_exe), bridge_endpoint=bridge.endpoint)

        lifecycle_span = span(
            "session.lifecycle",
            session_id=args.session_id,
            metadata={"kernel_host": str(host_exe)},
        )
        with span("session.create", metadata={"phase": "create"}) as item:
            created = session01._session_control(
                host_client,
                "session.create",
                {"session_id": args.session_id},
                f"{TASK_ID}-session-create",
                session_id=args.session_id,
            )
            item.set(
                accepted=created.get("accepted"),
                context_revision=created.get("context_revision"),
                session_state=created.get("session_state"),
                error=created.get("error"),
            )
            item.set_status("ok" if created.get("accepted") else "error")
        if not created.get("accepted"):
            raise RuntimeError(
                "session.create failed: "
                f"{created.get('error') or created}"
            )
        entry04.CONTEXT_REVISION = created.get("context_revision")
        if result.get("experiment") is not None:
            result["experiment"]["context_revision"] = entry04.CONTEXT_REVISION

        memory_record = {
            "enabled": bool(args.memory_enabled),
            "group": experiment_group,
            "db_path": str(args.memory_db) if args.memory_db else None,
            "scene_query": None,
            "retrieval_status": "disabled",
            "retrieved_experience_ids": [],
            "match_levels": {},
            "injection": None,
            "context_revision_before_injection": None,
            "context_revision_after_injection": None,
            "first_prompt_contains_experience": None,
        }
        result["memory"] = memory_record

        injection = None
        if args.memory_enabled:
            map_name = session.world.get_map().name
            scene = ParkingSceneQuery(
                map_name=map_name,
                target_type="parking_bay",
                parking_type=None,
                obstacle_condition={
                    "parked_obstacle_actor_id": int(parked.id),
                    "parked_obstacle_role": parked.attributes.get("role_name"),
                    "recovery_used": False,
                },
                environment_features={},
            )
            with span(
                "memory.pipeline",
                metadata={
                    "db_path": str(args.memory_db),
                    "limit": 3,
                    "create_session": False,
                },
            ) as memory_span:
                retrieval, injection = retrieve_and_inject_experience(
                    host_client,
                    args.session_id,
                    scene,
                    memory_client=AgentKernelMemoryClient(
                        args.memory_db,
                        timeout_s=float(
                            getattr(args, "memory_timeout_s", 30.0) or 30.0
                        ),
                    ),
                    limit=3,
                    create_session=False,
                    request_id_prefix=f"{TASK_ID}-memory",
                )
                memory_span.set(
                    retrieval_status=retrieval.status,
                    candidate_matches=len(retrieval.matches),
                    decision_matches=len(retrieval.decision_matches),
                    injected=injection.injected,
                    injected_experience_ids=list(injection.experience_ids),
                    context_revision_before=injection.context_revision_before,
                    context_revision_after=injection.context_revision_after,
                )
                memory_span.set_status(
                    "ok"
                    if retrieval.status == "matched" and injection.injected
                    else "error"
                )
            decision_ids = [
                match.experience.experience_id
                for match in retrieval.decision_matches
            ]
            memory_record.update(
                {
                    "scene_query": scene.to_dict(),
                    "retrieval_status": retrieval.status,
                    "retrieved_experience_ids": decision_ids,
                    "match_levels": {
                        match.experience.experience_id: match.match.level
                        for match in retrieval.decision_matches
                    },
                    "injection": injection.to_metadata(),
                    "context_revision_before_injection": (
                        injection.context_revision_before
                    ),
                    "context_revision_after_injection": (
                        injection.context_revision_after
                    ),
                }
            )
            session01._write_json(
                memory_dir / "retrieval.json", retrieval.to_metadata()
            )
            session01._write_json(
                memory_dir / "context_injection.json",
                injection.to_metadata(),
            )
            _apply_memory_stage_result(
                args,
                retrieval=retrieval,
                injection=injection,
                result=result,
                run_state=run_state,
                memory_record=memory_record,
                state=state,
            )
        else:
            session01._write_json(memory_dir / "retrieval.json", memory_record)

        # Only ids that were ACTUALLY injected may drive the fast-path
        # decision and the first-prompt check: retrieval candidates alone
        # are diagnostics, never an injection claim.
        expected_ids: tuple[str, ...] = _expected_injected_ids(
            bool(args.memory_enabled), injection
        )
        # A Memory experiment validates that the injected experience reaches
        # the first model prompt.  It therefore must use the original image +
        # Taichu path even for an instruction the fast path understands.
        fast_path_enabled = _fast_path_enabled_for_memory(expected_ids)

        with span(
            "stage.GOAL_UNDERSTANDING",
            metadata={"skill": "vln.parking.task_understanding"},
        ) as stage_span:
            task = _run_task_understanding(
                session=session,
                ego=ego,
                host_client=host_client,
                session_id=args.session_id,
                state=state,
                out_dir=task_dir,
                instruction=instruction,
                fast_path_enabled=fast_path_enabled,
                supported_explicit_bay_ids=frozenset({scenario.target_bay}),
            )
            # The Binding input is a live object; keep it out of the JSON task
            # record and hand it to main through a private key.
            binding_instruction = task.pop("_binding_instruction", None)
            stage_span.set(
                ok=task.get("ok"),
                attempts=len(task.get("attempts") or ()),
                evaluated=task.get("evaluated"),
                server_response_id=task.get("server_response_id"),
                **dict(task.get("trace_metadata") or {}),
            )
            stage_span.set_status("ok" if task.get("ok") else "error")
        run_state["task"] = task
        session01._write_json(task_dir / "result.json", task)
        if args.memory_enabled and expected_ids:
            first_prompts = [
                ((attempt.get("request") or {}).get("final_prompt") or "")
                for attempt in task.get("attempts") or ()
            ]
            contains = any(
                experience_id in prompt
                for experience_id in expected_ids
                for prompt in first_prompts
            )
            memory_record["first_prompt_contains_experience"] = contains
            session01._write_json(
                memory_dir / "first_prompt_check.json",
                {
                    "expected_experience_ids": list(expected_ids),
                    "attempt_count": len(first_prompts),
                    "first_prompt_contains_experience": contains,
                },
            )
            _apply_first_prompt_experience_check(
                args,
                contains=contains,
                result=result,
                run_state=run_state,
            )
        if not task.get("ok"):
            run_state["failure"] = (
                "task understanding did not start: "
                + ", ".join(task.get("reasons") or ())
            )
            state["stage_results"]["GOAL_UNDERSTANDING"] = {
                "ok": False,
                "reason": run_state["failure"],
            }
            _set_stage(
                "GOAL_UNDERSTANDING",
                status="blocked",
                request_id=f"{TASK_ID}-stage-task-understanding-blocked",
                host_client=host_client,
            )
            raise RuntimeError(run_state["failure"])
        state["goal_understanding"] = task.get("understanding")
        state["stage_results"]["GOAL_UNDERSTANDING"] = {
            "ok": True,
            "understanding": task.get("understanding"),
            "parsed_constraints": task.get("parsed_constraints"),
            "source": task.get("source"),
            "goal": task.get("goal"),
        }
        if binding_instruction is None:
            binding_reason = (
                task.get("binding_instruction_error")
                or "binding_instruction_unavailable"
            )
            run_state["failure"] = (
                "target selection is not supported by the current driver: "
                + binding_reason
            )
            state["stage_results"]["GOAL_UNDERSTANDING"] = {
                "ok": True,
                "reason": run_state["failure"],
                "goal_understanding": task.get("goal_understanding"),
                "binding_instruction_error": binding_reason,
            }
            _set_stage(
                "GOAL_UNDERSTANDING",
                status="blocked",
                request_id=f"{TASK_ID}-stage-target-support-blocked",
                host_client=host_client,
            )
            raise RuntimeError(run_state["failure"])
        _set_stage(
            "TARGET_BINDING",
            completed=["GOAL_UNDERSTANDING"],
            status="running",
            request_id=f"{TASK_ID}-stage-target-binding",
            host_client=host_client,
        )

        parsed_instruction = binding_instruction
        with span(
            "stage.TARGET_BINDING",
            metadata={"skill": "vln.parking.target_binding"},
        ) as stage_span:
            if args.target_binding_json:
                prebound_path = Path(args.target_binding_json).resolve()
                prebound = prebound_binding_artifact
                if prebound is None or prebound_binding_validation is None:
                    raise RuntimeError(
                        "prebound binding was not validated before CARLA spawn"
                    )
                artifact_sha256 = session01._sha256_file(prebound_path)
                if artifact_sha256 != prebound_binding_sha256:
                    raise RuntimeError(
                        "prebound binding artifact changed after pre-spawn "
                        "validation"
                    )
                if prebound.status != "bound":
                    raise RuntimeError(
                        "pre-bound artifact is not bound: "
                        f"{prebound.status!r}"
                    )
                assert_binding_matches_target(
                    prebound,
                    target_bay_id=scenario.target_bay,
                    target_slot_node_id=scenario.target_slot_node,
                )
                binding_run = {
                    "ok": True,
                    "binding": prebound,
                    "binding_metadata": prebound.to_metadata(),
                    "binding_path": str(binding_dir / "binding.json"),
                    "record": {
                        "source": "prebound_artifact_reused",
                        "artifact_path": str(prebound_path),
                        "artifact_sha256": artifact_sha256,
                        "prebound_validation": prebound_binding_validation,
                        "note": (
                            "identity artifact reused for the same scene and "
                            "bound target after pre-spawn task/identity/"
                            "direction/floor validation; live Target "
                            "Verification still runs from the execution pose "
                            "and is the occupancy authority"
                        ),
                    },
                    "attempts": [],
                    "recovery": None,
                    "recovery_context": None,
                    "assessment": None,
                    "assessment_summary": None,
                    "reused": True,
                }
                session01._write_json(
                    Path(binding_run["binding_path"]),
                    prebound.to_metadata(),
                )
            else:
                binding_run = _run_binding(
                    session=session,
                    ego=ego,
                    out_dir=binding_dir,
                    parsed_instruction=parsed_instruction,
                    target_bay_id=scenario.target_bay,
                    target_slot_node_id=scenario.target_slot_node,
                    recovery_max_views=args.binding_recovery_max_views,
                    recovery_min_vacant=args.binding_recovery_min_vacant,
                    preflight=binding_preflight,
                )
            stage_span.set(
                ok=binding_run.get("ok"),
                attempts=len(binding_run.get("attempts") or ()),
                selected_view=binding_run.get("selected_view"),
                selected_attempt=binding_run.get("selected_attempt"),
                recovery_used=binding_run.get("recovery") is not None,
                bay_id=(
                    None
                    if not isinstance(binding_run.get("binding_metadata"), dict)
                    else binding_run["binding_metadata"].get("bay_id")
                ),
                reason=binding_run.get("reason"),
            )
            stage_span.set_status(
                "ok" if binding_run.get("ok") else "error"
            )
        run_state["binding"] = binding_run
        recovery_context = binding_run.get("recovery_context") or binding_run.get(
            "recovery"
        )
        state["binding_recovery"] = recovery_context
        state["target_occupancy_assessment"] = binding_run.get(
            "assessment_summary"
        )
        if not binding_run.get("ok"):
            run_state["failure"] = (
                "live target binding did not select "
                f"{scenario.target_bay}/{scenario.target_slot_node}: "
                f"{binding_run.get('reason')}"
            )
            state["stage_results"]["TARGET_BINDING"] = {
                "ok": False,
                "binding": binding_run.get("binding_metadata"),
                "recovery": recovery_context,
                "assessment": binding_run.get("assessment_summary"),
                "diagnostics": binding_run.get("diagnostics"),
                "reason": binding_run.get("reason"),
            }
            _stage_task_failure(
                "TARGET_BINDING",
                reason=run_state["failure"],
                failure_class="EVIDENCE",
                stage_payloads=(binding_run,),
                revision_status="blocked",
                request_id=f"{TASK_ID}-stage-binding-blocked",
                host_client=host_client,
            )
        binding = binding_run["binding"]
        assert_binding_matches_target(
            binding,
            target_bay_id=scenario.target_bay,
            target_slot_node_id=scenario.target_slot_node,
        )
        state["target"] = {
            "bay_id": binding.bay_id,
            "slot_node_id": binding.slot_node_id,
            "target_id": binding.bay_id,
            "approach_node_id": approach_node_for_slot(binding.slot_node_id),
        }
        state["target_binding"] = binding_run["binding_metadata"]
        state["stage_results"]["TARGET_BINDING"] = {
            "ok": True,
            "binding": binding_run["binding_metadata"],
            "model_text": binding_run["record"].get("model_text"),
            "recovery": binding_run.get("recovery_context")
            or binding_run.get("recovery"),
            "assessment": binding_run.get("assessment_summary"),
        }
        _set_stage(
            "APPROACH",
            completed=["GOAL_UNDERSTANDING", "TARGET_BINDING"],
            status="running",
            request_id=f"{TASK_ID}-stage-approach",
            host_client=host_client,
        )

        profile = require_target_profile(binding.bay_id, binding.slot_node_id)
        feasibility_target = profile.alignment_target(
            task_id=TASK_ID,
            obstacle_points=_load_obstacles(GEOMETRY_PROBE),
        )
        validation_override = None
        joint_plan = None
        joint_alignment_policy = None
        joint_terminal_offset_m = 2.4
        approach_failure = None
        path_acquisition_completed = False
        if args.joint_connector_plan:
            joint_plan = load_joint_connector_plan(args.joint_connector_plan)
            if bridged_target is not None and not joint_plan_identity_matches(
                joint_plan.candidate_id, bridged_target
            ):
                raise RuntimeError(
                    "joint connector plan identity "
                    f"{joint_plan.candidate_id!r} does not match the bridged "
                    f"target {bridged_target.bay_id!r}"
                )
            joint_alignment_policy = _joint_alignment_policy(joint_plan)
            run_state["joint_alignment_policy"] = joint_alignment_policy
            joint_terminal_offset_m = joint_terminal_offset_for_length(
                _joint_connector_length_m(joint_plan)
            )
            # Geometry-aware coarse/fine split: when the plan ends with a
            # straight segment, stop the coarse AT ITS START so the split
            # station is on a straight (projection-stable) and the bounded
            # terminal stage receives nearly the whole straight as its
            # range. The fine's start connector is an exact-tangent cubic:
            # its min radius scales with the square of the chord, so a
            # stop deep inside the straight leaves too short a chord for
            # the measured stop transient (EXP-05 attempt 11: 0.70 m
            # remaining, +2.13 deg/+0.035 m same-side residual → best
            # connector radius 0.24 m < 3.0 m floor), while attempt 10
            # (1.23 m remaining) was feasible and converged. The coarse
            # settling the deeper station gives up is absorbed by the
            # connector over the long chord instead.
            final_line_m = _joint_final_straight_length_m(joint_plan)
            if final_line_m >= 1.4:
                joint_terminal_offset_m = final_line_m - 0.10
            staging_x, staging_y, staging_yaw = joint_plan.staging_pose
            if not feasibility_target.region_contains(staging_x, staging_y):
                raise RuntimeError(
                    "joint candidate staging pose is outside the measured "
                    "Alignment acceptance region"
                )
            # The hand-off consistency is measured against the ENTRY START -
            # the measured alignment reference the Entry route departs from -
            # not the entry_xy waypoint it passes later (straight-in
            # descriptors like east11 stage 2.9 m outside entry_xy by
            # design). For every static geometry this is also stricter:
            # bay03's staging sits 0.55 m from entry_xy but exactly on its
            # reference.
            entry_distance = math.hypot(
                staging_x - feasibility_target.reference_xy[0],
                staging_y - feasibility_target.reference_xy[1],
            )
            if entry_distance > APPROACH_AREA_RADIUS_M + 1e-9:
                raise RuntimeError(
                    "joint candidate staging pose is "
                    f"{entry_distance:.3f} m from the measured Entry start "
                    f"(alignment reference; limit {APPROACH_AREA_RADIUS_M:.3f} m)"
                )
            stop_offset = float(args.joint_approach_stop_offset_m)
            if stop_offset < 0.0:
                raise RuntimeError("joint approach stop offset must be >= 0")
            if stop_offset > 0.0:
                stop_x, stop_y, stop_yaw = approach_stop_pose(
                    joint_plan, offset_m=stop_offset
                )
            else:
                stop_x, stop_y, stop_yaw = staging_x, staging_y, staging_yaw
            if not feasibility_target.region_contains(stop_x, stop_y):
                raise RuntimeError(
                    "joint approach stop pose is outside the measured "
                    "Alignment acceptance region"
                )
            joint_endpoint = ApproachEndpoint(
                endpoint_id=f"joint_{joint_plan.candidate_id}",
                x=stop_x,
                y=stop_y,
                yaw_rad=stop_yaw,
                standoff_m=math.hypot(
                    stop_x - feasibility_target.entry_xy[0],
                    stop_y - feasibility_target.entry_xy[1],
                ),
                lateral_m=0.0,
                source="joint_connector_plan_alignment_envelope",
            )
            approach_plan = _JointApproachPlan(
                joint_plan,
                joint_endpoint,
                metadata={
                    "schema": "vln.cap08c02.joint_approach_plan.v1",
                    "status": ApproachPlanStatus.SELECTED,
                    "source": "evaluated joint candidate",
                    "joint_candidate_id": joint_plan.candidate_id,
                    "connector_planner": joint_plan.connector_planner,
                    "start_pose": {
                        "x": round(joint_plan.start_pose[0], 6),
                        "y": round(joint_plan.start_pose[1], 6),
                        "yaw_rad": round(joint_plan.start_pose[2], 9),
                    },
                    "staging_pose": {
                        "x": round(staging_x, 6),
                        "y": round(staging_y, 6),
                        "yaw_rad": round(staging_yaw, 9),
                    },
                    "approach_stop_offset_m": stop_offset,
                    "approach_stop_pose": {
                        "x": round(stop_x, 6),
                        "y": round(stop_y, 6),
                        "yaw_rad": round(stop_yaw, 9),
                    },
                    "entry_distance_m": round(entry_distance, 6),
                    "pose_count": len(joint_plan.poses),
                    "selected": {
                        "endpoint": joint_endpoint.to_metadata(),
                        "joint_candidate_id": joint_plan.candidate_id,
                    },
                    "semantics": (
                        "the joint navigator executes this exact trajectory "
                        "through the Agent-Kernel; no endpoint re-planning"
                    ),
                },
            )
        elif args.validation_approach_endpoint:
            if profile.bay_id != "bay03":
                raise RuntimeError(
                    "endpoint override is only defined for the bay03 "
                    "validation scene"
                )
            override_x, override_y, override_yaw_deg = (
                _parse_validation_endpoint(args.validation_approach_endpoint)
            )
            override_endpoint = endpoint_from_pose(
                target=feasibility_target,
                x=override_x,
                y=override_y,
                yaw_rad=math.radians(override_yaw_deg),
                endpoint_id="validation_override",
                source="validation_only_forced_endpoint",
            )
            override_evaluation = evaluate_approach_endpoint(
                override_endpoint,
                target=feasibility_target,
                task_id=TASK_ID,
                max_alignment_rounds=4,
            )
            approach_plan = _ValidationApproachPlan(
                override_endpoint, override_evaluation
            )
            validation_override = {
                "schema": "vln.cap12_02_01.validation_override.v1",
                "enabled": True,
                "endpoint": override_endpoint.to_metadata(),
                "entry_feasibility": override_evaluation.to_metadata(),
                "note": (
                    "pre-Approach feasibility planning bypassed for validation; "
                    "post-Approach Entry audit, Alignment recovery and all "
                    "Kernel/completion gates remain enforced"
                ),
            }
        else:
            route_points = None
            approach_node_id = getattr(feasibility_target, "approach_node_id", None)
            if approach_node_id:
                path, _status = underground_carpark_parking_graph().astar(
                    scenario.start_node, approach_node_id
                )
                if path is not None:
                    route_points = tuple(
                        underground_carpark_parking_graph().points(path)
                    )
            ego_transform = ego.get_transform()
            approach_plan = plan_approach_endpoint(
                task_id=TASK_ID,
                target=feasibility_target,
                max_alignment_rounds=4,
                route_points=route_points,
                start_pose=(
                    float(ego_transform.location.x),
                    float(ego_transform.location.y),
                    math.radians(float(ego_transform.rotation.yaw)),
                ),
                footprint=getattr(feasibility_target, "footprint", None),
                obstacle_points=getattr(feasibility_target, "obstacle_points", ()),
            )
            if approach_plan.status != ApproachPlanStatus.SELECTED:
                # CAP-18.03-08-07: the short terminal connector is the only
                # reachability gate above. When it refuses the measured start,
                # plan a real multi-segment acquisition from the current pose
                # and execute it through the same Agent-Kernel path before the
                # terminal Approach.
                measured_pose = (
                    float(ego_transform.location.x),
                    float(ego_transform.location.y),
                    math.radians(float(ego_transform.rotation.yaw)),
                )
                acquisition_evidence, acquisition_evidence_meta = (
                    align03._fresh_steering_evidence(
                        out_dir=approach_dir,
                        session=session,
                        ego=ego,
                        bridge=bridge,
                    )
                )
                run_state["acquisition_evidence"] = acquisition_evidence_meta
                acquisition_validity = None
                if acquisition_evidence is not None:
                    acquisition_validity = (
                        align03.evaluate_steering_evidence_validity(
                            acquisition_evidence,
                            mode=align03.EVIDENCE_MODE_LIVE,
                            expectation=align03._entry_expectation(session, ego),
                        )
                    )
                run_state["acquisition_evidence_validity"] = (
                    None
                    if acquisition_validity is None
                    else acquisition_validity.to_metadata()
                )
                continuous = plan_continuous_parking(
                    start_pose=measured_pose,
                    target=feasibility_target,
                    evidence=acquisition_evidence,
                    telemetry=(
                        None
                        if acquisition_validity is None
                        else {"evidence_valid": acquisition_validity.valid}
                    ),
                    # First-motion bootstrap only: no steering evidence exists
                    # before the acquisition itself, so this explicit lifecycle
                    # exception is recorded as UNMEASURED_BOOTSTRAP and is
                    # never reused by Alignment/Entry planning.
                    bootstrap_forward_unmeasured=acquisition_evidence is None,
                )
                run_state["continuous_parking_plan"] = continuous.to_metadata()
                session01._write_json(
                    approach_dir / "continuous_parking_plan.json",
                    continuous.to_metadata(),
                )
                if continuous.planning_feasible:
                    acquisition_result = _run_path_acquisition(
                        session=session,
                        ego=ego,
                        host_client=host_client,
                        bridge=bridge,
                        session_id=args.session_id,
                        target=feasibility_target,
                        acquisition=continuous,
                        out_dir=approach_dir,
                        state=state,
                        operator_abort=operator_abort_channel,
                    )
                    run_state["path_acquisition"] = acquisition_result
                    if not acquisition_result.get("ok"):
                        approach_failure = (
                            "path acquisition failed: "
                            + str(acquisition_result.get("reason"))
                        )
                    else:
                        staging_x, staging_y, staging_yaw = continuous.staging_pose
                        staging_endpoint = ApproachEndpoint(
                            endpoint_id="continuous_acquisition_staging",
                            x=float(staging_x),
                            y=float(staging_y),
                            yaw_rad=float(staging_yaw),
                            standoff_m=float(feasibility_target.standoff_m),
                            lateral_m=0.0,
                            source="continuous_path_acquisition",
                            approach_node_distance_m=0.0,
                        )
                        staging_evaluation = evaluate_approach_endpoint(
                            staging_endpoint,
                            target=feasibility_target,
                            task_id=TASK_ID,
                            max_alignment_rounds=4,
                        )
                        if staging_evaluation.ok:
                            approach_plan = ApproachEndpointPlan(
                                status=ApproachPlanStatus.SELECTED,
                                selected=staging_evaluation,
                                evaluations=(staging_evaluation,),
                                reason=(
                                    "selected continuous path-acquisition "
                                    f"staging pose {staging_x:.3f},"
                                    f"{staging_y:.3f}; the acquisition leg was "
                                    "executed through Agent-Kernel"
                                ),
                                terminal_reference=(
                                    resolve_approach_terminal_reference(
                                        feasibility_target
                                    )
                                ),
                            )
                            path_acquisition_completed = True
                        else:
                            approach_failure = (
                                "continuous acquisition staging is not "
                                "Entry-feasible: "
                                + ", ".join(staging_evaluation.reasons)
                            )
        session01._write_json(
            approach_dir / "approach_endpoint_plan.json",
            approach_plan.to_metadata(),
        )
        if validation_override is not None:
            session01._write_json(
                approach_dir / "validation_override.json",
                validation_override,
            )
        run_state["approach_plan"] = approach_plan.to_metadata()
        run_state["validation_approach_endpoint_override"] = (
            validation_override
        )
        result["validation_approach_endpoint_override"] = validation_override
        if approach_plan.status != ApproachPlanStatus.SELECTED:
            approach_failure = approach_failure or (
                "no entry-feasible approach endpoint: " + approach_plan.reason
            )
            approach_run = {
                "ok": False,
                "code": None,
                "result": {"approach_endpoint_plan": approach_plan.to_metadata()},
                "path": None,
            }
        else:
            if path_acquisition_completed:
                # The real multi-segment acquisition reached the staging pose
                # within the production endpoint tolerance; the graph node is
                # already occupied, so the Approach runner has no edge left.
                # The Approach stage is completed by the measured acquisition
                # result (real Kernel motion), not by a fabricated nav verdict.
                with span(
                    "stage.APPROACH",
                    metadata={"skill": "vln.motion.reposition.path_acquisition"},
                ) as stage_span:
                    approach_run = _path_acquisition_approach_run(
                        acquisition_result=run_state.get("path_acquisition")
                        or {},
                        binding=binding,
                        target=feasibility_target,
                        endpoint_plan=approach_plan,
                        out_dir=approach_dir,
                    )
                    stage_span.set(
                        ok=approach_run.get("ok"),
                        code=approach_run.get("code"),
                        status=(approach_run.get("result") or {}).get("status"),
                        task_status=(approach_run.get("result") or {}).get(
                            "task_status"
                        ),
                        source="path_acquisition",
                    )
                    stage_span.set_status(
                        "ok" if approach_run.get("ok") else "error"
                    )
            else:
                nav01e.PARKING_CONTEXT = session01._context_payload(state)
                with span(
                    "stage.APPROACH",
                    metadata={"skill": "vln.navigation.approach"},
                ) as stage_span:
                    approach_run = _run_approach(
                        session=session,
                        ego=ego,
                        host_client=host_client,
                        bridge=bridge,
                        session_id=args.session_id,
                        binding_path=binding_run["binding_path"],
                        endpoint_plan_path=(
                            None
                            if joint_plan is not None
                            else str(approach_dir / "approach_endpoint_plan.json")
                        ),
                        joint_connector_plan_path=args.joint_connector_plan,
                        joint_approach_stop_offset_m=float(
                            args.joint_approach_stop_offset_m
                        ),
                        # The single open-loop coarse connector overshoots the
                        # production 0.10 m Approach endpoint (run-01 of this
                        # CAP stopped 0.180 m past it). Any joint connector must
                        # hand the final metres to the existing two-stage
                        # terminal stage, exactly as the CAP-13 graph entry does.
                        joint_terminal_fine_approach=(
                            joint_terminal_stage_required(
                                joint_connector_present=(
                                    args.joint_connector_plan is not None
                                )
                            )
                        ),
                        joint_terminal_staging_offset_m=joint_terminal_offset_m,
                        joint_goal_distance_tolerance_m=float(
                            args.joint_goal_distance_tolerance_m
                        ),
                        joint_goal_heading_tolerance_deg=float(
                            args.joint_goal_heading_tolerance_deg
                        ),
                        out_dir=approach_dir,
                        scenario=scenario,
                        instruction=instruction,
                        approach_continuation=args.approach_continuation,
                        target_id=binding.bay_id,
                        terminal_area_radius_m=None,
                    )
                    stage_span.set(
                        ok=approach_run.get("ok"),
                        code=approach_run.get("code"),
                        status=(approach_run.get("result") or {}).get("status"),
                        task_status=(approach_run.get("result") or {}).get(
                            "task_status"
                        ),
                        rounds=len(
                            (approach_run.get("result") or {}).get("rounds") or ()
                        ),
                    )
                    stage_span.set_status(
                        "ok" if approach_run.get("ok") else "error"
                    )
            if approach_run.get("ok"):
                try:
                    final_state = (
                        (approach_run.get("result") or {}).get("final_state")
                        or {}
                    )
                    endpoint_comparison = _compare_selected_endpoint(
                        approach_plan,
                        final_state,
                        position_tolerance_m=(
                            float(args.joint_goal_distance_tolerance_m)
                            if joint_plan is not None
                            else APPROACH_TERMINAL_POSITION_TOLERANCE_M
                        ),
                        heading_tolerance_deg=(
                            float(args.joint_goal_heading_tolerance_deg)
                            if joint_plan is not None
                            else APPROACH_TERMINAL_HEADING_TOLERANCE_DEG
                        ),
                    )
                    actual_endpoint = endpoint_from_pose(
                        target=feasibility_target,
                        x=final_state["x"],
                        y=final_state["y"],
                        yaw_rad=math.radians(final_state["yaw"]),
                    )
                    endpoint_check = evaluate_approach_endpoint(
                        actual_endpoint,
                        target=feasibility_target,
                        task_id=TASK_ID,
                        max_alignment_rounds=4,
                        # The fixed-trajectory joint mode stops at the
                        # evaluated staging pose, not at the terminal-area
                        # node; its scene layer disables exactly this check
                        # (same documented semantics as
                        # scene_approach_planning).
                        enforce_approach_area=(joint_plan is None),
                    )
                    endpoint_check_meta = endpoint_check.to_metadata()
                    entry_ok = endpoint_check.ok
                    entry_reasons = list(endpoint_check.reasons)
                    alignment_status = endpoint_check.alignment_status
                    alignment_start = endpoint_check.alignment_start
                except (KeyError, TypeError, ValueError) as error:
                    approach_run["ok"] = False
                    approach_failure = (
                        "approach endpoint evaluation failed: "
                        f"{type(error).__name__}: {error}"
                    )
                else:
                    session01._write_json(
                        approach_dir / "approach_endpoint_check.json",
                        endpoint_check_meta,
                    )
                    session01._write_json(
                        approach_dir / "approach_endpoint_verification.json",
                        endpoint_comparison,
                    )
                    approach_run["endpoint_plan"] = approach_plan.to_metadata()
                    approach_run["endpoint_feasibility"] = endpoint_check_meta
                    approach_run["endpoint_verification"] = endpoint_comparison
                    if not endpoint_comparison["terminal_pose_reached"]:
                        approach_run["ok"] = False
                        approach_run["terminal_failure_code"] = (
                            endpoint_comparison["terminal_failure_code"]
                        )
                        approach_failure = (
                            f"{endpoint_comparison['terminal_failure_code']}: "
                            "real CARLA stop did not satisfy the selected "
                            "endpoint ("
                            f"position_error="
                            f"{endpoint_comparison['errors']['position_error_m']} m, "
                            f"heading_error="
                            f"{endpoint_comparison['errors']['heading_error_deg']} deg)"
                        )
                    elif not entry_ok:
                        defer_recovery = defer_post_approach_feasibility(
                            alignment_status, alignment_start
                        )
                        approach_run["entry_feasibility_failure"] = {
                            "reasons": entry_reasons,
                            "alignment_status": alignment_status,
                            "deferred_to_alignment": defer_recovery,
                        }
                        if defer_recovery:
                            # The Approach terminal pose is inside the declared
                            # Alignment envelope. Alignment will re-measure and
                            # must establish Entry feasibility before Entry is
                            # authorized; preserve the original failure here.
                            approach_run["entry_feasibility_deferred"] = True
                        else:
                            approach_run["ok"] = False
                            approach_run["terminal_failure_code"] = (
                                TerminalFailureCode.TERMINAL_ENTRY_FEASIBILITY_FAILED
                            )
                            approach_failure = (
                                "approach endpoint is not Entry-feasible and "
                                "cannot be deferred to Alignment: "
                                + ", ".join(entry_reasons)
                            )
        run_state["approach"] = approach_run
        if approach_failure is not None or not approach_run.get("ok"):
            terminal_failure_code = approach_run.get("terminal_failure_code")
            approach_failure = approach_failure or approach_run.get(
                "failure_reason"
            )
            if approach_failure is None and terminal_failure_code:
                approach_failure = (
                    f"{terminal_failure_code}: approach did not reach the "
                    "selected endpoint"
                )
            run_state["failure"] = (
                approach_failure or "live approach did not reach park_entry"
            )
            state["stage_results"]["APPROACH"] = {
                "ok": False,
                "result": approach_run.get("result"),
                "terminal_failure_code": terminal_failure_code,
                "approach_endpoint_plan": approach_plan.to_metadata(),
                "approach_endpoint_feasibility": approach_run.get(
                    "endpoint_feasibility"
                ),
                "approach_endpoint_verification": approach_run.get(
                    "endpoint_verification"
                ),
            }
            _stage_task_failure(
                "APPROACH",
                reason=run_state["failure"],
                failure_class="LOCAL_MOTION",
                stage_payloads=(approach_run, approach_run.get("result")),
                candidates=_extract_failed_candidates(
                    approach_run.get("result")
                ),
                request_id=f"{TASK_ID}-stage-approach-failed",
                host_client=host_client,
            )
        approach_result = approach_run["result"]
        result["connections"].append(
            _connection_snapshot(session, ego, "APPROACH_COMPLETED")
        )
        state["approach"] = {
            "result_path": approach_run["path"],
            "final_state": approach_result.get("final_state"),
            "target_approach_verdict": approach_result.get(
                "target_approach_verdict"
            ),
            "endpoint_plan": approach_run.get("endpoint_plan"),
            "endpoint_feasibility": approach_run.get("endpoint_feasibility"),
            "endpoint_verification": approach_run.get("endpoint_verification"),
            "entry_feasibility_failure": approach_run.get(
                "entry_feasibility_failure"
            ),
            "entry_feasibility_deferred": approach_run.get(
                "entry_feasibility_deferred", False
            ),
        }
        state["stage_results"]["APPROACH"] = {
            "ok": True,
            "final_state": approach_result.get("final_state"),
            "target_approach_verdict": approach_result.get(
                "target_approach_verdict"
            ),
            "endpoint_plan": approach_run.get("endpoint_plan"),
            "endpoint_feasibility": approach_run.get("endpoint_feasibility"),
            "endpoint_verification": approach_run.get("endpoint_verification"),
            "entry_feasibility_failure": approach_run.get(
                "entry_feasibility_failure"
            ),
            "entry_feasibility_deferred": approach_run.get(
                "entry_feasibility_deferred", False
            ),
        }
        _set_stage(
            "TARGET_VERIFICATION",
            completed=["GOAL_UNDERSTANDING", "TARGET_BINDING", "APPROACH"],
            status="running",
            request_id=f"{TASK_ID}-stage-target-verification",
            host_client=host_client,
        )

        approach_state = approach_state_from_result(approach_result)
        approach_live = replace(
            approach_state,
            task_id="cap07b-02",
            source="live approach in the current session",
        )
        nav01e.PARKING_CONTEXT = session01._context_payload(state)
        with span(
            "stage.TARGET_VERIFICATION",
            metadata={"skill": "vln.parking.autonomous"},
        ) as stage_span:
            verification = session01._run_verification_attempts(
                session=session,
                ego=ego,
                out_dir=verification_dir,
                binding=binding,
                approach_live=approach_live,
                host_client=host_client,
                session_id=args.session_id,
                state=state,
                collision_count=len(approach_result.get("collision_events") or ()),
            )
            stage_span.set(
                ok=verification.get("ok"),
                stage=verification.get("stage"),
                attempts=len(verification.get("attempts") or ()),
                recovery_used=verification.get("recovery_used"),
            )
            stage_span.set_status(
                "ok" if verification.get("ok") else "error"
            )
        result_object = verification.pop("result_object", None)
        run_state["verification"] = verification
        session01._write_json(verification_dir / "result.json", verification)
        state["target_verification"] = verification.get("verification")
        state["recovery_state"]["used"] = bool(
            verification.get("recovery_used")
        )
        state["recovery_state"]["attempts"] = len(
            verification.get("attempts") or []
        )
        if not verification.get("ok") or result_object is None:
            run_state["failure"] = "live target verification failed"
            state["stage_results"]["TARGET_VERIFICATION"] = {
                "ok": False,
                "verification": verification.get("verification"),
            }
            _stage_task_failure(
                "TARGET_VERIFICATION",
                reason=run_state["failure"],
                failure_class="EVIDENCE",
                stage_payloads=(verification,),
                request_id=f"{TASK_ID}-stage-target-verification-failed",
                host_client=host_client,
            )
        entry_authorization = authorize_entry(
            result_object, stopped=True, collision_count=0
        )
        if entry_authorization.decision != "ENTRY_AUTHORIZED":
            run_state["failure"] = (
                "live verification did not issue ENTRY_AUTHORIZED"
            )
            _stage_task_failure(
                "TARGET_VERIFICATION",
                reason=run_state["failure"],
                failure_class="EVIDENCE",
                stage_payloads=(verification,),
                request_id=f"{TASK_ID}-stage-entry-authorization-failed",
                host_client=host_client,
            )
        verification_path = verification_dir / "verification.json"
        entry_authorization_path = verification_dir / "entry_authorization.json"
        session01._write_json(
            verification_path, result_object.to_metadata()
        )
        session01._write_json(
            entry_authorization_path, entry_authorization.to_metadata()
        )
        state["stage_results"]["TARGET_VERIFICATION"] = {
            "ok": True,
            "verification": result_object.to_metadata(),
            "authorization": entry_authorization.to_metadata(),
            "recovery_used": verification.get("recovery_used"),
        }
        if args.stop_after_verification:
            run_state["stop_after_verification"] = True
            state["stage_results"]["TARGET_VERIFICATION"][
                "stopped_after_verification"
            ] = True
            _set_stage(
                "TARGET_VERIFICATION",
                completed=[
                    "GOAL_UNDERSTANDING",
                    "TARGET_BINDING",
                    "APPROACH",
                    "TARGET_VERIFICATION",
                ],
                status="completed",
                request_id=(
                    f"{TASK_ID}-stage-target-verification-stop"
                ),
                host_client=host_client,
            )
            raise _StopAfterVerification()
        _set_stage(
            "ALIGNMENT",
            completed=[
                "GOAL_UNDERSTANDING",
                "TARGET_BINDING",
                "APPROACH",
                "TARGET_VERIFICATION",
            ],
            status="running",
            request_id=f"{TASK_ID}-stage-alignment",
            host_client=host_client,
        )

        align03.PARKING_CONTEXT = session01._context_payload(state)
        align03.SESSION_ID = args.session_id
        align03.CONTEXT_REVISION = entry04.CONTEXT_REVISION
        with span(
            "stage.ALIGNMENT",
            metadata={"skill": "vln.parking.alignment"},
        ) as stage_span:
            alignment_run = _run_alignment(
                session=session,
                ego=ego,
                host_client=host_client,
                bridge=bridge,
                session_id=args.session_id,
                binding_path=binding_run["binding_path"],
                approach_result_path=approach_run["path"],
                entry_authorization_path=str(entry_authorization_path),
                verification_path=str(verification_path),
                out_dir=alignment_dir,
                region_margin_m=(
                    joint_alignment_policy["region_margin_m"]
                    if joint_alignment_policy is not None
                    else 0.0
                ),
                max_lateral_worsening_m=(
                    joint_alignment_policy["max_lateral_worsening_m"]
                    if joint_alignment_policy is not None
                    else None
                ),
                terminal_kind=(
                    joint_alignment_policy["terminal_kind"]
                    if joint_alignment_policy is not None
                    else None
                ),
                operator_abort=operator_abort_channel,
                stop_after_calibration=bool(args.stop_after_calibration),
                calibration_start_pose_request=(
                    args.calibration_start_pose_request
                ),
                forward_steering_evidence_run=(
                    args.forward_steering_evidence_run
                ),
                forward_steering_evidence_experiment_id=(
                    args.forward_steering_evidence_experiment_id
                ),
                post_calibration_reobservation=bool(
                    getattr(args, "post_calibration_reobservation", False)
                ),
            )
            stage_span.set(
                ok=alignment_run.get("ok"),
                decision=(alignment_run.get("result") or {}).get("decision"),
                rounds=len(
                    (alignment_run.get("result") or {}).get("rounds") or ()
                ),
            )
            stage_span.set_status(
                "ok" if alignment_run.get("ok") else "error"
            )
        run_state["alignment"] = alignment_run
        if not alignment_run.get("ok"):
            run_state["failure"] = (
                "live calibration terminal did not complete"
                if args.stop_after_calibration
                else "live alignment did not complete"
            )
            if alignment_run.get("calibration_terminal_reasons"):
                result["calibration_terminal_reasons"] = list(
                    alignment_run["calibration_terminal_reasons"]
                )
            state["stage_results"]["ALIGNMENT"] = {
                "ok": False,
                "result": alignment_run.get("result"),
            }
            alignment_detail_reason = alignment_run.get("reason") or (
                (alignment_run.get("result") or {}).get("error")
            )
            _stage_task_failure(
                "ALIGNMENT",
                reason=(
                    run_state["failure"]
                    + (
                        f": {alignment_detail_reason}"
                        if alignment_detail_reason
                        else ""
                    )
                ),
                failure_class=None,
                stage_payloads=(alignment_run, alignment_run.get("result")),
                candidates=_extract_failed_candidates(
                    alignment_run.get("result")
                ),
                request_id=f"{TASK_ID}-stage-alignment-failed",
                host_client=host_client,
            )
        if args.stop_after_calibration:
            if alignment_run.get("calibration_terminal") is not True:
                run_state["failure"] = (
                    "calibration terminal verification failed"
                )
                state["stage_results"]["ALIGNMENT"] = {
                    "ok": False,
                    "result": alignment_run.get("result"),
                }
                raise RuntimeError(run_state["failure"])
            terminal_record = (
                (alignment_run.get("result") or {}).get(
                    "calibration_terminal"
                )
                or {}
            )
            result["calibration_terminal"] = terminal_record
            result["terminal_state"] = "CALIBRATION_COMPLETE"
            result["entry_executed"] = False
            run_state["calibration_terminal"] = True
            state["alignment"] = {
                "result_path": alignment_run["result_path"],
                "authorization_path": alignment_run["authorization_path"],
                "decision": "CALIBRATION_COMPLETE",
                "terminal_state": "CALIBRATION_COMPLETE",
                "final_state": (
                    alignment_run.get("result") or {}
                ).get("final_state"),
            }
            state["stage_results"]["CALIBRATION_COMPLETE"] = {
                "ok": True,
                "decision": "CALIBRATION_COMPLETE",
                "terminal_state": "CALIBRATION_COMPLETE",
                "calibration_terminal": terminal_record,
                "final_state": (
                    alignment_run.get("result") or {}
                ).get("final_state"),
            }
            _set_stage(
                "CALIBRATION_COMPLETE",
                completed=[
                    "GOAL_UNDERSTANDING",
                    "TARGET_BINDING",
                    "APPROACH",
                    "TARGET_VERIFICATION",
                ],
                status="completed",
                request_id=f"{TASK_ID}-stage-calibration-complete",
                host_client=host_client,
            )
            run_state["calibration_experiment_id"] = (
                terminal_record.get("experiment_id")
            )
            raise _StopAfterCalibration()
        handoff_ok, handoff_reasons = (
            cal_start.verify_calibration_pose_handoff(
                alignment_run.get("result") or {}
            )
        )
        if not handoff_ok:
            run_state["failure"] = (
                "continuous calibration pose was not handed to Alignment: "
                + ", ".join(handoff_reasons)
            )
            state["stage_results"]["ALIGNMENT"] = {
                "ok": False,
                "decision": "SAFE_STOP",
                "calibration_pose_handoff": {
                    "ok": False,
                    "reasons": handoff_reasons,
                },
            }
            _stage_task_failure(
                "ALIGNMENT",
                reason=run_state["failure"],
                failure_class="LOCAL_MOTION",
                stage_payloads=(alignment_run.get("result") or {},),
                request_id=f"{TASK_ID}-stage-alignment-pose-handoff",
                host_client=host_client,
            )
        result["connections"].append(
            _connection_snapshot(session, ego, "ALIGNMENT_COMPLETED")
        )
        state["alignment"] = {
            "result_path": alignment_run["result_path"],
            "authorization_path": alignment_run["authorization_path"],
            "decision": alignment_run["result"].get("decision"),
            "final_state": alignment_run["result"].get("final_state"),
            "calibration_pose_handoff": {
                "ok": handoff_ok,
                "reasons": handoff_reasons,
            },
        }
        state["stage_results"]["ALIGNMENT"] = {
            "ok": True,
            "decision": alignment_run["result"].get("decision"),
            "authorization": alignment_run["authorization"],
            "final_state": alignment_run["result"].get("final_state"),
            "calibration_pose_handoff": {
                "ok": handoff_ok,
                "reasons": handoff_reasons,
            },
        }
        if args.stop_after_alignment:
            result["stopped_after_alignment"] = True
            result["alignment_completed"] = True
            result["entry_executed"] = False
            result["parking_completed"] = False
            run_state["stop_after_alignment"] = True
            _set_stage(
                "ALIGNMENT_COMPLETED",
                completed=[
                    "GOAL_UNDERSTANDING",
                    "TARGET_BINDING",
                    "APPROACH",
                    "TARGET_VERIFICATION",
                    "ALIGNMENT",
                ],
                status="completed",
                request_id=f"{TASK_ID}-stage-alignment-complete",
                host_client=host_client,
            )
            raise _StopAfterAlignment()
        # Mandatory fresh image-level scene and occupancy reobservation after
        # Alignment. The pre-Alignment verification images are deliberately
        # not reused: the vehicle has moved, so a new two-view Taichu verdict
        # from the measured pose is the only Occupancy authority for Entry.
        _set_stage(
            "POST_ALIGNMENT_OBSERVATION",
            completed=[
                "GOAL_UNDERSTANDING",
                "TARGET_BINDING",
                "APPROACH",
                "TARGET_VERIFICATION",
                "ALIGNMENT",
            ],
            status="running",
            request_id=f"{TASK_ID}-stage-post-alignment-observation",
            host_client=host_client,
        )
        with span(
            "stage.POST_ALIGNMENT_REOBSERVATION",
            metadata={"skill": "vln.parking.autonomous"},
        ) as reobservation_span:
            collision_count = len(
                approach_result.get("collision_events") or ()
            ) + len(alignment_run["result"].get("collision_events") or ())
            post_alignment_observation = (
                _run_post_alignment_reobservation(
                    session=session,
                    ego=ego,
                    out_dir=post_alignment_observation_dir,
                    binding=binding,
                    approach_live=approach_live,
                    host_client=host_client,
                    session_id=args.session_id,
                    state=state,
                    collision_count=collision_count,
                    alignment_final_state=alignment_run["result"].get(
                        "final_state"
                    )
                    or {},
                )
            )
            reobservation_span.set(
                ok=post_alignment_observation.get("ok"),
                status=post_alignment_observation.get("status"),
                frames=post_alignment_observation.get("frame_ids"),
                attempts=post_alignment_observation.get("attempts"),
            )
            reobservation_span.set_status(
                "ok" if post_alignment_observation.get("ok") else "error"
            )
        run_state["post_alignment_reobservation"] = (
            post_alignment_observation
        )
        result["post_alignment_reobservation"] = (
            post_alignment_observation
        )
        state["stage_results"]["POST_ALIGNMENT_REOBSERVATION"] = {
            "ok": post_alignment_observation.get("ok"),
            "status": post_alignment_observation.get("status"),
            "reasons": post_alignment_observation.get("reasons"),
            "frame_ids": post_alignment_observation.get("frame_ids"),
            "alignment_final_frame": post_alignment_observation.get(
                "alignment_final_frame"
            ),
            "observation_ids": post_alignment_observation.get(
                "observation_ids"
            ),
            "verification": post_alignment_observation.get("verification"),
            "authorization": post_alignment_observation.get("authorization"),
        }
        if not post_alignment_observation.get("ok"):
            run_state["failure"] = (
                "post-alignment reobservation did not authorize Entry: "
                + ", ".join(post_alignment_observation.get("reasons") or ())
            )
            state["stage_results"]["ALIGNMENT"] = {
                "ok": False,
                "decision": "SAFE_STOP",
                "final_state": alignment_run["result"].get("final_state"),
                "post_alignment_reobservation": post_alignment_observation,
            }
            _stage_task_failure(
                "POST_ALIGNMENT_OBSERVATION",
                reason=run_state["failure"],
                failure_class="EVIDENCE",
                stage_payloads=(post_alignment_observation,),
                request_id=(
                    f"{TASK_ID}-stage-post-alignment-reobservation"
                ),
                host_client=host_client,
            )
        # The Alignment result was written before this stage regained control.
        # Re-evaluate Entry from the real, freshly measured ego pose and the
        # current live transactions instead of trusting the recorded planning
        # state; a mismatch, missing evidence or a non-ready route fails closed.
        align03.PARKING_CONTEXT = session01._context_payload(state)
        post_alignment_entry = align03.reaudit_entry_after_alignment(
            session=session,
            ego=ego,
            target=feasibility_target,
            out_dir=alignment_dir,
            bridge=bridge,
            alignment_final_state=alignment_run["result"].get("final_state"),
        )
        run_state["post_alignment_entry_audit"] = post_alignment_entry
        state["stage_results"]["POST_ALIGNMENT_ENTRY_AUDIT"] = {
            "ok": post_alignment_entry.get("ok"),
            "status": post_alignment_entry.get("status"),
            "pose": post_alignment_entry.get("pose"),
            "pose_gate": post_alignment_entry.get("pose_gate"),
            "entry_feasibility": post_alignment_entry.get("entry_feasibility"),
            "reasons": post_alignment_entry.get("reasons"),
        }
        session01._write_json(
            alignment_dir / "post_alignment_entry_audit.json",
            post_alignment_entry,
        )
        if not post_alignment_entry.get("ok"):
            run_state["failure"] = (
                "post-alignment Entry feasibility not established: "
                + ", ".join(post_alignment_entry.get("reasons") or ())
            )
            state["stage_results"]["ALIGNMENT"] = {
                "ok": False,
                "decision": "SAFE_STOP",
                "final_state": alignment_run["result"].get("final_state"),
                "post_alignment_entry_audit": post_alignment_entry,
            }
            _stage_task_failure(
                "ALIGNMENT",
                reason=run_state["failure"],
                failure_class=None,
                stage_payloads=(
                    post_alignment_entry,
                    alignment_run.get("result"),
                ),
                candidates=_extract_failed_candidates(
                    post_alignment_entry.get("entry_feasibility")
                ),
                request_id=f"{TASK_ID}-stage-post-alignment-entry-audit",
                host_client=host_client,
            )
        _set_stage(
            "ENTRY",
            completed=[
                "GOAL_UNDERSTANDING",
                "TARGET_BINDING",
                "APPROACH",
                "TARGET_VERIFICATION",
                "ALIGNMENT",
                "POST_ALIGNMENT_REOBSERVATION",
            ],
            status="running",
            request_id=f"{TASK_ID}-stage-entry",
            host_client=host_client,
        )

        entry04.PARKING_CONTEXT = session01._context_payload(state)
        entry_args = [
            "--host", args.host,
            "--port", str(args.port),
            "--kernel-host", str(host_exe),
            "--output-dir", str(entry_dir),
            "--alignment-result", alignment_run["result_path"],
            "--alignment-authorization", alignment_run["authorization_path"],
            "--binding-json", binding_run["binding_path"],
            "--geometry-probe", str(GEOMETRY_PROBE),
            "--kernel-exec-timeout-ms", str(args.kernel_exec_timeout_ms),
            "--ttl-s", "1800",
        ]
        if experiment_spec is not None:
            entry_args.extend(
                [
                    "--experiment-spec",
                    str(Path(args.experiment_spec).resolve()),
                    "--experiment-id",
                    experiment_id,
                ]
            )
        entry_started = True
        with span(
            "stage.ENTRY",
            metadata={"skill": "vln.parking.entry"},
        ) as entry_stage:
            entry_code = entry04.main(
                entry_args,
                runtime={
                    "session": session,
                    "ego": ego,
                    "host_client": host_client,
                    "bridge": bridge,
                },
                after_entry=_after_entry,
            )
            entry_stage.set(
                exit_code=entry_code,
                entry_completed=(
                    (run_state.get("entry") or {}).get("completed")
                ),
                refinement_ok=(
                    (run_state.get("refinement") or {}).get("status")
                ),
                final_verified=(
                    (run_state.get("final") or {}).get(
                        "final_parking_verified"
                    )
                ),
            )
            entry_stage.set_status("ok" if entry_code == 0 else "error")
        result["entry_exit_code"] = entry_code
        result["entry_result"] = (
            json.loads((entry_dir / "result.json").read_text(encoding="utf-8"))
            if (entry_dir / "result.json").is_file()
            else None
        )
        if result.get("experiment") is not None:
            result["experiment"]["context_revision"] = entry04.CONTEXT_REVISION
            result["experiment"]["entry_kernel_executions"] = (
                result.get("entry_result") or {}
            ).get("kernel_executions")
            result["experiment"]["entry_exit_code"] = entry_code

        # Production Entry restaging. The Entry stage can discover an
        # executable staging pose but historically stopped with
        # "repositioning_executor_unavailable". Connect that rejected Entry to
        # the existing Alignment recovery executor, then re-observe and retry
        # Entry from the real restaged pose.
        if entry_code != 0:
            restaging_collision_events = list(
                approach_result.get("collision_events") or ()
            ) + list(
                alignment_run["result"].get("collision_events") or ()
            )
            restaging_dir = entry_dir.parent / "entry_restaging"
            alignment_result_record = alignment_run.get("result") or {}
            alignment_calibration_record = (
                alignment_result_record.get("steering_calibration")
                if isinstance(alignment_result_record, dict)
                else None
            )
            restaging_calibration_required = bool(
                isinstance(alignment_calibration_record, dict)
                and alignment_calibration_record
                and (
                    alignment_calibration_record.get("calibration_executed")
                    is True
                    or alignment_result_record.get(
                        "calibration_executed"
                    )
                    is True
                    or (
                        isinstance(
                            alignment_calibration_record.get("execution"),
                            dict,
                        )
                        and alignment_calibration_record["execution"].get("ok")
                        is True
                    )
                )
            )
            restaging_calibration_experiment_id = (
                alignment_calibration_record.get("experiment_id")
                if isinstance(alignment_calibration_record, dict)
                else None
            )
            with span(
                "stage.ENTRY_RESTAGING",
                metadata={"skill": "vln.parking.entry_restaging"},
            ) as restaging_span:
                entry_restaging = _run_entry_restaging(
                    session=session,
                    ego=ego,
                    host_client=host_client,
                    bridge=bridge,
                    binding=binding,
                    binding_path=binding_run["binding_path"],
                    target=feasibility_target,
                    entry_result=result.get("entry_result") or {},
                    entry_dir=entry_dir,
                    host_session_id=args.session_id,
                    host_context_revision=entry04.CONTEXT_REVISION,
                    collision_events=restaging_collision_events,
                    state=state,
                    approach_live=approach_live,
                    out_dir=restaging_dir,
                    authorization_metadata=alignment_run.get("authorization"),
                    args=args,
                    kernel_host=host_exe,
                    after_entry=_after_entry,
                    operator_abort=operator_abort_channel,
                    calibration_experiment_id=(
                        restaging_calibration_experiment_id
                    ),
                    require_calibration_only=restaging_calibration_required,
                    user_instruction=instruction,
                )
                restaging_span.set(
                    status=entry_restaging.get("status"),
                    failure_class=entry_restaging.get("failure_class"),
                    entry_motion=entry_restaging.get("entry_motion"),
                    reason=entry_restaging.get("reason"),
                )
                restaging_span.set_status(
                    "ok" if entry_restaging.get("ok") else "error"
                )
            session01._write_json(
                restaging_dir / "result.json", entry_restaging
            )
            result["entry_restaging"] = entry_restaging
            if not entry_restaging.get("ok"):
                run_state["failure"] = (
                    entry_restaging.get("reason")
                    or "Entry restaging did not complete"
                )
                _stage_task_failure(
                    "ENTRY",
                    reason=run_state["failure"],
                    failure_class=_RESTAGING_FAILURE_CLASS_MAP.get(
                        entry_restaging.get("failure_class")
                    ),
                    stage_payloads=_entry_failure_stage_payloads(
                        entry_restaging,
                        run_state.get("entry") or {},
                        result.get("entry_result"),
                        entry_executed=True,
                    ),
                    candidates=_extract_failed_candidates(entry_restaging),
                    request_id=f"{TASK_ID}-stage-entry-restaging",
                    host_client=host_client,
                )
    except Exception as error:
        if isinstance(error, _StopAfterCalibration):
            result["stopped_after_calibration"] = True
            result["terminal_state"] = "CALIBRATION_COMPLETE"
        elif isinstance(error, _StopAfterVerification):
            result["stopped_after_verification"] = True
        elif isinstance(error, _StopAfterAlignment):
            result["stopped_after_alignment"] = True
        elif isinstance(error, TaskDeferredError):
            # R10-IMPLEMENT-01: a recoverable stage failure deferred the
            # task instead of terminating it. This is expected control
            # flow, not an error: the resumable state was persisted and
            # the vehicle was stopped through the normal Kernel path.
            result["task_deferred"] = True
            result["task_continuation"] = error.to_metadata()
            run_state["task_deferred"] = True
            run_state["task_state"] = error.task_state.value
        else:
            result["error"] = f"{type(error).__name__}: {error}"
            result["traceback"] = traceback.format_exc()
        if not entry_started:
            unresolved_reason = _bridge_unresolved_reason(bridge)
            if unresolved_reason is not None:
                result["execution_unresolved"] = unresolved_reason
                result["cleanup_skipped"] = {
                    "reason": unresolved_reason
                }
            try:
                if bridge is not None:
                    bridge.close()
            except Exception as bridge_error:
                result.setdefault("kernel_cleanup", {})[
                    "execution_bridge_close_error"
                ] = f"{type(bridge_error).__name__}: {bridge_error}"
            try:
                if session is not None and unresolved_reason is None:
                    cleanup = cleanup_session(
                        session.world, session.actors, session.original
                    )
                    result["cleanup"] = {
                        "destroy_errors": cleanup["destroy_errors"],
                        "leftover_vln_actors": cleanup["leftover_vln_actors"],
                    }
            except Exception as cleanup_error:
                result["cleanup_error"] = (
                    f"{type(cleanup_error).__name__}: {cleanup_error}"
                )
    finally:
        if (
            host_client is not None
            and args.session_id
            and not run_state.get("_session_closed")
        ):
            failure_reason = (
                "CALIBRATION_COMPLETE"
                if run_state.get("calibration_terminal")
                else "VERIFICATION_PASS"
                if run_state.get("stop_after_verification")
                else "ALIGNMENT_COMPLETE"
                if run_state.get("stop_after_alignment")
                else determine_session_close_reason(
                    result, state, run_state,
                    task_state=run_state.get("task_state"),
                )
            )
            closure = _close_kernel_session(
                host_client,
                args.session_id,
                TASK_ID,
                failure_reason,
                run_state,
            )
            run_state["session_closure"] = closure
            run_state["_session_closed"] = True
        if bridge is not None:
            try:
                bridge.close()
            except Exception as exc:
                result.setdefault("kernel_cleanup", {})[
                    "execution_bridge_close_error"
                ] = f"{type(exc).__name__}: {exc}"
        if host_client is not None:
            try:
                host_client.close()
            except Exception as exc:
                result.setdefault("kernel_cleanup", {})["host_close_error"] = (
                    f"{type(exc).__name__}: {exc}"
                )
        # The shared CARLA session outlives the individual stage processes.
        # Entry keeps a caller-owned ego for restaging; the orchestrator must
        # release this run's actors at the end or the next run is refused by
        # the unchanged leftover gate. Never destroy actors while a bridge
        # handler is still unresolved.
        unresolved_reason = _bridge_unresolved_reason(bridge)
        if unresolved_reason is not None:
            result["execution_unresolved"] = unresolved_reason
            run_state["actor_cleanup"] = {
                "skipped_unresolved_execution": unresolved_reason
            }
        if (
            session is not None
            and not run_state.get("_actors_cleaned")
            and unresolved_reason is None
        ):
            try:
                actor_cleanup = cleanup_session(
                    session.world, session.actors, session.original
                )
                session.actors = []
                run_state["_actors_cleaned"] = True
                run_state["actor_cleanup"] = {
                    "destroy_errors": actor_cleanup["destroy_errors"],
                    "leftover_vln_actors": actor_cleanup[
                        "leftover_vln_actors"
                    ],
                    "settings_restored": actor_cleanup["settings_restored"],
                }
            except Exception as exc:
                run_state["actor_cleanup"] = {
                    "error": f"{type(exc).__name__}: {exc}"
                }
        with span("planner_bridge.stop") as item:
            bridge_stopped = bridge_runner._stop_planner_bridge(bridge_state)
            item.set(stopped=bridge_stopped)
        if operator_abort_listener is not None:
            try:
                result["operator_abort_listener_final"] = (
                    operator_abort_listener.metadata()
                )
                operator_abort_listener.close()
                if operator_abort_channel is not None:
                    result["operator_abort_channel_final"] = (
                        operator_abort_channel.snapshot()
                    )
            except Exception as exc:  # noqa: BLE001 - cleanup evidence
                result.setdefault("operator_abort_cleanup", {})["error"] = (
                    f"{type(exc).__name__}: {exc}"
                )
        for key, value in old_env.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value

    result["goal_understanding"] = run_state.get("task")
    binding_run = run_state.get("binding") or {}
    result["target_binding"] = {
        key: value
        for key, value in binding_run.items()
        if key not in ("binding", "occupancy_evidence", "identity_observations")
    }
    result["target_binding"]["occupancy_evidence"] = (
        _binding_evidence_metadata(
            binding_run.get("occupancy_evidence"),
            field="target_binding.occupancy_evidence",
        )
    )
    result["target_binding"]["identity_observations"] = (
        _binding_evidence_metadata(
            binding_run.get("identity_observations"),
            field="target_binding.identity_observations",
        )
    )
    result["approach"] = run_state.get("approach")
    result["approach_endpoint_plan"] = run_state.get("approach_plan")
    result["joint_alignment_policy"] = run_state.get("joint_alignment_policy")
    result["verification"] = run_state.get("verification")
    result["alignment"] = run_state.get("alignment")
    result["entry"] = run_state.get("entry")
    result["refinement"] = run_state.get("refinement")
    result["final"] = run_state.get("final")
    result["session"] = run_state.get("session")
    session_closure = run_state.get("session_closure")
    if session_closure is not None:
        result["session_closure"] = {
            key: value
            for key, value in session_closure.items()
            if not key.startswith("_")
        }
    elif host_client is not None and args.session_id:
        result["session_closure"] = {
            "session_id": args.session_id,
            "close_required": True,
            "close_requested": False,
            "close_attempted": False,
            "close_succeeded": False,
            "close_error": "session_close_not_reached",
            "close_reason": "EXCEPTION",
            "state_after_close": "UNKNOWN",
        }
    else:
        result["session_closure"] = {
            "session_id": args.session_id,
            "close_required": False,
            "close_requested": False,
            "close_attempted": False,
            "close_succeeded": False,
            "close_error": None,
            "close_reason": "NO_SESSION",
            "state_after_close": "NOT_CREATED",
        }
    result["parking_state"] = state
    if run_state.get("actor_cleanup") is not None:
        result["cleanup"] = run_state["actor_cleanup"]
    result["stage_revisions"] = run_state.get("revisions")
    result["planner_bridge_stopped"] = bridge_stopped
    result["parking_completed"] = bool(
        state.get("current_stage") == "COMPLETED"
        and (state.get("completion_gate") or {}).get("parking_completed") is True
    )
    if run_state.get("calibration_terminal"):
        result["parking_completed"] = False
        result["entry_executed"] = False
        result["alignment_completed"] = False
    result["status"] = (
        "INVALID_EXPERIMENT_SETUP"
        if result.get("experiment_status") == "INVALID_EXPERIMENT_SETUP"
        else "CALIBRATION_COMPLETE"
        if run_state.get("calibration_terminal")
        else "VERIFICATION_PASS"
        if run_state.get("stop_after_verification")
        else "ALIGNMENT_COMPLETE"
        if run_state.get("stop_after_alignment")
        else "TASK_DEFERRED"
        if run_state.get("task_deferred")
        else "FAIL"
        if result["parking_completed"]
        and (result.get("session_closure") or {}).get("close_required")
        and not (result.get("session_closure") or {}).get("close_succeeded")
        else "PASS"
        if result["parking_completed"]
        else "SAFE_STOP"
        if run_state.get("failure")
        else "FAIL"
    )
    if (
        result["parking_completed"]
        and (result.get("session_closure") or {}).get("close_required")
        and not (result.get("session_closure") or {}).get("close_succeeded")
    ):
        result["error"] = (
            result.get("error") or "session_close_failed"
        )
    if result["parking_completed"]:
        result["completion_level"] = [
            "IMPLEMENTED",
            "UNIT_TESTED",
            "INTEGRATED",
            "REAL_MODEL_VALIDATED",
            "CARLA_TASK_COMPLETED",
        ]
        if (run_state.get("verification") or {}).get("recovery_used"):
            result["completion_level"].append("RECOVERY_VALIDATED")
    result["error"] = result.get("error") or run_state.get("failure")
    result["finished_utc"] = _utc_now()
    session01._write_json(output / "result.json", result)
    if lifecycle_span is not None and not lifecycle_span.finished:
        lifecycle_span.set(
            close_state=(
                (run_state.get("session") or {}).get("close") or {}
            ).get("session_state"),
            final_context_revision=(
                (run_state.get("session") or {}).get("get") or {}
            ).get("context_revision"),
            parking_completed=result["parking_completed"],
            error=result.get("error"),
            status=result["status"],
            stages_completed=list(state.get("completed_stages") or ()),
        )
        lifecycle_span.set_status(
            "ok" if result["parking_completed"] else "error"
        )
        lifecycle_span.finish()
    root_span.set(
        status=result["status"],
        parking_completed=result["parking_completed"],
        current_stage=state.get("current_stage"),
        completed_stages=list(state.get("completed_stages") or ()),
        session_id=args.session_id,
        error=result.get("error"),
        finish_reason=(
            None
            if not isinstance(result.get("final"), dict)
            else (result["final"].get("gate") or {}).get("decision")
        ),
        memory_enabled=bool(args.memory_enabled),
        experiment_group=experiment_group,
    )
    root_span.set_status(
        "ok" if result["parking_completed"] else "error"
    )
    root_span.finish()
    trace_recorder.close()
    print(
        json.dumps(
            {
                "status": result["status"],
                "scenario_id": scenario.scenario_id,
                "session_id": args.session_id,
                "parking_completed": result["parking_completed"],
                "current_stage": state.get("current_stage"),
                "completed_stages": state.get("completed_stages"),
                "task_understanding": (
                    (run_state.get("task") or {}).get("evaluated")
                ),
                "binding": {
                    "bay_id": (
                        (run_state.get("binding") or {}).get(
                            "binding_metadata"
                        )
                        or {}
                    ).get("bay_id"),
                    "selected_label": (
                        (run_state.get("binding") or {}).get(
                            "binding_metadata"
                        )
                        or {}
                    ).get("selected_label"),
                },
                "approach": (
                    (run_state.get("approach") or {}).get("result", {}).get(
                        "final_state"
                    )
                ),
                "verification_stage": (
                    (run_state.get("verification") or {}).get("stage")
                ),
                "alignment": (
                    (run_state.get("alignment") or {}).get("result", {}).get(
                        "decision"
                    )
                ),
                "final": {
                    "verifier": (
                        (run_state.get("final") or {}).get("verifier") or {}
                    ).get("decision"),
                    "gate": (
                        (run_state.get("final") or {}).get("gate") or {}
                    ).get("decision"),
                },
                "memory": result.get("memory"),
                "experiment_group": result.get("experiment_group"),
                "experiment_status": result.get("experiment_status"),
                "session": {
                    "close": (
                        (run_state.get("session") or {}).get("close") or {}
                    ).get("session_state"),
                    "revision": (
                        (run_state.get("session") or {}).get("get") or {}
                    ).get("context_revision"),
                },
                "error": result["error"],
            },
            ensure_ascii=False,
            indent=2,
        )
    )
    return (
        0
        if result["parking_completed"]
        or run_state.get("calibration_terminal")
        or run_state.get("stop_after_alignment")
        else 4
        if run_state.get("task_deferred")
        else 3
    )


if __name__ == "__main__":
    sys.exit(main())
