#!/usr/bin/env python3
"""M1-VLN-CARLA-CAP-07B-03: bounded low-speed Alignment for bound bay03.

Flow (one round = one verified adjustment):

    restored approach pose + real CARLA state
      -> binding identity + CAP-07B-02 ENTRY_AUTHORIZED precondition
      -> deterministic alignment measurement
      -> if not aligned: bounded local route (reverse heading correction or
         forward return to the staging line)
      -> geometric route validation + forward/reverse safety precheck
      -> Agent-Kernel parking.move single-use permit
      -> CARLA bridge -> bounded low-speed control -> brake -> real post state
      -> re-measure, require improvement, re-verify
      -> ALIGNMENT_COMPLETED, or SAFE_STOP with no retry

The vehicle may only move inside the declared alignment region, north of the
staging line, with the whole footprint outside the painted bay polygon. It
never follows the parking arc, never enters the bay and never emits an Entry
execution permission. The stage permission is single-use, task-bound and
expires; every round also needs its own Kernel execution permit.

No Taichu call is made: Alignment is geometry-driven, and the model's verified
close-range judgement already exists in the CAP-07B-02 artifact consumed as a
precondition. This avoids presenting an old model output as a new call.

Exit codes: 0 ALIGNMENT_COMPLETED, 2 rejected, 3 SAFE_STOP/partial, 4 setup.
"""

from __future__ import annotations

import argparse
import hashlib
from contextlib import contextmanager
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
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Callable, Mapping, Optional, Sequence

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import carla  # noqa: E402

import carla_parking_nav as nav01b  # noqa: E402
import carla_vln_navigate as nav01e  # noqa: E402
from vln.carla import steering_telemetry  # noqa: E402
from vln.carla import steering_response_analysis  # noqa: E402
from vln.carla import steering_calibration as steering_cal  # noqa: E402
from vln.carla import calibration_start_pose as cal_start  # noqa: E402
from vln.carla.operator_abort import read_operator_abort  # noqa: E402
from vln.carla import reposition_safety  # noqa: E402
from vln.carla.forward_staging_discovery import (  # noqa: E402
    discover_forward_staging_pose,
)
from vln.carla.evidence_budget import (  # noqa: E402
    build_evidence_budget_snapshot,
)
from vln.carla.evidence_deadline import (  # noqa: E402
    EvidenceDeadlineExpired,
    build_evidence_deadline,
    evidence_deadline_scope,
)
from vln.carla.deterministic_cache import deterministic_cache_scope  # noqa: E402
from vln.carla.performance_instrumentation import (  # noqa: E402
    PerformanceRecorder,
    fingerprint_payload,
    performance_scope,
    traced_operation,
)
from vln.carla.experiment_driver import (  # noqa: E402
    DriverExperiment,
    ExperimentDriverError,
    build_driver_request,
    capture_driver_configuration,
    load_driver_experiment,
    register_driver_permit,
)
from vln.carla.steering_experiment_runtime import (  # noqa: E402
    production_experiment_from_permit,
    schedule_digest as experiment_schedule_digest,
    spec_digest as experiment_spec_digest,
)
from vln.carla.experiment_integration import (  # noqa: E402
    effective_speed_cap,
)
from vln.carla.alignment_control import (  # noqa: E402
    ALIGNMENT_FORWARD_SPEED_CAP_MPS,
    ALIGNMENT_FORWARD_THROTTLE,
    ALIGNMENT_HEADING_GAIN,
    ALIGNMENT_OVERSHOOT_TOLERANCE_M,
    ALIGNMENT_REVERSE_SPEED_CAP_MPS,
    ALIGNMENT_REVERSE_THROTTLE,
    ALIGNMENT_SPEED_BRAKE,
    ALIGNMENT_STAGING_TOLERANCE_M,
    ALIGNMENT_STEER_CLAMP,
    HEADING_STOP_DEG,
    alignment_completion_succeeded,
    alignment_overall_improved,
    alignment_phase_command,
    alignment_round_improved,
)
from vln.carla.alignment_route import (  # noqa: E402
    AlignmentPlan,
    AlignmentRouteStatus,
    plan_alignment_restage_round,
    plan_alignment_round,
    plan_endpoint_admission_violations,
    terminal_pose_violations,
    validate_alignment_poses,
)
from vln.carla.target_profiles import require_target_profile  # noqa: E402
from vln.carla.goal import GoalSpec, evaluate_goal  # noqa: E402
from vln.carla.kernel_bridge import (  # noqa: E402
    CarlaExecutionBridge,
    KernelBridgeError,
)
from vln.simulation_motion import (  # noqa: E402
    SIMULATION_MOTION_CAPABILITY,
    build_stage_motion_request,
    is_simulation_motion_client,
)
from vln.carla.authorization import (  # noqa: E402
    AuthorizationConfigError,
    authorization_config_environment,
    resolve_local_authorization_config,
)
from vln.carla.session import cleanup_session, leftover_actors  # noqa: E402
from vln.carla.route_control import (  # noqa: E402
    MAX_GROUND_Z,
    MAX_STEER_EFF,
    STEER_COMMAND_LIMIT,
    WHEELBASE,
    cumulative_lengths,
    point_at_s,
    project_to_path,
    wrap_angle,
)
from vln.client import HostClient, build_request  # noqa: E402
from vln.intent import AgentIntent, Target  # noqa: E402
from vln.nav import VehiclePose  # noqa: E402
from vln.nav.binding_runtime import load_binding_artifact  # noqa: E402
from vln.parking.alignment import (  # noqa: E402
    AlignmentAuthorization,
    AlignmentBudget,
    AlignmentPhase,
    AlignmentStability,
    AlignmentStage,
    alignment_authorization_from_metadata,
    alignment_refusal_authorization,
    authorize_alignment,
    consume_alignment_authorization,
    measure_alignment,
    measure_stability,
    measurement_terminal_violations,
    revoke_alignment_authorization,
    verify_alignment,
)
from vln.parking.autonomous import (  # noqa: E402
    EntryAuthorization,
    approach_state_from_result,
    entry_authorization_from_metadata,
)
from vln.parking.entry import EntryBudget, EntryTolerances  # noqa: E402
from vln.parking.entry_recovery import (  # noqa: E402
    EntryStartFeasibility,
    evaluate_entry_start_feasibility,
    plan_forward_phase,
    plan_restage,
    plan_reverse_phase,
)
from vln.parking.restage_lifecycle import (  # noqa: E402
    POST_RESTAGE_FEASIBILITY_DEFINITIVE_INFEASIBLE,
    POST_RESTAGE_FEASIBILITY_DEFERRED,
    POST_RESTAGE_FEASIBILITY_FEASIBLE,
    classify_post_restage_entry_feasibility,
    finalize_restage_recovery,
    run_restage_phase_loop,
    validate_phase_execution,
)
from vln.parking.entry_restaging import (  # noqa: E402
    ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG,
    ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
    ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
    ENTRY_STAGING_ALTERNATIVE_MAX_POSES,
    ENTRY_STAGING_ALTERNATIVE_MAX_SELECTOR_INVOCATIONS,
    ENTRY_STAGING_SEARCH_MAX_POSES,
    ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS,
)
from vln.carla.alignment_lateral import plan_lateral_correction  # noqa: E402
from vln.carla.entry_reachability import (  # noqa: E402
    DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
    EVIDENCE_MODE_LIVE,
    SteeringEvidenceExpectation,
    closed_loop_evidence_from_analysis,
    evaluate_steering_evidence_validity,
)
from vln.carla.entry_maneuvers import (  # noqa: E402
    ENTRY_STAGING_SEARCH_SCHEMA,
    find_executable_entry_staging_pose,
    staging_search_budget_preflight,
)
from vln.carla.entry_scene import ENTRY_ROUTE_SELECTORS  # noqa: E402
from vln.carla.reposition_control import (  # noqa: E402
    REPOSITION_FORWARD_SPEED_CAP_MPS,
    REPOSITION_REVERSE_SPEED_CAP_MPS,
    TERMINAL_HEADING_SERVO_M,
    reposition_phase_command,
)
from vln.carla.reposition_maneuvers import (  # noqa: E402
    DEFAULT_ALIGNMENT_BUDGET_M,
    REPOSITION_STATUS_FEASIBLE,
    build_reposition_phases,
    plan_reposition,
    staging_pose_preference,
)
from vln.carla.production_reposition import (  # noqa: E402
    check_production_start_speed,
    plan_production_reposition,
    production_reposition_target,
)
from vln.carla import joint_terminal_planning as joint_terminal  # noqa: E402
from vln.carla.joint_staging_feasibility import (  # noqa: E402
    evaluate_joint_candidate,
    nominal_from_staging_candidate,
    production_endpoint_scenarios,
    restaging_qualification_from_plan,
    select_robust_staging,
)
from vln.carla.approach_endpoint_execution import (  # noqa: E402
    terminal_pose_reached,
)
from vln.carla.parking_geometry import (  # noqa: E402
    footprint_clearance,
    footprint_polygon_clearance,
    path_clearance,
)

TASK_ID = "cap07b-03"
SKILL_ID = "vln.parking.alignment"
SESSION_ID: str | None = None
CONTEXT_REVISION: int | None = None
_FORWARD_EVIDENCE_OVERRIDE = None
PARKING_CONTEXT: dict | None = None
EGO_ROLE = "vln_cap07b03_ego"
COLLISION_ROLE = "vln_cap07b03_collision"
FIXED_DT = 0.05
# Recorded once per authorized execution as CONFIGURATION_ONLY provenance for
# the alignment heading controller. These are source constants, not measured
# vehicle responses.
ALIGNMENT_CONTROLLER_PARAMETERS = {
    "law": "alignment_phase_command",
    "wheelbase_m": WHEELBASE,
    "max_steer_eff_rad": MAX_STEER_EFF,
    "max_steer_eff_deg": round(math.degrees(MAX_STEER_EFF), 4),
    "steer_command_limit": STEER_COMMAND_LIMIT,
    "heading_gain_per_rad": ALIGNMENT_HEADING_GAIN,
    "steer_clamp": ALIGNMENT_STEER_CLAMP,
    "heading_stop_deg": HEADING_STOP_DEG,
    "forward_speed_cap_mps": ALIGNMENT_FORWARD_SPEED_CAP_MPS,
    "reverse_speed_cap_mps": ALIGNMENT_REVERSE_SPEED_CAP_MPS,
    "forward_throttle": ALIGNMENT_FORWARD_THROTTLE,
    "reverse_throttle": ALIGNMENT_REVERSE_THROTTLE,
    "speed_brake": ALIGNMENT_SPEED_BRAKE,
    "staging_tolerance_m": ALIGNMENT_STAGING_TOLERANCE_M,
    "overshoot_tolerance_m": ALIGNMENT_OVERSHOOT_TOLERANCE_M,
    "source": "vln.carla.alignment_control constants",
}
STOP_SPEED_MPS = 0.05
# Wall-clock guard for one reposition controller loop. It is checked between
# synchronous CARLA calls; it cannot interrupt a CARLA RPC that is itself
# blocked inside session.tick() / ego.get_transform() / apply_control().
REPOSITION_WALL_CLOCK_LIMIT_S = 300.0
DEFAULT_KERNEL_HOST = (
    "/home/gaosong/workspace/Agentic_Program/cap18-03-08-43-r3a-build/kernel_host"
)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _sha256_file(path: str | Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False),
        encoding="utf-8",
    )


def _git_state() -> dict:
    try:
        head = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=REPO_ROOT, text=True, timeout=10
        ).strip()
        branch = subprocess.check_output(
            ["git", "rev-parse", "--abbrev-ref", "HEAD"],
            cwd=REPO_ROOT,
            text=True,
            timeout=10,
        ).strip()
        status = subprocess.check_output(
            ["git", "status", "--short"], cwd=REPO_ROOT, text=True, timeout=10
        )
        lines = status.splitlines()
        return {
            "head": head,
            "branch": branch,
            "worktree_clean": not lines,
            "status_short_count": len(lines),
            "status_short": lines[:200],
        }
    except Exception as error:  # evidence must not fail the run
        return {"error": f"{type(error).__name__}: {error}"}


def _telemetry_abort_stop(
    health, *, stop_confirmed: bool, confirmation_source: str
) -> dict:
    """Describe the three separate experiment-abort/safety-stop events."""

    return {
        "schedule_aborted": True,
        "abort_reason": "experiment_telemetry_unhealthy",
        "safety_stop_requested": True,
        "safety_stop_mechanism": (
            "existing production handler brake control plus its bounded tick "
            "stop loop; no Kernel bypass and no new controller"
        ),
        "stop_confirmed": bool(stop_confirmed),
        "stop_status": "STOP_CONFIRMED" if stop_confirmed else "STOP_UNCONFIRMED",
        "stop_confirmation_source": confirmation_source,
        "telemetry_health": health,
    }


def _note_bridge_host_response(
    bridge,
    request_id: str,
    *,
    ok: bool,
    error: str | None = None,
) -> dict | None:
    note = getattr(bridge, "note_host_response", None)
    if not callable(note):
        return None
    try:
        return note(request_id, ok=ok, error=error)
    except Exception:  # noqa: BLE001 - compatibility with test doubles
        return None


def _bridge_execution_state(bridge, request_id: str | None) -> dict | None:
    getter = getattr(bridge, "get_execution_state", None)
    if not callable(getter):
        return None
    try:
        return getter(request_id)
    except Exception:  # noqa: BLE001 - compatibility with test doubles
        return None


def _ego_collision_geometry(ego) -> dict | None:
    """Live actor bounding-box geometry for probe origin placement.

    Returns ``None`` when the CARLA actor geometry is unreadable; the dynamic
    safety check then fails closed with UNKNOWN before any ray is cast.
    """

    try:
        bounding = ego.bounding_box
        location = bounding.location
        rotation = bounding.rotation
        extent = bounding.extent
        return {
            "location": {
                "x": float(location.x),
                "y": float(location.y),
                "z": float(location.z),
            },
            "rotation_deg": {
                "pitch": float(rotation.pitch),
                "yaw": float(rotation.yaw),
                "roll": float(rotation.roll),
            },
            "extent": {
                "x": float(extent.x),
                "y": float(extent.y),
                "z": float(extent.z),
            },
        }
    except Exception:  # noqa: BLE001 - unavailable geometry fails closed
        return None


def _execution_record_pose_number(value: Any, name: str) -> float:
    if type(value) not in (int, float) or not math.isfinite(float(value)):
        raise ValueError(f"{name}_must_be_finite_number")
    return float(value)


def _execution_record_trace_pose(
    record: Mapping[str, Any],
) -> tuple[float, float, float]:
    """Schema-aware (x, y, yaw_rad) extraction for per-tick records.

    Normal records carry flat ``x/y/yaw_deg``. ``dynamic_safety_stop`` records
    carry the pose nested under ``pose``. Malformed records raise ValueError so
    the caller fails closed instead of inventing a zero pose.
    """

    if not isinstance(record, Mapping):
        raise ValueError("execution_record_malformed:not_mapping")
    if record.get("record_kind") == "dynamic_safety_stop":
        pose = record.get("pose")
        if not isinstance(pose, Mapping):
            raise ValueError(
                "execution_record_malformed:dynamic_safety_stop_pose_missing"
            )
        try:
            x = _execution_record_pose_number(pose.get("x"), "pose.x")
            y = _execution_record_pose_number(pose.get("y"), "pose.y")
            yaw_deg = pose.get("yaw_deg")
            if yaw_deg is not None:
                yaw_rad = math.radians(
                    _execution_record_pose_number(yaw_deg, "pose.yaw_deg")
                )
            else:
                yaw_rad = _execution_record_pose_number(
                    pose.get("yaw_rad"), "pose.yaw_rad"
                )
        except ValueError as error:
            raise ValueError(
                "execution_record_malformed:dynamic_safety_stop_pose:"
                f"{error}"
            ) from error
        return (x, y, yaw_rad)
    x = _execution_record_pose_number(record.get("x"), "record.x")
    y = _execution_record_pose_number(record.get("y"), "record.y")
    yaw_deg = _execution_record_pose_number(
        record.get("yaw_deg"), "record.yaw_deg"
    )
    return (x, y, math.radians(yaw_deg))


def _state(session, ego) -> dict:
    transform = ego.get_transform()
    velocity = ego.get_velocity()
    return {
        "x": round(transform.location.x, 4),
        "y": round(transform.location.y, 4),
        "z": round(transform.location.z, 4),
        "yaw_deg": round(transform.rotation.yaw, 4),
        "yaw_rad": round(math.radians(transform.rotation.yaw), 6),
        "pitch": round(transform.rotation.pitch, 4),
        "roll": round(transform.rotation.roll, 4),
        "speed": round(math.hypot(velocity.x, velocity.y), 4),
        "frame": int(session.world.get_snapshot().frame),
        "sim_time": round(session.sim_time(), 4),
    }


def _permit_transaction_provenance(
    permit,
    *,
    run_id: str | None = None,
    stage: str | None = None,
    session_id: str | None = None,
) -> dict:
    """Build normal production transaction provenance from one live permit."""

    context = getattr(permit, "context", None)
    context = context if isinstance(context, dict) else {}
    revision = getattr(permit, "context_revision", None)
    if revision is None:
        revision = CONTEXT_REVISION
    direction = context.get("direction")
    if direction is None:
        phase = context.get("phase")
        direction = getattr(phase, "direction", None)
    provenance = steering_telemetry.build_transaction_provenance(
        request_id=getattr(permit, "request_id", None),
        intent_id=getattr(permit, "intent_id", None),
        session_id=(
            getattr(permit, "session_id", None)
            or session_id
            or SESSION_ID
        ),
        context_revision=revision,
        stage=stage,
        round_index=context.get(
            "round_index", context.get("attempt_index")
        ),
        direction=direction,
        run_id=run_id,
        source=(
            "SimulationMotionDelegate (explicit simulation-development "
            "motion boundary, no Kernel authorization) + live ego actor"
            if getattr(permit, "simulation_motion", False)
            else "ExecutionPermit (Kernel-authorized parking.move) + live ego actor"
        ),
    )
    if getattr(permit, "simulation_motion", False):
        provenance.update(
            {
                "capability_id": SIMULATION_MOTION_CAPABILITY,
                "authorization_path": "simulation_development_explicit_motion_boundary",
                "runtime_mode": "simulation_development",
                "run_mode": "simulation_development",
                "evidence_scope": "simulation_development",
                "simulation_development": True,
                "simulation_motion": True,
                "production_evidence_allowed": False,
            }
        )
    return provenance


def _hold_and_sample(session, ego, ticks: int = 5) -> tuple[list[dict], dict]:
    samples: list[dict] = []
    for _ in range(ticks):
        ego.apply_control(
            carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0)
        )
        session.tick()
        state = _state(session, ego)
        samples.append({"x": state["x"], "y": state["y"], "speed": state["speed"]})
    return samples, _state(session, ego)


def _measure(session, ego, target, ticks: int = 5):
    samples, state = _hold_and_sample(session, ego, ticks)
    stability = measure_stability(samples, target.tolerances)
    measurement = measure_alignment(
        target,
        x=state["x"],
        y=state["y"],
        yaw_rad=state["yaw_rad"],
        speed_mps=state["speed"],
        stopped=state["speed"] < target.tolerances.stop_speed_mps,
        stability=stability,
    )
    return measurement, state, samples


def _load_obstacles(path: Path) -> tuple[tuple[float, float], ...]:
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
        points = payload["obstacle_points"]
        return tuple((float(point[0]), float(point[1])) for point in points)
    except (OSError, ValueError, KeyError, TypeError):
        return ()


def _load_entry_precondition(
    entry_authorization_path: Path,
    verification_path: Path,
    binding,
) -> tuple[EntryAuthorization, dict]:
    """Load and cross-check the CAP-07B-02 permission and its evidence."""

    entry = entry_authorization_from_metadata(
        json.loads(entry_authorization_path.read_text(encoding="utf-8"))
    )
    verification = json.loads(verification_path.read_text(encoding="utf-8"))
    if entry.decision != "ENTRY_AUTHORIZED" or not entry.permits_entry:
        raise ValueError("entry authorization is not ENTRY_AUTHORIZED")
    if entry.executes_motion:
        raise ValueError("entry authorization must not execute motion")
    if entry.task_id != "cap07b-02" or verification.get("task_id") != "cap07b-02":
        raise ValueError("entry authorization and verification task mismatch")
    if verification.get("stage") != "TARGET_CONFIRMED":
        raise ValueError("target verification did not reach TARGET_CONFIRMED")
    if not verification.get("target_confirmed"):
        raise ValueError("target verification is not confirmed")
    hashes = verification.get("observation_image_hashes")
    if not isinstance(hashes, list) or len(set(hashes)) < 2:
        raise ValueError("verification evidence has fewer than two distinct images")
    if set(hashes) != set(entry.observation_image_hashes):
        raise ValueError(
            "entry authorization evidence is not the current verification evidence"
        )
    if (
        entry.bay_id != getattr(binding, "bay_id", None)
        or entry.slot_node_id != getattr(binding, "slot_node_id", None)
    ):
        raise ValueError("entry authorization identity does not match the binding")
    if not entry.is_usable_by(
        task_id=entry.task_id,
        target_id=entry.target_id,
        bay_id=entry.bay_id,
        slot_node_id=entry.slot_node_id,
        approach_node_id=entry.approach_node_id,
    ):
        raise ValueError("entry authorization is not usable for its own identity")
    if not entry.is_current(
        binding_status="bound",
        approach_stage="APPROACH_COMPLETED",
        observation_image_hashes=hashes,
    ):
        raise ValueError("entry authorization is no longer current")
    return entry, verification


def _preflight(
    session,
    ego,
    target,
    plan,
    *,
    budget: AlignmentBudget,
) -> dict:
    if not isinstance(budget, AlignmentBudget):
        raise TypeError("budget must be an AlignmentBudget")
    points = list(plan.points)
    cumulative = nav01b.cumulative_lengths(points)
    details: dict = {}
    blocked, min_hit, ground = nav01b.safety_check(
        session,
        ego,
        points,
        cumulative,
        0.0,
        floor_probe_z=nav01e.FLOOR_PROBE_Z,
        ray_z_offset=nav01e.SAFETY_RAY_Z_OFFSET,
        reverse=plan.reverse,
        stop_distance_m=nav01e.PARKING_STOP_DISTANCE_M,
        min_probe_distance_m=7.0,
        details_out=details,
    )
    violations = validate_alignment_poses(target, plan.poses)
    current = _state(session, ego)
    current_measurement = measure_alignment(
        target,
        x=current["x"],
        y=current["y"],
        yaw_rad=current["yaw_rad"],
        speed_mps=current["speed"],
        stopped=current["speed"] < target.tolerances.stop_speed_mps,
        stability=AlignmentStability(0, current["speed"], 0.0, False),
    )
    reasons: list[str] = []
    if blocked:
        reasons.append("safety_ray_or_floor_blocked")
    reasons.extend(violations)
    admission_violations = plan_endpoint_admission_violations(
        target, plan, budget=budget
    )
    reasons.extend(admission_violations)
    if not current_measurement.inside_allowed_region:
        reasons.append("current_pose_outside_region")
    if (
        current_measurement.boundary_clearance_m is None
        or current_measurement.boundary_clearance_m
        < target.tolerances.boundary_clearance_m
    ):
        reasons.append("current_boundary_clearance")
    return {
        "ok": not reasons,
        "reasons": reasons,
        "terminal_violations": list(
            terminal_pose_violations(
                target,
                float(plan.end_pose[0]),
                float(plan.end_pose[1]),
                float(plan.end_pose[2]),
            )
        ),
        "plan_admission_violations": list(admission_violations),
        "budget": budget.to_metadata(),
        "blocked": bool(blocked),
        "min_hit_m": None if min_hit is None else round(min_hit, 4),
        "ground_z": ground,
        "details": details,
        "route_violations": list(violations),
        "current_pose": current,
        "current_measurement": current_measurement.to_metadata(),
        "route": plan.to_metadata(),
    }


def _calibration_speed_hold_command(
    command,
    *,
    speed_mps: float,
    speed_cap_mps: float,
):
    """Hold the calibration speed near its existing cap without bang-bang dips.

    The production alignment law brakes hard whenever speed reaches the cap,
    which at 0.12 m/s oscillates down to ~0.04 m/s and leaves most ticks below
    the analyzer's existing 0.10 m/s MOVING threshold.  This keeps the same
    throttle/brake bounds and cap while coasting inside a +/-0.015 m/s band.
    """

    if getattr(command, "done", False) or getattr(command, "reverse", False):
        return command
    cap = float(speed_cap_mps)
    if not math.isfinite(cap) or cap <= 0.0:
        return command
    speed = float(speed_mps)
    low = max(0.0, cap - 0.005)
    high = cap + 0.015
    if low <= speed <= high:
        return _with_throttle_brake(command, 0.0, 0.0)
    if speed > high:
        brake = min(
            ALIGNMENT_SPEED_BRAKE,
            max(0.05, 2.0 * (speed - cap)),
        )
        return _with_throttle_brake(command, 0.0, brake)
    return command


def _with_throttle_brake(command, throttle: float, brake: float):
    try:
        return replace(command, throttle=float(throttle), brake=float(brake))
    except TypeError:
        data = dict(getattr(command, "__dict__", {}))
        data.update(throttle=float(throttle), brake=float(brake))
        return SimpleNamespace(**data)


def _experiment_from_permit(permit):
    """Return a runtime built from a Kernel-verified experiment permit, or None.

    The bridge attaches ``permit.authorization`` only after verifying the
    Kernel HMAC over the exact raw payload and matching the four experiment
    fields, session and context revision. ``production_experiment_from_permit``
    then rebuilds the binding from the trusted driver context and applies the
    existing authorization gate. A v1 permit (or a forged/plain object) yields
    None; it never enables experiment mode locally.
    """
    return production_experiment_from_permit(permit)


def _drive_alignment_phase(
    session,
    ego,
    target,
    plan,
    *,
    baseline_collisions: int,
    collision_events: list[dict],
    experiment=None,
    association_context: dict | None = None,
    telemetry_context: Mapping[str, Any] | None = None,
    operator_abort: Callable[[], bool] | None = None,
) -> dict:
    """Run one already-authorized bounded phase; always brake before return."""

    pre = _state(session, ego)
    if experiment is not None and not experiment.executable:
        ego.apply_control(
            carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0)
        )
        return {
            "status": "failed",
            "stop_reason": "experiment_authorization_blocked",
            "error": {
                "type": "ExperimentAuthorizationError",
                "message": "experiment runtime is not authorized",
            },
            "safety_stop": True,
            "phase_success": False,
            "pre_state": {"x": pre["x"], "y": pre["y"], "speed": pre["speed"]},
            "post_state": {"x": pre["x"], "y": pre["y"], "speed": pre["speed"]},
            "stopped": False,
            "moved_m": 0.0,
            "travelled_m": 0.0,
            "records": [],
        }
    records: list[dict] = []
    travelled = 0.0
    started = time.monotonic()
    started_sim = pre["sim_time"]
    stop_reason = "step_limit"
    safety_stop = False
    telemetry_failure = None
    last_telemetry_frame = None
    last_telemetry_sim_time = None
    x, y, yaw = pre["x"], pre["y"], pre["yaw_rad"]
    max_steps = int(round(plan.max_sim_seconds / FIXED_DT)) + 100
    try:
        for step in range(max_steps):
            current = _state(session, ego)
            x, y, yaw = current["x"], current["y"], current["yaw_rad"]
            if operator_abort is not None and _operator_abort_requested(
                operator_abort
            ):
                if experiment is not None:
                    experiment.request_abort()
                stop_reason = (
                    "experiment_operator_abort"
                    if experiment is not None
                    else "operator_abort"
                )
                safety_stop = True
                records.append(
                    {
                        "step": step,
                        "record_kind": "operator_abort",
                        "phase": plan.phase,
                        "round_index": getattr(plan, "round_index", None),
                        "x": current["x"],
                        "y": current["y"],
                        "yaw_deg": current["yaw_deg"],
                        "yaw_rad": current["yaw_rad"],
                        "speed": current["speed"],
                        "frame": current.get("frame"),
                        "travelled_m": round(travelled, 4),
                        "trigger_utc": datetime.now(timezone.utc).isoformat(),
                        "operator_abort_read": read_operator_abort(
                            operator_abort
                        ),
                    }
                )
                break
            measurement = measure_alignment(
                target,
                x=x,
                y=y,
                yaw_rad=yaw,
                speed_mps=current["speed"],
                stopped=False,
                stability=AlignmentStability(0, current["speed"], 0.0, False),
            )
            if len(collision_events) > baseline_collisions:
                stop_reason = "collision"
                safety_stop = True
                break
            if not measurement.inside_allowed_region:
                stop_reason = "outside_alignment_region"
                safety_stop = True
                break
            if measurement.reference_inside_bay:
                stop_reason = "reference_inside_bay"
                safety_stop = True
                break
            if (
                measurement.boundary_clearance_m is None
                or measurement.boundary_clearance_m
                < target.tolerances.boundary_clearance_m
            ):
                stop_reason = "boundary_clearance"
                safety_stop = True
                break
            if (
                measurement.obstacle_clearance_m is not None
                and measurement.obstacle_clearance_m
                < target.tolerances.obstacle_clearance_m
            ):
                stop_reason = "obstacle_clearance"
                safety_stop = True
                break
            experiment_decision = None
            experiment_tags = None
            step_speed_cap = None
            production_speed_cap = (
                ALIGNMENT_REVERSE_SPEED_CAP_MPS
                if plan.phase == AlignmentPhase.REVERSE_ALIGN
                else ALIGNMENT_FORWARD_SPEED_CAP_MPS
            )
            effective_cap = production_speed_cap
            if experiment is not None:
                experiment_decision = experiment.observe(
                    current["sim_time"] - started_sim, travelled
                )
                if experiment_decision.done:
                    stop_reason = (
                        experiment_decision.done_reason or "experiment_stopped"
                    )
                    break
                step_speed_cap = experiment_decision.speed_cap_mps
                effective_cap = effective_speed_cap(
                    production_speed_cap, step_speed_cap
                )
            command = alignment_phase_command(
                target,
                phase=plan.phase,
                x=x,
                y=y,
                yaw_rad=yaw,
                speed_mps=current["speed"],
                travelled_m=travelled,
                max_distance_m=plan.max_distance_m,
                sim_seconds=max(0.0, current["sim_time"] - started_sim),
                max_sim_seconds=plan.max_sim_seconds,
                speed_cap_mps=(
                    effective_cap if experiment_decision is not None else None
                ),
            )
            if command.done:
                stop_reason = command.done_reason
                break
            if (
                experiment_decision is not None
                and isinstance(getattr(plan, "checks", None), Mapping)
                and plan.checks.get("source")
                == "steering_calibration_dynamic_qualification"
            ):
                command = _calibration_speed_hold_command(
                    command,
                    speed_mps=float(current["speed"]),
                    speed_cap_mps=float(effective_cap),
                )
            applied_steer = float(command.steer)
            if experiment_decision is not None:
                applied_steer = float(experiment_decision.steer_override)
                experiment_tags = experiment.telemetry_tags(experiment_decision)
                experiment_tags["production_speed_cap_mps"] = round(
                    production_speed_cap, 6
                )
                experiment_tags["effective_speed_cap_mps"] = round(
                    effective_cap, 6
                )
            control = carla.VehicleControl(
                throttle=float(command.throttle),
                steer=applied_steer,
                brake=float(command.brake),
                reverse=bool(command.reverse),
            )
            dynamic_phase = SimpleNamespace(
                phase_index=int(getattr(plan, "round_index", 0) or 0),
                direction=(
                    "REVERSE"
                    if bool(getattr(plan, "reverse", False))
                    else "FORWARD"
                ),
            )
            dynamic_command = command
            if applied_steer != float(command.steer):
                dynamic_command = SimpleNamespace(
                    steer=applied_steer,
                    reverse=bool(command.reverse),
                )
            dynamic_action_distance_m = None
            if experiment_decision is not None:
                dynamic_action_distance_m = getattr(
                    experiment_decision,
                    "step_remaining_distance_m",
                    None,
                )
            try:
                dynamic_safety = (
                    reposition_safety.check_reposition_dynamic_safety(
                        session=session,
                        target=target,
                        phase=dynamic_phase,
                        current_state=current,
                        command=dynamic_command,
                        carla_module=carla,
                        stop_distance_m=float(
                            nav01e.PARKING_STOP_DISTANCE_M
                        ),
                        obstacle_clearance_m=float(
                            target.tolerances.obstacle_clearance_m
                        ),
                        floor_probe_z=float(nav01e.FLOOR_PROBE_Z),
                        max_ground_z=float(MAX_GROUND_Z),
                        ego_geometry=_ego_collision_geometry(ego),
                        action_distance_m=dynamic_action_distance_m,
                    )
                )
            except Exception as error:  # noqa: BLE001 - fail closed
                dynamic_safety = reposition_safety.DynamicSafetyResult(
                    status=reposition_safety.SAFETY_ERROR,
                    reason_code="dynamic_safety_check_exception",
                    reasons=(
                        "dynamic_safety_check_exception:"
                        f"{type(error).__name__}:{error}",
                    ),
                    metadata={
                        "phase": plan.phase,
                        "round_index": getattr(plan, "round_index", None),
                        "reverse": bool(getattr(plan, "reverse", False)),
                    },
                )
            if not dynamic_safety.ok:
                safety_stop = True
                stop_reason = (
                    f"dynamic_safety_{dynamic_safety.status.lower()}:"
                    f"{dynamic_safety.reason_code}"
                )
                records.append(
                    {
                        "step": step,
                        "record_kind": "dynamic_safety_stop",
                        "phase": plan.phase,
                        "round_index": getattr(plan, "round_index", None),
                        "reverse": bool(getattr(plan, "reverse", False)),
                        "pose": {
                            "x": current.get("x"),
                            "y": current.get("y"),
                            "z": current.get("z"),
                            "yaw_deg": current.get("yaw_deg"),
                            "yaw_rad": current.get("yaw_rad"),
                            "speed_mps": current.get("speed"),
                            "frame": current.get("frame"),
                        },
                        "travelled_m": round(travelled, 4),
                        "trigger_utc": datetime.now(
                            timezone.utc
                        ).isoformat(),
                        "command_not_applied": command.to_metadata(),
                        "dynamic_safety": dynamic_safety.to_metadata(),
                    }
                )
                break
            dynamic_safety_summary = {
                "status": dynamic_safety.status,
                "reason_code": dynamic_safety.reason_code,
                "reasons": list(dynamic_safety.reasons),
                "completed_ray_count": dynamic_safety.metadata.get(
                    "completed_ray_count"
                ),
                "expected_ray_count": dynamic_safety.metadata.get(
                    "expected_ray_count"
                ),
                "completed_ground_count": dynamic_safety.metadata.get(
                    "completed_ground_count"
                ),
                "expected_ground_count": dynamic_safety.metadata.get(
                    "expected_ground_count"
                ),
                "valid_hit_count": dynamic_safety.metadata.get(
                    "valid_hit_count"
                ),
                "min_hit_m": dynamic_safety.metadata.get("min_hit_m"),
                "min_footprint_clearance_m": dynamic_safety.metadata.get(
                    "min_footprint_clearance_m"
                ),
                "probe_timeout_s": dynamic_safety.metadata.get(
                    "probe_timeout_s"
                ),
                "ground_probe_mode": dynamic_safety.metadata.get(
                    "ground_probe_mode"
                ),
                "action_distance_m": dynamic_safety.metadata.get(
                    "action_distance_m"
                ),
                "stopping_extension_m": dynamic_safety.metadata.get(
                    "stopping_extension_m"
                ),
                "action_reachable_distance_m": dynamic_safety.metadata.get(
                    "action_reachable_distance_m"
                ),
                "effective_ground_offsets_m": dynamic_safety.metadata.get(
                    "effective_ground_offsets_m"
                ),
                "ground_probe_diagnostics": dynamic_safety.metadata.get(
                    "ground_probe_diagnostics"
                ),
            }
            if operator_abort is not None and _operator_abort_requested(
                operator_abort
            ):
                if experiment is not None:
                    experiment.request_abort()
                stop_reason = (
                    "experiment_operator_abort"
                    if experiment is not None
                    else "operator_abort"
                )
                safety_stop = True
                records.append(
                    {
                        "step": step,
                        "record_kind": "operator_abort",
                        "phase": plan.phase,
                        "round_index": getattr(plan, "round_index", None),
                        "x": current["x"],
                        "y": current["y"],
                        "yaw_deg": current["yaw_deg"],
                        "yaw_rad": current["yaw_rad"],
                        "speed": current["speed"],
                        "frame": current.get("frame"),
                        "travelled_m": round(travelled, 4),
                        "trigger_utc": datetime.now(timezone.utc).isoformat(),
                        "operator_abort_read": read_operator_abort(
                            operator_abort
                        ),
                    }
                )
                break
            command_submission_ns = time.monotonic_ns()
            ego.apply_control(control)
            session.tick()
            nxt = _state(session, ego)
            travelled += math.hypot(nxt["x"] - current["x"], nxt["y"] - current["y"])
            command_metadata = command.to_metadata()
            if experiment_decision is not None:
                command_metadata["steer_law"] = command_metadata["steer"]
                command_metadata["steer"] = round(applied_steer, 4)
                command_metadata["steer_source"] = "experiment_schedule"
                command_metadata["experiment_step_id"] = (
                    experiment_decision.step_id
                )
                command_metadata["experiment_speed_cap_mps"] = round(
                    float(step_speed_cap), 6
                )
                command_metadata["production_speed_cap_mps"] = round(
                    production_speed_cap, 6
                )
                command_metadata["effective_speed_cap_mps"] = round(
                    effective_cap, 6
                )
            record = {
                "step": step,
                "t": nxt["sim_time"],
                "x": nxt["x"],
                "y": nxt["y"],
                "yaw_deg": nxt["yaw_deg"],
                "speed": nxt["speed"],
                "command": command_metadata,
                "lateral_error_m": round(measurement.lateral_error_m, 4),
                "heading_error_deg": round(
                    measurement.heading_error_deg, 4
                ),
                "longitudinal_error_m": round(
                    measurement.longitudinal_error_m, 4
                ),
                "boundary_clearance_m": measurement.boundary_clearance_m,
                "travelled_m": round(travelled, 4),
                "dynamic_safety": dynamic_safety_summary,
            }
            record.update(
                steering_telemetry.safe_step_telemetry(
                    carla_module=carla,
                    world=session.world,
                    ego=ego,
                    pre_state=current,
                    extra_context={
                        "alignment_phase": plan.phase,
                        "lateral_error_m": round(measurement.lateral_error_m, 4),
                        "heading_error_deg": round(
                            measurement.heading_error_deg, 4
                        ),
                        "longitudinal_error_m": round(
                            measurement.longitudinal_error_m, 4
                        ),
                    },
                    command_submission_monotonic_ns=command_submission_ns,
                    experiment=experiment_tags,
                    association_context=association_context,
                )
            )
            # Capture provenance is what makes this record usable as fresh
            # steering evidence; the nav recorder attaches the same block.
            if isinstance(telemetry_context, Mapping):
                transaction_block = dict(telemetry_context)
            else:
                transaction_block = steering_telemetry.build_transaction_provenance(
                    stage="alignment",
                    round_index=plan.round_index,
                    context_revision=CONTEXT_REVISION,
                    source="vln.carla.alignment_phase",
                )
            response_block = record.get("response_state")
            if isinstance(response_block, Mapping):
                if transaction_block.get("vehicle_actor_id") is None:
                    transaction_block["vehicle_actor_id"] = response_block.get(
                        "ego_actor_id"
                    )
            if transaction_block.get("vehicle_type_id") is None:
                type_id = getattr(ego, "type_id", None)
                transaction_block["vehicle_type_id"] = (
                    type_id if isinstance(type_id, str) else None
                )
            transaction_block["captured_utc"] = datetime.now(
                timezone.utc
            ).isoformat()
            transaction_block["capture_source"] = (
                "vln.carla.alignment_phase"
            )
            record["transaction"] = transaction_block
            records.append(record)
            if experiment is not None:
                health = steering_telemetry.evaluate_step_telemetry_health(
                    record,
                    experiment_required=True,
                    previous_frame=last_telemetry_frame,
                    previous_sim_time_s=last_telemetry_sim_time,
                    expected_experiment_id=experiment.experiment_id,
                    expected_request_id=experiment.binding.request_id,
                    expected_session_id=experiment.binding.session_id,
                    expected_vehicle_configuration_hash=(
                        experiment.binding.vehicle_configuration_hash
                    ),
                    expected_step_id=experiment_decision.step_id,
                )
                record["telemetry_health"] = health.to_metadata()
                if not health.healthy:
                    telemetry_failure = health.to_metadata()
                    stop_reason = "experiment_telemetry_unhealthy"
                    safety_stop = True
                    experiment.request_abort()
                    break
                last_telemetry_frame = health.frame
                last_telemetry_sim_time = health.sim_time_s
            if travelled > plan.max_distance_m + 0.10:
                stop_reason = "distance_overshoot"
                safety_stop = True
                break
            if current["sim_time"] - started_sim > plan.max_sim_seconds:
                stop_reason = "time_limit"
                break
    except Exception as error:
        ego.apply_control(
            carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0)
        )
        result = {
            "status": "failed",
            "stop_reason": "controller_exception",
            "error": {"type": type(error).__name__, "message": str(error)},
            "safety_stop": True,
            "phase_success": False,
            "pre_state": {"x": pre["x"], "y": pre["y"], "speed": pre["speed"]},
            "post_state": {"x": pre["x"], "y": pre["y"], "speed": pre["speed"]},
            "stopped": False,
            "moved_m": 0.0,
            "travelled_m": round(travelled, 4),
            "records": records,
        }
        if telemetry_failure is not None:
            result["experiment_status"] = "ABORTED_TELEMETRY_UNHEALTHY"
            result["experiment_stop"] = _telemetry_abort_stop(
                telemetry_failure,
                stop_confirmed=False,
                confirmation_source=(
                    "STOP_UNCONFIRMED: an exception interrupted the production "
                    "brake/tick stop loop after the telemetry health failure"
                ),
            )
        return result

    ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0))
    control_travelled = travelled
    braking_distance = 0.0
    brake_previous = _state(session, ego)
    for _ in range(100):
        session.tick()
        brake_current = _state(session, ego)
        braking_distance += math.hypot(
            brake_current["x"] - brake_previous["x"],
            brake_current["y"] - brake_previous["y"],
        )
        brake_previous = brake_current
        if brake_current["speed"] < 0.03:
            break
    post = brake_previous
    travelled += braking_distance
    moved = math.hypot(post["x"] - pre["x"], post["y"] - pre["y"])
    stopped = post["speed"] < 0.03
    result = {
        "status": "completed",
        "phase": plan.phase,
        "stop_reason": stop_reason,
        "safety_stop": safety_stop,
        "phase_success": stop_reason
        in ("heading_aligned", "staging_reached", "distance_limit", "time_limit")
        and not safety_stop,
        "pre_state": {"x": pre["x"], "y": pre["y"], "speed": pre["speed"]},
        "post_state": {"x": post["x"], "y": post["y"], "speed": post["speed"]},
        "pre_full": pre,
        "post_full": post,
        "stopped": stopped,
        "moved_m": round(moved, 4),
        "travelled_m": round(travelled, 4),
        "control_travelled_m": round(control_travelled, 4),
        "braking_distance_m": round(braking_distance, 4),
        "wall_seconds": round(time.monotonic() - started, 3),
        "sim_seconds": round(post["sim_time"] - started_sim, 3),
        "collision_count": len(collision_events) - baseline_collisions,
        "records": records,
    }
    if telemetry_failure is not None:
        result["experiment_status"] = "ABORTED_TELEMETRY_UNHEALTHY"
        result["experiment_stop"] = _telemetry_abort_stop(
            telemetry_failure,
            stop_confirmed=stopped,
            confirmation_source=(
                "independent handler _state reads after the production "
                "brake/tick stop loop (not the unhealthy telemetry envelope)"
            ),
        )
    return result


def make_alignment_handler(*, session, ego, out_dir):
    """Module-level Alignment permit handler for callers outside ``main``.

    The live Entry-restaging lifecycle reuses the Alignment recovery executor,
    whose post-reposition phases need the same production handler that
    ``main`` installs. Keeping the handler as a factory avoids a second
    controller or a bypass execution path.
    """

    def _handle_kernel_execution(permit):
        context = permit.context
        experiment = _experiment_from_permit(permit)
        result = _drive_alignment_phase(
            session,
            ego,
            context["target"],
            context["plan"],
            baseline_collisions=context["baseline_collisions"],
            collision_events=context["collision_events"],
            experiment=experiment,
            association_context={"context_revision": CONTEXT_REVISION},
            telemetry_context=_permit_transaction_provenance(
                permit, run_id=out_dir.name, stage="alignment"
            ),
            operator_abort=context.get("operator_abort"),
        )
        return steering_telemetry.record_configuration(
            result,
            session=session,
            ego=ego,
            carla_module=carla,
            fixed_dt=FIXED_DT,
            controller_parameters=ALIGNMENT_CONTROLLER_PARAMETERS,
            run_id=out_dir.name,
            experiment=(
                experiment.configuration_tags()
                if experiment is not None
                else None
            ),
        )

    return _handle_kernel_execution


def _run_round_via_kernel(
    *,
    session,
    ego,
    target,
    plan,
    host_client,
    bridge,
    round_index,
    baseline_collisions,
    collision_events,
    budget: AlignmentBudget,
    experiment: DriverExperiment | None = None,
    operator_abort=None,
) -> dict:
    global CONTEXT_REVISION
    if not isinstance(budget, AlignmentBudget):
        raise TypeError("budget must be an AlignmentBudget")
    if operator_abort is not None and _operator_abort_requested(operator_abort):
        return {
            "ok": False,
            "error": "operator_abort",
            "kernel": {
                "called": False,
                "reason": "operator_abort",
                "operator_abort_read": read_operator_abort(operator_abort),
            },
            "execution": None,
        }
    planned_admission_violations = plan_endpoint_admission_violations(
        target, plan, budget=budget
    )
    if planned_admission_violations:
        return {
            "ok": False,
            "error": (
                "intermediate_phase_contract_infeasible: "
                if getattr(plan, "intermediate", False)
                else "terminal_pose_infeasible: "
            )
            + "; ".join(planned_admission_violations),
            "kernel": {
                "called": False,
                "plan_phase": plan.phase,
                "budget": budget.to_metadata(),
                "terminal_violations": list(
                    terminal_pose_violations(
                        target,
                        float(plan.end_pose[0]),
                        float(plan.end_pose[1]),
                        float(plan.end_pose[2]),
                    )
                ),
                "plan_admission_violations": list(
                    planned_admission_violations
                ),
            },
            "execution": None,
        }
    pre = _state(session, ego)
    intent_id = f"{TASK_ID}-r{round_index:02d}-{pre['frame']}"
    intent = AgentIntent(
        intent_id=intent_id,
        target=Target(
            x=plan.end_pose[0],
            y=plan.end_pose[1],
            heading=plan.heading_target_rad,
        ),
    )
    request_id = f"{TASK_ID}-r{round_index:02d}-req-{pre['frame']}"
    base_context = {
        "plan": plan,
        "target": target,
        "round_index": round_index,
        "baseline_collisions": baseline_collisions,
        "collision_events": collision_events,
        "pre_state": pre,
        "operator_abort": operator_abort,
    }
    experimental_authorization = None
    if experiment is not None:
        materials = build_driver_request(
            experiment,
            intent=intent,
            request_id=request_id,
            session_id=SESSION_ID,
            context_revision=CONTEXT_REVISION,
        )
        request = materials.request
        register_driver_permit(bridge, materials, base_context=base_context)
        authorization_path = (
            "Host-signed AgentIntent v2 -> Bridge HMAC verification -> "
            "single-use permit -> production Alignment handler"
        )
        experimental_authorization = {
            "experiment_id": materials.expectation.experiment_id,
            "schedule_digest": materials.expectation.schedule_digest,
            "binding_digest": materials.expectation.binding_digest,
            "session_id": materials.expectation.session_id,
            "context_revision": materials.expectation.context_revision,
        }
    else:
        request = build_stage_motion_request(
            intent,
            host_client=host_client,
            request_id=request_id,
            session_id=SESSION_ID,
            expected_context_revision=CONTEXT_REVISION,
            domain={
                "parking_session_id": SESSION_ID or TASK_ID,
                "parking": PARKING_CONTEXT,
                "skill_execution_id": request_id,
                "phase": plan.phase,
                "bay_id": target.bay_id,
                "slot_node_id": target.slot_node_id,
            },
        )
        bridge.register_permit(
            request_id=request_id,
            intent_id=intent.intent_id,
            target=intent.target.to_object(),
            payload=intent.to_payload(),
            context=base_context,
        )
        authorization_path = (
            "simulation_development explicit motion boundary "
            "(SimulationMotionDelegate; no Kernel authorization, no permit, "
            "no HMAC)"
            if is_simulation_motion_client(host_client)
            else (
                "IssueRuntimeExecutionAuthority -> Port().Submit/Observe -> "
                "Runtime::Run -> registered parking.move invoker"
            )
        )
    kernel_record = {
        "called": True,
        "capability_id": request.capability_id,
        "request_id": request_id,
        "intent_id": intent.intent_id,
        "intent_payload": request.payload,
        "target": intent.target.to_object(),
        "authorization": authorization_path,
        "experimental_authorization": experimental_authorization,
        "plan_phase": plan.phase,
        "single_use_permit": not is_simulation_motion_client(host_client),
        "simulation_development": is_simulation_motion_client(host_client),
    }
    started = time.monotonic()
    try:
        response = host_client.send(request)
        if response.context_revision is not None:
            CONTEXT_REVISION = response.context_revision
        response_ok = bool(getattr(response, "ok", True))
        response_error = None
        if not response_ok:
            error_object = getattr(response, "error", None)
            response_error = (
                json.dumps(
                    error_object,
                    ensure_ascii=False,
                    sort_keys=True,
                    default=str,
                )
                if isinstance(error_object, Mapping)
                else str(error_object or "host_error_response")
            )
        _note_bridge_host_response(
            bridge,
            request_id,
            ok=response_ok,
            error=response_error,
        )
        execution_state = _bridge_execution_state(bridge, request_id)
        if isinstance(execution_state, Mapping) and execution_state.get(
            "unresolved"
        ):
            kernel_record.update(
                {
                    "request_ok": False,
                    "error": "path_acquisition_execution_unresolved:"
                    + str(
                        execution_state.get("host_failure")
                        or execution_state.get("classification")
                        or "handler_active"
                    ),
                    "execution_unresolved": True,
                    "execution_state": execution_state,
                    "execution_status": getattr(
                        response, "execution_status", None
                    ),
                    "wall_seconds": round(time.monotonic() - started, 3),
                }
            )
            return {
                "ok": False,
                "unresolved": True,
                "error": kernel_record["error"],
                "kernel": kernel_record,
            }
        transaction = bridge.get_transaction(request_id)
        error, output = nav01e._validate_kernel_correlation(
            response, request, intent, transaction
        )
        kernel_record.update(
            {
                "request_ok": error is None,
                "error": error,
                "execution_status": response.execution_status,
                "output": output,
                "transaction": transaction,
                "wall_seconds": round(time.monotonic() - started, 3),
            }
        )
        if error is not None:
            return {"ok": False, "error": error, "kernel": kernel_record}
        execution = (
            transaction.get("vehicle")
            if isinstance(transaction, dict)
            else None
        )
        phase_success = bool(execution and execution.get("phase_success"))
        kernel_record["phase_success"] = phase_success
        return {
            "ok": True,
            "phase_success": phase_success,
            "moved_m": None
            if not isinstance(execution, dict)
            else execution.get("moved_m"),
            "execution": execution,
            "kernel": kernel_record,
        }
    except Exception as error:
        transport_error = f"{type(error).__name__}: {error}"
        _note_bridge_host_response(
            bridge,
            request_id,
            ok=False,
            error=f"kernel_transport:{transport_error}",
        )
        execution_state = _bridge_execution_state(bridge, request_id)
        unresolved = bool(
            isinstance(execution_state, Mapping)
            and execution_state.get("unresolved")
        )
        error_text = (
            f"path_acquisition_execution_unresolved:{transport_error}"
            if unresolved
            else transport_error
        )
        kernel_record.update(
            {
                "request_ok": False,
                "error": error_text,
                "execution_unresolved": unresolved,
                "execution_state": execution_state,
                "traceback": traceback.format_exc(),
            }
        )
        return {
            "ok": False,
            "unresolved": unresolved,
            "error": error_text,
            "kernel": kernel_record,
        }


def _execute_restage_phase(
    *,
    session,
    ego,
    target,
    phase,
    phase_target,
    round_index: int,
    budget: AlignmentBudget,
    current_state: dict,
    collision_events: list[dict],
    all_trace_poses: list[tuple[float, float, float]],
    host_client,
    bridge,
    experiment: DriverExperiment | None = None,
    operator_abort=None,
) -> dict:
    before = measure_alignment(
        target,
        x=current_state["x"],
        y=current_state["y"],
        yaw_rad=current_state["yaw_rad"],
        speed_mps=current_state["speed"],
        stopped=current_state["speed"] < target.tolerances.stop_speed_mps,
        stability=AlignmentStability(0, current_state["speed"], 0.0, False),
    )
    plan = phase.to_alignment_plan(round_index=round_index, before=before)
    preflight = _preflight(session, ego, phase_target, plan, budget=budget)
    if not preflight["ok"]:
        return {
            "ok": False,
            "reason": "recovery_preflight: "
            + ", ".join(preflight["reasons"]),
            "plan": plan.to_metadata(),
            "preflight": preflight,
            "budget": budget,
        }
    kernel = _run_round_via_kernel(
        session=session,
        ego=ego,
        target=phase_target,
        plan=plan,
        host_client=host_client,
        bridge=bridge,
        round_index=round_index,
        baseline_collisions=len(collision_events),
        collision_events=collision_events,
        budget=budget,
        experiment=experiment,
        operator_abort=operator_abort,
    )
    if not kernel.get("ok"):
        return {
            "ok": False,
            "reason": "recovery_kernel: " + str(kernel.get("error")),
            "plan": plan.to_metadata(),
            "preflight": preflight,
            "kernel": kernel,
            "budget": budget,
        }
    execution = kernel.get("execution") or {}
    if execution.get("safety_stop"):
        return {
            "ok": False,
            "reason": "recovery_execution_safety_stop: "
            + str(execution.get("stop_reason")),
            "plan": plan.to_metadata(),
            "preflight": preflight,
            "kernel": kernel,
            "budget": budget,
        }
    if not kernel.get("phase_success") and execution.get(
        "stop_reason"
    ) != "overshoot":
        return {
            "ok": False,
            "reason": "recovery_execution_not_successful: "
            + str(execution.get("stop_reason")),
            "plan": plan.to_metadata(),
            "preflight": preflight,
            "kernel": kernel,
            "budget": budget,
        }
    if int(execution.get("collision_count") or 0) > 0:
        return {
            "ok": False,
            "reason": "recovery_execution_collision",
            "plan": plan.to_metadata(),
            "preflight": preflight,
            "kernel": kernel,
            "budget": budget,
        }
    moved = float(
        execution.get("travelled_m") or execution.get("moved_m") or 0.0
    )
    try:
        budget = budget.record_round(moved)
    except ValueError as error:
        return {
            "ok": False,
            "reason": f"recovery_budget: {error}",
            "plan": plan.to_metadata(),
            "preflight": preflight,
            "kernel": kernel,
            "budget": budget,
        }
    measurement, state, samples = _measure(session, ego, target)
    for record in execution.get("records") or []:
        all_trace_poses.append(_execution_record_trace_pose(record))
    all_trace_poses.append((state["x"], state["y"], state["yaw_rad"]))
    return {
        "ok": True,
        "reason": None,
        "plan": plan.to_metadata(),
        "preflight": preflight,
        "kernel": kernel,
        "budget": budget,
        "measurement": measurement,
        "state": state,
        "samples": samples,
        "phase_record": {
            "recovery": True,
            "round": round_index,
            "phase": phase.phase,
            "reverse": phase.reverse,
            "offset_deg": round(
                math.degrees(
                    phase.heading_target_rad - target.reference_heading_rad
                ),
                4,
            ),
            "pre_state": dict(current_state),
            "pre_measurement": before.to_metadata(),
            "plan": plan.to_metadata(),
            "safety_preflight": preflight,
            "kernel": kernel.get("kernel"),
            "execution": {
                key: execution.get(key)
                for key in (
                    "status",
                    "phase",
                    "stop_reason",
                    "safety_stop",
                    "phase_success",
                    "stopped",
                    "moved_m",
                    "travelled_m",
                    "wall_seconds",
                    "sim_seconds",
                    "collision_count",
                )
            },
            "post_state": state,
            "post_measurement": measurement.to_metadata(),
        },
    }


REPOSITION_CONTROLLER_PARAMETERS = {
    "law": "reposition_phase_command -> pure_pursuit_command (production 01B)",
    "wheelbase_m": WHEELBASE,
    "max_steer_eff_rad": MAX_STEER_EFF,
    "max_steer_eff_deg": round(math.degrees(MAX_STEER_EFF), 4),
    "steer_command_limit": STEER_COMMAND_LIMIT,
    "forward_speed_cap_mps": REPOSITION_FORWARD_SPEED_CAP_MPS,
    "reverse_speed_cap_mps": REPOSITION_REVERSE_SPEED_CAP_MPS,
    "reverse_steer_sign": "sign-flipped motion-space steering for reverse gear",
    "source": "vln.carla.reposition_control constants",
}


def _write_live_transaction_snapshot(bridge, out_dir: Path) -> Path | None:
    """Persist the in-memory bridge transactions for the fresh analyzer."""

    if bridge is None:
        return None
    try:
        transactions = list(bridge.transactions)
    except Exception:
        return None
    if not transactions:
        return None
    path = out_dir / "kernel_bridge_transactions.live.jsonl"
    with path.open("w", encoding="utf-8") as handle:
        for transaction in transactions:
            handle.write(json.dumps(transaction, ensure_ascii=False) + "\n")
    return path


def _fresh_steering_evidence(
    *,
    out_dir: Path,
    session,
    ego,
    bridge,
    calibration_experiment_ids: Sequence[str] | None = None,
    calibration_only: bool = False,
):
    """Build the same fresh closed-loop evidence the Entry stage consumes.

    The analyzer and the closed-loop contract are unchanged.  The live
    transaction set (when a bridge is attached) is filtered only for
    experiment-tagged records whose provenance is incomplete or mismatched;
    ordinary samples are never altered.  When ``calibration_only`` is true the
    identical positive calibration-population selection is applied on both the
    bridge transaction path and the file fallback path.
    """

    if (
        _FORWARD_EVIDENCE_OVERRIDE is not None
        and calibration_experiment_ids is None
        and not calibration_only
    ):
        evidence, meta = _FORWARD_EVIDENCE_OVERRIDE
        return evidence, dict(meta)
    try:
        run_root = Path(out_dir).parent
        snapshot = _write_live_transaction_snapshot(
            bridge,
            Path(out_dir),
        )
        transactions = None
        if bridge is not None:
            try:
                transactions = list(bridge.transactions)
            except Exception:  # noqa: BLE001 - fall through to file inputs
                transactions = None
        if transactions:
            evidence, meta = steering_cal.evidence_from_transactions(
                transactions,
                vehicle_id=ego.type_id,
                map_name=session.world.get_map().name,
                source_episode_id=str(run_root.name),
                source_telemetry_ref=str(run_root),
                session_id=SESSION_ID,
                calibration_experiment_ids=calibration_experiment_ids,
                calibration_only=bool(calibration_only),
                now_utc=datetime.now(timezone.utc),
                source_files=(
                    [] if snapshot is None else [str(snapshot)]
                ),
            )
            meta["inputs"] = [] if snapshot is None else [str(snapshot)]
            if evidence is not None:
                meta["source"] = "fresh_live_transactions"
            return evidence, meta
        if snapshot is not None:
            inputs = [snapshot]
        else:
            alignment_tx = run_root / "alignment" / "kernel_bridge_transactions.jsonl"
            approach_tx = run_root / "approach" / "kernel_bridge_transactions.jsonl"
            if alignment_tx.is_file():
                inputs = [alignment_tx]
            elif approach_tx.is_file():
                inputs = [approach_tx]
            else:
                inputs = [run_root]
        now = datetime.now(timezone.utc)
        if calibration_only:
            loaded = steering_response_analysis.load_transactions(inputs)
            evidence, meta = steering_cal.evidence_from_transactions(
                loaded["transactions"],
                vehicle_id=ego.type_id,
                map_name=session.world.get_map().name,
                source_episode_id=str(run_root.name),
                source_telemetry_ref=str(run_root),
                session_id=SESSION_ID,
                calibration_experiment_ids=calibration_experiment_ids,
                calibration_only=True,
                now_utc=now,
                source_files=loaded["files"],
            )
            meta["inputs"] = [str(item) for item in inputs]
            if evidence is not None:
                meta["source"] = "fresh_live_transactions"
            return evidence, meta
        report = steering_response_analysis.analyze_paths(inputs)
        filtered_report, provenance_audit = (
            steering_cal.sanitize_report_for_evidence(
                report,
                session_id=SESSION_ID,
                allowed_experiment_ids=calibration_experiment_ids,
            )
        )
        accounting = steering_cal.account_evidence_report(
            filtered_report,
            max_phase_age_s=(
                DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY.max_age_s
            ),
            now_utc=now,
            calibration_experiment_ids=calibration_experiment_ids,
        )
        evidence = closed_loop_evidence_from_analysis(
            filtered_report,
            vehicle_id=ego.type_id,
            map_name=session.world.get_map().name,
            source_episode_id=str(run_root.name),
            source_telemetry_ref=str(run_root),
            require_forward_phases=True,
            max_phase_age_s=(
                DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY.max_age_s
            ),
            now_utc=now,
        )
        return evidence, {
            "source": "fresh_live_transactions",
            "captured_at": evidence.captured_at,
            "sample_count": evidence.sample_count,
            "high_command_sample_count": evidence.high_command_sample_count,
            "max_observed_command": evidence.max_observed_command,
            "support_envelope_deg": evidence.support_envelope_deg,
            "response_ratio_low": evidence.response_ratio_low,
            "phase_qualification": evidence.phase_qualification,
            "sample_accounting": accounting,
            "provenance_audit": provenance_audit,
            "ordinary_samples_used": accounting["ordinary_samples"]["samples"],
            "experiment_samples_used": accounting["experiment_samples"]["samples"],
            "inputs": [str(item) for item in inputs],
        }
    except Exception as error:  # noqa: BLE001 - fail closed to unavailable
        return None, {
            "source": "unavailable",
            "error": f"{type(error).__name__}: {error}",
        }


def _calibration_scene_probe(session, ego):
    """Reuse the production safety ray/floor preflight for local free space."""

    def _probe(points):
        point_list = [(float(x), float(y)) for x, y in points]
        if len(point_list) < 2:
            return {"ok": False, "reasons": ["probe_path_too_short"]}
        cumulative = nav01b.cumulative_lengths(point_list)
        details: dict = {}
        blocked, min_hit, ground = nav01b.safety_check(
            session,
            ego,
            point_list,
            cumulative,
            0.0,
            floor_probe_z=nav01e.FLOOR_PROBE_Z,
            ray_z_offset=nav01e.SAFETY_RAY_Z_OFFSET,
            reverse=False,
            stop_distance_m=nav01e.PARKING_STOP_DISTANCE_M,
            min_probe_distance_m=7.0,
            details_out=details,
        )
        return {
            "ok": not bool(blocked),
            "blocked": bool(blocked),
            "min_hit_m": None if min_hit is None else round(float(min_hit), 4),
            "ground_z": ground,
            "details": details,
            "probe_source": "production_safety_check",
        }

    return _probe


def _authorization_deadline_remaining_s(authorization, now=None) -> float | None:
    if authorization is None:
        return None
    raw = getattr(authorization, "expires_at", None)
    if not isinstance(raw, str) or not raw.strip():
        return None
    text = raw.strip()
    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    try:
        expires = datetime.fromisoformat(text)
    except ValueError:
        return None
    if expires.tzinfo is None:
        expires = expires.replace(tzinfo=timezone.utc)
    now_dt = datetime.now(timezone.utc) if now is None else now
    if now_dt.tzinfo is None:
        now_dt = now_dt.replace(tzinfo=timezone.utc)
    return (expires.astimezone(timezone.utc) - now_dt.astimezone(timezone.utc)).total_seconds()


def _operator_abort_requested(operator_abort) -> bool:
    """Fail-closed cancellation predicate using the single public reader."""

    if operator_abort is None:
        return False
    state = read_operator_abort(operator_abort)
    if not state.get("available"):
        return True
    return bool(state.get("abort_requested"))


def _validate_operator_abort_channel(operator_abort) -> dict:
    """Validate the unified zero-argument-callable abort channel."""

    return read_operator_abort(operator_abort)


def _calibration_target_steering_demand(
    *,
    session,
    ego,
    target,
    evidence,
) -> tuple[Any, Any, dict]:
    """Measure the actual production Entry steering demand at the live pose.

    Missing route demand or an unreadable pose fails closed (None values).
    """

    if evidence is None:
        return None, None, {
            "ok": False,
            "required_steer_deg": None,
            "required_command": None,
            "reasons": ["calibration_evidence_unavailable"],
        }
    try:
        state = _state(session, ego)
        pose = (
            float(state["x"]),
            float(state["y"]),
            float(state["yaw_rad"]),
        )
        feasibility = evaluate_entry_start_feasibility(
            target=target,
            pose=pose,
            task_id=TASK_ID,
            closed_loop_evidence=evidence,
            evidence_expectation=_entry_expectation(session, ego),
            require_fresh_evidence=True,
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return None, None, {
            "ok": False,
            "required_steer_deg": None,
            "required_command": None,
            "reasons": ["calibration_target_steering_demand_unavailable"],
            "error": f"{type(error).__name__}: {error}",
        }
    required_steer = getattr(feasibility, "required_steer_deg", None)
    required_command = getattr(feasibility, "required_command", None)
    info = {
        "ok": required_steer is not None and required_command is not None,
        "required_steer_deg": required_steer,
        "required_command": required_command,
        "feasibility_ok": bool(getattr(feasibility, "ok", False)),
        "feasibility_state": getattr(feasibility, "feasibility_state", None),
        "selected_candidate_id": getattr(
            feasibility, "selected_candidate_id", None
        ),
        "route_length_m": getattr(feasibility, "route_length_m", None),
        "reasons": list(getattr(feasibility, "reasons", ()) or ()),
        "pose": {
            "x": state["x"],
            "y": state["y"],
            "yaw_rad": state["yaw_rad"],
        },
    }
    return required_steer, required_command, info


def _calibration_terminal_conditions(
    *,
    acquisition,
    post_state,
    post_measurement,
    post_verification,
    post_error,
    calibration_executed,
    target,
) -> tuple[dict, list[str]]:
    """Independently verify every CALIBRATION_COMPLETE prerequisite."""

    acquisition = acquisition if isinstance(acquisition, Mapping) else {}
    acq_record = acquisition.get("record")
    acq_record = acq_record if isinstance(acq_record, Mapping) else {}
    qualification = acq_record.get("calibration_qualification")
    qualification = (
        qualification if isinstance(qualification, Mapping) else {}
    )
    execution = acq_record.get("execution")
    execution = execution if isinstance(execution, Mapping) else {}
    tolerances = getattr(target, "tolerances", None)
    stop_speed = float(getattr(tolerances, "stop_speed_mps", 0.05))
    post_stop_ok = False
    if (
        post_error is None
        and post_state is not None
        and post_measurement is not None
    ):
        try:
            speed = post_state["speed"]
        except (KeyError, TypeError):
            speed = None
        stability = getattr(post_measurement, "stability", None)
        post_stop_ok = bool(
            type(speed) in (int, float)
            and not isinstance(speed, bool)
            and math.isfinite(float(speed))
            and 0.0 <= float(speed) < stop_speed
            and stability is not None
            and getattr(stability, "stable", None) is True
        )
    execution_stop_ok = bool(
        acq_record.get("vehicle_stop_verified") is True
        and execution.get("stop_verified") is True
        and execution.get("vehicle_stopped") is True
    )
    conditions = {
        "calibration_executed": bool(calibration_executed),
        "calibration_execution_ok": bool(
            acq_record.get("execution_ok") is True
            or (execution.get("ok") is True and acq_record.get("execution_ok") is not False)
        ),
        "evidence_qualification_ok": bool(
            qualification.get("ok") is True
        ),
        "provenance_ok": bool(qualification.get("provenance_ok") is True),
        "target_demand_covered": bool(
            qualification.get("target_demand_covered") is True
        ),
        "post_calibration_state_refresh_ok": bool(
            post_error is None
            and post_state is not None
            and post_measurement is not None
        ),
        "vehicle_stop_verified": bool(
            execution_stop_ok and post_stop_ok
        ),
        "entry_executed": False,
        "parking_completed": False,
        "alignment_completed": False,
    }
    reasons: list[str] = []
    if not conditions["calibration_executed"]:
        reasons.append("calibration_not_executed")
    if not conditions["calibration_execution_ok"]:
        reasons.append("calibration_execution_not_verified")
    if not conditions["evidence_qualification_ok"]:
        reasons.append("calibration_evidence_qualification_failed")
        for reason in qualification.get("reasons") or ():
            reasons.append(str(reason))
    if not conditions["provenance_ok"]:
        reasons.append("calibration_provenance_failed")
    if not conditions["target_demand_covered"]:
        reasons.append("calibration_target_demand_not_covered")
    if not conditions["post_calibration_state_refresh_ok"]:
        reasons.append(
            "post_calibration_state_refresh_failed:"
            + str(post_error or "state_unavailable")
        )
    if not conditions["vehicle_stop_verified"]:
        reasons.append("calibration_vehicle_stop_not_verified")
    if post_verification is not None:
        conditions["post_calibration_verification_stage"] = str(
            getattr(post_verification, "stage", None) or ""
        )
    return conditions, list(dict.fromkeys(reasons))


def _persist_calibration_terminal_artifacts(
    *,
    out_dir: Path,
    acquisition,
    post_state,
    post_measurement,
    post_verification,
    terminal_conditions: Mapping[str, Any],
) -> tuple[bool, list[str], Optional[dict]]:
    """Write and verify terminal evidence/state artifacts before any marker."""

    acquisition = acquisition if isinstance(acquisition, Mapping) else {}
    acq_record = acquisition.get("record")
    acq_record = acq_record if isinstance(acq_record, Mapping) else {}
    post_calibration = acq_record.get("post_calibration")
    post_calibration = (
        post_calibration if isinstance(post_calibration, Mapping) else {}
    )
    evidence_meta = post_calibration.get("evidence")
    evidence_meta = (
        evidence_meta if isinstance(evidence_meta, Mapping) else {}
    )
    qualification = acq_record.get("calibration_qualification")
    qualification = (
        qualification if isinstance(qualification, Mapping) else {}
    )
    evidence_artifact = {
        "schema": "vln.carla.steering_calibration_evidence.v1",
        "terminal_state": "CALIBRATION_COMPLETE",
        "experiment_id": acq_record.get("experiment_id"),
        "session_id": SESSION_ID,
        "population_scope": (
            qualification.get("population_scope")
            or evidence_meta.get("population_scope")
        ),
        "calibration_experiment_ids": (
            qualification.get("calibration_experiment_ids")
            or evidence_meta.get("calibration_experiment_ids")
        ),
        "qualification": dict(qualification),
        "sample_accounting": evidence_meta.get("sample_accounting"),
        "provenance_audit": evidence_meta.get("provenance_audit"),
        "calibration_population_audit": evidence_meta.get(
            "calibration_population_audit"
        ),
        "transaction_verification_audit": evidence_meta.get(
            "transaction_verification_audit"
        ),
        "evidence_metrics": {
            key: evidence_meta.get(key)
            for key in (
                "captured_at",
                "sample_count",
                "high_command_sample_count",
                "max_observed_command",
                "support_envelope_deg",
                "response_ratio_low",
                "phase_qualification",
            )
        },
        "validity": post_calibration.get("validity"),
        "terminal_conditions": dict(terminal_conditions),
        "entry_executed": False,
        "parking_completed": False,
        "alignment_completed": False,
        "failure_reasons": [],
    }
    state_artifact = {
        "schema": "vln.carla.calibration_terminal_state.v1",
        "terminal_state": "CALIBRATION_COMPLETE",
        "experiment_id": acq_record.get("experiment_id"),
        "session_id": SESSION_ID,
        "post_state": (
            dict(post_state) if isinstance(post_state, Mapping) else None
        ),
        "post_measurement": (
            post_measurement.to_metadata()
            if hasattr(post_measurement, "to_metadata")
            else None
        ),
        "post_verification": (
            post_verification.to_metadata()
            if post_verification is not None
            and hasattr(post_verification, "to_metadata")
            else None
        ),
        "terminal_conditions": dict(terminal_conditions),
        "entry_executed": False,
        "parking_completed": False,
        "alignment_completed": False,
    }
    written: list[str] = []
    try:
        for name, payload in (
            ("steering_calibration_evidence.json", evidence_artifact),
            ("alignment_state_post_calibration.json", state_artifact),
        ):
            path = out_dir / name
            _write_json(path, payload)
            if not path.is_file() or path.stat().st_size <= 0:
                return False, [
                    f"calibration_terminal_artifact_write_failed:{name}"
                ], None
            written.append(str(path))
    except Exception as error:  # noqa: BLE001 - fail closed
        return False, [
            "calibration_terminal_persistence_failed:"
            f"{type(error).__name__}:{error}"
        ], None
    return True, [], {
        "paths": written,
        "evidence_artifact": evidence_artifact,
        "state_artifact": state_artifact,
    }


def _finalize_calibration_terminal_result(
    *,
    base: dict,
    out_dir: Path,
    acquisition,
    terminal_conditions: Mapping[str, Any],
    persisted: Mapping[str, Any],
    post_state,
    post_measurement,
    post_verification,
) -> tuple[bool, list[str]]:
    """Write the successful terminal marker last and verify it exists."""

    acquisition = acquisition if isinstance(acquisition, Mapping) else {}
    acq_record = acquisition.get("record")
    acq_record = acq_record if isinstance(acq_record, Mapping) else {}
    terminal_payload = {
        "terminal_state": "CALIBRATION_COMPLETE",
        "status": "CALIBRATION_COMPLETE",
        "decision": "CALIBRATION_COMPLETE",
        "entry_executed": False,
        "parking_completed": False,
        "alignment_completed": False,
        "calibration_executed": True,
        "calibration_terminal": {
            "schema": "vln.carla.calibration_terminal.v1",
            "terminal_state": "CALIBRATION_COMPLETE",
            "experiment_id": acq_record.get("experiment_id"),
            "session_id": SESSION_ID,
            "conditions": dict(terminal_conditions),
            "artifacts": list(persisted.get("paths") or ()),
            "entry_executed": False,
            "parking_completed": False,
            "alignment_completed": False,
            "failure_reasons": [],
        },
        "final_state": (
            dict(post_state) if isinstance(post_state, Mapping) else None
        ),
        "final_measurement": (
            post_measurement.to_metadata()
            if hasattr(post_measurement, "to_metadata")
            else None
        ),
        "final_verification": (
            post_verification.to_metadata()
            if post_verification is not None
            and hasattr(post_verification, "to_metadata")
            else None
        ),
        "collision_events": list(base.get("collision_events") or ()),
        "finished_utc": _utc_now(),
    }
    payload = {**base, **terminal_payload}
    try:
        result_path = out_dir / "result.json"
        _write_json(result_path, payload)
        if not result_path.is_file() or result_path.stat().st_size <= 0:
            return False, ["calibration_terminal_result_write_failed"]
    except Exception as error:  # noqa: BLE001 - fail closed
        return False, [
            "calibration_terminal_result_write_failed:"
            f"{type(error).__name__}:{error}"
        ]
    base.update(terminal_payload)
    return True, []


def _post_calibration_alignment_state(*, session, ego, target) -> tuple[Any, Any, Any, str | None]:
    """Confirm stop and rebuild measurement/samples from the live CARLA state.

    This is the mandatory state handoff after any calibration motion.  It uses
    the existing ``_measure`` path (brake hold + real state/pose reads +
    ``measure_alignment`` / ``measure_stability``) and rejects any unconfirmed
    stop, invalid pose or incomplete measurement.
    """

    try:
        measurement, state, samples = _measure(session, ego, target)
    except Exception as error:  # noqa: BLE001 - fail closed
        return None, None, None, (
            "post_calibration_state_read_failed:"
            f"{type(error).__name__}:{error}"
        )
    if not isinstance(state, Mapping):
        return None, None, samples, "post_calibration_state_missing"
    for name in ("x", "y", "yaw_rad", "speed"):
        value = state.get(name)
        if (
            type(value) not in (int, float)
            or isinstance(value, bool)
            or not math.isfinite(float(value))
        ):
            return (
                None,
                dict(state),
                samples,
                f"post_calibration_state_invalid:{name}",
            )
    speed = float(state["speed"])
    if speed < 0.0:
        return (
            None,
            dict(state),
            samples,
            "post_calibration_state_invalid:speed_negative",
        )
    tolerances = getattr(target, "tolerances", None)
    stop_speed = float(
        getattr(tolerances, "stop_speed_mps", STOP_SPEED_MPS)
    )
    if speed >= stop_speed:
        return (
            None,
            dict(state),
            samples,
            (
                "vehicle_not_stopped_after_calibration:"
                f"{speed:.4f}>={stop_speed:.4f}"
            ),
        )
    stability = getattr(measurement, "stability", None)
    if stability is None or getattr(stability, "stable", None) is not True:
        return (
            None,
            dict(state),
            samples,
            "post_calibration_stop_stability_not_confirmed",
        )
    for name in (
        "lateral_error_m",
        "heading_error_deg",
        "longitudinal_error_m",
        "boundary_clearance_m",
    ):
        value = getattr(measurement, name, None)
        if (
            type(value) not in (int, float)
            or isinstance(value, bool)
            or not math.isfinite(float(value))
        ):
            return (
                None,
                dict(state),
                samples,
                f"post_calibration_measurement_incomplete:{name}",
            )
    for name in ("inside_allowed_region", "reference_inside_bay"):
        if not isinstance(getattr(measurement, name, None), bool):
            return (
                None,
                dict(state),
                samples,
                f"post_calibration_measurement_incomplete:{name}",
            )
    return measurement, dict(state), samples, None


def _calibration_failure_state_record(
    *,
    session,
    ego,
    target,
    execution=None,
    bridge=None,
    precomputed_measurement_state=None,
) -> dict:
    """Record real vehicle state after a failed/aborted calibration attempt.

    Only a failed calibration that may have issued an execution request is
    re-measured.  Pre-execution refusals return ``attempted=False`` without
    any extra CARLA motion/measurement.  Failure state is never treated as
    calibration success evidence.
    """

    record: dict = {
        "schema": "vln.carla.post_calibration_failure_state.v1",
        "attempted": False,
        "source": "fresh_carla_read_after_failed_calibration",
        "ok": False,
        "error": None,
        "stop_verified": False,
        "stop_speed_threshold_mps": None,
        "state": None,
        "measurement": None,
        "samples": None,
        "state_unavailable": True,
        "request_id": None,
        "intent_id": None,
        "execution_status": None,
        "transaction_status": None,
        "transaction_stop_verified": None,
        "unresolved": None,
        "execution_unresolved_reason": None,
    }
    if bridge is not None:
        getter = getattr(bridge, "unresolved_execution_reason", None)
        if callable(getter):
            try:
                record["execution_unresolved_reason"] = getter()
            except Exception as error:  # noqa: BLE001 - fail closed
                record["execution_unresolved_reason"] = (
                    "unresolved_state_query_failed:"
                    f"{type(error).__name__}:{error}"
                )
    may_have_moved = False
    if isinstance(execution, Mapping):
        record["request_id"] = execution.get("request_id")
        record["intent_id"] = execution.get("intent_id")
        record["execution_status"] = execution.get("status")
        kernel = execution.get("kernel")
        if isinstance(kernel, Mapping):
            record["execution_status"] = (
                execution.get("status") or kernel.get("status")
            )
            transaction = kernel.get("transaction")
            if isinstance(transaction, Mapping):
                record["transaction_status"] = transaction.get("status")
                record["transaction_stop_verified"] = transaction.get(
                    "stop_verified"
                )
            if kernel.get("execution_unresolved") is True:
                record["unresolved"] = True
        if execution.get("unresolved") is True:
            record["unresolved"] = True
        if (
            execution.get("request_id") is not None
            or execution.get("kernel") is not None
            or execution.get("status") == "EXECUTED"
        ):
            may_have_moved = True
    if record.get("execution_unresolved_reason") is not None:
        record["unresolved"] = True
    if not may_have_moved:
        return record
    record["attempted"] = True
    stop_speed = float(
        getattr(
            getattr(target, "tolerances", None),
            "stop_speed_mps",
            STOP_SPEED_MPS,
        )
    )
    record["stop_speed_threshold_mps"] = stop_speed
    if precomputed_measurement_state is not None:
        measurement, state, samples, error = precomputed_measurement_state
    else:
        measurement, state, samples, error = _post_calibration_alignment_state(
            session=session, ego=ego, target=target
        )
    record["error"] = error
    record["state"] = state
    record["samples"] = samples
    record["measurement"] = (
        None if measurement is None else measurement.to_metadata()
    )
    record["state_unavailable"] = state is None
    record["ok"] = error is None and measurement is not None
    if isinstance(state, Mapping):
        speed = state.get("speed")
        record["stop_verified"] = bool(
            error is None
            and type(speed) in (int, float)
            and not isinstance(speed, bool)
            and math.isfinite(float(speed))
            and 0.0 <= float(speed) < stop_speed
        )
    return record


def _calibration_alignment_target(
    target,
    state: Mapping[str, Any],
    points: Sequence[Sequence[float]],
    candidate_id: str,
):
    xs = [float(point[0]) for point in points] or [float(state["x"])]
    ys = [float(point[1]) for point in points] or [float(state["y"])]
    end_x, end_y = xs[-1], ys[-1]
    region_x_min = min(
        float(getattr(target, "region_x_min", min(xs) - 2.0)),
        min(xs) - 0.75,
    )
    region_x_max = max(
        float(getattr(target, "region_x_max", max(xs) + 2.0)),
        max(xs) + 0.75,
    )
    region_y_min = min(
        float(getattr(target, "region_y_min", min(ys) - 2.0)),
        min(ys) - 0.75,
    )
    region_y_max = max(
        float(getattr(target, "region_y_max", max(ys) + 2.0)),
        max(ys) + 0.75,
    )
    return replace(
        target,
        reference_xy=(end_x, end_y),
        reference_heading_rad=float(state["yaw_rad"]),
        approach_terminal_xy=None,
        region_x_min=region_x_min,
        region_x_max=region_x_max,
        region_y_min=region_y_min,
        region_y_max=region_y_max,
        source=(
            str(getattr(target, "source", ""))
            + " | bounded calibration target region extended over the "
            f"qualified dynamic trajectory ({candidate_id}); bay polygon, "
            "obstacles, footprint and tolerances unchanged"
        ),
    )


def _calibration_alignment_plan(candidate, state: Mapping[str, Any]) -> AlignmentPlan:
    poses = tuple(
        (float(x), float(y), float(yaw)) for x, y, yaw in candidate.poses
    )
    points = tuple((x, y) for x, y, _ in poses)
    return AlignmentPlan(
        phase=AlignmentPhase.FORWARD_TO_STAGING,
        round_index=0,
        reverse=False,
        points=points,
        poses=poses,
        length_m=max(float(candidate.predicted_travel_m), 1e-3),
        start_pose=poses[0],
        end_pose=poses[-1],
        heading_target_rad=float(state["yaw_rad"]),
        speed_cap_mps=float(candidate.speed_cap_mps),
        max_sim_seconds=float(candidate.predicted_sim_seconds),
        max_distance_m=float(candidate.predicted_travel_m),
        heading_before_deg=0.0,
        longitudinal_before_m=float(candidate.predicted_travel_m),
        lateral_before_m=0.0,
        checks={
            "source": "steering_calibration_dynamic_qualification",
            "candidate_id": candidate.candidate_id,
            "spec_digest": steering_cal._spec_digest(candidate.spec),
            "schedule_digest": steering_cal._schedule_digest(candidate.spec),
        },
    )


def _execute_qualified_calibration(
    *,
    session,
    ego,
    target,
    out_dir: Path,
    host_client,
    bridge,
    alignment_handler,
    collision_events: list[dict],
    qualification,
    experiment_id: str,
    deadline_remaining_s: float | None,
    authorization=None,
    operator_abort=None,
) -> dict:
    """Execute one dynamically qualified schedule via the existing Kernel path."""

    global CONTEXT_REVISION

    record: dict = {
        "schema": "vln.carla.steering_calibration_execution.v1",
        "status": "REJECTED",
        "ok": False,
        "reasons": [],
        "experiment_id": experiment_id,
        "qualification": qualification.to_metadata() if qualification is not None else None,
        "execution": None,
        "request_id": None,
        "intent_id": None,
        "capability_id": "parking.move",
        "target": None,
        "round_provenance": None,
    }

    def _fail(reason: str, **extra) -> dict:
        record["ok"] = False
        record["status"] = "SAFE_STOP"
        record["reasons"] = [reason]
        record.update(extra)
        return record

    if qualification is None or not qualification.ok:
        reasons = (
            list(qualification.reasons)
            if qualification is not None
            else ["qualification_missing"]
        )
        record["reasons"] = reasons or ["no_qualified_calibration_trajectory"]
        record["status"] = "SAFE_STOP"
        return record
    if is_simulation_motion_client(host_client):
        return _fail("simulation_development_calibration_forbidden")
    if host_client is None or bridge is None:
        return _fail("calibration_runtime_unavailable:host_client_or_bridge_missing")
    channel = _validate_operator_abort_channel(operator_abort)
    record["operator_abort_channel"] = channel
    if not channel["available"]:
        return _fail(channel["reason"] or "operator_abort_channel_unavailable")
    if channel["abort_requested"]:
        return _fail(
            "operator_abort_requested_before_calibration",
            operator_abort_channel=channel,
        )
    if not SESSION_ID:
        return _fail("calibration_session_id_unavailable")
    if CONTEXT_REVISION is None or type(CONTEXT_REVISION) is not int or CONTEXT_REVISION < 0:
        return _fail("calibration_context_revision_unavailable")
    if authorization is not None:
        try:
            active = authorization.is_active(
                task_id=TASK_ID,
                target_id=getattr(target, "target_id", None),
                bay_id=getattr(target, "bay_id", None),
                slot_node_id=getattr(target, "slot_node_id", None),
                approach_node_id=getattr(target, "approach_node_id", None),
            )
        except Exception as error:  # noqa: BLE001 - fail closed
            return _fail(f"calibration_authorization_check_failed:{type(error).__name__}:{error}")
        if active is not True:
            return _fail("alignment_authorization_inactive")
        remaining = _authorization_deadline_remaining_s(authorization)
        if remaining is None or remaining <= float(
            qualification.candidate.predicted_sim_seconds
            + steering_cal.CALIBRATION_CONSUMPTION_MARGIN_S
        ):
            return _fail(
                "evidence_deadline_insufficient_for_calibration:"
                + (f"{remaining:.2f}" if remaining is not None else "unavailable")
            )
        deadline_remaining_s = remaining
    elif deadline_remaining_s is None:
        return _fail("evidence_deadline_unavailable")
    elif float(deadline_remaining_s) <= float(
        qualification.candidate.predicted_sim_seconds
        + steering_cal.CALIBRATION_CONSUMPTION_MARGIN_S
    ):
        return _fail("evidence_deadline_insufficient_for_calibration")

    candidate = qualification.candidate
    try:
        experiment = DriverExperiment(
            spec=candidate.spec,
            experiment_id=experiment_id,
        )
        experiment = capture_driver_configuration(
            experiment,
            session=session,
            ego=ego,
            carla_module=carla,
            fixed_dt=FIXED_DT,
            controller_parameters=ALIGNMENT_CONTROLLER_PARAMETERS,
            run_id=out_dir.name,
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return _fail(
            f"calibration_configuration_failed:{type(error).__name__}:{error}"
        )
    if not experiment.configured:
        return _fail("calibration_configuration_unavailable")
    state = _state(session, ego)
    try:
        calibration_target = _calibration_alignment_target(
            target, state, candidate.points, candidate.candidate_id
        )
        calibration_plan = _calibration_alignment_plan(candidate, state)
    except Exception as error:  # noqa: BLE001 - fail closed
        return _fail(f"calibration_plan_failed:{type(error).__name__}:{error}")
    end_pose = calibration_plan.end_pose
    intent_id = f"{TASK_ID}-cal-{state['frame']}-intent"
    request_id = f"{TASK_ID}-cal-{state['frame']}-req"
    intent = AgentIntent(
        intent_id=intent_id,
        target=Target(
            x=float(end_pose[0]),
            y=float(end_pose[1]),
            heading=float(end_pose[2]),
        ),
    )
    try:
        materials = build_driver_request(
            experiment,
            intent=intent,
            request_id=request_id,
            session_id=SESSION_ID,
            context_revision=CONTEXT_REVISION,
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return _fail(
            f"calibration_request_build_failed:{type(error).__name__}:{error}"
        )
    base_context = {
        "plan": calibration_plan,
        "target": calibration_target,
        "round_index": 0,
        "baseline_collisions": len(collision_events),
        "collision_events": collision_events,
        "pre_state": state,
        "phase": AlignmentPhase.FORWARD_TO_STAGING,
        "operator_abort": operator_abort,
        "calibration": {
            "experiment_id": experiment_id,
            "candidate_id": candidate.candidate_id,
            "request_id": request_id,
            "intent_id": intent_id,
        },
    }
    try:
        register_driver_permit(bridge, materials, base_context=base_context)
    except Exception as error:  # noqa: BLE001 - fail closed
        return _fail(
            f"calibration_permit_registration_failed:{type(error).__name__}:{error}"
        )
    if alignment_handler is not None:
        try:
            bridge.set_handler(alignment_handler)
        except Exception as error:  # noqa: BLE001 - fail closed
            return _fail(
                f"calibration_handler_install_failed:{type(error).__name__}:{error}"
            )
    record.update(
        {
            "request_id": request_id,
            "intent_id": intent_id,
            "target": intent.target.to_object(),
            "round_provenance": {
                "stage": "steering_calibration",
                "round_index": 0,
                "experiment_id": experiment_id,
                "candidate_id": candidate.candidate_id,
                "request_id": request_id,
                "intent_id": intent_id,
                "capability_id": materials.request.capability_id,
                "session_id": SESSION_ID,
                "context_revision": CONTEXT_REVISION,
                "vehicle_configuration_hash": experiment.vehicle_configuration_hash,
                "spec_digest": experiment_spec_digest(candidate.spec),
                "schedule_digest": experiment_schedule_digest(candidate.spec),
            },
        }
    )
    if _operator_abort_requested(operator_abort):
        return _fail("operator_abort_requested_before_kernel_request")

    started = time.monotonic()
    try:
        response = host_client.send(materials.request)
        if getattr(response, "context_revision", None) is not None:
            CONTEXT_REVISION = response.context_revision
        response_ok = bool(getattr(response, "ok", True))
        response_error = None
        if not response_ok:
            error_object = getattr(response, "error", None)
            response_error = (
                json.dumps(
                    error_object,
                    ensure_ascii=False,
                    sort_keys=True,
                    default=str,
                )
                if isinstance(error_object, Mapping)
                else str(error_object or "host_error_response")
            )
        _note_bridge_host_response(
            bridge,
            request_id,
            ok=response_ok,
            error=response_error,
        )
        execution_state = _bridge_execution_state(bridge, request_id)
        if isinstance(execution_state, Mapping) and execution_state.get(
            "unresolved"
        ):
            return _fail(
                "calibration_execution_unresolved:"
                + str(
                    execution_state.get("host_failure")
                    or execution_state.get("classification")
                    or "handler_active"
                ),
                unresolved=True,
                execution_state=execution_state,
            )
        transaction = bridge.get_transaction(request_id)
        validation_error, _output = nav01e._validate_kernel_correlation(
            response,
            materials.request,
            intent,
            transaction,
        )
        record["kernel"] = {
            "called": True,
            "request_id": request_id,
            "intent_id": intent_id,
            "capability_id": materials.request.capability_id,
            "wall_seconds": round(time.monotonic() - started, 3),
            "validation_error": validation_error,
            "transaction": (
                {
                    "request_id": transaction.get("request_id"),
                    "intent_id": transaction.get("intent_id"),
                    "status": transaction.get("status"),
                    "authorized": transaction.get("authorized"),
                    "authorization_verified": transaction.get(
                        "authorization_verified"
                    ),
                    "handler_started": transaction.get("handler_started"),
                    "handler_finished": transaction.get("handler_finished"),
                    "stop_verified": transaction.get("stop_verified"),
                    "stop_verification": transaction.get("stop_verification"),
                    "experiment_id": transaction.get("experiment_id"),
                    "schedule_digest": transaction.get("schedule_digest"),
                    "binding_digest": transaction.get("binding_digest"),
                    "session_id": transaction.get("session_id"),
                    "context_revision": transaction.get("context_revision"),
                }
                if isinstance(transaction, Mapping)
                else None
            ),
        }
        if validation_error is not None:
            return _fail(f"calibration_kernel_validation_failed:{validation_error}")
        if not isinstance(transaction, Mapping):
            return _fail("calibration_transaction_missing")
        expected_transaction = {
            "experiment_id": experiment.experiment_id,
            "schedule_digest": experiment_schedule_digest(candidate.spec),
            "binding_digest": materials.expectation.binding_digest,
            "session_id": SESSION_ID,
        }
        for key, expected_value in expected_transaction.items():
            if transaction.get(key) != expected_value:
                return _fail(
                    f"calibration_transaction_binding_mismatch:{key}"
                )
        if transaction.get("authorization_verified") is not True:
            return _fail("calibration_transaction_not_authorization_verified")
        if transaction.get("context_revision") != materials.expectation.context_revision:
            return _fail("calibration_transaction_context_revision_mismatch")
        if transaction.get("stop_verified") is not True:
            return _fail(
                "calibration_stop_verification_failed",
                stop_verification=transaction.get("stop_verification"),
            )
        vehicle = transaction.get("vehicle")
        if not isinstance(vehicle, Mapping):
            return _fail("calibration_transaction_vehicle_missing")
        if vehicle.get("stopped") is not True:
            return _fail(
                "calibration_vehicle_not_confirmed_stopped",
                vehicle_stop_reason=vehicle.get("stop_reason"),
                operator_abort_requested=_operator_abort_requested(
                    operator_abort
                ),
            )
        if vehicle.get("status") != "completed":
            return _fail(
                "calibration_execution_not_completed:"
                + str(vehicle.get("status"))
            )
        stop_reason = vehicle.get("stop_reason")
        if _operator_abort_requested(operator_abort) or stop_reason in (
            "experiment_operator_abort",
            "operator_abort",
        ):
            return _fail(
                "calibration_operator_abort",
                stop_reason=stop_reason,
            )
        if vehicle.get("safety_stop") is True or int(
            vehicle.get("collision_count") or 0
        ) > 0:
            return _fail(
                "calibration_safety_stop:"
                + str(vehicle.get("stop_reason") or "unknown")
            )
        if vehicle.get("experiment_status") == "ABORTED_TELEMETRY_UNHEALTHY":
            return _fail("calibration_telemetry_unhealthy")
        if stop_reason not in (
            "experiment_complete",
            "staging_reached",
            "distance_limit",
            "time_limit",
        ):
            return _fail(
                "calibration_unexpected_stop_reason:" + str(stop_reason)
            )
        records = vehicle.get("records")
        experiment_records = [
            item
            for item in (records or ())
            if isinstance(item, Mapping)
            and isinstance(item.get("command"), Mapping)
            and item["command"].get("steer_source") == "experiment_schedule"
        ]
        if not experiment_records:
            return _fail("calibration_no_experiment_telemetry_records")
        record["execution"] = {
            "stop_reason": stop_reason,
            "records": len(records or ()),
            "experiment_records": len(experiment_records),
            "moved_m": vehicle.get("moved_m"),
            "travelled_m": vehicle.get("travelled_m"),
            "stopped": vehicle.get("stopped"),
            "vehicle_stopped": vehicle.get("stopped"),
            "stop_verified": transaction.get("stop_verified"),
            "collision_count": vehicle.get("collision_count"),
            "sim_seconds": vehicle.get("sim_seconds"),
            "wall_seconds": vehicle.get("wall_seconds"),
            "vehicle_configuration_hash": experiment.vehicle_configuration_hash,
        }
        record.update(
            {
                "ok": True,
                "status": "EXECUTED",
                "reasons": [],
                "stop_verified": transaction.get("stop_verified"),
                "vehicle_stopped": vehicle.get("stopped"),
            }
        )
        return record
    except Exception as error:
        transport_error = f"{type(error).__name__}: {error}"
        _note_bridge_host_response(
            bridge,
            request_id,
            ok=False,
            error=f"kernel_transport:{transport_error}",
        )
        execution_state = _bridge_execution_state(bridge, request_id)
        unresolved = bool(
            isinstance(execution_state, Mapping)
            and execution_state.get("unresolved")
        )
        return _fail(
            (
                "calibration_execution_unresolved:"
                if unresolved
                else "calibration_kernel_transport_failed:"
            )
            + transport_error,
            unresolved=unresolved,
            execution_state=execution_state,
            traceback=traceback.format_exc(),
        )


def _ensure_steering_evidence_for_entry(
    *,
    session,
    ego,
    target,
    target_demand_target=None,
    out_dir: Path,
    host_client,
    bridge,
    alignment_handler,
    collision_events: list[dict],
    authorization=None,
    operator_abort=None,
    calibration_experiment_id: str | None = None,
    existing_evidence=None,
    existing_meta: Mapping[str, Any] | None = None,
    existing_validity=None,
    evidence_was_probed: bool = False,
    dynamic_obstacle_constraint=None,
    dynamic_obstacle_observation=None,
) -> dict:
    """Acquire fresh steering evidence before Entry feasibility, conditionally.

    1. If the current session already has live-eligible evidence, skip
       calibration (``skipped=True``).
    2. Otherwise dynamically qualify a bounded trajectory on the measured pose
       and live scene, execute it through the existing Kernel experiment path
       and re-run the existing analyzer/contract.
    3. Any qualification failure, execution ambiguity, deadline expiry or
       remaining sample insufficiency stays fail-closed.
    """

    demand_target = (
        target if target_demand_target is None else target_demand_target
    )
    record: dict = {
        "schema": "vln.carla.steering_evidence_acquisition.v1",
        "status": "NOT_RUN",
        "skipped": False,
        "reasons": [],
        "pre_calibration": None,
        "qualification": None,
        "execution": None,
        "post_calibration": None,
        "sample_adequacy": None,
        "directional_coverage": None,
        "experiment_id": calibration_experiment_id,
        "calibration_executed": False,
        "execution_ok": False,
        "evidence_qualification_ok": False,
        "provenance_ok": False,
        "target_demand_covered": False,
        "vehicle_stop_verified": False,
        "calibration_qualification": None,
    }

    if is_simulation_motion_client(host_client):
        record.update(
            status="SKIPPED_SIMULATION_DEVELOPMENT",
            skipped=True,
            ok=True,
            calibration_executed=False,
            experiment_id=None,
            simulation_development=True,
            production_evidence_allowed=False,
            reasons=["simulation_development_calibration_not_created"],
        )
        return {
            "ok": True,
            "skipped": True,
            "evidence": existing_evidence,
            "meta": dict(existing_meta or {}),
            "validity": existing_validity,
            "record": record,
        }

    if evidence_was_probed:
        evidence = existing_evidence
        evidence_meta = dict(existing_meta or {})
        validity = existing_validity
    else:
        evidence, evidence_meta = _fresh_steering_evidence(
            out_dir=out_dir,
            session=session,
            ego=ego,
            bridge=bridge,
        )
        validity = None
        if evidence is not None:
            validity = evaluate_steering_evidence_validity(
                evidence,
                mode=EVIDENCE_MODE_LIVE,
                expectation=_entry_expectation(session, ego),
            )
    record["pre_calibration"] = {
        "evidence": evidence_meta,
        "validity": None if validity is None else validity.to_metadata(),
    }
    if (
        evidence is not None
        and validity is not None
        and getattr(validity, "live_eligible", False)
        and isinstance(evidence_meta, Mapping)
        and evidence_meta.get("population_scope") == "calibration_only"
    ):
        required_steer, required_command, demand_info = (
            _calibration_target_steering_demand(
                session=session,
                ego=ego,
                target=demand_target,
                evidence=evidence,
            )
        )
        record["target_demand"] = demand_info
        existing_qualification = (
            steering_cal.evaluate_calibration_evidence_qualification(
                evidence,
                meta=evidence_meta,
                policy=DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
                now_utc=datetime.now(timezone.utc),
                expectation=_entry_expectation(session, ego),
                required_steer_deg=required_steer,
                required_command=required_command,
                validity=validity,
            )
        )
        record["calibration_qualification"] = existing_qualification
        record["evidence_qualification_ok"] = bool(
            existing_qualification.get("ok")
        )
        record["provenance_ok"] = bool(
            existing_qualification.get("provenance_ok")
        )
        record["target_demand_covered"] = bool(
            existing_qualification.get("target_demand_covered")
        )
        if not existing_qualification.get("ok"):
            # Ordinary or unqualified evidence must never cause a skip.
            pass
        else:
            if operator_abort is not None:
                skip_channel = _validate_operator_abort_channel(operator_abort)
                record["operator_abort_channel"] = skip_channel
                if not skip_channel["available"]:
                    record.update(
                        status="SAFE_STOP",
                        reasons=[
                            skip_channel["reason"]
                            or "operator_abort_channel_unavailable"
                        ],
                    )
                    return {
                        "ok": False,
                        "skipped": False,
                        "evidence": None,
                        "meta": {},
                        "validity": None,
                        "record": record,
                    }
                if skip_channel["abort_requested"]:
                    record.update(
                        status="SAFE_STOP",
                        reasons=["operator_abort_requested"],
                    )
                    return {
                        "ok": False,
                        "skipped": True,
                        "evidence": None,
                        "meta": {},
                        "validity": None,
                        "record": record,
                    }
            record.update(
                {
                    "status": "SKIPPED_EVIDENCE_SUFFICIENT",
                    "skipped": True,
                    "ok": True,
                    "calibration_executed": False,
                    "vehicle_stop_verified": False,
                }
            )
            return {
                "ok": True,
                "skipped": True,
                "evidence": evidence,
                "meta": evidence_meta,
                "validity": validity,
                "record": record,
            }

    state = _state(session, ego)
    if calibration_experiment_id is None:
        calibration_experiment_id = (
            f"{TASK_ID}-cal-{SESSION_ID or 'nosession'}-{state['frame']}"
        )
        record["experiment_id"] = calibration_experiment_id
    channel = _validate_operator_abort_channel(operator_abort)
    record["operator_abort_channel"] = channel
    if not channel["available"]:
        record.update(
            status="SAFE_STOP",
            reasons=[
                channel["reason"] or "operator_abort_channel_unavailable"
            ],
        )
        return {
            "ok": False,
            "skipped": False,
            "evidence": None,
            "meta": {},
            "validity": None,
            "record": record,
        }
    if channel["abort_requested"]:
        record.update(
            status="SAFE_STOP",
            reasons=["operator_abort_requested"],
        )
        return {
            "ok": False,
            "skipped": False,
            "evidence": None,
            "meta": {},
            "validity": None,
            "record": record,
        }
    deadline_remaining = _authorization_deadline_remaining_s(authorization)
    qualification = steering_cal.qualify_calibration_trajectory(
        current_state=state,
        target=target,
        scene_probe=_calibration_scene_probe(session, ego),
        deadline_remaining_s=deadline_remaining,
        speed_cap_mps=ALIGNMENT_FORWARD_SPEED_CAP_MPS,
        experiment_id=calibration_experiment_id,
        provenance_extra={
            "session_id": SESSION_ID,
            "task_id": TASK_ID,
            "scene_probe_source": "live_carla_safety_check",
        },
    )
    record["qualification"] = qualification.to_metadata()
    if not qualification.ok:
        record.update(
            status="SAFE_STOP",
            reasons=[
                "calibration_trajectory_not_qualified",
                *qualification.reasons,
            ],
        )
        return {
            "ok": False,
            "skipped": False,
            "evidence": None,
            "meta": {},
            "validity": None,
            "record": record,
        }
    if dynamic_obstacle_constraint is not None:
        if dynamic_obstacle_observation is None:
            record.update(
                status="SAFE_STOP",
                reasons=["calibration_dynamic_observation_missing"],
            )
            return {
                "ok": False,
                "skipped": False,
                "evidence": None,
                "meta": {},
                "validity": None,
                "record": record,
            }
        try:
            dynamic_ok, dynamic_report = (
                cal_start.check_calibration_dynamic_occupancy(
                    dynamic_obstacle_observation,
                    qualification.candidate,
                    footprint=target.footprint,
                    required_clearance_m=float(
                        target.tolerances.obstacle_clearance_m
                    ),
                    stop_extension_m=float(
                        steering_cal.CALIBRATION_STOP_EXTENSION_M
                    ),
                )
            )
        except Exception as error:  # noqa: BLE001 - fail closed
            dynamic_ok = False
            dynamic_report = {
                "status": "UNKNOWN",
                "trusted": False,
                "reasons": [
                    f"dynamic_occupancy_check_exception:{type(error).__name__}:{error}"
                ],
            }
        record["dynamic_occupancy_check"] = dynamic_report
        if not dynamic_ok:
            reasons = [
                "calibration_dynamic_obstacle_conflict_or_unknown",
                *[
                    str(reason)
                    for reason in dynamic_report.get("reasons") or ()
                ],
            ]
            record.update(
                status="SAFE_STOP",
                reasons=list(dict.fromkeys(reasons or ["calibration_dynamic_obstacle_conflict_or_unknown"])),
            )
            return {
                "ok": False,
                "skipped": False,
                "evidence": None,
                "meta": {},
                "validity": None,
                "record": record,
            }
    execution = _execute_qualified_calibration(
        session=session,
        ego=ego,
        target=target,
        out_dir=out_dir,
        host_client=host_client,
        bridge=bridge,
        alignment_handler=alignment_handler,
        collision_events=collision_events,
        qualification=qualification,
        experiment_id=calibration_experiment_id,
        deadline_remaining_s=deadline_remaining,
        authorization=authorization,
        operator_abort=operator_abort,
    )
    record["execution"] = execution
    record["execution_ok"] = bool(execution.get("ok"))
    record["vehicle_stop_verified"] = bool(
        execution.get("stop_verified") is True
        and execution.get("vehicle_stopped") is True
    )
    if not execution.get("ok"):
        record.update(
            status="SAFE_STOP",
            reasons=list(execution.get("reasons") or ["calibration_execution_failed"]),
        )
        return {
            "ok": False,
            "skipped": False,
            "evidence": None,
            "meta": {},
            "validity": None,
            "record": record,
        }
    record["calibration_executed"] = True
    after_channel = _validate_operator_abort_channel(operator_abort)
    record["operator_abort_channel_after_execution"] = after_channel
    if not after_channel["available"]:
        record.update(
            status="SAFE_STOP",
            reasons=[
                after_channel["reason"]
                or "operator_abort_channel_unavailable"
            ],
        )
        return {
            "ok": False,
            "skipped": False,
            "evidence": None,
            "meta": {},
            "validity": None,
            "record": record,
        }
    if after_channel["abort_requested"]:
        record.update(
            status="SAFE_STOP",
            reasons=["calibration_operator_abort_after_execution"],
        )
        return {
            "ok": False,
            "skipped": False,
            "evidence": None,
            "meta": {},
            "validity": None,
            "record": record,
        }

    fresh_evidence, fresh_meta = _fresh_steering_evidence(
        out_dir=out_dir,
        session=session,
        ego=ego,
        bridge=bridge,
        calibration_experiment_ids=[calibration_experiment_id],
        calibration_only=True,
    )
    fresh_validity = None
    if fresh_evidence is not None:
        fresh_validity = evaluate_steering_evidence_validity(
            fresh_evidence,
            mode=EVIDENCE_MODE_LIVE,
            expectation=_entry_expectation(session, ego),
        )
    record["post_calibration"] = {
        "evidence": fresh_meta,
        "validity": None if fresh_validity is None else fresh_validity.to_metadata(),
    }
    required_steer, required_command, demand_info = (
        _calibration_target_steering_demand(
            session=session,
            ego=ego,
            target=demand_target,
            evidence=fresh_evidence,
        )
    )
    record["target_demand"] = demand_info
    calibration_qualification = (
        steering_cal.evaluate_calibration_evidence_qualification(
            fresh_evidence,
            meta=fresh_meta,
            policy=DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
            now_utc=datetime.now(timezone.utc),
            expectation=_entry_expectation(session, ego),
            required_steer_deg=required_steer,
            required_command=required_command,
            validity=fresh_validity,
        )
    )
    record["calibration_qualification"] = calibration_qualification
    record["evidence_qualification_ok"] = bool(
        calibration_qualification.get("ok")
    )
    record["provenance_ok"] = bool(
        calibration_qualification.get("provenance_ok")
    )
    record["target_demand_covered"] = bool(
        calibration_qualification.get("target_demand_covered")
    )
    if (
        fresh_evidence is None
        or fresh_validity is None
        or not getattr(fresh_validity, "live_eligible", False)
    ):
        reasons = (
            ["post_calibration_evidence_not_live_eligible"]
            if fresh_validity is not None
            else [
                "post_calibration_evidence_unavailable:"
                + str(fresh_meta.get("error") or "no evidence")
            ]
        )
        if fresh_validity is not None:
            reasons.extend(
                f"evidence_validity:{reason}"
                for reason in getattr(fresh_validity, "reasons", ())
            )
        record.update(status="SAFE_STOP", reasons=reasons)
        return {
            "ok": False,
            "skipped": False,
            "evidence": None,
            "meta": fresh_meta,
            "validity": fresh_validity,
            "record": record,
        }
    accounting = fresh_meta.get("sample_accounting")
    if not isinstance(accounting, Mapping):
        record.update(
            status="SAFE_STOP",
            reasons=["sample_accounting_missing"],
        )
        return {
            "ok": False,
            "skipped": False,
            "evidence": None,
            "meta": fresh_meta,
            "validity": fresh_validity,
            "record": record,
        }
    adequacy = steering_cal.evaluate_sample_adequacy(
        accounting,
        policy=DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
        require_calibration_high_command=True,
    )
    record["sample_adequacy"] = adequacy
    record["directional_coverage"] = {
        "left_turn_samples": adequacy.get("left_turn_samples"),
        "right_turn_samples": adequacy.get("right_turn_samples"),
        "bidirectional_coverage": adequacy.get("bidirectional_coverage"),
        "bidirectional_claimed": adequacy.get("bidirectional_claimed"),
        "coverage": adequacy.get("directional_coverage"),
    }
    provenance_audit = fresh_meta.get("provenance_audit") or {}
    rejected_calibration = [
        item
        for item in provenance_audit.get("rejected") or ()
        if isinstance(item, Mapping)
        and (
            item.get("request_id") == execution.get("request_id")
            or item.get("experiment_id") == calibration_experiment_id
        )
    ]
    if rejected_calibration:
        adequacy = {
            **adequacy,
            "ok": False,
            "reasons": list(adequacy.get("reasons") or ())
            + ["calibration_experiment_provenance_rejected"],
        }
        record["sample_adequacy"] = adequacy
    record["experiment_group"] = accounting.get("by_experiment_id", {}).get(
        calibration_experiment_id
    )
    strict_reasons = list(calibration_qualification.get("reasons") or ())
    if not adequacy.get("ok") or strict_reasons:
        combined_reasons = list(
            dict.fromkeys(
                list(adequacy.get("reasons") or ())
                + strict_reasons
                + (["sample_adequacy_failed"] if not adequacy.get("ok") and not adequacy.get("reasons") else [])
            )
        )
        record.update(
            status="SAFE_STOP",
            reasons=combined_reasons,
        )
        return {
            "ok": False,
            "skipped": False,
            "evidence": None,
            "meta": fresh_meta,
            "validity": fresh_validity,
            "record": record,
        }
    bidirectional = bool(adequacy.get("bidirectional_coverage"))
    record.update(
        status=(
            "CALIBRATION_COMPLETE_BIDIRECTIONAL_EVIDENCE_VALID"
            if bidirectional
            else "CALIBRATION_COMPLETE_ONE_SIDED_EVIDENCE_VALID"
        ),
        bidirectional_calibration_claimed=bidirectional,
        skipped=False,
        ok=True,
        reasons=[],
    )
    return {
        "ok": True,
        "skipped": False,
        "evidence": fresh_evidence,
        "meta": fresh_meta,
        "validity": fresh_validity,
        "record": record,
    }


def _entry_expectation(session, ego) -> SteeringEvidenceExpectation:
    return SteeringEvidenceExpectation(
        vehicle_id=ego.type_id,
        map_name=session.world.get_map().name,
    )


def _evaluate_entry_feasibility_live(
    *,
    target,
    pose,
    out_dir: Path,
    session,
    ego,
    bridge,
    precomputed_evidence=None,
    precomputed_meta: Mapping[str, Any] | None = None,
    evidence_deadline=None,
    evidence_clock=None,
    include_alignment_replan: bool = True,
    evidence_now_utc=None,
    geometry_evaluation_regardless_of_evidence: bool = False,
) -> tuple[object, dict]:
    if precomputed_evidence is not None:
        evidence = precomputed_evidence
        evidence_meta = dict(precomputed_meta or {})
    else:
        evidence, evidence_meta = _fresh_steering_evidence(
            out_dir=out_dir,
            session=session,
            ego=ego,
            bridge=bridge,
        )
    if evidence_deadline is None and evidence is not None:
        built_deadline = build_evidence_deadline(evidence=evidence)
        if built_deadline.has_deadline:
            evidence_deadline = built_deadline
    if evidence_deadline is not None and evidence_clock is None:
        evidence_clock = lambda: datetime.now(timezone.utc)  # noqa: E731
    if evidence is None:
        # Missing production steering evidence still runs the real-scene Entry
        # planning in explicit PLANNING_ONLY mode; the verdict remains
        # fail-closed (ok=False, execution_ready=False, evidence UNAVAILABLE).
        feasibility = evaluate_entry_start_feasibility(
            target=target,
            pose=pose,
            task_id=TASK_ID,
            require_fresh_evidence=True,
            evidence_unavailable_reason=(
                str(evidence_meta.get("error") or "no fresh telemetry")
            ),
            evidence_deadline=evidence_deadline,
            evidence_clock=evidence_clock,
            include_alignment_replan=bool(include_alignment_replan),
            evidence_now_utc=evidence_now_utc,
            geometry_evaluation_regardless_of_evidence=bool(
                geometry_evaluation_regardless_of_evidence
            ),
        )
        return feasibility, evidence_meta
    feasibility = evaluate_entry_start_feasibility(
        target=target,
        pose=pose,
        task_id=TASK_ID,
        closed_loop_evidence=evidence,
        evidence_expectation=_entry_expectation(session, ego),
        require_fresh_evidence=True,
        evidence_deadline=evidence_deadline,
        evidence_clock=evidence_clock,
        include_alignment_replan=bool(include_alignment_replan),
        evidence_now_utc=evidence_now_utc,
        geometry_evaluation_regardless_of_evidence=bool(
            geometry_evaluation_regardless_of_evidence
        ),
    )
    return feasibility, evidence_meta


def reaudit_entry_after_alignment(
    *,
    session,
    ego,
    target,
    out_dir: Path,
    bridge,
    alignment_final_state: Mapping[str, Any] | None = None,
) -> dict:
    """Re-evaluate Entry at the measured post-Alignment pose.

    Called by the live pipeline *after* Alignment returns, before Entry is
    allowed to start.  The verdict is derived from the real ego transform and
    the same fresh closed-loop evidence the production Entry stage consumes;
    the Alignment result's recorded final pose is only used as a consistency
    gate (0.15 m / 2.0 deg, identical to the Entry stage's own gate).  An
    unreadable pose, a mismatch, missing telemetry or a non-ready route all
    fail closed.
    """

    state = _state(session, ego)
    pose = (state["x"], state["y"], state["yaw_rad"])
    result: dict = {
        "schema": "vln.carla.post_alignment_entry_audit.v1",
        "pose": {
            "x": state["x"],
            "y": state["y"],
            "yaw_deg": state["yaw_deg"],
            "yaw_rad": state["yaw_rad"],
            "speed": state["speed"],
            "frame": state["frame"],
        },
        "alignment_final_state": (
            dict(alignment_final_state) if alignment_final_state else None
        ),
        "pose_gate": None,
        "entry_feasibility": None,
        "evidence": None,
        "ok": False,
        "status": "SAFE_STOP",
        "reasons": [],
    }
    if alignment_final_state:
        try:
            expected_x = float(alignment_final_state["x"])
            expected_y = float(alignment_final_state["y"])
            if alignment_final_state.get("yaw_rad") is not None:
                expected_yaw = float(alignment_final_state["yaw_rad"])
            else:
                expected_yaw = math.radians(float(alignment_final_state["yaw"]))
        except (KeyError, TypeError, ValueError) as error:
            result["status"] = "ALIGNMENT_POSE_UNAVAILABLE"
            result["reasons"] = [
                f"alignment_final_state_unreadable:{type(error).__name__}:{error}"
            ]
            return result
        distance = math.hypot(state["x"] - expected_x, state["y"] - expected_y)
        heading_error = abs(
            math.degrees(wrap_angle(state["yaw_rad"] - expected_yaw))
        )
        gate_reasons = []
        if distance > 0.15:
            gate_reasons.append(f"alignment_pose_distance={distance:.3f}")
        if heading_error > 2.0:
            gate_reasons.append(
                f"alignment_pose_heading={heading_error:.3f}"
            )
        if state["speed"] >= ENTRY_POSE_STOP_SPEED_MPS:
            gate_reasons.append(f"alignment_pose_speed={state['speed']:.3f}")
        result["pose_gate"] = {
            "ok": not gate_reasons,
            "distance_m": round(distance, 4),
            "heading_error_deg": round(heading_error, 4),
            "speed_mps": state["speed"],
            "reasons": gate_reasons,
        }
        if gate_reasons:
            result["status"] = "ALIGNMENT_POSE_MISMATCH"
            result["reasons"] = gate_reasons
            return result
    else:
        result["pose_gate"] = {
            "ok": False,
            "reasons": ["alignment_final_state_unavailable"],
        }
        result["status"] = "ALIGNMENT_POSE_UNAVAILABLE"
        result["reasons"] = ["alignment_final_state_unavailable"]
        return result

    feasibility, evidence_meta = _evaluate_entry_feasibility_live(
        target=target,
        pose=pose,
        out_dir=out_dir,
        session=session,
        ego=ego,
        bridge=bridge,
    )
    result["entry_feasibility"] = feasibility.to_metadata()
    result["evidence"] = evidence_meta
    result["ok"] = bool(getattr(feasibility, "ok", False))
    result["reasons"] = list(getattr(feasibility, "reasons", ()) or ())
    if result["ok"]:
        result["status"] = "ENTRY_FEASIBLE"
    elif evidence_meta.get("source") == "unavailable":
        result["status"] = "PENDING_EVIDENCE"
    else:
        result["status"] = "SAFE_STOP"
    return result


#: Mirrors the production Entry stage's alignment-pose speed gate.
ENTRY_POSE_STOP_SPEED_MPS = 0.05


def _relocated_alignment_target(target, pose: Sequence[float], *, path_points=()):
    """Alignment target at a searched staging pose (same target identity).

    The allowed region is extended to cover the measured reposition path (the
    reverse S-curve briefly goes north of the staging pose) and the staging
    pose itself. It is never extended south into the bay: the original south
    boundary and all bay/obstacle checks are kept.
    """

    from dataclasses import replace

    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    xs = [x]
    ys = [y]
    for point in path_points or ():
        xs.append(float(point[0]))
        ys.append(float(point[1]))
    return replace(
        target,
        reference_xy=(x, y),
        reference_heading_rad=yaw,
        approach_terminal_xy=(x, y),
        region_x_min=min(float(target.region_x_min), min(xs) - 0.75),
        region_x_max=max(float(target.region_x_max), max(xs) + 0.75),
        region_y_min=float(target.region_y_min),
        region_y_max=max(float(target.region_y_max), max(ys) + 0.75),
        source=(
            target.source
            + " | relocated to the scene-derived Entry staging pose "
            "(identity, tolerances and bay boundary unchanged; region "
            "extended over the measured reposition path only)"
        ),
    )


def _reposition_preflight(*, session, ego, target, phase) -> dict:
    points = list(phase.points)
    cumulative = list(cumulative_lengths(points))
    details: dict = {}
    blocked, min_hit, ground = nav01b.safety_check(
        session,
        ego,
        points,
        cumulative,
        0.0,
        floor_probe_z=nav01e.FLOOR_PROBE_Z,
        ray_z_offset=nav01e.SAFETY_RAY_Z_OFFSET,
        reverse=phase.reverse,
        stop_distance_m=nav01e.PARKING_STOP_DISTANCE_M,
        min_probe_distance_m=7.0,
        details_out=details,
    )
    clearance = path_clearance(
        points,
        target.footprint,
        target.obstacle_points,
        sample_step_m=0.10,
    )
    min_boundary = None
    for index, (x, y) in enumerate(points):
        # The footprint yaw must follow the path, not the phase's first pose:
        # on a curved phase the start yaw exaggerates the painted-boundary
        # clearance (run-03 acquisition phase 4: 0.083 m measured with the
        # start yaw vs the planner's tangent-based >=0.10 m).
        if index < len(points) - 1:
            tangent = math.atan2(
                points[index + 1][1] - y, points[index + 1][0] - x
            )
        else:
            tangent = math.atan2(
                y - points[index - 1][1], x - points[index - 1][0]
            )
        yaw = (
            wrap_angle(tangent + math.pi) if phase.reverse else tangent
        )
        measured = footprint_polygon_clearance(
            x, y, yaw, target.footprint, target.bay_polygon
        )
        value = measured.get("min_clearance_m")
        if value is not None and (
            min_boundary is None or float(value) < min_boundary
        ):
            min_boundary = float(value)
    reasons: list[str] = []
    if blocked:
        reasons.append("safety_ray_or_floor_blocked")
    obstacle = clearance.get("min_clearance_m")
    if obstacle is None:
        reasons.append("obstacle_clearance_not_measured")
    elif float(obstacle) < target.tolerances.obstacle_clearance_m - 1e-9:
        reasons.append(
            f"obstacle_clearance:{obstacle}<{target.tolerances.obstacle_clearance_m}"
        )
    if min_boundary is not None and (
        min_boundary < target.tolerances.boundary_clearance_m - 1e-9
    ):
        reasons.append(
            f"boundary_clearance:{min_boundary}<"
            f"{target.tolerances.boundary_clearance_m}"
        )
    return {
        "ok": not reasons,
        "reasons": reasons,
        "blocked": bool(blocked),
        "min_hit_m": None if min_hit is None else round(min_hit, 4),
        "ground_z": ground,
        "details": details,
        "phase": phase.to_metadata(),
        "obstacle_clearance": clearance,
        "min_boundary_clearance_m": min_boundary,
    }


def _json_safe_state_record(value: Any) -> Any:
    """Convert non-finite floats into traceable strings for JSON evidence.

    NaN/Inf are preserved as ``"nan"``/``"inf"``/``"-inf"`` strings instead of
    being hidden or replaced with a valid-looking zero.
    """

    if isinstance(value, float) and not math.isfinite(value):
        return repr(value)
    if isinstance(value, Mapping):
        return {
            str(key): _json_safe_state_record(item)
            for key, item in value.items()
        }
    if isinstance(value, (list, tuple)):
        return [_json_safe_state_record(item) for item in value]
    return value


def _finite_pose_state(state: Any) -> dict | None:
    if not isinstance(state, Mapping):
        return None
    try:
        x = float(state.get("x"))
        y = float(state.get("y"))
    except (TypeError, ValueError):
        return None
    if not (math.isfinite(x) and math.isfinite(y)):
        return None
    yaw = state.get("yaw_rad")
    try:
        yaw_value = None if yaw is None else float(yaw)
    except (TypeError, ValueError):
        yaw_value = None
    if yaw_value is not None and not math.isfinite(yaw_value):
        yaw_value = None
    speed = state.get("speed")
    try:
        speed_value = None if speed is None else float(speed)
    except (TypeError, ValueError):
        speed_value = None
    if speed_value is not None and not math.isfinite(speed_value):
        speed_value = None
    return {"x": x, "y": y, "yaw_rad": yaw_value, "speed": speed_value}


def _attach_phase_transition_telemetry(
    phase_record: dict,
    vehicle: Any,
    previous_post: Mapping[str, Any] | None,
    goal_pose: Sequence[float],
) -> dict | None:
    """Derive phase/transition errors from the recorded transaction states.

    Only values present in the real transaction states are computed. Missing
    measurements remain None; nothing is interpolated or fabricated.
    """

    vehicle = vehicle if isinstance(vehicle, Mapping) else {}
    pre = _finite_pose_state(vehicle.get("pre_state"))
    post = _finite_pose_state(vehicle.get("post_state"))
    displacement = None
    heading_change = None
    if pre is not None and post is not None:
        displacement = math.hypot(
            post["x"] - pre["x"], post["y"] - pre["y"]
        )
        if pre["yaw_rad"] is not None and post["yaw_rad"] is not None:
            heading_change = math.degrees(
                wrap_angle(post["yaw_rad"] - pre["yaw_rad"])
            )
    drift_m = None
    drift_heading = None
    if (
        previous_post is not None
        and pre is not None
        and isinstance(previous_post, Mapping)
        and previous_post.get("x") is not None
        and previous_post.get("y") is not None
    ):
        try:
            drift_m = math.hypot(
                pre["x"] - float(previous_post["x"]),
                pre["y"] - float(previous_post["y"]),
            )
            if (
                pre["yaw_rad"] is not None
                and previous_post.get("yaw_rad") is not None
            ):
                drift_heading = math.degrees(
                    wrap_angle(
                        pre["yaw_rad"] - float(previous_post["yaw_rad"])
                    )
                )
        except (TypeError, ValueError):
            drift_m = None
            drift_heading = None
    cumulative_position = None
    cumulative_heading = None
    if post is not None and goal_pose is not None and len(goal_pose) >= 3:
        try:
            gx, gy, gyaw = (float(goal_pose[0]), float(goal_pose[1]), float(goal_pose[2]))
            cumulative_position = math.hypot(post["x"] - gx, post["y"] - gy)
            if post["yaw_rad"] is not None:
                cumulative_heading = abs(
                    math.degrees(wrap_angle(post["yaw_rad"] - gyaw))
                )
        except (TypeError, ValueError):
            cumulative_position = None
            cumulative_heading = None
    phase_record.update(
        {
            "phase_displacement_m": (
                None if displacement is None else round(displacement, 4)
            ),
            "phase_heading_change_deg": (
                None if heading_change is None else round(heading_change, 4)
            ),
            "phase_to_phase_drift_m": (
                None if drift_m is None else round(drift_m, 4)
            ),
            "phase_to_phase_drift_heading_deg": (
                None
                if drift_heading is None
                else round(drift_heading, 4)
            ),
            "cumulative_goal_position_error_m": (
                None
                if cumulative_position is None
                else round(cumulative_position, 4)
            ),
            "cumulative_goal_heading_error_deg": (
                None
                if cumulative_heading is None
                else round(cumulative_heading, 4)
            ),
        }
    )
    return post if post is not None else previous_post


def _execution_travelled_m(execution: Mapping[str, Any]) -> float | None:
    """Return validated actual travelled distance, or None to fail closed."""

    raw = execution.get("travelled_m")
    if type(raw) not in (int, float):
        return None
    value = float(raw)
    if not math.isfinite(value) or value < 0.0:
        return None
    return value


def execute_reposition_plan(
    *,
    session,
    ego,
    target,
    plan,
    host_client,
    bridge,
    out_dir: Path,
    request_prefix: str,
    session_id: str,
    task_id: str,
    parking_context: Mapping[str, Any],
    collision_events: list[dict] | None = None,
    replan: Callable[[tuple[float, float, float], float | None, tuple[float, float, float]], Mapping[str, Any]]
    | None = None,
    max_replans: int = 0,
    total_budget_m: float | None = None,
    terminal_position_tolerance_m: float | None = None,
    terminal_heading_tolerance_deg: float | None = None,
    phase_label: str = "path_acquisition",
    operator_abort=None,
) -> dict:
    """Execute one already-planned multi-segment reposition via Agent-Kernel.

    This is the reused production executor behind:
    * the Alignment-stage wide-reposition recovery, and
    * the pre-Approach *path acquisition* leg (CAP-18.03-08-07).

    Every phase is independently authorized with ``parking.move`` and the
    single-use bridge permit; context revisions are read from each Kernel
    response and the module-level ``CONTEXT_REVISION`` is kept in sync for the
    next stage.  Nothing is driven without an accepted Kernel response.

    When a phase stops *safely* on a recoverable tracking failure (endpoint
    hand-off miss or ``route_deviation``), and a ``replan`` callback is supplied,
    the executor re-reads the real ego pose, asks the callback for a new plan
    from that pose under the remaining cumulative budget, re-runs the full
    preflight on the new phases and continues through the normal Kernel
    authorization path.  Collisions, footprint/obstacle/boundary violations,
    control errors, stale telemetry, budget exhaustion and infeasible replans
    all fail closed.  Without a ``replan`` callback the recoverable failure is
    returned with ``recoverable=True`` so the caller may replan itself.
    """

    global CONTEXT_REVISION

    if plan is None or not getattr(plan, "ok", False) or plan.selected is None:
        return {
            "ok": False,
            "reason": "no_executable_reposition_plan",
            "failure_class": "no_plan",
            "phases": [],
            "attempts": [],
            "recoveries": [],
            "total_moved_m": 0.0,
            "state": _state(session, ego),
            "trace_poses": [],
        }
    collision_events = collision_events if collision_events is not None else []
    record: dict = {
        "schema": "vln.carla.path_acquisition.v1",
        "ok": False,
        "reason": None,
        "failure_class": None,
        "maneuver": plan.selected.maneuver.to_metadata(),
        "phases": [],
        "preflights": [],
        "attempts": [],
        "recoveries": [],
        "replan_count": 0,
        "max_replans": int(max_replans),
        "total_budget_m": total_budget_m,
        "terminal_position_tolerance_m": terminal_position_tolerance_m,
        "terminal_heading_tolerance_deg": terminal_heading_tolerance_deg,
        "total_moved_m": 0.0,
    }
    total_moved = 0.0
    trace_poses: list[tuple[float, float, float]] = []

    def _remaining_budget() -> float | None:
        if total_budget_m is None:
            return None
        return round(float(total_budget_m) - total_moved, 4)

    def _trace_metadata() -> list[list[float]]:
        return [
            [round(x, 4), round(y, 4), round(yaw, 6)]
            for x, y, yaw in trace_poses
        ]

    def _failure(
        reason: str,
        *,
        failure_class: str,
        active_phases,
        state: dict | None = None,
        recoverable: bool = False,
        pending_evidence: bool = False,
        unresolved: bool = False,
    ) -> dict:
        unresolved = bool(unresolved or failure_class == "execution_unresolved")
        record["reason"] = reason
        record["failure_class"] = failure_class
        record["unresolved"] = unresolved
        record["total_moved_m"] = round(total_moved, 4)
        return {
            "ok": False,
            "recoverable": bool(recoverable),
            "pending_evidence": bool(pending_evidence),
            "unresolved": unresolved,
            "failure_class": failure_class,
            "reason": reason,
            "record": record,
            "phases": [item.to_metadata() for item in active_phases],
            "attempts": record["attempts"],
            "recoveries": record["recoveries"],
            "replan_count": record["replan_count"],
            "goal_pose": [
                round(float(goal_pose[0]), 6),
                round(float(goal_pose[1]), 6),
                round(float(goal_pose[2]), 6),
            ],
            "total_moved_m": round(total_moved, 4),
            "remaining_budget_m": _remaining_budget(),
            "state": state if state is not None else _state(session, ego),
            "trace_poses": _trace_metadata(),
        }

    def _handle(permit):
        context = permit.context
        result = _drive_reposition_phase(
            session=session,
            ego=ego,
            target=target,
            phase=context["phase"],
            baseline_collisions=context["baseline_collisions"],
            collision_events=context["collision_events"],
            attempt_index=context["attempt_index"],
            terminal_heading_rad=context.get("terminal_heading_rad"),
            terminal_position_tolerance_m=context.get(
                "terminal_position_tolerance_m"
            ),
            terminal_heading_tolerance_deg=context.get(
                "terminal_heading_tolerance_deg"
            ),
            operator_abort=operator_abort,
            telemetry_context=_permit_transaction_provenance(
                permit,
                run_id=out_dir.name,
                stage="path_acquisition",
                session_id=session_id,
            ),
        )
        return steering_telemetry.record_configuration(
            result,
            session=session,
            ego=ego,
            carla_module=carla,
            fixed_dt=FIXED_DT,
            controller_parameters=REPOSITION_CONTROLLER_PARAMETERS,
            run_id=out_dir.name,
            experiment=None,
        )

    def _preflight_all(active_phases) -> list[dict]:
        return [
            _reposition_preflight(
                session=session, ego=ego, target=target, phase=phase
            )
            for phase in active_phases
        ]

    current_plan = plan
    goal_pose = tuple(current_plan.selected.maneuver.goal_pose)
    phases = build_reposition_phases(current_plan.selected.maneuver)
    preflights = _preflight_all(phases)
    record["phases"] = [phase.to_metadata() for phase in phases]
    record["preflights"] = preflights
    if not all(item["ok"] for item in preflights):
        return _failure(
            "path_acquisition_preflight_failed",
            failure_class="preflight",
            active_phases=phases,
        )

    attempt_index = 0
    last_phase_post_state: dict | None = None
    try:
        bridge.set_handler(_handle)
    except KernelBridgeError as error:
        return _failure(
            f"path_acquisition_execution_unresolved:set_handler:{error}",
            failure_class="execution_unresolved",
            active_phases=phases,
            unresolved=True,
        )
    while True:
        restart_with_new_plan = False
        for phase in phases:
            if operator_abort is not None and _operator_abort_requested(
                operator_abort
            ):
                return _failure(
                    "operator_abort",
                    failure_class="safety_stop",
                    active_phases=phases,
                )
            pre_phase = _state(session, ego)
            attempt_index += 1
            intent = AgentIntent(
                intent_id=(
                    f"{request_prefix}-p{phase.phase_index:02d}-{pre_phase['frame']}"
                ),
                target=Target(
                    x=phase.end_pose[0],
                    y=phase.end_pose[1],
                    heading=phase.end_pose[2],
                ),
            )
            request_id = (
                f"{request_prefix}-p{phase.phase_index:02d}-req-{pre_phase['frame']}"
            )
            request = build_stage_motion_request(
                intent,
                host_client=host_client,
                request_id=request_id,
                session_id=session_id,
                expected_context_revision=CONTEXT_REVISION,
                domain={
                    "parking_session_id": session_id or task_id,
                    "parking": dict(parking_context),
                    "skill_execution_id": request_id,
                    "phase": phase_label,
                    "direction": phase.direction,
                    "phase_index": phase.phase_index,
                    "bay_id": target.bay_id,
                    "slot_node_id": target.slot_node_id,
                },
            )
            try:
                bridge.register_permit(
                    request_id=request_id,
                    intent_id=intent.intent_id,
                    target=intent.target.to_object(),
                    payload=intent.to_payload(),
                    context={
                        "phase": phase,
                        "attempt_index": attempt_index,
                        "baseline_collisions": len(collision_events),
                        "collision_events": collision_events,
                        "pre_state": pre_phase,
                        "operator_abort": operator_abort,
                        "terminal_position_tolerance_m": (
                            terminal_position_tolerance_m
                            if phase.phase_index == phases[-1].phase_index
                            else None
                        ),
                        "terminal_heading_tolerance_deg": (
                            terminal_heading_tolerance_deg
                            if phase.phase_index == phases[-1].phase_index
                            else None
                        ),
                        "terminal_heading_rad": (
                            float(target.reference_heading_rad)
                            if phase.phase_index == phases[-1].phase_index
                            else (
                                float(phase.end_pose[2])
                                if phase.direction == "FORWARD"
                                else None
                            )
                        ),
                    },
                )
            except KernelBridgeError as error:
                unresolved = "unresolved" in str(error)
                return _failure(
                    f"path_acquisition_permit_refused:{error}",
                    failure_class=(
                        "execution_unresolved" if unresolved else "permit"
                    ),
                    active_phases=phases,
                    unresolved=unresolved,
                )
            started = time.monotonic()
            try:
                response = host_client.send(request)
            except Exception as error:  # noqa: BLE001
                bridge.revoke_permit(request_id)
                transport_error = f"{type(error).__name__}:{error}"
                _note_bridge_host_response(
                    bridge,
                    request_id,
                    ok=False,
                    error=f"kernel_transport:{transport_error}",
                )
                execution_state = _bridge_execution_state(bridge, request_id)
                if isinstance(execution_state, Mapping) and execution_state.get(
                    "unresolved"
                ):
                    record["last_execution_state"] = execution_state
                    return _failure(
                        "path_acquisition_execution_unresolved:"
                        f"kernel_transport:{transport_error}",
                        failure_class="execution_unresolved",
                        active_phases=phases,
                        unresolved=True,
                    )
                return _failure(
                    f"path_acquisition_kernel_transport:"
                    f"{transport_error}",
                    failure_class="kernel_transport",
                    active_phases=phases,
                )
            if response.context_revision is not None:
                CONTEXT_REVISION = response.context_revision
            response_ok = bool(getattr(response, "ok", True))
            response_error = None
            if not response_ok:
                error_object = getattr(response, "error", None)
                response_error = (
                    json.dumps(
                        error_object,
                        ensure_ascii=False,
                        sort_keys=True,
                        default=str,
                    )
                    if isinstance(error_object, Mapping)
                    else str(error_object or "host_error_response")
                )
            _note_bridge_host_response(
                bridge,
                request_id,
                ok=response_ok,
                error=response_error,
            )
            execution_state = _bridge_execution_state(bridge, request_id)
            if isinstance(execution_state, Mapping) and execution_state.get(
                "unresolved"
            ):
                record["last_execution_state"] = execution_state
                record["attempts"].append(
                    {
                        "phase_index": phase.phase_index,
                        "direction": phase.direction,
                        "request_id": request_id,
                        "intent_id": intent.intent_id,
                        "kernel_error": "execution_unresolved",
                        "execution_status": getattr(
                            response, "execution_status", None
                        ),
                        "output": None,
                        "transaction": bridge.get_transaction(request_id),
                        "wall_seconds": round(time.monotonic() - started, 3),
                        "phase_success": False,
                        "execution_unresolved": True,
                        "execution_state": execution_state,
                    }
                )
                return _failure(
                    "path_acquisition_execution_unresolved:"
                    + str(
                        execution_state.get("host_failure")
                        or execution_state.get("classification")
                        or "handler_active"
                    ),
                    failure_class="execution_unresolved",
                    active_phases=phases,
                    unresolved=True,
                )
            transaction = bridge.get_transaction(request_id)
            error, output = nav01e._validate_kernel_correlation(
                response, request, intent, transaction
            )
            execution = (
                transaction.get("vehicle")
                if isinstance(transaction, dict)
                else None
            )
            phase_record = {
                "phase_index": phase.phase_index,
                "direction": phase.direction,
                "request_id": request_id,
                "intent_id": intent.intent_id,
                "kernel_error": error,
                "execution_status": response.execution_status,
                "output": output,
                "transaction": transaction,
                "wall_seconds": round(time.monotonic() - started, 3),
                "phase_success": bool(
                    isinstance(execution, dict)
                    and execution.get("phase_success")
                ),
            }
            record["attempts"].append(phase_record)

            execution_data = execution if isinstance(execution, dict) else {}
            last_phase_post_state = _attach_phase_transition_telemetry(
                phase_record,
                execution_data,
                last_phase_post_state,
                goal_pose,
            )
            collision_count = int(execution_data.get("collision_count") or 0)
            stop_reason = str(execution_data.get("stop_reason"))
            recoverable_execution = bool(
                execution_data.get("recoverable")
                and not execution_data.get("phase_success")
                and collision_count == 0
                and execution_data.get("stopped")
            )
            if not recoverable_execution and isinstance(execution_data, dict):
                # Older handlers only carry the stop reason; preserve the same
                # recoverable classification for them.
                recoverable_execution = bool(
                    not execution_data.get("phase_success")
                    and execution_data.get("stopped")
                    and collision_count == 0
                    and (
                        (
                            not execution_data.get("safety_stop")
                            and stop_reason
                            in ("phase_endpoint", "distance_limit", "heading_aligned")
                        )
                        or stop_reason == "route_deviation"
                    )
                )

            if recoverable_execution:
                moved = _execution_travelled_m(execution_data)
                post = _state(session, ego)
                if moved is None:
                    if post["speed"] >= target.tolerances.stop_speed_mps:
                        try:
                            session.brake_to_stop(ego, max_ticks=100)
                        except Exception:  # noqa: BLE001 - already fail-closed
                            pass
                        post = _state(session, ego)
                    return _failure(
                        "path_acquisition_travelled_distance_unavailable",
                        failure_class="budget_unverifiable",
                        active_phases=phases,
                        state=post,
                    )
                total_moved += moved
                if post["speed"] >= target.tolerances.stop_speed_mps:
                    try:
                        session.brake_to_stop(ego, max_ticks=100)
                    except Exception:  # noqa: BLE001 - already fail-closed
                        pass
                    post = _state(session, ego)
                stopped = post["speed"] < target.tolerances.stop_speed_mps
                recovery = {
                    "phase_index": phase.phase_index,
                    "direction": phase.direction,
                    "stop_reason": stop_reason,
                    "failure_class": "tracking_recoverable",
                    "pose": {
                        "x": post["x"],
                        "y": post["y"],
                        "yaw_rad": post["yaw_rad"],
                    },
                    "frame": post["frame"],
                    "stopped": stopped,
                    "travelled_m": round(moved, 4),
                    "remaining_budget_m": _remaining_budget(),
                }
                record["recoveries"].append(recovery)
                if not stopped:
                    return _failure(
                        "path_acquisition_recovery_not_stopped",
                        failure_class="vehicle_not_stopped",
                        active_phases=phases,
                        state=post,
                    )
                if replan is None:
                    return _failure(
                        "path_acquisition_phase_endpoint_miss:"
                        + stop_reason
                        if stop_reason != "route_deviation"
                        else "path_acquisition_route_deviation:" + stop_reason,
                        failure_class="tracking_recoverable",
                        active_phases=phases,
                        state=post,
                        recoverable=True,
                    )
                if record["replan_count"] >= max_replans:
                    return _failure(
                        "path_acquisition_recovery_round_limit:"
                        + str(max_replans),
                        failure_class="recovery_round_limit",
                        active_phases=phases,
                        state=post,
                    )
                if total_budget_m is None:
                    return _failure(
                        "path_acquisition_recovery_budget_unavailable",
                        failure_class="budget_unverifiable",
                        active_phases=phases,
                        state=post,
                    )
                remaining_budget = _remaining_budget()
                if remaining_budget is None:
                    return _failure(
                        "path_acquisition_recovery_budget_unavailable",
                        failure_class="budget_unverifiable",
                        active_phases=phases,
                        state=post,
                    )
                if remaining_budget <= 0.05:
                    return _failure(
                        "path_acquisition_recovery_budget_exhausted:"
                        f"{remaining_budget:.3f}m",
                        failure_class="budget_exhausted",
                        active_phases=phases,
                        state=post,
                    )
                fresh_pose = (post["x"], post["y"], post["yaw_rad"])
                decision = replan(fresh_pose, remaining_budget, goal_pose)
                decision_map = (
                    dict(decision) if isinstance(decision, Mapping) else {}
                )
                if not decision_map.get("ok"):
                    failure_class = str(
                        decision_map.get("failure_class")
                        or "replan_infeasible"
                    )
                    recovery["replan_decision"] = {
                        key: value
                        for key, value in decision_map.items()
                        if key not in ("plan", "evidence")
                    }
                    return _failure(
                        str(
                            decision_map.get("reason")
                            or "path_acquisition_replan_infeasible"
                        ),
                        failure_class=failure_class,
                        active_phases=phases,
                        state=post,
                        pending_evidence=failure_class == "pending_evidence",
                    )
                new_plan = decision.get("plan")
                recovery["replan_decision"] = {
                    key: value
                    for key, value in dict(decision).items()
                    if key not in ("plan", "evidence")
                }
                if (
                    new_plan is None
                    or not getattr(new_plan, "ok", False)
                    or new_plan.selected is None
                ):
                    return _failure(
                        "path_acquisition_replan_invalid_plan",
                        failure_class="replan_infeasible",
                        active_phases=phases,
                        state=post,
                    )
                new_maneuver = new_plan.selected.maneuver
                start_error = math.hypot(
                    float(new_maneuver.start_pose[0]) - fresh_pose[0],
                    float(new_maneuver.start_pose[1]) - fresh_pose[1],
                )
                if start_error > 1e-3:
                    # A plan that does not start at the measured pose would
                    # silently reuse an already-invalidated endpoint.
                    return _failure(
                        "path_acquisition_replan_stale_start:"
                        f"{start_error:.4f}m",
                        failure_class="replan_pose_mismatch",
                        active_phases=phases,
                        state=post,
                    )
                if remaining_budget is None:
                    return _failure(
                        "path_acquisition_replan_budget_unavailable",
                        failure_class="budget_unverifiable",
                        active_phases=phases,
                        state=post,
                    )
                planned_joint = getattr(
                    new_plan.selected, "total_budget_m", None
                )
                if planned_joint is not None:
                    if (
                        type(planned_joint) not in (int, float)
                        or not math.isfinite(float(planned_joint))
                        or float(planned_joint) < 0.0
                    ):
                        return _failure(
                            "path_acquisition_replan_budget_unverifiable",
                            failure_class="budget_unverifiable",
                            active_phases=phases,
                            state=post,
                        )
                    if float(planned_joint) > float(remaining_budget) + 1e-9:
                        return _failure(
                            "path_acquisition_replan_budget_exhausted:"
                            f"joint={float(planned_joint):.3f}m>"
                            f"{float(remaining_budget):.3f}m",
                            failure_class="budget_exhausted",
                            active_phases=phases,
                            state=post,
                        )
                if (
                    float(new_maneuver.path_length_m)
                    > float(remaining_budget) + 1e-9
                ):
                    return _failure(
                        "path_acquisition_replan_budget_exhausted:"
                        f"{new_maneuver.path_length_m:.3f}m>"
                        f"{remaining_budget:.3f}m",
                        failure_class="budget_exhausted",
                        active_phases=phases,
                        state=post,
                    )
                new_phases = build_reposition_phases(new_maneuver)
                new_preflights = _preflight_all(new_phases)
                recovery["replanned_phases"] = [
                    item.to_metadata() for item in new_phases
                ]
                recovery["replanned_preflights"] = new_preflights
                record["replan_count"] += 1
                record["phases"].extend(
                    item.to_metadata() for item in new_phases
                )
                record["preflights"].extend(new_preflights)
                if not new_phases or not all(
                    item["ok"] for item in new_preflights
                ):
                    return _failure(
                        "path_acquisition_replan_preflight_failed",
                        failure_class="replan_preflight",
                        active_phases=phases,
                        state=post,
                    )
                phases = new_phases
                current_plan = new_plan
                goal_pose = tuple(new_maneuver.goal_pose)
                recovery["replanned_goal_pose"] = {
                    "x": round(float(goal_pose[0]), 6),
                    "y": round(float(goal_pose[1]), 6),
                    "yaw_rad": round(float(goal_pose[2]), 6),
                }
                record["maneuver"] = new_maneuver.to_metadata()
                restart_with_new_plan = True
                break

            if error is not None:
                return _failure(
                    f"path_acquisition_kernel:{error}",
                    failure_class="kernel",
                    active_phases=phases,
                )
            execution = execution_data
            if execution.get("safety_stop") or collision_count > 0:
                return _failure(
                    "path_acquisition_safety_stop:" + stop_reason,
                    failure_class="safety_stop",
                    active_phases=phases,
                )
            moved = _execution_travelled_m(execution)
            if moved is None:
                return _failure(
                    "path_acquisition_travelled_distance_unavailable",
                    failure_class="budget_unverifiable",
                    active_phases=phases,
                    state=_state(session, ego),
                )
            total_moved += moved
            for item in execution.get("records") or []:
                trace_poses.append(_execution_record_trace_pose(item))
            post = _state(session, ego)
            trace_poses.append((post["x"], post["y"], post["yaw_rad"]))
            if not phase_record["phase_success"]:
                return _failure(
                    "path_acquisition_phase_not_successful:" + stop_reason,
                    failure_class="phase_not_successful",
                    active_phases=phases,
                    state=post,
                    recoverable=bool(
                        execution.get("recoverable", False)
                    ),
                )
            if (
                total_budget_m is not None
                and total_moved > float(total_budget_m) + 1e-9
            ):
                return _failure(
                    "path_acquisition_budget_exceeded:"
                    f"{total_moved:.3f}m>{float(total_budget_m):.3f}m",
                    failure_class="budget_exhausted",
                    active_phases=phases,
                    state=post,
                )
        if restart_with_new_plan:
            continue
        break
    # The next production stage installs its own handler before submitting its
    # permits; leaving this one installed keeps the bridge callable.

    state = _state(session, ego)
    endpoint = goal_pose
    position_error = math.hypot(state["x"] - endpoint[0], state["y"] - endpoint[1])
    heading_error = abs(
        math.degrees(wrap_angle(state["yaw_rad"] - endpoint[2]))
    )
    stopped = state["speed"] < target.tolerances.stop_speed_mps
    record["total_moved_m"] = round(total_moved, 4)
    record["remaining_budget_m"] = _remaining_budget()
    record["endpoint"] = {
        "position_error_m": round(position_error, 4),
        "heading_error_deg": round(heading_error, 4),
    }
    endpoint_position_tol = (
        terminal_position_tolerance_m
        if terminal_position_tolerance_m is not None
        else 0.25
    )
    endpoint_heading_tol = (
        terminal_heading_tolerance_deg
        if terminal_heading_tolerance_deg is not None
        else 3.0
    )
    record["endpoint_tolerances"] = {
        "position_m": endpoint_position_tol,
        "heading_deg": endpoint_heading_tol,
    }
    record["ok"] = bool(
        stopped
        and position_error <= endpoint_position_tol + 1e-9
        and heading_error <= endpoint_heading_tol + 1e-9
    )
    if not record["ok"]:
        record["reason"] = (
            "path_acquisition_endpoint_not_reached:"
            f"position={position_error:.3f}m,heading={heading_error:.3f}deg,"
            f"stopped={stopped}"
        )
        record["failure_class"] = "endpoint_not_reached"
    return {
        "ok": record["ok"],
        "reason": record["reason"],
        "failure_class": record["failure_class"],
        "record": record,
        "phases": [item.to_metadata() for item in phases],
        "attempts": record["attempts"],
        "recoveries": record["recoveries"],
        "replan_count": record["replan_count"],
        "goal_pose": [
            round(float(goal_pose[0]), 6),
            round(float(goal_pose[1]), 6),
            round(float(goal_pose[2]), 6),
        ],
        "total_moved_m": round(total_moved, 4),
        "remaining_budget_m": _remaining_budget(),
        "state": state,
        "trace_poses": _trace_metadata(),
    }


def _drive_reposition_phase(
    *,
    session,
    ego,
    target,
    phase,
    baseline_collisions: int,
    collision_events: list[dict],
    attempt_index: int,
    terminal_heading_rad: float | None = None,
    terminal_position_tolerance_m: float | None = None,
    terminal_heading_tolerance_deg: float | None = None,
    telemetry_context: Mapping[str, Any] | None = None,
    max_wall_s: float | None = None,
    operator_abort=None,
) -> dict:
    pre = _state(session, ego)
    last_position = (pre["x"], pre["y"])
    started_utc = datetime.now(timezone.utc).isoformat()
    wall_limit_s = (
        REPOSITION_WALL_CLOCK_LIMIT_S
        if max_wall_s is None
        else float(max_wall_s)
    )
    if wall_limit_s <= 0.0:
        raise ValueError("max_wall_s must be positive")
    points = list(phase.points)
    cumulative = list(cumulative_lengths(points))
    control_length = float(cumulative[-1]) if cumulative else phase.length_m
    # The terminal heading servo is bounded so most of the phase still tracks
    # the planned path with the production Pure Pursuit law.
    terminal_distance = 0.0
    if terminal_heading_rad is not None:
        terminal_distance = min(
            TERMINAL_HEADING_SERVO_M,
            max(0.0, control_length - 0.15),
        )

    def _terminal_joint_satisfied(pose) -> bool:
        # A terminal phase is complete only when the production Approach
        # position and heading tolerances are both satisfied. Position alone
        # is not a hand-off success (run-06: 0.079 m and 2.369 deg).
        if (
            terminal_heading_rad is None
            or terminal_heading_tolerance_deg is None
        ):
            return True
        position_error = math.hypot(
            float(pose["x"]) - phase.end_pose[0],
            float(pose["y"]) - phase.end_pose[1],
        )
        heading_error = abs(
            math.degrees(
                wrap_angle(float(pose["yaw_rad"]) - terminal_heading_rad)
            )
        )
        return terminal_pose_reached(
            {
                "position_error_m": position_error,
                "heading_error_deg": heading_error,
            },
            position_tolerance_m=(
                terminal_position_tolerance_m
                if terminal_position_tolerance_m is not None
                else 0.35
            ),
            heading_tolerance_deg=terminal_heading_tolerance_deg,
        )
    records: list[dict] = []
    travelled = 0.0
    started = time.monotonic()
    started_sim = pre["sim_time"]
    stop_reason = "step_limit"
    safety_stop = False
    last_s = 0.0
    wall_clock_limit_reached = False
    max_steps = int(round(40.0 / FIXED_DT)) + 100

    def _planned_path_frame(s_value: float):
        s_clamped = max(0.0, min(float(s_value), control_length))
        p0 = point_at_s(points, cumulative, s_clamped)
        p1 = point_at_s(
            points, cumulative, min(control_length, s_clamped + 0.50)
        )
        if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 1e-6:
            if len(points) >= 2:
                p0, p1 = points[-2], points[-1]
        tangent = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
        vehicle_yaw = wrap_angle(
            tangent + (math.pi if phase.reverse else 0.0)
        )
        return p0[0], p0[1], vehicle_yaw

    try:
        for step in range(max_steps):
            # Wall-clock protection is evaluated between synchronous CARLA
            # calls; a blocked CARLA RPC inside tick/get_transform cannot be
            # interrupted by this loop.
            if time.monotonic() - started >= wall_limit_s:
                stop_reason = "wall_clock_limit"
                wall_clock_limit_reached = True
                safety_stop = True
                break
            current = _state(session, ego)
            last_position = (current["x"], current["y"])
            if operator_abort is not None and _operator_abort_requested(
                operator_abort
            ):
                stop_reason = "operator_abort"
                safety_stop = True
                records.append(
                    {
                        "record_kind": "operator_abort",
                        "step": step,
                        "phase_index": phase.phase_index,
                        "direction": phase.direction,
                        "route_s": round(last_s, 4),
                        "x": current["x"],
                        "y": current["y"],
                        "yaw_deg": current["yaw_deg"],
                        "yaw_rad": current["yaw_rad"],
                        "speed": current["speed"],
                        "frame": current.get("frame"),
                        "travelled_m": round(travelled, 4),
                        "trigger_utc": datetime.now(timezone.utc).isoformat(),
                        "operator_abort_read": read_operator_abort(
                            operator_abort
                        ),
                    }
                )
                break
            s, px, py, cross = project_to_path(
                points, cumulative, current["x"], current["y"], last_s,
                window_m=3.0,
            )
            planned_x, planned_y, planned_yaw_rad = _planned_path_frame(s)
            heading_tracking_error_deg = math.degrees(
                wrap_angle(current["yaw_rad"] - planned_yaw_rad)
            )
            last_s = s
            if len(collision_events) > baseline_collisions:
                stop_reason = "collision"
                safety_stop = True
                break
            if cross > 0.50:
                stop_reason = "route_deviation"
                safety_stop = True
                break
            boundary = footprint_polygon_clearance(
                current["x"],
                current["y"],
                current["yaw_rad"],
                target.footprint,
                target.bay_polygon,
            )
            boundary_clearance = boundary.get("min_clearance_m")
            if (
                boundary_clearance is None
                or float(boundary_clearance)
                < target.tolerances.boundary_clearance_m
            ):
                stop_reason = "boundary_clearance"
                safety_stop = True
                break
            obstacle = footprint_clearance(
                current["x"],
                current["y"],
                current["yaw_rad"],
                target.footprint,
                target.obstacle_points,
            )
            obstacle_clearance = obstacle.get("min_clearance_m")
            if (
                obstacle_clearance is not None
                and float(obstacle_clearance)
                < target.tolerances.obstacle_clearance_m
            ):
                stop_reason = "obstacle_clearance"
                safety_stop = True
                break
            command = reposition_phase_command(
                direction=phase.direction,
                x=current["x"],
                y=current["y"],
                yaw_rad=current["yaw_rad"],
                speed_mps=current["speed"],
                points=points,
                cumulative=cumulative,
                s=s,
                phase_length_m=control_length,
                terminal_heading_rad=terminal_heading_rad,
                terminal_heading_distance_m=terminal_distance,
            )
            if command.done:
                stop_reason = command.done_reason or "phase_endpoint"
                break
            dynamic_action_distance_m = None
            try:
                if not math.isfinite(float(control_length)) or not math.isfinite(
                    float(s)
                ):
                    raise ValueError(
                        "dynamic_action_distance_inputs_nonfinite"
                    )
                dynamic_action_distance_m = max(
                    0.0, float(control_length) - float(s)
                )
                if not math.isfinite(dynamic_action_distance_m):
                    raise ValueError("dynamic_action_distance_m_nonfinite")
                dynamic_safety = (
                    reposition_safety.check_reposition_dynamic_safety(
                        session=session,
                        target=target,
                        phase=phase,
                        current_state=current,
                        command=command,
                        carla_module=carla,
                        stop_distance_m=float(
                            nav01e.PARKING_STOP_DISTANCE_M
                        ),
                        obstacle_clearance_m=float(
                            target.tolerances.obstacle_clearance_m
                        ),
                        floor_probe_z=float(nav01e.FLOOR_PROBE_Z),
                        max_ground_z=float(MAX_GROUND_Z),
                        ego_geometry=_ego_collision_geometry(ego),
                        action_distance_m=dynamic_action_distance_m,
                    )
                )
            except Exception as error:  # noqa: BLE001 - fail closed
                dynamic_safety = reposition_safety.DynamicSafetyResult(
                    status=reposition_safety.SAFETY_ERROR,
                    reason_code="dynamic_safety_check_exception",
                    reasons=(
                        "dynamic_safety_check_exception:"
                        f"{type(error).__name__}:{error}",
                    ),
                    metadata={
                        "phase_index": phase.phase_index,
                        "direction": phase.direction,
                        "action_distance_m": dynamic_action_distance_m,
                        "pose": {
                            "x": current.get("x"),
                            "y": current.get("y"),
                            "z": current.get("z"),
                            "yaw_deg": current.get("yaw_deg"),
                            "yaw_rad": current.get("yaw_rad"),
                            "speed_mps": current.get("speed"),
                        },
                    },
                )
            if not dynamic_safety.ok:
                # Fail closed before applying this tick's command. The loop
                # still runs the existing brake/stop-verification path inside
                # this same Kernel-authorized handler; no next phase permit is
                # requested because safety_stop marks the phase failed.
                safety_stop = True
                stop_reason = (
                    f"dynamic_safety_{dynamic_safety.status.lower()}:"
                    f"{dynamic_safety.reason_code}"
                )
                records.append(
                    {
                        "record_kind": "dynamic_safety_stop",
                        "step": step,
                        "phase_index": phase.phase_index,
                        "direction": phase.direction,
                        "reverse": bool(
                            getattr(command, "reverse", phase.reverse)
                        ),
                        "route_s": round(s, 4),
                        "pose": {
                            "x": current.get("x"),
                            "y": current.get("y"),
                            "z": current.get("z"),
                            "yaw_deg": current.get("yaw_deg"),
                            "yaw_rad": current.get("yaw_rad"),
                            "speed_mps": current.get("speed"),
                            "frame": current.get("frame"),
                        },
                        "trigger_utc": datetime.now(timezone.utc).isoformat(),
                        "command_not_applied": command.to_metadata(),
                        "dynamic_safety": dynamic_safety.to_metadata(),
                    }
                )
                break
            dynamic_safety_summary = {
                "status": dynamic_safety.status,
                "reason_code": dynamic_safety.reason_code,
                "reasons": list(dynamic_safety.reasons),
                "completed_ray_count": dynamic_safety.metadata.get(
                    "completed_ray_count"
                ),
                "expected_ray_count": dynamic_safety.metadata.get(
                    "expected_ray_count"
                ),
                "completed_ground_count": dynamic_safety.metadata.get(
                    "completed_ground_count"
                ),
                "expected_ground_count": dynamic_safety.metadata.get(
                    "expected_ground_count"
                ),
                "valid_hit_count": dynamic_safety.metadata.get(
                    "valid_hit_count"
                ),
                "min_hit_m": dynamic_safety.metadata.get("min_hit_m"),
                "min_footprint_clearance_m": dynamic_safety.metadata.get(
                    "min_footprint_clearance_m"
                ),
                "max_observation_age_s": dynamic_safety.metadata.get(
                    "max_observation_age_s"
                ),
                "probe_timeout_s": dynamic_safety.metadata.get(
                    "probe_timeout_s"
                ),
                "ground_probe_mode": dynamic_safety.metadata.get(
                    "ground_probe_mode"
                ),
                "action_distance_m": dynamic_safety.metadata.get(
                    "action_distance_m"
                ),
                "stopping_extension_m": dynamic_safety.metadata.get(
                    "stopping_extension_m"
                ),
                "action_reachable_distance_m": dynamic_safety.metadata.get(
                    "action_reachable_distance_m"
                ),
                "effective_ground_offsets_m": dynamic_safety.metadata.get(
                    "effective_ground_offsets_m"
                ),
                "ground_probe_diagnostics": dynamic_safety.metadata.get(
                    "ground_probe_diagnostics"
                ),
            }
            if operator_abort is not None and _operator_abort_requested(
                operator_abort
            ):
                stop_reason = "operator_abort"
                safety_stop = True
                records.append(
                    {
                        "record_kind": "operator_abort",
                        "step": step,
                        "phase_index": phase.phase_index,
                        "direction": phase.direction,
                        "route_s": round(s, 4),
                        "x": current["x"],
                        "y": current["y"],
                        "yaw_deg": current["yaw_deg"],
                        "yaw_rad": current["yaw_rad"],
                        "speed": current["speed"],
                        "frame": current.get("frame"),
                        "travelled_m": round(travelled, 4),
                        "trigger_utc": datetime.now(timezone.utc).isoformat(),
                        "operator_abort_read": read_operator_abort(
                            operator_abort
                        ),
                    }
                )
                break
            command_submission_ns = time.monotonic_ns()
            ego.apply_control(
                carla.VehicleControl(
                    throttle=float(command.throttle),
                    steer=float(command.steer),
                    brake=float(command.brake),
                    reverse=bool(command.reverse),
                )
            )
            session.tick()
            nxt = _state(session, ego)
            travelled += math.hypot(
                nxt["x"] - current["x"], nxt["y"] - current["y"]
            )
            last_position = (nxt["x"], nxt["y"])
            record = {
                "step": step,
                "t": nxt["sim_time"],
                "x": nxt["x"],
                "y": nxt["y"],
                "yaw_deg": nxt["yaw_deg"],
                "speed": nxt["speed"],
                "phase_index": phase.phase_index,
                "direction": phase.direction,
                "route_s": round(s, 4),
                "cross_track_m": round(cross, 4),
                "planned_x_m": round(planned_x, 4),
                "planned_y_m": round(planned_y, 4),
                "planned_heading_deg": round(
                    math.degrees(planned_yaw_rad), 4
                ),
                "heading_tracking_error_deg": round(
                    heading_tracking_error_deg, 4
                ),
                "phase_start_station_m": round(
                    float(phase.start_station_m), 4
                ),
                "phase_end_station_m": round(float(phase.end_station_m), 4),
                "boundary_clearance_m": boundary_clearance,
                "obstacle_clearance_m": obstacle_clearance,
                "travelled_m": round(travelled, 4),
                "command": command.to_metadata(),
                "dynamic_safety": dynamic_safety_summary,
            }
            record.update(
                steering_telemetry.safe_step_telemetry(
                    carla_module=carla,
                    world=session.world,
                    ego=ego,
                    pre_state=current,
                    route_s=s,
                    cross_track_m=cross,
                    extra_context={
                        "reposition_attempt": attempt_index,
                        "reposition_phase": phase.phase_index,
                        "reposition_direction": phase.direction,
                        "phase_start_station_m": round(
                            float(phase.start_station_m), 4
                        ),
                        "phase_end_station_m": round(
                            float(phase.end_station_m), 4
                        ),
                        "planned_x_m": round(planned_x, 4),
                        "planned_y_m": round(planned_y, 4),
                        "planned_heading_deg": round(
                            math.degrees(planned_yaw_rad), 4
                        ),
                        "heading_tracking_error_deg": round(
                            heading_tracking_error_deg, 4
                        ),
                    },
                    command_submission_monotonic_ns=command_submission_ns,
                    association_context={"context_revision": CONTEXT_REVISION},
                )
            )
            # Capture provenance for fresh-evidence derivation (same contract
            # the nav recorder uses). The enclosing permit identity is copied
            # from the live permit, never inferred from the record.
            if isinstance(telemetry_context, Mapping):
                transaction_block = dict(telemetry_context)
            else:
                transaction_block = (
                    steering_telemetry.build_transaction_provenance(
                        stage="path_acquisition",
                        round_index=attempt_index,
                        direction=phase.direction,
                        context_revision=CONTEXT_REVISION,
                        source="vln.carla.reposition_control",
                    )
                )
            response_block = record.get("response_state")
            if isinstance(response_block, Mapping):
                if transaction_block.get("vehicle_actor_id") is None:
                    transaction_block["vehicle_actor_id"] = (
                        response_block.get("ego_actor_id")
                    )
            if transaction_block.get("vehicle_type_id") is None:
                type_id = getattr(ego, "type_id", None)
                transaction_block["vehicle_type_id"] = (
                    type_id if isinstance(type_id, str) else None
                )
            transaction_block["captured_utc"] = datetime.now(
                timezone.utc
            ).isoformat()
            transaction_block["capture_source"] = (
                "vln.carla.reposition_control"
            )
            record["transaction"] = transaction_block
            records.append(record)
            endpoint_distance = math.hypot(
                nxt["x"] - phase.end_pose[0],
                nxt["y"] - phase.end_pose[1],
            )
            if (
                endpoint_distance <= 0.08
                and control_length - s <= 0.15
                and _terminal_joint_satisfied(nxt)
            ):
                stop_reason = "phase_endpoint"
                break
    except Exception as error:  # noqa: BLE001 - fail closed
        stop_reason = f"control_error:{type(error).__name__}:{error}"
        safety_stop = True
    brake_error: str | None = None
    brake_attempted = False
    try:
        brake_attempted = True
        session.brake_to_stop(ego, max_ticks=100)
    except Exception as error:  # noqa: BLE001 - preserve and fail closed
        brake_error = f"{type(error).__name__}: {error}"
        safety_stop = True
        if not stop_reason.startswith("control_error"):
            stop_reason = f"brake_error:{brake_error}"
    control_travelled = travelled
    braking_distance: float | None = None
    post_state_error: str | None = None
    try:
        post = _state(session, ego)
        braking_distance = math.hypot(
            post["x"] - last_position[0], post["y"] - last_position[1]
        )
        travelled += braking_distance
    except Exception as error:  # noqa: BLE001 - never fabricate state
        post_state_error = f"{type(error).__name__}: {error}"
        post = None
        safety_stop = True
        if not stop_reason.startswith("control_error") and brake_error is None:
            stop_reason = f"state_read_error:{post_state_error}"
    finished_utc = datetime.now(timezone.utc).isoformat()
    stopped = bool(post is not None and post["speed"] < 0.05)
    stop_verified = bool(post is not None and stopped)
    endpoint_distance = (
        math.hypot(
            post["x"] - phase.end_pose[0], post["y"] - phase.end_pose[1]
        )
        if post is not None
        else None
    )
    phase_success = bool(
        post is not None
        and not safety_stop
        and stopped
        and stop_reason in ("phase_endpoint", "distance_limit")
        and endpoint_distance <= 0.35
        and _terminal_joint_satisfied(post)
    )
    collision_count = len(collision_events) - baseline_collisions
    # A safely-stopped phase that stopped on its own terminal reason but missed
    # the hand-off tolerance, or a tracking deviation with no impact, can be
    # recovered from the measured pose. Collisions, footprint/boundary/obstacle
    # violations and control errors are never recoverable.
    terminal_miss = bool(
        post is not None
        and stopped
        and not safety_stop
        and collision_count == 0
        and stop_reason in ("phase_endpoint", "distance_limit", "heading_aligned")
        and endpoint_distance > 0.35
    )
    recoverable_deviation = bool(
        post is not None
        and stop_reason == "route_deviation"
        and collision_count == 0
        and stopped
    )
    terminal_heading_miss = bool(
        post is not None
        and stopped
        and not safety_stop
        and collision_count == 0
        and terminal_heading_rad is not None
        and terminal_heading_tolerance_deg is not None
        and endpoint_distance <= 0.35
        and not _terminal_joint_satisfied(post)
    )
    recoverable = bool(
        not phase_success
        and (terminal_miss or recoverable_deviation or terminal_heading_miss)
    )
    if post is None:
        stop_class = "unknown_stop_state"
    elif phase_success:
        stop_class = "success"
    elif recoverable:
        stop_class = "recoverable_tracking"
    elif safety_stop:
        stop_class = "safety_stop"
    else:
        stop_class = "failed"
    return {
        "status": "completed" if phase_success else "failed",
        "phase_index": phase.phase_index,
        "direction": phase.direction,
        "reverse": phase.reverse,
        "stop_reason": stop_reason,
        "stop_class": stop_class,
        "recoverable": recoverable,
        "safety_stop": safety_stop,
        "phase_success": phase_success,
        "stopped": stopped,
        "stop_verified": stop_verified,
        "brake_attempted": brake_attempted,
        "brake_error": brake_error,
        "stop_state_error": post_state_error,
        "wall_clock_limit_s": wall_limit_s,
        "wall_clock_limit_reached": wall_clock_limit_reached,
        "endpoint_distance_m": (
            round(endpoint_distance, 4)
            if endpoint_distance is not None
            else None
        ),
        "pre_state": {
            "x": pre["x"],
            "y": pre["y"],
            "yaw_rad": pre["yaw_rad"],
            "speed": pre["speed"],
        },
        "post_state": (
            {
                "x": post["x"],
                "y": post["y"],
                "yaw_rad": post["yaw_rad"],
                "speed": post["speed"],
            }
            if post is not None
            else None
        ),
        "started_utc": started_utc,
        "finished_utc": finished_utc,
        "start_frame": pre.get("frame"),
        "end_frame": post.get("frame") if post is not None else None,
        "start_sim_time_s": pre.get("sim_time"),
        "end_sim_time_s": post.get("sim_time") if post is not None else None,
        "heading_change_deg": (
            round(
                math.degrees(wrap_angle(post["yaw_rad"] - pre["yaw_rad"])), 4
            )
            if post is not None
            else None
        ),
        "moved_m": (
            round(
                math.hypot(post["x"] - pre["x"], post["y"] - pre["y"]), 4
            )
            if post is not None
            else None
        ),
        "travelled_m": round(travelled, 4),
        "control_travelled_m": round(control_travelled, 4),
        "braking_distance_m": (
            None if braking_distance is None else round(braking_distance, 4)
        ),
        "wall_seconds": round(time.monotonic() - started, 3),
        "sim_seconds": (
            round(post["sim_time"] - started_sim, 3)
            if post is not None
            else None
        ),
        "collision_count": len(collision_events) - baseline_collisions,
        "records": records,
    }


def _run_post_reposition_alignment(
    *,
    session,
    ego,
    target,
    binding,
    measurement,
    collision_events: list[dict],
    budget: AlignmentBudget,
    round_records: list[dict],
    trace_poses: list[tuple[float, float, float]],
    host_client,
    bridge,
    max_rounds: int,
    region_margin_m: float,
    max_lateral_worsening_m,
    operator_abort=None,
) -> dict:
    """Bounded corrective Alignment rounds at the relocated staging pose.

    The loop is the production Restage lifecycle: each phase is validated for
    safety/feedback/hand-off before the next phase may run. A false
    phase-local improvement is recorded as evidence, not used as a terminal
    condition when the next phase is still valid (CAP-18.03-08-06-01).
    """

    def _verify_phase(measurement_candidate):
        return verify_alignment(
            target,
            binding=binding,
            measurement=measurement_candidate,
            collision_count=len(collision_events),
        )

    current_budget = {"value": budget}

    def _plan_phase(measurement_candidate, budget_candidate, round_index):
        current_budget["value"] = budget_candidate
        return plan_alignment_restage_round(
            target,
            measurement_candidate,
            budget=budget_candidate,
            round_index=round_index,
            region_margin_m=region_margin_m,
            max_lateral_worsening_m=max_lateral_worsening_m,
        )

    def _preflight_phase(plan):
        return _preflight(
            session,
            ego,
            target,
            plan,
            budget=current_budget["value"],
        )

    def _execute_phase(plan, round_index):
        return _run_round_via_kernel(
            session=session,
            ego=ego,
            target=target,
            plan=plan,
            host_client=host_client,
            bridge=bridge,
            round_index=round_index,
            baseline_collisions=len(collision_events),
            collision_events=collision_events,
            budget=current_budget["value"],
            experiment=None,
            operator_abort=operator_abort,
        )

    def _measure_state():
        return _measure(session, ego, target)

    def _phase_improved(plan, before, after):
        return alignment_round_improved(
            target, phase=plan.phase, before=before, after=after
        )

    def _on_phase(record, after_measurement, after_state, execution):
        record["recovery"] = True
        trace_poses.append(
            (after_state["x"], after_state["y"], after_state["yaw_rad"])
        )
        for item in execution.get("records") or []:
            trace_poses.append(_execution_record_trace_pose(item))
        round_records.append(record)

    result = run_restage_phase_loop(
        target=target,
        initial_measurement=measurement,
        budget=budget,
        max_rounds=max_rounds,
        verify_phase=_verify_phase,
        plan_phase=_plan_phase,
        preflight_phase=_preflight_phase,
        execute_phase=_execute_phase,
        measure_state=_measure_state,
        phase_improved=_phase_improved,
        on_phase=_on_phase,
    )
    return {
        "ok": result.ok,
        "reason": result.reason,
        "loop_status": result.status,
        "phase_count": result.executed_phase_count,
        "phases": [dict(phase) for phase in result.phases],
        "budget": result.budget.to_metadata(),
        "final_measurement": result.final_measurement.to_metadata(),
        "final_verification": result.final_verification,
    }


def _lateral_correction_required(
    target,
    measurement,
    normal_route,
) -> bool:
    """Whether the heading-only Alignment planner cannot fix the residuals."""

    tol = target.tolerances
    if (
        abs(measurement.lateral_error_m) <= tol.lateral_m
        and abs(measurement.heading_error_deg) <= tol.heading_deg
        and abs(measurement.longitudinal_error_m) <= tol.longitudinal_m
    ):
        return False
    normal_after = None
    if getattr(normal_route, "ok", False) and normal_route.plan is not None:
        checks = getattr(normal_route.plan, "checks", {}) or {}
        normal_after = checks.get("lateral_after_m")
    lateral_out = abs(measurement.lateral_error_m) > tol.lateral_m
    if lateral_out:
        if normal_after is None:
            return True
        return abs(float(normal_after)) >= abs(measurement.lateral_error_m) - 0.01
    # Lateral is already acceptable; only use a maneuver if the normal phase
    # would push it outside the unchanged tolerance.
    if normal_after is None:
        return True
    return abs(float(normal_after)) > tol.lateral_m


def _run_lateral_correction(
    *,
    session,
    ego,
    target,
    binding,
    measurement,
    budget: AlignmentBudget,
    collision_events: list[dict],
    round_records: list[dict],
    host_client,
    bridge,
    alignment_handler,
    out_dir: Path,
    telemetry: Mapping[str, Any],
    operator_abort=None,
) -> dict:
    """Plan and execute one bounded lateral/heading correction maneuver.

    The maneuver is generated from the real current pose to the measured
    staging reference with the existing production maneuver primitives and is
    executed by the existing reposition path follower, one Kernel permit per
    phase. No second controller or runtime is introduced.
    """

    global CONTEXT_REVISION

    plan = plan_lateral_correction(
        target=target,
        measurement=measurement,
        budget_remaining_m=budget.remaining_distance_m(),
        footprint=target.footprint,
        obstacle_points=target.obstacle_points,
        bay_polygon=target.bay_polygon,
        telemetry=telemetry,
    )
    record: dict = {
        "schema": "vln.carla.alignment_lateral_correction.v1",
        "skill": SKILL_ID,
        "executed": False,
        "ok": False,
        "reason": None,
        "plan": plan.to_metadata(),
        "actual_endpoint_error": None,
        "expected_tracking_error": None,
        "expected_execution_error": None,
        "expected_tracking_error_status": "no_grounded_estimate",
        "attempts": [],
        "preflights": [],
        "total_moved_m": 0.0,
    }
    if not plan.required:
        record["ok"] = True
        record["reason"] = "not_required"
        return {
            "ok": True,
            "executed": False,
            "record": record,
            "measurement": measurement,
            "state": None,
            "samples": None,
            "budget": budget,
        }
    if not plan.ok:
        record["reason"] = plan.reason or "lateral_correction_infeasible"
        return {
            "ok": False,
            "executed": False,
            "record": record,
            "measurement": measurement,
            "state": None,
            "samples": None,
            "budget": budget,
        }

    phases = tuple(plan.phases)
    preflights = [
        _reposition_preflight(session=session, ego=ego, target=target, phase=phase)
        for phase in phases
    ]
    record["preflights"] = preflights
    if not all(item["ok"] for item in preflights):
        record["reason"] = "lateral_correction_preflight_failed"
        return {
            "ok": False,
            "executed": False,
            "record": record,
            "measurement": measurement,
            "state": None,
            "samples": None,
            "budget": budget,
        }

    def _handle_lateral(permit):
        context = permit.context
        result = _drive_reposition_phase(
            session=session,
            ego=ego,
            target=target,
            phase=context["phase"],
            baseline_collisions=context["baseline_collisions"],
            collision_events=context["collision_events"],
            attempt_index=context["attempt_index"],
            terminal_heading_rad=context.get("terminal_heading_rad"),
            terminal_position_tolerance_m=context.get(
                "terminal_position_tolerance_m"
            ),
            terminal_heading_tolerance_deg=context.get(
                "terminal_heading_tolerance_deg"
            ),
            operator_abort=operator_abort,
            telemetry_context=_permit_transaction_provenance(
                permit,
                run_id=out_dir.name,
                stage="lateral_correction",
                session_id=SESSION_ID,
            ),
        )
        return steering_telemetry.record_configuration(
            result,
            session=session,
            ego=ego,
            carla_module=carla,
            fixed_dt=FIXED_DT,
            controller_parameters=REPOSITION_CONTROLLER_PARAMETERS,
            run_id=out_dir.name,
            experiment=None,
        )

    total_moved = 0.0
    lateral_trace: list[tuple[float, float, float]] = [
        (measurement.x, measurement.y, measurement.yaw_rad)
    ]
    first_pre: dict | None = None
    last_stop_reason = None
    total_sim = 0.0
    bridge.set_handler(_handle_lateral)
    try:
        for phase in phases:
            if operator_abort is not None and _operator_abort_requested(
                operator_abort
            ):
                record["reason"] = "operator_abort"
                record["operator_abort_read"] = read_operator_abort(
                    operator_abort
                )
                return {
                    "ok": False,
                    "executed": bool(total_moved > 0.0),
                    "record": record,
                    "measurement": _measure(session, ego, target)[0],
                    "state": _state(session, ego),
                    "samples": None,
                    "budget": budget,
                }
            pre_phase = _state(session, ego)
            if first_pre is None:
                first_pre = pre_phase
            intent = AgentIntent(
                intent_id=(
                    f"{TASK_ID}-lat-p{phase.phase_index:02d}-{pre_phase['frame']}"
                ),
                target=Target(
                    x=phase.end_pose[0],
                    y=phase.end_pose[1],
                    heading=phase.end_pose[2],
                ),
            )
            request_id = (
                f"{TASK_ID}-lat-p{phase.phase_index:02d}-req-{pre_phase['frame']}"
            )
            request = build_stage_motion_request(
                intent,
                host_client=host_client,
                request_id=request_id,
                session_id=SESSION_ID,
                expected_context_revision=CONTEXT_REVISION,
                domain={
                    "parking_session_id": SESSION_ID or TASK_ID,
                    "parking": PARKING_CONTEXT,
                    "skill_execution_id": request_id,
                    "phase": "lateral_correction",
                    "direction": phase.direction,
                    "phase_index": phase.phase_index,
                    "bay_id": target.bay_id,
                    "slot_node_id": target.slot_node_id,
                },
            )
            bridge.register_permit(
                request_id=request_id,
                intent_id=intent.intent_id,
                target=intent.target.to_object(),
                payload=intent.to_payload(),
                context={
                    "phase": phase,
                    "attempt_index": 1,
                    "baseline_collisions": len(collision_events),
                    "collision_events": collision_events,
                    "pre_state": pre_phase,
                    # Each forward phase hands off the planned tangent heading;
                    # the final phase (either gear) lands the Alignment
                    # reference heading. Non-final reverse phases keep the
                    # validated reverse heading law. Alignment lateral
                    # correction keeps its own contract: the Approach
                    # 0.10 m / 1.5 deg values are scoped to
                    # execute_reposition_plan and must not leak here.
                    "terminal_position_tolerance_m": None,
                    "terminal_heading_tolerance_deg": None,
                    "terminal_heading_rad": (
                        float(target.reference_heading_rad)
                        if phase.phase_index == phases[-1].phase_index
                        else (
                            float(phase.end_pose[2])
                            if phase.direction == "FORWARD"
                            else None
                        )
                    ),
                },
            )
            try:
                response = host_client.send(request)
            except Exception as error:  # noqa: BLE001
                bridge.revoke_permit(request_id)
                record["executed"] = bool(total_moved > 0.0)
                record["reason"] = (
                    f"lateral_kernel_transport:{type(error).__name__}:{error}"
                )
                return {
                    "ok": False,
                    "executed": record["executed"],
                    "record": record,
                    "measurement": _measure(session, ego, target)[0],
                    "state": _state(session, ego),
                    "samples": None,
                    "budget": budget,
                }
            if response.context_revision is not None:
                CONTEXT_REVISION = response.context_revision
            transaction = bridge.get_transaction(request_id)
            error, output = nav01e._validate_kernel_correlation(
                response, request, intent, transaction
            )
            execution = (
                transaction.get("vehicle")
                if isinstance(transaction, dict)
                else None
            )
            phase_record = {
                "phase_index": phase.phase_index,
                "direction": phase.direction,
                "request_id": request_id,
                "intent_id": intent.intent_id,
                "kernel_error": error,
                "execution_status": response.execution_status,
                "output": output,
                "transaction": transaction,
                "phase_success": bool(
                    isinstance(execution, dict)
                    and execution.get("phase_success")
                ),
            }
            record["attempts"].append(phase_record)
            if error is not None:
                record["executed"] = bool(total_moved > 0.0)
                record["reason"] = f"lateral_kernel:{error}"
                return {
                    "ok": False,
                    "executed": record["executed"],
                    "record": record,
                    "measurement": _measure(session, ego, target)[0],
                    "state": _state(session, ego),
                    "samples": None,
                    "budget": budget,
                }
            execution = execution or {}
            if execution.get("safety_stop") or int(
                execution.get("collision_count") or 0
            ) > 0:
                record["executed"] = True
                record["reason"] = (
                    "lateral_execution_safety_stop:"
                    + str(execution.get("stop_reason"))
                )
                return {
                    "ok": False,
                    "executed": True,
                    "record": record,
                    "measurement": _measure(session, ego, target)[0],
                    "state": _state(session, ego),
                    "samples": None,
                    "budget": budget,
                }
            total_moved += float(execution.get("travelled_m") or 0.0)
            record["total_moved_m"] = round(total_moved, 4)
            total_sim += float(execution.get("sim_seconds") or 0.0)
            last_stop_reason = execution.get("stop_reason")
            for item in execution.get("records") or []:
                lateral_trace.append(_execution_record_trace_pose(item))
            post = _state(session, ego)
            lateral_trace.append((post["x"], post["y"], post["yaw_rad"]))
            record["executed"] = True
            if not phase_record["phase_success"]:
                record["reason"] = (
                    "lateral_phase_not_successful:"
                    + str(execution.get("stop_reason"))
                )
                return {
                    "ok": False,
                    "executed": True,
                    "record": record,
                    "measurement": _measure(session, ego, target)[0],
                    "state": post,
                    "samples": None,
                    "budget": budget,
                }
    finally:
        bridge.set_handler(alignment_handler)

    record["total_moved_m"] = round(total_moved, 4)
    try:
        budget_after = budget.record_round(total_moved)
    except ValueError as error:
        record["reason"] = f"lateral_correction_budget:{error}"
        return {
            "ok": False,
            "executed": True,
            "record": record,
            "measurement": _measure(session, ego, target)[0],
            "state": _state(session, ego),
            "samples": None,
            "budget": budget,
        }
    after_measurement, after_state, after_samples = _measure(
        session, ego, target
    )
    final_verification = verify_alignment(
        target,
        binding=binding,
        measurement=after_measurement,
        collision_count=len(collision_events),
    )
    execution_summary = {
        "status": "completed",
        "stop_reason": last_stop_reason or "distance_limit",
        "safety_stop": False,
        "phase_success": True,
        "stopped": after_state["speed"]
        < target.tolerances.stop_speed_mps,
        "collision_count": len(collision_events),
        "travelled_m": round(total_moved, 4),
        "moved_m": round(total_moved, 4),
        "sim_seconds": round(total_sim, 4),
        "pre_state": (
            {"x": first_pre["x"], "y": first_pre["y"], "speed": first_pre["speed"]}
            if first_pre is not None
            else None
        ),
        "post_state": {
            "x": after_state["x"],
            "y": after_state["y"],
            "speed": after_state["speed"],
        },
        "records": [],
    }
    validity = validate_phase_execution(
        execution=execution_summary,
        actual_state=after_state,
        measurement=after_measurement,
        target=target,
        budget_before=budget,
        budget_after=budget_after,
    )
    improved = bool(
        abs(after_measurement.lateral_error_m)
        < abs(measurement.lateral_error_m) - 0.01
        and abs(after_measurement.heading_error_deg)
        <= max(
            abs(measurement.heading_error_deg),
            target.tolerances.heading_deg,
        )
        + 0.5
        and abs(after_measurement.longitudinal_error_m)
        <= max(
            abs(measurement.longitudinal_error_m),
            target.tolerances.longitudinal_m,
        )
        + 0.05
    )
    record.update(
        {
            "ok": bool(validity.ok and final_verification.completed),
            "reason": (
                None
                if validity.ok and final_verification.completed
                else (
                    "lateral_phase_invalid:" + ",".join(validity.reasons)
                    if not validity.ok
                    else "lateral_alignment_not_complete:"
                    + ",".join(final_verification.reasons)
                )
            ),
            "endpoint": {
                "x": round(after_state["x"], 4),
                "y": round(after_state["y"], 4),
                "yaw_deg": round(after_state["yaw_deg"], 4),
            },
            "actual_endpoint_error": {
                "source": "measured_carla_pose",
                "x": round(after_state["x"], 4),
                "y": round(after_state["y"], 4),
                "yaw_deg": round(after_state["yaw_deg"], 4),
                "lateral_error_m": after_measurement.lateral_error_m,
                "heading_error_deg": after_measurement.heading_error_deg,
                "longitudinal_error_m": after_measurement.longitudinal_error_m,
            },
            "final_measurement": after_measurement.to_metadata(),
            "final_verification": final_verification.to_metadata(),
            "phase_validity": validity.to_metadata(),
            "improvement": {
                "ok": improved,
                "before": measurement.to_metadata(),
                "after": after_measurement.to_metadata(),
            },
            "budget_after": budget_after.to_metadata(),
            "trace_pose_count": len(lateral_trace),
            "trace_poses": [
                [round(x, 4), round(y, 4), round(yaw, 6)]
                for x, y, yaw in lateral_trace
            ],
        }
    )
    round_records.append(
        {
            "recovery": True,
            "round": "lateral",
            "phase": "LATERAL_CORRECTION",
            "reverse": False,
            "plan": plan.to_metadata(),
            "safety_preflight": preflights,
            "execution": execution_summary,
            "improvement": record["improvement"],
            "phase_validity": validity.to_metadata(),
            "post_measurement": after_measurement.to_metadata(),
            "post_state": after_state,
            "budget_after": budget_after.to_metadata(),
        }
    )
    return {
        "ok": record["ok"],
        "executed": True,
        "record": record,
        "measurement": after_measurement,
        "state": after_state,
        "samples": after_samples,
        "budget": budget_after,
        "trace_poses": lateral_trace,
    }




def _staging_candidate_steer_priority(row: Mapping[str, Any]) -> tuple[float, float]:
    """Ranking key from measured Entry steering demand/headroom only.

    Lower required steering and larger measured steering margin sort first.
    Missing values sort last. This is an ordering hint, never a feasibility or
    reserve verification result.
    """

    raw_required = row.get("required_steer_deg")
    try:
        required = float(raw_required)
    except (TypeError, ValueError):
        required = 1e9
    if not math.isfinite(required):
        required = 1e9
    margins = row.get("margins") or {}
    raw_margin = margins.get("steer_margin_deg")
    try:
        steer_margin = float(raw_margin)
    except (TypeError, ValueError):
        steer_margin = -1e9
    if not math.isfinite(steer_margin):
        steer_margin = -1e9
    if steer_margin <= -1e8:
        raw_support = row.get("support_envelope_deg")
        try:
            support = float(raw_support)
        except (TypeError, ValueError):
            support = None
        if (
            support is not None
            and math.isfinite(support)
            and required < 1e8
        ):
            steer_margin = support - required
    return required, -steer_margin


def _staging_candidate_sort_key(
    current_pose: Sequence[float],
    row: Mapping[str, Any],
) -> tuple:
    pose = row.get("pose") or {}
    goal = (
        float(pose.get("x")),
        float(pose.get("y")),
        math.radians(float(pose.get("yaw_deg"))),
    )
    _priority, distance = staging_pose_preference(current_pose, goal)
    heading_delta = abs(float(row.get("heading_delta_deg") or 0.0))
    margins = row.get("margins") or {}

    def margin(key: str) -> float:
        value = margins.get(key)
        return -1e9 if value is None else float(value)

    required_key, negative_steer_margin = _staging_candidate_steer_priority(row)
    forward_only_row = row.get("forward_only") is True
    forward_meta = row.get("forward_restaging") or {}
    forward_path = forward_meta.get("path_length_m")
    try:
        forward_path_value = float(forward_path)
    except (TypeError, ValueError):
        forward_path_value = 0.0
    return (
        0 if forward_only_row else 1,
        required_key,
        negative_steer_margin,
        forward_path_value,
        # Movement-cost tie-break among equal steering demand (nearer staging
        # pose is evaluated first); this is not a reserve claim.
        distance,
        -margin("preview_clearance_margin_m"),
        -margin("preview_cross_track_margin_m"),
        -margin("route_clearance_margin_m"),
        -margin("start_heading_margin_deg"),
        -margin("start_offset_margin_m"),
        0 if heading_delta <= 0.5 else 1,
        required_key,
    )


def _merge_recovery_reporting_fields(
    *,
    base: dict,
    recovery_result: Mapping[str, Any] | None,
    initial_entry_feasibility: Mapping[str, Any] | None,
    initial_rejection_reasons: Sequence[str] | None,
) -> dict | None:
    """Preserve the original Entry failure alongside recovery diagnostics.

    The initial post-Alignment Entry feasibility failure (evidence VALID) is
    never overwritten by a secondary recovery failure such as an expired
    evidence window. Both the Alignment result and the recovery record keep
    the same initial fields and the complete evaluated/unevaluated candidate
    accounting.
    """

    initial_meta = (
        None
        if initial_entry_feasibility is None
        else dict(initial_entry_feasibility)
    )
    initial_reasons = [str(item) for item in (initial_rejection_reasons or ())]
    if initial_meta is not None:
        base["initial_entry_feasibility"] = initial_meta
    if initial_reasons or "initial_rejection_reasons" not in base:
        base["initial_rejection_reasons"] = initial_reasons
    if recovery_result is None:
        return None
    record_obj = recovery_result.get("record")
    if not isinstance(record_obj, dict):
        return None
    if initial_meta is not None:
        record_obj.setdefault("initial_entry_feasibility", initial_meta)
    if initial_reasons or "initial_rejection_reasons" not in record_obj:
        record_obj.setdefault("initial_rejection_reasons", list(initial_reasons))
    record_obj["recovery_attempts"] = list(record_obj.get("attempts") or ())
    terminal_reason = recovery_result.get("reason") or record_obj.get("reason")
    record_obj["recovery_terminal_reason"] = terminal_reason
    base["initial_entry_feasibility"] = record_obj.get(
        "initial_entry_feasibility", initial_meta
    )
    base["initial_rejection_reasons"] = list(
        record_obj.get("initial_rejection_reasons") or initial_reasons
    )
    base["recovery_attempts"] = list(
        record_obj.get("recovery_attempts") or ()
    )
    base["evaluated_candidates"] = list(
        record_obj.get("evaluated_candidates") or ()
    )
    base["unevaluated_candidates"] = list(
        record_obj.get("unevaluated_candidates") or ()
    )
    base["evidence_deadline"] = record_obj.get("evidence_deadline")
    base["evidence_age_at_recovery_start"] = record_obj.get(
        "evidence_age_at_recovery_start"
    )
    base["evidence_age_at_each_selection_boundary"] = list(
        record_obj.get("evidence_age_at_each_selection_boundary") or ()
    )
    base["evidence_budget"] = record_obj.get("evidence_budget")
    base["recovery_terminal_reason"] = terminal_reason
    return record_obj


def _recovery_result_deadline_aborted(recovery_result: Mapping[str, Any]) -> bool:
    record = recovery_result.get("record") or {}
    if not isinstance(record, Mapping):
        record = {}
    reason = str(
        record.get("reason") or recovery_result.get("reason") or ""
    )
    return bool(
        record.get("deadline_aborted")
        or record.get("evidence_deadline_expired")
        or record.get("budget_aborted")
        or "telemetry_evidence_expired" in reason
        or "deadline" in reason
        or "budget_preflight" in reason
        or "staging_search_budget" in reason
        or "budget_insufficient" in reason
    )


def _execute_wide_reposition_recovery(
    *,
    session,
    ego,
    target,
    binding,
    authorization,
    out_dir: Path,
    measurement,
    state: dict,
    samples: list[dict],
    collision_events: list[dict],
    round_records: list[dict],
    all_trace_poses: list[tuple[float, float, float]],
    host_client,
    bridge,
    alignment_handler,
    max_attempts: int,
    region_margin_m: float,
    max_lateral_worsening_m,
    lateral_offsets: Sequence[float] | None = None,
    longitudinal_offsets: Sequence[float] | None = None,
    heading_offsets_deg: Sequence[float] | None = None,
    require_tracking_preview: bool = True,
    max_poses: int = ENTRY_STAGING_SEARCH_MAX_POSES,
    max_reachable_maneuvers: int = 160,
    max_joint_candidates: int | None = None,
    max_joint_endpoint_calls: int | None = 32,
    max_compensated_candidates: int = 16,
    joint_endpoint_scenarios=None,
    operator_abort=None,
    stop_after_calibration: bool = False,
    initial_entry_feasibility: Mapping[str, Any] | None = None,
    initial_rejection_reasons: Sequence[str] | None = None,
    forward_only_staging: bool = False,
) -> dict:
    """Search a staging pose, execute a bounded Reposition, then re-align.

    Every executed phase is a separate Agent-Kernel ``parking.move`` with its
    own single-use permit. The sequence recorded here is
    ``REPOSITION -> (bounded) ALIGNMENT`` at the searched pose; the caller runs
    the production Re-observation between this recovery and Entry.
    """

    global CONTEXT_REVISION

    record = {
        "schema": "vln.carla.reposition_stage.v1",
        "skill": "vln.motion.reposition",
        "enabled": True,
        "max_attempts": max_attempts,
        "attempts": [],
        "executed": False,
        "ok": False,
        "reason": None,
        "production_reference": (
            "vln.carla.reposition_maneuvers + Agent-Kernel parking.move"
        ),
        "initial_entry_feasibility": (
            None
            if initial_entry_feasibility is None
            else dict(initial_entry_feasibility)
        ),
        "initial_rejection_reasons": list(initial_rejection_reasons or ()),
        "recovery_attempts": [],
        "evaluated_candidates": [],
        "unevaluated_candidates": [],
        "evidence_age_at_recovery_start": None,
        "evidence_age_at_each_selection_boundary": [],
        "recovery_terminal_reason": None,
    }
    calibration_executed = False
    calibration_execution_attempted = False
    calibration_experiment_id_for_run = None
    acquisition = None
    evidence, evidence_meta = _fresh_steering_evidence(
        out_dir=out_dir, session=session, ego=ego, bridge=bridge
    )
    entry_validity = None
    if evidence is not None:
        entry_validity = evaluate_steering_evidence_validity(
            evidence,
            mode=EVIDENCE_MODE_LIVE,
            expectation=_entry_expectation(session, ego),
        )
    if (
        evidence is None
        or entry_validity is None
        or not getattr(entry_validity, "live_eligible", False)
        or (
            stop_after_calibration
            and not (
                isinstance(evidence_meta, Mapping)
                and evidence_meta.get("population_scope")
                == "calibration_only"
            )
        )
    ):
        # Reposition must not deadlock on "motion requires high-command
        # evidence, but only motion can produce it": acquire bounded fresh
        # evidence once on the measured pose before refusing.  No retry.
        try:
            acquisition = _ensure_steering_evidence_for_entry(
                session=session,
                ego=ego,
                target=target,
                out_dir=out_dir,
                host_client=host_client,
                bridge=bridge,
                alignment_handler=alignment_handler,
                collision_events=collision_events,
                authorization=authorization,
                existing_evidence=evidence,
                existing_meta=evidence_meta,
                existing_validity=entry_validity,
                evidence_was_probed=True,
                operator_abort=operator_abort,
            )
        except Exception as error:  # noqa: BLE001 - fail closed
            acquisition = {
                "ok": False,
                "skipped": False,
                "record": {
                    "schema": "vln.carla.steering_evidence_acquisition.v1",
                    "status": "SAFE_STOP",
                    "reasons": [
                        f"calibration_acquisition_exception:{type(error).__name__}:{error}"
                    ],
                },
            }
        acquisition_record = acquisition.get("record") or {}
        record["steering_calibration"] = acquisition_record
        if acquisition.get("ok"):
            evidence = acquisition["evidence"]
            evidence_meta = acquisition["meta"]
            entry_validity = acquisition["validity"]
            calibration_executed = not bool(acquisition.get("skipped"))
            if calibration_executed:
                calibration_experiment_id_for_run = (
                    acquisition_record.get("experiment_id")
                )
        else:
            execution_record = acquisition_record.get("execution")
            if isinstance(execution_record, Mapping) and (
                execution_record.get("request_id") is not None
                or execution_record.get("kernel") is not None
            ):
                calibration_execution_attempted = True
    if calibration_execution_attempted and not calibration_executed:
        # Calibration may have partially moved the vehicle on a failed/aborted
        # attempt.  Never continue with the caller's pre-calibration state.
        (
            post_measurement,
            post_state,
            post_samples,
            post_error,
        ) = _post_calibration_alignment_state(
            session=session, ego=ego, target=target
        )
        failure_state = _calibration_failure_state_record(
            session=session,
            ego=ego,
            target=target,
            execution=(acquisition.get("record") or {}).get("execution"),
            bridge=bridge,
            precomputed_measurement_state=(
                post_measurement,
                post_state,
                post_samples,
                post_error,
            ),
        )
        record["post_calibration_failure_state"] = failure_state
        record["post_calibration_state_refresh"] = {
            "source": "fresh_carla_read_after_failed_calibration",
            "ok": post_error is None and post_measurement is not None,
            "error": post_error,
            "stop_verified": failure_state.get("stop_verified"),
            "state_unavailable": failure_state.get("state_unavailable"),
            "request_id": failure_state.get("request_id"),
            "transaction_status": failure_state.get("transaction_status"),
            "unresolved": failure_state.get("unresolved"),
            "state_after": post_state,
            "measurement_after": (
                None
                if post_measurement is None
                else post_measurement.to_metadata()
            ),
        }
        measurement = post_measurement
        state = post_state if post_state is not None else {}
        samples = post_samples or []
        if post_error is not None or post_measurement is None:
            record["reason"] = "telemetry_evidence_unavailable"
            record["post_calibration_state_fail_closed"] = (
                post_error or "measurement_unavailable"
            )
            return {
                "ok": False,
                "reason": record["reason"],
                "record": record,
                "target": target,
                "measurement": measurement,
                "state": state,
                "samples": samples,
                "trace_poses": all_trace_poses,
            }
    record["steering_evidence"] = evidence_meta
    if evidence is None:
        record["reason"] = "telemetry_evidence_unavailable"
        return {
            "ok": False,
            "reason": record["reason"],
            "record": record,
            "target": target,
            "measurement": measurement,
            "state": state,
            "samples": samples,
            "trace_poses": all_trace_poses,
        }
    if entry_validity is None:
        entry_validity = evaluate_steering_evidence_validity(
            evidence,
            mode=EVIDENCE_MODE_LIVE,
            expectation=_entry_expectation(session, ego),
        )
    record["steering_evidence_validity_at_entry"] = (
        entry_validity.to_metadata()
    )
    if not getattr(entry_validity, "live_eligible", False):
        record["reason"] = "telemetry_evidence_unavailable"
        return {
            "ok": False,
            "reason": record["reason"],
            "record": record,
            "target": target,
            "measurement": measurement,
            "state": state,
            "samples": samples,
            "trace_poses": all_trace_poses,
        }
    if calibration_executed:
        # A successful calibration may have moved the vehicle.  Confirm stop,
        # rebuild measurement/samples and re-evaluate Alignment from the real
        # post-calibration pose before any recovery planning/staging search.
        pre_calibration_state = dict(state)
        pre_calibration_measurement = (
            measurement.to_metadata()
            if hasattr(measurement, "to_metadata")
            else None
        )
        (
            post_measurement,
            post_state,
            post_samples,
            post_error,
        ) = _post_calibration_alignment_state(
            session=session, ego=ego, target=target
        )
        record["post_calibration_state_refresh"] = {
            "source": "fresh_carla_read_after_calibration",
            "ok": post_error is None and post_measurement is not None,
            "error": post_error,
            "state_before": pre_calibration_state,
            "measurement_before": pre_calibration_measurement,
            "state_after": post_state,
            "measurement_after": (
                None
                if post_measurement is None
                else post_measurement.to_metadata()
            ),
        }
        if post_error is not None or post_measurement is None:
            record["reason"] = (
                "post_calibration_state_invalid:"
                + str(post_error or "measurement_unavailable")
            )
            return {
                "ok": False,
                "reason": record["reason"],
                "record": record,
                "target": target,
                "measurement": post_measurement,
                "state": post_state if post_state is not None else {},
                "samples": post_samples or [],
                "trace_poses": all_trace_poses,
            }
        measurement = post_measurement
        state = post_state
        samples = post_samples
        post_verification = verify_alignment(
            target,
            binding=binding,
            measurement=measurement,
            collision_count=len(collision_events),
        )
        record["post_calibration_alignment"] = {
            "measurement": measurement.to_metadata(),
            "verification": post_verification.to_metadata(),
            "state": state,
        }
        all_trace_poses.append(
            (state["x"], state["y"], state["yaw_rad"])
        )
    if stop_after_calibration:
        terminal_conditions, terminal_reasons = (
            _calibration_terminal_conditions(
                acquisition=acquisition,
                post_state=state,
                post_measurement=measurement,
                post_verification=(
                    post_verification if calibration_executed else None
                ),
                post_error=None,
                calibration_executed=calibration_executed,
                target=target,
            )
        )
        record["terminal_conditions"] = terminal_conditions
        if terminal_reasons:
            record["reason"] = (
                "calibration_terminal_failed: "
                + ", ".join(terminal_reasons)
            )
            record["terminal_state"] = "CALIBRATION_TERMINAL_FAILED"
            return {
                "ok": False,
                "terminal_state": "CALIBRATION_TERMINAL_FAILED",
                "reason": record["reason"],
                "record": record,
                "target": target,
                "measurement": measurement,
                "state": state,
                "samples": samples,
                "trace_poses": all_trace_poses,
                "acquisition": acquisition,
            }
        persisted_ok, persisted_reasons, persisted = (
            _persist_calibration_terminal_artifacts(
                out_dir=out_dir,
                acquisition=acquisition,
                post_state=state,
                post_measurement=measurement,
                post_verification=post_verification,
                terminal_conditions=terminal_conditions,
            )
        )
        if not persisted_ok or persisted is None:
            record["reason"] = (
                "calibration_terminal_persistence_failed: "
                + ", ".join(persisted_reasons)
            )
            record["terminal_state"] = "CALIBRATION_TERMINAL_FAILED"
            return {
                "ok": False,
                "terminal_state": "CALIBRATION_TERMINAL_FAILED",
                "reason": record["reason"],
                "record": record,
                "target": target,
                "measurement": measurement,
                "state": state,
                "samples": samples,
                "trace_poses": all_trace_poses,
                "acquisition": acquisition,
                "terminal_conditions": terminal_conditions,
            }
        record["terminal_state"] = "CALIBRATION_COMPLETE"
        record["calibration_terminal"] = {
            "schema": "vln.carla.calibration_terminal.v1",
            "terminal_state": "CALIBRATION_COMPLETE",
            "experiment_id": (
                (acquisition or {}).get("record") or {}
            ).get("experiment_id"),
            "session_id": SESSION_ID,
            "conditions": dict(terminal_conditions),
            "artifacts": list(persisted.get("paths") or ()),
            "entry_executed": False,
            "parking_completed": False,
            "alignment_completed": False,
            "failure_reasons": [],
        }
        return {
            "ok": True,
            "terminal_state": "CALIBRATION_COMPLETE",
            "record": record,
            "target": target,
            "measurement": measurement,
            "state": state,
            "samples": samples,
            "trace_poses": all_trace_poses,
            "acquisition": acquisition,
            "terminal_conditions": terminal_conditions,
            "persisted": persisted,
            "post_verification": post_verification,
            "steering_calibration": (acquisition or {}).get("record"),
        }
    evidence_clock = lambda: datetime.now(timezone.utc)  # noqa: E731
    evidence_deadline = None
    if getattr(entry_validity, "captured_at", None) is not None:
        built_deadline = build_evidence_deadline(
            validity=entry_validity,
            evidence=evidence,
        )
        if built_deadline.has_deadline:
            evidence_deadline = built_deadline
    enforcement_clock = (
        evidence_clock if evidence_deadline is not None else None
    )
    record["evidence_deadline_entry"] = (
        None
        if evidence_deadline is None
        else evidence_deadline.to_metadata(evidence_clock())
    )
    _evidence_boundaries: list[dict] = []

    def _record_evidence_boundary(label: str) -> dict:
        snapshot = build_evidence_budget_snapshot(
            validity=entry_validity,
            evidence=evidence,
            evidence_deadline=evidence_deadline,
            now_utc=evidence_clock(),
            boundary=label,
        )
        _evidence_boundaries.append(snapshot)
        record["evidence_age_at_each_selection_boundary"] = list(
            _evidence_boundaries
        )
        if isinstance(record.get("evidence_budget"), Mapping):
            record["evidence_budget"]["boundaries"] = list(
                _evidence_boundaries
            )
        return snapshot

    _budget_at_recovery_start = _record_evidence_boundary("recovery_start")
    record["evidence_age_at_recovery_start"] = (
        _budget_at_recovery_start.get("authoritative_age_s")
    )
    record["evidence_deadline"] = {
        "authoritative_evidence_timestamp": _budget_at_recovery_start.get(
            "authoritative_evidence_timestamp"
        ),
        "max_age_s": _budget_at_recovery_start.get("max_age_s"),
        "deadline_at": _budget_at_recovery_start.get(
            "authoritative_deadline_at"
        ),
        "policy": (
            "age = now_utc - captured_at; expired iff now_utc > deadline_at "
            "(unchanged TTL)"
        ),
    }
    record["evidence_budget"] = {
        "schema": _budget_at_recovery_start.get("schema"),
        "authoritative_evidence_timestamp": _budget_at_recovery_start.get(
            "authoritative_evidence_timestamp"
        ),
        "max_age_s": _budget_at_recovery_start.get("max_age_s"),
        "authoritative_deadline_at": _budget_at_recovery_start.get(
            "authoritative_deadline_at"
        ),
        "authoritative_age_s_at_recovery_start": _budget_at_recovery_start.get(
            "authoritative_age_s"
        ),
        "authoritative_remaining_s_at_recovery_start": (
            _budget_at_recovery_start.get("authoritative_remaining_s")
        ),
        "expired_at_recovery_start": _budget_at_recovery_start.get(
            "expired"
        ),
        "deadline_source": _budget_at_recovery_start.get("deadline_source"),
        "explicit_deadline_at": _budget_at_recovery_start.get(
            "explicit_deadline_at"
        ),
        "capture_ttl_deadline_at": _budget_at_recovery_start.get(
            "capture_ttl_deadline_at"
        ),
        "oldest_qualified_sample_timestamp": (
            _budget_at_recovery_start.get("oldest_qualified_sample_timestamp")
        ),
        "last_qualified_sample_timestamp": (
            _budget_at_recovery_start.get("last_qualified_sample_timestamp")
        ),
        "phase_qualification_now_utc": _budget_at_recovery_start.get(
            "phase_qualification_now_utc"
        ),
        "qualified_capture_window": _budget_at_recovery_start.get(
            "qualified_capture_window"
        ),
        "evidence_validity_captured_at": _budget_at_recovery_start.get(
            "evidence_validity_captured_at"
        ),
        "steering_evidence_captured_at": _budget_at_recovery_start.get(
            "steering_evidence_captured_at"
        ),
        "time_fields": _budget_at_recovery_start.get("time_fields"),
        "freshness_policy": (
            "authoritative age = now_utc - authoritative_evidence_timestamp; "
            "expired iff age > max_age_s (now > deadline_at); unchanged"
        ),
        "boundaries": _evidence_boundaries,
    }
    performance_recorder = PerformanceRecorder(
        episode_id=f"{SESSION_ID or TASK_ID}:entry-recovery",
        evidence_deadline=evidence_deadline,
        clock=evidence_clock,
    )

    def _persist_performance() -> None:
        summary = performance_recorder.to_metadata(include_records=False)
        trace_path = out_dir / "reposition_performance.jsonl"
        summary["trace_path"] = str(trace_path)
        record["performance"] = summary
        try:
            _write_json(out_dir / "reposition_performance.json", summary)
            with trace_path.open("w", encoding="utf-8") as handle:
                for item in performance_recorder.records:
                    handle.write(
                        json.dumps(item, ensure_ascii=False) + "\n"
                    )
        except Exception:  # noqa: BLE001 - evidence must not change flow
            pass

    cache_episode_id = (
        f"{SESSION_ID or TASK_ID}:{TASK_ID}:entry-recovery:{out_dir}"
    )
    record["deterministic_cache_episode_id"] = cache_episode_id

    @contextmanager
    def _recovery_cache_scope():
        with deterministic_cache_scope(cache_episode_id) as cache:
            record["deterministic_cache_enabled"] = cache is not None
            try:
                yield cache
            finally:
                if cache is None:
                    summary = {
                        "schema": "cap18_03_08_39_d2.cache_stats.v1",
                        "episode_id": cache_episode_id,
                        "algorithm_version": None,
                        "enabled": False,
                        "hits": 0,
                        "misses": 0,
                        "entries": 0,
                        "evictions": 0,
                        "saved_ms": 0.0,
                        "compute_ms": 0.0,
                        "hit_ms": 0.0,
                        "by_namespace": {},
                    }
                else:
                    summary = {**cache.to_metadata(), "enabled": True}
                record["deterministic_cache"] = summary
                try:
                    _write_json(
                        out_dir / "reposition_cache_stats.json", summary
                    )
                except Exception:  # noqa: BLE001 - evidence must not change flow
                    pass

    def _authorization_inactive() -> bool:
        if not isinstance(authorization, AlignmentAuthorization):
            return True
        identity = {
            "task_id": TASK_ID,
            "target_id": getattr(target, "target_id", None),
            "bay_id": getattr(target, "bay_id", None),
            "slot_node_id": getattr(target, "slot_node_id", None),
            "approach_node_id": getattr(target, "approach_node_id", None),
        }
        if any(
            type(value) is not str or not value.strip()
            for value in identity.values()
        ):
            return True
        target_definition = getattr(authorization, "target_definition", None)
        if not isinstance(target_definition, Mapping):
            return True
        for key, expected in identity.items():
            if target_definition.get(key) != expected:
                return True
        try:
            active = authorization.is_active(**identity)
        except Exception:  # noqa: BLE001 - fail closed
            return True
        return active is not True

    def _deadline_expired() -> bool:
        return bool(
            evidence_deadline is not None
            and evidence_deadline.expired(evidence_clock())
        )

    current_state = _state(session, ego)
    current_pose = (
        current_state["x"],
        current_state["y"],
        current_state["yaw_rad"],
    )
    builder = ENTRY_ROUTE_SELECTORS.get((target.bay_id, target.slot_node_id))
    if builder is None:
        record["reason"] = "no_entry_route_selector_for_bound_target"
        return {
            "ok": False,
            "reason": record["reason"],
            "record": record,
            "target": target,
            "measurement": measurement,
            "state": state,
            "samples": samples,
            "trace_poses": all_trace_poses,
        }
    if _deadline_expired():
        record["reason"] = "telemetry_evidence_expired_during_search"
        record["deadline_aborted"] = True
        _persist_performance()
        return {
            "ok": False,
            "reason": record["reason"],
            "record": record,
            "target": target,
            "measurement": measurement,
            "state": state,
            "samples": samples,
            "trace_poses": all_trace_poses,
        }
    recovery_budget_preflight = staging_search_budget_preflight(
        evidence_deadline=evidence_deadline,
        evidence_clock=enforcement_clock,
        max_poses=int(max_poses),
        max_selector_invocations=int(
            ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS
        ),
    )
    record["recovery_search_budget_preflight"] = {
        key: value
        for key, value in recovery_budget_preflight.items()
        if key != "effective_search_deadline_utc"
    }
    if recovery_budget_preflight.get("enforced") and not (
        recovery_budget_preflight.get("ok")
    ):
        record["reason"] = (
            "recovery_search_budget_preflight_failed:"
            + str(
                (recovery_budget_preflight.get("reasons") or ["insufficient"])[
                    0
                ]
            )
        )
        record["deadline_aborted"] = True
        record["evidence_deadline_expired"] = bool(
            recovery_budget_preflight.get("status") == "EVIDENCE_INSUFFICIENT"
        )
        _persist_performance()
        return {
            "ok": False,
            "reason": record["reason"],
            "record": record,
            "target": target,
            "measurement": measurement,
            "state": state,
            "samples": samples,
            "trace_poses": all_trace_poses,
        }
    if _authorization_inactive():
        record["reason"] = "alignment_authorization_inactive"
        record["authorization_gate"] = "pre_planning"
        return {
            "ok": False,
            "reason": record["reason"],
            "record": record,
            "target": target,
            "measurement": measurement,
            "state": state,
            "samples": samples,
            "trace_poses": all_trace_poses,
        }
    with _recovery_cache_scope():
        _record_evidence_boundary("before_production_route_builder")
        try:
            with performance_scope(
                performance_recorder,
                deadline=evidence_deadline,
                clock=enforcement_clock,
            ):
                with traced_operation(
                    "production_route_builder",
                    candidate_id=f"pose:{current_pose[0]:.4f},{current_pose[1]:.4f},{math.degrees(current_pose[2]):.4f}",
                    input_fingerprint=fingerprint_payload(
                        {
                            "task_id": TASK_ID,
                            "current_pose": [
                                round(float(v), 6) for v in current_pose
                            ],
                            "target": [target.bay_id, target.slot_node_id],
                        }
                    ),
                ) as builder_ctx:
                    production_route, _production_audit = builder(
                        task_id=TASK_ID,
                        actual_pose=current_pose,
                        obstacle_points=target.obstacle_points,
                        recover_from_rejection=True,
                        recovery_closed_loop_evidence=evidence,
                        recovery_evidence_expectation=_entry_expectation(
                            session, ego
                        ),
                        # The recovery path uses only the returned fixed route
                        # geometry for staging search; the alignment-replan
                        # requirement audit was discarded. D2 offline replay on
                        # the original fixture returns the same route hash
                        # (12c1347fc1fe...) and audit result; the full staging
                        # selector validation remains unchanged.
                        include_alignment_replan=False,
                    )
                    builder_ctx.result = (
                        "selected"
                        if production_route is not None
                        else "missing"
                    )
        except Exception as error:  # noqa: BLE001
            record["reason"] = f"production_route_error:{type(error).__name__}:{error}"
            _persist_performance()
            return {
                "ok": False,
                "reason": record["reason"],
                "record": record,
                "target": target,
                "measurement": measurement,
                "state": state,
                "samples": samples,
                "trace_poses": all_trace_poses,
            }
        _record_evidence_boundary("after_production_route_builder")
        if _deadline_expired():
            record["reason"] = "telemetry_evidence_expired_during_search"
            _persist_performance()
            return {
                "ok": False,
                "reason": record["reason"],
                "record": record,
                "target": target,
                "measurement": measurement,
                "state": state,
                "samples": samples,
                "trace_poses": all_trace_poses,
            }
        _record_evidence_boundary("before_staging_search")
        forward_discovery_record = None
        if forward_only_staging:
            try:
                forward_discovery_record = discover_forward_staging_pose(
                    task_id=TASK_ID,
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
                    boundary_clearance_m=float(
                        target.tolerances.boundary_clearance_m
                    ),
                    closed_loop_evidence=evidence,
                    evidence_expectation=_entry_expectation(session, ego),
                    evidence_validity=entry_validity,
                    entry_route_selector=builder,
                    entry_route_selector_source="ENTRY_ROUTE_SELECTORS",
                    alignment_reference_xy=target.reference_xy,
                    alignment_reference_heading_rad=(
                        target.reference_heading_rad
                    ),
                    lateral_offsets=(
                        (-2.0, -1.0, 0.0, 1.0, 2.0)
                        if lateral_offsets is None
                        else tuple(lateral_offsets)
                    ),
                    longitudinal_offsets=(
                        (0.0, 1.0, 2.0, 3.0, 4.0, 5.0)
                        if longitudinal_offsets is None
                        else tuple(longitudinal_offsets)
                    ),
                    heading_offsets_deg=(
                        (0.0, -10.0, 10.0)
                        if heading_offsets_deg is None
                        else tuple(heading_offsets_deg)
                    ),
                    region_y_min=getattr(target, "region_y_min", None),
                    region_y_max=getattr(target, "region_y_max", None),
                    max_candidates=None,
                    max_selector_invocations=int(
                        ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS
                    ),
                    require_tracking_preview=bool(require_tracking_preview),
                    evidence_deadline=evidence_deadline,
                    evidence_clock=enforcement_clock,
                    performance_recorder=performance_recorder,
                )
            except Exception as error:  # noqa: BLE001 - fail closed
                forward_discovery_record = {
                    "schema": "vln.carla.forward_staging_discovery.v1",
                    "status": "UNKNOWN",
                    "candidates": [],
                    "executable_pose_count": 0,
                    "selector_invocations": 0,
                    "termination_reason": (
                        f"forward_staging_discovery_error:"
                        f"{type(error).__name__}:{error}"
                    ),
                    "pose_dispositions": [],
                    "classification_counts": {},
                }
            record["forward_staging_discovery"] = (
                forward_discovery_record
            )
            try:
                _write_json(
                    out_dir / "forward_staging_discovery.json",
                    forward_discovery_record,
                )
            except Exception:  # noqa: BLE001
                pass
            _record_evidence_boundary("after_forward_staging_discovery")
            if forward_discovery_record.get("status") != (
                "EXECUTABLE_STAGING_FOUND"
            ) or not forward_discovery_record.get("candidates"):
                status = str(
                    forward_discovery_record.get("status") or "UNKNOWN"
                )
                if status == "EVIDENCE_INSUFFICIENT":
                    record["reason"] = (
                        "telemetry_evidence_expired_during_forward_staging_discovery"
                        if _deadline_expired()
                        else "forward_staging_evidence_unavailable"
                    )
                elif status == "SEARCH_BUDGET_EXHAUSTED":
                    record["reason"] = "forward_staging_search_budget_exhausted"
                elif status == "UNKNOWN":
                    record["reason"] = (
                        "forward_staging_discovery_unknown:"
                        + str(
                            forward_discovery_record.get("termination_reason")
                            or "unknown"
                        )
                    )
                else:
                    record["reason"] = "no_forward_feasible_staging"
                record["staging_search"] = forward_discovery_record
                record["staging_status"] = status
                record["staging_search_bounds"] = (
                    forward_discovery_record.get("search_bounds")
                )
                record["evaluated_candidates"] = [
                    {
                        "pose": item.get("pose"),
                        "candidate_id": None,
                        "source": "forward_staging_discovery",
                        "status": item.get("classification"),
                        "outcome_category": (
                            "evidence_expired"
                            if str(item.get("disposition") or "").startswith(
                                "UNEVALUATED_EVIDENCE"
                            )
                            else "not_evaluated"
                            if str(item.get("disposition") or "").startswith(
                                "UNEVALUATED"
                            )
                            else "candidate_infeasible"
                        ),
                        "reasons": list(item.get("reasons") or ())[:10],
                    }
                    for item in (
                        forward_discovery_record.get("pose_dispositions") or ()
                    )
                    if not str(item.get("disposition") or "").startswith(
                        "UNEVALUATED"
                    )
                ]
                record["unevaluated_candidates"] = [
                    {
                        "pose": item.get("pose"),
                        "candidate_id": None,
                        "source": "forward_staging_discovery",
                        "status": item.get("classification"),
                        "assessment": "UNASSESSED",
                        "assessment_reason": item.get("disposition"),
                        "outcome_category": (
                            "evidence_expired"
                            if "EVIDENCE_EXPIRED" in str(
                                item.get("disposition") or ""
                            )
                            else "planning_budget_exhausted"
                        ),
                        "infeasible": False,
                        "reasons": list(item.get("reasons") or ())[:10],
                    }
                    for item in (
                        forward_discovery_record.get("pose_dispositions") or ()
                    )
                    if str(item.get("disposition") or "").startswith(
                        "UNEVALUATED"
                    )
                ]
                _persist_performance()
                return {
                    "ok": False,
                    "reason": record["reason"],
                    "record": record,
                    "target": target,
                    "measurement": measurement,
                    "state": state,
                    "samples": samples,
                    "trace_poses": all_trace_poses,
                }
            staging = forward_discovery_record
        else:
            staging = find_executable_entry_staging_pose(
                task_id=TASK_ID,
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
                entry_route_selector_source="ENTRY_ROUTE_SELECTORS",
                evidence_expectation=_entry_expectation(session, ego),
                lateral_offsets=(
                    (-2.0, -1.0, 0.0, 1.0, 2.0)
                    if lateral_offsets is None
                    else tuple(lateral_offsets)
                ),
                longitudinal_offsets=(
                    (0.0, 1.0, 2.0, 3.0, 4.0, 5.0)
                    if longitudinal_offsets is None
                    else tuple(longitudinal_offsets)
                ),
                # A small heading offset can reduce the Current Pose -> staging
                # steering demand enough to stay inside the measured support envelope;
                # the Entry route from the rotated staging pose is still fully audited.
                heading_offsets_deg=(
                    (0.0, -10.0, 10.0)
                    if heading_offsets_deg is None
                    else tuple(heading_offsets_deg)
                ),
                max_poses=int(max_poses),
                max_selector_invocations=int(
                    ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS
                ),
                max_scene_maneuvers=0,
                # The cheap screen is only a prioritizer; the selector regenerates the
                # complete production family (including reachable/recovery).
                max_reachable_maneuvers=0,
                # The tangent-only clearance audit overestimates the executed margin:
                # run-05 measured a 16 deg tracker heading lag at the clearance-critical
                # pose, turning a planned 0.249 m into the unchanged 0.196 m stop.
                require_tracking_preview=bool(require_tracking_preview),
                # Stop on the first fully Entry-qualified executable staging pose.
                # Broad-phase READY / geometry SELECTED never trigger a stop:
                # the stop decision is taken only after qualify_production_entry_route
                # returns ok=True (full selector + tracking preview + clearance +
                # evidence support). Offline analysis callers can still pass
                # stop_on_first=False to collect the full candidate set.
                stop_on_first=True,
                # No silent truncation: every Entry-executable pose must reach the
                # Current -> Staging connection evaluation below.
                max_candidates=None,
                evidence_deadline=evidence_deadline,
                evidence_clock=enforcement_clock,
                performance_recorder=performance_recorder,
            )
        _record_evidence_boundary("after_staging_search")
        record["staging_search"] = staging
        record["evidence_deadline_after_staging"] = (
            None
            if evidence_deadline is None
            else evidence_deadline.to_metadata(evidence_clock())
        )
        _persist_performance()
        record["staging_candidate_accounting"] = {
            "executable_pose_count": staging.get("executable_pose_count"),
            "candidates_returned": staging.get("candidates_returned"),
            "candidate_capacity": staging.get("candidate_capacity"),
            "candidates_truncated": staging.get("candidates_truncated"),
        }
        staging_rows = list(staging.get("candidates") or ())
        # CAP-SIM-LOOP-08: evaluate the lowest Entry steering demand first so
        # candidates with larger measured steering/support headroom are not
        # starved by the evidence window. Every row is retained and still
        # passes the full joint validation unchanged.
        staging_rows.sort(
            key=lambda row: _staging_candidate_sort_key(current_pose, row)
        )
        staging_status = staging.get("status")
        if staging_status != "EXECUTABLE_STAGING_FOUND" or not staging_rows:
            if _deadline_expired():
                record["reason"] = "telemetry_evidence_expired_during_search"
                record["deadline_aborted"] = True
            elif staging_status == "SEARCH_BUDGET_INSUFFICIENT":
                record["reason"] = "staging_search_budget_insufficient"
                record["budget_aborted"] = True
            elif staging_status == "SEARCH_BUDGET_EXHAUSTED":
                record["reason"] = "staging_search_budget_exhausted"
                record["budget_aborted"] = True
            elif staging_status == "EVIDENCE_INSUFFICIENT":
                record["reason"] = "staging_evidence_insufficient"
            else:
                record["reason"] = "no_executable_entry_staging_pose"
            record["staging_status"] = staging_status
            record["staging_deadline_aborted"] = bool(
                staging.get("deadline_aborted")
            )
            record["staging_qualified_candidates_preserved"] = list(
                staging.get("candidates") or ()
            )
            record["staging_search_bounds"] = staging.get("search_bounds")
            _persist_performance()
            return {
                "ok": False,
                "reason": record["reason"],
                "record": record,
                "target": target,
                "measurement": measurement,
                "state": state,
                "samples": samples,
                "trace_poses": all_trace_poses,
            }

        evidence_valid = False
        evidence_validity = None
        if evidence is not None:
            evidence_validity = evaluate_steering_evidence_validity(
                evidence,
                mode=EVIDENCE_MODE_LIVE,
                expectation=_entry_expectation(session, ego),
            )
            evidence_valid = bool(evidence_validity.valid)
        record["steering_evidence_validity"] = (
            None
            if evidence_validity is None
            else evidence_validity.to_metadata()
        )
        if _deadline_expired() or evidence_validity is None or not getattr(
            evidence_validity, "live_eligible", False
        ):
            # TTL expired during the long staging search. Re-observe and re-run
            # production qualification; old in-memory evidence is never reused.
            refreshed_evidence, refreshed_meta = _fresh_steering_evidence(
                out_dir=out_dir,
                session=session,
                ego=ego,
                bridge=bridge,
                calibration_only=bool(calibration_experiment_id_for_run),
                calibration_experiment_ids=(
                    [calibration_experiment_id_for_run]
                    if calibration_experiment_id_for_run
                    else None
                ),
            )
            refreshed_validity = None
            if refreshed_evidence is not None:
                refreshed_validity = evaluate_steering_evidence_validity(
                    refreshed_evidence,
                    mode=EVIDENCE_MODE_LIVE,
                    expectation=_entry_expectation(session, ego),
                )
            record["steering_evidence_reobservation"] = {
                "trigger": "evidence_not_live_eligible_before_joint_selection",
                "fresh_evidence": refreshed_meta,
                "fresh_validity": (
                    None
                    if refreshed_validity is None
                    else refreshed_validity.to_metadata()
                ),
                "requalified": bool(
                    refreshed_validity is not None
                    and getattr(refreshed_validity, "live_eligible", False)
                ),
            }
            if (
                refreshed_evidence is None
                or refreshed_validity is None
                or not getattr(refreshed_validity, "live_eligible", False)
            ):
                record["reason"] = "telemetry_evidence_expired_during_search"
            else:
                # The nominal staging rows were qualified with the old evidence
                # envelope; fail closed and require a fresh recovery search.
                record["reason"] = (
                    "telemetry_evidence_refreshed_requires_requalification"
                )
            _persist_performance()
            return {
                "ok": False,
                "reason": record["reason"],
                "record": record,
                "target": target,
                "measurement": measurement,
                "state": state,
                "samples": samples,
                "trace_poses": all_trace_poses,
            }
        telemetry = {
            "evidence_valid": evidence_valid,
            "support_envelope_deg": getattr(evidence, "support_envelope_deg", None),
            "forward_support_status": (
                "MEASURED_AND_SUPPORTED"
                if getattr(evidence, "support_envelope_deg", None) is not None
                else "UNMEASURED"
            ),
            # The live recorder explicitly does not measure the reverse steering
            # response; only reverse straight legs may be selected.
            "reverse_support_status": "UNMEASURED_BY_RECORDER_CONTRACT",
            "reverse_support_envelope_deg": None,
            "source_id": getattr(evidence, "source_id", None),
            "captured_at": getattr(evidence, "captured_at", None),
        }
        # The joint gate is the authoritative staging decision: a nominal Entry
        # pass is not enough. A candidate is returned only if its executable
        # Restaging plan survives every endpoint perturbation with a fresh
        # production Entry rebuild. There is no nominal-only fallback.
        ordered_staging = dict(staging)
        ordered_staging["candidates"] = staging_rows
        _record_evidence_boundary("before_joint_selection")
        selection = select_robust_staging(
            task_id=TASK_ID,
            staging_result=ordered_staging,
            current_pose=current_pose,
            footprint=target.footprint,
            obstacle_points=target.obstacle_points,
            bay_polygon=target.bay_polygon,
            entry_route_selector=builder,
            closed_loop_evidence=evidence,
            evidence_expectation=_entry_expectation(session, ego),
            evidence_validity=evidence_validity,
            tolerances=EntryTolerances(),
            budget=EntryBudget(),
            telemetry=telemetry,
            total_budget_m=float(EntryBudget().max_total_distance_m),
            alignment_budget_m=float(DEFAULT_ALIGNMENT_BUDGET_M),
            boundary_clearance_m=float(target.tolerances.boundary_clearance_m),
            endpoint_scenarios=(
                joint_endpoint_scenarios
                if joint_endpoint_scenarios is not None
                else production_endpoint_scenarios()
            ),
            restaging_planner=plan_reposition,
            include_alignment_replan=False,
            require_tracking_preview=bool(require_tracking_preview),
            max_candidates=(
                None if max_joint_candidates is None else int(max_joint_candidates)
            ),
            max_endpoint_selector_calls=max_joint_endpoint_calls,
            max_compensated_candidates=int(max_compensated_candidates),
            error_aware_candidates=True,
            forward_only_restaging=bool(forward_only_staging),
            evidence_deadline=evidence_deadline,
            evidence_clock=enforcement_clock,
            performance_recorder=performance_recorder,
        )
        _record_evidence_boundary("after_joint_selection")
        record["joint_staging_selection"] = selection.to_metadata()
        selection_stats = getattr(selection, "stats", None)
        if not isinstance(selection_stats, Mapping):
            selection_stats = {}
        record["evaluated_candidates"] = list(
            selection_stats.get("evaluated_candidates") or ()
        )
        record["unevaluated_candidates"] = list(
            selection_stats.get("unevaluated_candidates") or ()
        )
        record["joint_termination_category"] = selection_stats.get(
            "termination_category"
        )
        record["joint_planning_budget_exhausted"] = selection_stats.get(
            "planning_budget_exhausted"
        )
        record["evidence_expired_boundary"] = selection_stats.get(
            "evidence_expired_boundary"
        )
        for boundary in (
            selection_stats.get("evidence_age_at_candidate_boundaries")
            or ()
        ):
            if isinstance(boundary, Mapping):
                _evidence_boundaries.append(dict(boundary))
        record["evidence_age_at_each_selection_boundary"] = list(
            _evidence_boundaries
        )
        if isinstance(record.get("evidence_budget"), Mapping):
            record["evidence_budget"]["boundaries"] = list(
                _evidence_boundaries
            )
        record["evidence_deadline_at_selection_exit"] = (
            None
            if evidence_deadline is None
            else evidence_deadline.to_metadata(evidence_clock())
        )
        _persist_performance()
    selection_exit_validity = evaluate_steering_evidence_validity(
        evidence,
        mode=EVIDENCE_MODE_LIVE,
        expectation=_entry_expectation(session, ego),
    )
    record["steering_evidence_validity_at_selection_exit"] = (
        selection_exit_validity.to_metadata()
    )
    if _deadline_expired() or not getattr(
        selection_exit_validity, "live_eligible", False
    ):
        refreshed_evidence, refreshed_meta = _fresh_steering_evidence(
            out_dir=out_dir,
            session=session,
            ego=ego,
            bridge=bridge,
            calibration_only=bool(calibration_experiment_id_for_run),
            calibration_experiment_ids=(
                [calibration_experiment_id_for_run]
                if calibration_experiment_id_for_run
                else None
            ),
        )
        refreshed_validity = None
        if refreshed_evidence is not None:
            refreshed_validity = evaluate_steering_evidence_validity(
                refreshed_evidence,
                mode=EVIDENCE_MODE_LIVE,
                expectation=_entry_expectation(session, ego),
            )
        record["steering_evidence_reobservation_at_selection_exit"] = {
            "trigger": "evidence_not_live_eligible_at_selection_exit",
            "fresh_evidence": refreshed_meta,
            "fresh_validity": (
                None
                if refreshed_validity is None
                else refreshed_validity.to_metadata()
            ),
            "requalified": bool(
                refreshed_validity is not None
                and getattr(refreshed_validity, "live_eligible", False)
            ),
        }
        record["reason"] = "telemetry_evidence_expired_during_selection"
        record["joint_status"] = selection.status
        record["joint_termination_reason"] = selection.termination_reason
        return {
            "ok": False,
            "reason": record["reason"],
            "record": record,
            "target": target,
            "measurement": measurement,
            "state": state,
            "samples": samples,
            "trace_poses": all_trace_poses,
        }
    selected_plan = None
    selected_row = None
    plans: list[dict] = []
    for candidate in selection.robust_candidates:
        row = candidate.row
        plan = candidate.plan
        entry = {
            "staging_pose": candidate.pose,
            "entry_candidate_id": row.get("candidate_id"),
            "entry_route_length_m": row.get("route_length_m"),
            "staging_required_steer_deg": row.get("required_steer_deg"),
            "source": str(row.get("source") or "nominal"),
            "compensation": row.get("compensation"),
            "joint_status": candidate.joint.status,
            "plan": plan.to_metadata(),
        }
        plans.append(entry)
        phases = build_reposition_phases(plan.selected.maneuver)
        preflights = [
            _reposition_preflight(
                session=session, ego=ego, target=target, phase=phase
            )
            for phase in phases
        ]
        entry["phases"] = [phase.to_metadata() for phase in phases]
        entry["preflights"] = preflights
        if all(item["ok"] for item in preflights) and phases:
            selected_plan = plan
            selected_row = row
            entry["selected"] = True
            break
        entry["selected"] = False
    record["plan_candidates"] = plans
    if selected_plan is None or selected_row is None:
        if selection.robust:
            record["reason"] = "reposition_preflight_failed"
        else:
            record["reason"] = f"no_robust_staging:{selection.status}"
            record["joint_status"] = selection.status
            record["joint_termination_reason"] = selection.termination_reason
        return {
            "ok": False,
            "reason": record["reason"],
            "record": record,
            "target": target,
            "measurement": measurement,
            "state": state,
            "samples": samples,
            "trace_poses": all_trace_poses,
        }

    maneuver = selected_plan.selected.maneuver
    phases = build_reposition_phases(maneuver)
    record["selected_maneuver"] = maneuver.to_metadata()
    record["selected_staging"] = selected_row
    record["phases"] = [phase.to_metadata() for phase in phases]
    record["preflights"] = [
        _reposition_preflight(session=session, ego=ego, target=target, phase=phase)
        for phase in phases
    ]
    if not all(item["ok"] for item in record["preflights"]):
        record["reason"] = "reposition_preflight_failed"
        return {
            "ok": False,
            "reason": record["reason"],
            "record": record,
            "target": target,
            "measurement": measurement,
            "state": state,
            "samples": samples,
            "trace_poses": all_trace_poses,
        }

    stage_pose = selected_row.get("pose") or {}
    planned_staging_pose = (
        float(stage_pose.get("x")),
        float(stage_pose.get("y")),
        math.radians(float(stage_pose.get("yaw_deg"))),
    )
    relocated_target = _relocated_alignment_target(
        target, planned_staging_pose, path_points=maneuver.points
    )

    def _plan_from_measured_pose(
        start_pose,
        goal_pose,
        joint_budget_m,
        telemetry_candidate,
        *,
        entry_route_length_m=None,
    ):
        if type(joint_budget_m) not in (int, float):
            raise ValueError("joint_budget_m must be a finite positive number")
        joint_budget = float(joint_budget_m)
        if not math.isfinite(joint_budget) or joint_budget <= 0.0:
            raise ValueError("joint_budget_m must be finite and positive")
        arguments = dict(
            start_pose=start_pose,
            goal_pose=goal_pose,
            footprint=target.footprint,
            obstacle_points=target.obstacle_points,
            bay_polygon=target.bay_polygon,
            entry_route_length_m=(
                selected_row.get("route_length_m")
                if entry_route_length_m is None
                else entry_route_length_m
            ),
            total_budget_m=float(EntryBudget().max_total_distance_m),
            alignment_budget_m=float(DEFAULT_ALIGNMENT_BUDGET_M),
            joint_budget_m=joint_budget,
            required_clearance_m=target.tolerances.obstacle_clearance_m,
            boundary_clearance_m=target.tolerances.boundary_clearance_m,
            telemetry=telemetry_candidate,
        )
        plan_candidate = plan_reposition(
            **arguments, prefer_topologies=("FORWARD_S_CURVE",)
        )
        if not plan_candidate.ok:
            plan_candidate = plan_reposition(**arguments)
        return plan_candidate

    def _search_alternative_staging(
        pose, fresh_evidence, telemetry_candidate, budget
    ):
        """Bounded staging re-search from the measured pose.

        Candidates stay inside the production Entry staging search: the Entry
        route itself (candidate staging -> Entry target -> final) is rebuilt and
        audited by ``find_executable_entry_staging_pose`` with the same fresh
        closed-loop evidence; this function only adds the Current Pose ->
        Candidate connection and re-checks every production limit.
        """

        builder = ENTRY_ROUTE_SELECTORS.get(
            (target.bay_id, target.slot_node_id)
        )
        if builder is None:
            return {
                "ok": False,
                "failure_class": "replan_infeasible",
                "reason": "replan_infeasible:no_entry_route_selector",
            }
        try:
            with evidence_deadline_scope(evidence_deadline, enforcement_clock):
                production_route, _route_audit = builder(
                    task_id=TASK_ID,
                    actual_pose=pose,
                    obstacle_points=target.obstacle_points,
                    recover_from_rejection=True,
                    recovery_closed_loop_evidence=fresh_evidence,
                    recovery_evidence_expectation=_entry_expectation(
                        session, ego
                    ),
                    include_alignment_replan=False,
                )
        except EvidenceDeadlineExpired:
            return {
                "ok": False,
                "failure_class": "evidence",
                "reason": "replan_infeasible:evidence_deadline_expired",
            }
        except Exception as error:  # noqa: BLE001 - fail closed
            return {
                "ok": False,
                "failure_class": "replan_infeasible",
                "reason": (
                    "replan_infeasible:entry_route_error:"
                    f"{type(error).__name__}:{error}"
                ),
            }
        if _deadline_expired():
            return {
                "ok": False,
                "failure_class": "evidence",
                "reason": "replan_infeasible:evidence_deadline_expired",
            }
        search = find_executable_entry_staging_pose(
            task_id=TASK_ID,
            current_pose=pose,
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
            closed_loop_evidence=fresh_evidence,
            entry_route_selector=builder,
            entry_route_selector_source="ENTRY_ROUTE_SELECTORS",
            evidence_expectation=_entry_expectation(session, ego),
            lateral_offsets=(-1.0, 0.0, 1.0),
            longitudinal_offsets=(0.0, 1.0),
            heading_offsets_deg=(0.0, -10.0, 10.0),
            max_poses=int(ENTRY_STAGING_ALTERNATIVE_MAX_POSES),
            max_selector_invocations=int(
                ENTRY_STAGING_ALTERNATIVE_MAX_SELECTOR_INVOCATIONS
            ),
            max_scene_maneuvers=0,
            max_reachable_maneuvers=0,
            require_tracking_preview=True,
            stop_on_first=True,
            max_candidates=None,
            evidence_deadline=evidence_deadline,
            evidence_clock=enforcement_clock,
        )
        record["alternative_staging_search"] = {
            "status": search.get("status"),
            "poses_checked": search.get("poses_checked"),
            "executable_pose_count": search.get("executable_pose_count"),
            "evidence_gap_count": search.get("evidence_gap_count"),
            "candidates_returned": search.get("candidates_returned"),
            "candidate_capacity": search.get("candidate_capacity"),
            "candidates_truncated": search.get("candidates_truncated"),
            "evidence": search.get("evidence"),
        }
        rows = list(search.get("candidates") or ())
        if _deadline_expired():
            return {
                "ok": False,
                "failure_class": "evidence",
                "reason": "replan_infeasible:evidence_deadline_expired",
            }

        rows.sort(
            key=lambda row: _staging_candidate_sort_key(pose, row)
        )
        attempts: list[dict] = []
        alt_validity = evaluate_steering_evidence_validity(
            fresh_evidence,
            mode=EVIDENCE_MODE_LIVE,
            expectation=_entry_expectation(session, ego),
        )
        alt_scenarios = production_endpoint_scenarios()
        joint_evaluations = 0
        for row in rows:
            candidate_pose = row.get("pose") or {}
            candidate_goal = (
                float(candidate_pose.get("x")),
                float(candidate_pose.get("y")),
                math.radians(float(candidate_pose.get("yaw_deg"))),
            )
            try:
                candidate_plan = _plan_from_measured_pose(
                    pose,
                    candidate_goal,
                    budget,
                    telemetry_candidate,
                    entry_route_length_m=row.get("route_length_m"),
                )
            except Exception as error:  # noqa: BLE001 - fail closed
                attempts.append(
                    {
                        "candidate_id": row.get("candidate_id"),
                        "staging_pose": candidate_goal,
                        "ok": False,
                        "reasons": [
                            f"plan_error:{type(error).__name__}:{error}"
                        ],
                    }
                )
                continue
            attempt = {
                "candidate_id": row.get("candidate_id"),
                "family": row.get("family"),
                "staging_pose": [
                    round(candidate_goal[0], 6),
                    round(candidate_goal[1], 6),
                    round(candidate_goal[2], 6),
                ],
                "entry_route_length_m": row.get("route_length_m"),
                "staging_required_steer_deg": row.get("required_steer_deg"),
                "distance_from_current_m": row.get("distance_from_current_m"),
                "ok": bool(candidate_plan.ok),
                "reasons": list(candidate_plan.reasons)[:8],
            }
            # The same joint gate as the primary selection: a re-planned
            # alternative is only accepted when its executable Restaging
            # endpoint survives the Entry rebuild. No nominal-only bypass.
            if candidate_plan.ok and joint_evaluations < 2:
                joint_evaluations += 1
                joint = evaluate_joint_candidate(
                    task_id=TASK_ID,
                    nominal=nominal_from_staging_candidate(row),
                    current_pose=pose,
                    footprint=target.footprint,
                    obstacle_points=target.obstacle_points,
                    bay_polygon=target.bay_polygon,
                    entry_route_selector=builder,
                    closed_loop_evidence=fresh_evidence,
                    evidence_expectation=_entry_expectation(session, ego),
                    evidence_validity=alt_validity,
                    tolerances=EntryTolerances(),
                    budget=EntryBudget(),
                    telemetry=telemetry_candidate,
                    total_budget_m=float(
                        EntryBudget().max_total_distance_m
                    ),
                    boundary_clearance_m=float(
                        target.tolerances.boundary_clearance_m
                    ),
                    endpoint_scenarios=alt_scenarios,
                    evidence_deadline=evidence_deadline,
                    evidence_clock=enforcement_clock,
                    include_alignment_replan=False,
                    restaging_qualification=restaging_qualification_from_plan(
                        candidate_plan
                    ),
                )
                attempt["joint_status"] = joint.status
                attempt["joint_reasons"] = list(joint.reasons)[:6]
                attempt["joint_robust"] = joint.robust
            attempts.append(attempt)
            if attempt.get("joint_robust"):
                record["alternative_staging_attempts"] = attempts
                return {
                    "ok": True,
                    "plan": candidate_plan,
                    "goal_pose": candidate_goal,
                    "staging": row,
                    "source": "alternative_staging",
                    "joint": joint.to_metadata(),
                }
        record["alternative_staging_attempts"] = attempts
        return {
            "ok": False,
            "failure_class": "replan_infeasible",
            "reason": (
                "replan_infeasible:no_alternative_staging;"
                f"search_status={search.get('status')}"
            ),
            "alternative_attempts": attempts,
        }

    def _replan_from_measured_pose(pose, remaining_budget_m, goal_pose):
        """Rebuild the remaining reposition from the real stopped pose.

        The callback never reuses the invalidated plan, its phase endpoints or
        the pre-execution telemetry: the pose is the one the executor just read
        after the safe stop, and the steering evidence is re-measured from the
        live transactions before a new plan is offered.  The original staging
        goal is tried first; if it is no longer reachable under the unchanged
        limits, a bounded alternative staging search reconnects the *original*
        Entry target from the measured pose.
        """

        fresh_evidence, fresh_meta = _fresh_steering_evidence(
            out_dir=out_dir,
            session=session,
            ego=ego,
            bridge=bridge,
            calibration_only=bool(calibration_experiment_id_for_run),
            calibration_experiment_ids=(
                [calibration_experiment_id_for_run]
                if calibration_experiment_id_for_run
                else None
            ),
        )
        record.setdefault("replan_evidence", []).append(fresh_meta)
        if fresh_evidence is None or getattr(
            fresh_evidence, "support_envelope_deg", None
        ) is None:
            return {
                "ok": False,
                "failure_class": "pending_evidence",
                "reason": "telemetry_evidence_unavailable:"
                + str(fresh_meta.get("error") or "no measured support envelope"),
            }
        fresh_validity = evaluate_steering_evidence_validity(
            fresh_evidence,
            mode=EVIDENCE_MODE_LIVE,
            expectation=_entry_expectation(session, ego),
        )
        record.setdefault("replan_evidence_validity", []).append(
            fresh_validity.to_metadata()
        )
        if not fresh_validity.valid:
            return {
                "ok": False,
                "failure_class": "pending_evidence",
                "reason": "telemetry_evidence_stale_or_invalid:"
                + ",".join(fresh_validity.reasons[:4]),
            }
        fresh_telemetry = {
            "evidence_valid": True,
            "support_envelope_deg": fresh_evidence.support_envelope_deg,
            "forward_support_status": "MEASURED_AND_SUPPORTED",
            "reverse_support_status": "UNMEASURED_BY_RECORDER_CONTRACT",
            "reverse_support_envelope_deg": None,
            "source_id": getattr(fresh_evidence, "source_id", None),
            "captured_at": getattr(fresh_evidence, "captured_at", None),
        }
        if remaining_budget_m is None:
            return {
                "ok": False,
                "failure_class": "budget_unverifiable",
                "reason": "replan_budget_missing",
            }
        if type(remaining_budget_m) not in (int, float):
            return {
                "ok": False,
                "failure_class": "budget_unverifiable",
                "reason": "replan_budget_invalid",
            }
        budget = float(remaining_budget_m)
        if not math.isfinite(budget):
            return {
                "ok": False,
                "failure_class": "budget_unverifiable",
                "reason": "replan_budget_invalid",
            }
        if budget <= 0.0:
            return {
                "ok": False,
                "failure_class": "budget_exhausted",
                "reason": f"replan_budget_exhausted:{budget:.3f}m",
            }
        try:
            new_plan = _plan_from_measured_pose(
                pose, goal_pose, budget, fresh_telemetry
            )
        except Exception as error:  # noqa: BLE001 - fail closed
            return {
                "ok": False,
                "failure_class": "replan_infeasible",
                "reason": f"replan_error:{type(error).__name__}:{error}",
            }
        if new_plan.ok:
            # WP3: a replanned maneuver must re-earn joint qualification. The
            # start pose, topology, curvature, path and predicted delivery
            # endpoint can all change mid-execution; an identical goal pose is
            # NOT proof that the original joint qualification still holds.
            replan_nominal = replace(
                nominal_from_staging_candidate(selected_row),
                pose=(
                    float(goal_pose[0]),
                    float(goal_pose[1]),
                    float(goal_pose[2]),
                ),
            )
            replan_joint = evaluate_joint_candidate(
                task_id=TASK_ID,
                nominal=replan_nominal,
                current_pose=pose,
                footprint=target.footprint,
                obstacle_points=target.obstacle_points,
                bay_polygon=target.bay_polygon,
                entry_route_selector=builder,
                closed_loop_evidence=fresh_evidence,
                evidence_expectation=_entry_expectation(session, ego),
                evidence_validity=fresh_validity,
                tolerances=EntryTolerances(),
                budget=EntryBudget(),
                telemetry=fresh_telemetry,
                total_budget_m=float(
                    EntryBudget().max_total_distance_m
                ),
                boundary_clearance_m=float(
                    target.tolerances.boundary_clearance_m
                ),
                endpoint_scenarios=production_endpoint_scenarios(),
                include_alignment_replan=False,
                restaging_qualification=restaging_qualification_from_plan(
                    new_plan
                ),
            )
            record.setdefault("replan_joint_qualification", []).append(
                replan_joint.to_metadata()
            )
            if not replan_joint.robust:
                return {
                    "ok": False,
                    "failure_class": "replan_joint_qualification_failed",
                    "reason": (
                        "replan_joint_qualification_failed:"
                        + replan_joint.status
                    ),
                    "joint_status": replan_joint.status,
                }
            return {
                "ok": True,
                "plan": new_plan,
                "evidence": fresh_telemetry,
                "joint": replan_joint.to_metadata(),
            }
        original_reasons = list(new_plan.reasons)
        alternative = _search_alternative_staging(
            pose, fresh_evidence, fresh_telemetry, budget
        )
        if alternative.get("ok"):
            alternative["evidence"] = fresh_telemetry
            alternative["original_staging_reasons"] = original_reasons[:6]
            return alternative
        return {
            "ok": False,
            "failure_class": "replan_infeasible",
            "reason": (
                "replan_infeasible:"
                + ",".join(original_reasons[:4])
                + ";"
                + str(alternative.get("reason"))
            ),
            "reasons": original_reasons,
            "alternative_search": alternative,
        }

    if _authorization_inactive():
        record["reason"] = "alignment_authorization_inactive"
        record["authorization_gate"] = "pre_execution"
        return {
            "ok": False,
            "reason": record["reason"],
            "record": record,
            "target": target,
            "measurement": measurement,
            "state": state,
            "samples": samples,
            "trace_poses": all_trace_poses,
        }
    try:
        execution = execute_reposition_plan(
            session=session,
            ego=ego,
            target=relocated_target,
            plan=selected_plan,
            host_client=host_client,
            bridge=bridge,
            out_dir=out_dir,
            request_prefix=f"{TASK_ID}-rep",
            session_id=SESSION_ID,
            task_id=TASK_ID,
            parking_context=PARKING_CONTEXT,
            collision_events=collision_events,
            replan=_replan_from_measured_pose,
            max_replans=2,
            # plan_reposition accepts the maneuver under the joint Entry +
            # Alignment envelope (15 + 6 m); the executor must use the same
            # envelope or a feasible plan becomes un-finishable at replan time.
            total_budget_m=float(
                EntryBudget().max_total_distance_m
                + DEFAULT_ALIGNMENT_BUDGET_M
            ),
            phase_label="reposition",
            operator_abort=operator_abort,
        )
    finally:
        # The corrective Alignment rounds submit their own permits and rely on
        # the stage handler being installed. An unresolved execution forbids
        # this replacement (bridge guard) and is recorded, not bypassed.
        try:
            bridge.set_handler(alignment_handler)
        except Exception as error:  # noqa: BLE001 - preserve unresolved state
            record["set_handler_refused"] = (
                f"{type(error).__name__}: {error}"
            )

    record["execution"] = execution.get("record")
    record["recoveries"] = list(execution.get("recoveries") or ())
    record["replan_count"] = execution.get("replan_count")
    record["attempts"].extend(execution.get("attempts") or ())
    total_moved = float(execution.get("total_moved_m") or 0.0)
    reposition_trace_poses = [
        (float(x), float(y), float(yaw))
        for x, y, yaw in (execution.get("trace_poses") or ())
    ]
    if not reposition_trace_poses:
        reposition_trace_poses = [
            (current_state["x"], current_state["y"], current_state["yaw_rad"])
        ]
    record["executed"] = bool(execution.get("attempts"))
    execution_goal = execution.get("goal_pose")
    if execution_goal is not None:
        goal_tuple = (
            float(execution_goal[0]),
            float(execution_goal[1]),
            float(execution_goal[2]),
        )
        goal_moved = bool(
            math.hypot(
                goal_tuple[0] - planned_staging_pose[0],
                goal_tuple[1] - planned_staging_pose[1],
            )
            > 1e-3
            or abs(
                math.degrees(
                    wrap_angle(goal_tuple[2] - planned_staging_pose[2])
                )
            )
            > 0.5
        )
        if goal_moved:
            previous_goal = planned_staging_pose
            planned_staging_pose = goal_tuple
            try:
                relocated_target = _relocated_alignment_target(
                    target,
                    planned_staging_pose,
                    path_points=[
                        (x, y) for x, y, _yaw in reposition_trace_poses
                    ],
                )
            except Exception as error:  # noqa: BLE001 - fail closed
                record["reason"] = (
                    "alternative_staging_target_invalid:"
                    f"{type(error).__name__}:{error}"
                )
                try:
                    actual_measurement, actual_state, actual_samples = _measure(
                        session, ego, target
                    )
                except Exception:  # noqa: BLE001
                    actual_measurement, actual_state, actual_samples = (
                        measurement,
                        execution.get("state") or state,
                        samples,
                    )
                return {
                    "ok": False,
                    "reason": record["reason"],
                    "record": record,
                    "target": target,
                    "measurement": actual_measurement,
                    "state": actual_state,
                    "samples": actual_samples,
                    "trace_poses": [],
                    "reposition_trace_poses": reposition_trace_poses,
                }
            record["alternative_staging"] = {
                "from": [
                    round(previous_goal[0], 6),
                    round(previous_goal[1], 6),
                    round(previous_goal[2], 6),
                ],
                "to": [
                    round(planned_staging_pose[0], 6),
                    round(planned_staging_pose[1], 6),
                    round(planned_staging_pose[2], 6),
                ],
                "source": "measured_pose_replan",
            }
            record["relocated_alignment_target"] = (
                relocated_target.to_metadata()
            )
            last_recovery = (
                (execution.get("recoveries") or ())[-1]
                if execution.get("recoveries")
                else {}
            )
            decision = last_recovery.get("replan_decision") or {}
            if decision.get("staging"):
                record["selected_staging"] = decision["staging"]
    if not execution.get("ok"):
        record["reason"] = str(execution.get("reason"))
        record["execution_failure_class"] = execution.get("failure_class")
        record["execution_unresolved"] = bool(
            execution.get("unresolved")
            or execution.get("failure_class") == "execution_unresolved"
        )
        record["execution_pending_evidence"] = bool(
            execution.get("pending_evidence")
        )
        try:
            actual_measurement, actual_state, actual_samples = _measure(
                session, ego, relocated_target
            )
        except Exception:  # noqa: BLE001 - keep the executor's real state
            actual_measurement, actual_state, actual_samples = (
                measurement,
                execution.get("state") or state,
                samples,
            )
        return {
            "ok": False,
            "reason": record["reason"],
            "record": record,
            "target": relocated_target,
            "measurement": actual_measurement,
            "state": actual_state,
            "samples": actual_samples,
            "trace_poses": [],
            "reposition_trace_poses": reposition_trace_poses,
        }

    record["total_moved_m"] = round(total_moved, 4)
    endpoint_pose = _state(session, ego)
    endpoint_error = math.hypot(
        endpoint_pose["x"] - planned_staging_pose[0],
        endpoint_pose["y"] - planned_staging_pose[1],
    )
    endpoint_heading_error = abs(
        math.degrees(
            wrap_angle(endpoint_pose["yaw_rad"] - planned_staging_pose[2])
        )
    )
    record["endpoint"] = {
        "pose": {
            "x": endpoint_pose["x"],
            "y": endpoint_pose["y"],
            "yaw_deg": endpoint_pose["yaw_deg"],
        },
        "position_error_m": round(endpoint_error, 4),
        "heading_error_deg": round(endpoint_heading_error, 4),
    }
    # Corrective Alignment at the searched pose (same identity/tolerances).
    post_measurement, post_state, post_samples = _measure(
        session, ego, relocated_target
    )
    alignment_trace_poses = [
        (endpoint_pose["x"], endpoint_pose["y"], endpoint_pose["yaw_rad"])
    ]
    record["reposition_trace_poses"] = [
        [round(x, 4), round(y, 4), round(yaw, 6)]
        for x, y, yaw in reposition_trace_poses
    ]
    post_budget = AlignmentBudget(max_rounds=4)
    normal_route = plan_alignment_round(
        relocated_target,
        post_measurement,
        budget=post_budget,
        round_index=1,
        region_margin_m=region_margin_m,
        max_lateral_worsening_m=max_lateral_worsening_m,
    )
    lateral_correction = None
    if _lateral_correction_required(
        relocated_target, post_measurement, normal_route
    ):
        lateral_correction = _run_lateral_correction(
            session=session,
            ego=ego,
            target=relocated_target,
            binding=binding,
            measurement=post_measurement,
            budget=post_budget,
            collision_events=collision_events,
            round_records=round_records,
            host_client=host_client,
            bridge=bridge,
            alignment_handler=alignment_handler,
            out_dir=out_dir,
            telemetry={
                "evidence_valid": evidence is not None,
                "support_envelope_deg": getattr(
                    evidence, "support_envelope_deg", None
                ),
                "source_id": getattr(evidence, "source_id", None),
            },
            operator_abort=operator_abort,
        )
        record["lateral_correction"] = lateral_correction["record"]
        if lateral_correction.get("executed"):
            post_measurement = lateral_correction["measurement"]
            post_state = lateral_correction["state"]
            post_samples = lateral_correction["samples"]
            post_budget = lateral_correction["budget"]
            alignment_trace_poses.append(
                (
                    post_state["x"],
                    post_state["y"],
                    post_state["yaw_rad"],
                )
            )
            if not lateral_correction["ok"] and (
                abs(post_measurement.lateral_error_m)
                > relocated_target.tolerances.lateral_m
            ):
                record["reason"] = (
                    "lateral_correction_failed:"
                    + str(lateral_correction.get("reason"))
                )
                return {
                    "ok": False,
                    "reason": record["reason"],
                    "record": record,
                    "target": relocated_target,
                    "measurement": post_measurement,
                    "state": post_state,
                    "samples": post_samples,
                    "trace_poses": [],
                    "reposition_trace_poses": reposition_trace_poses,
                }
        elif not lateral_correction["ok"]:
            record["reason"] = (
                "lateral_correction_infeasible:"
                + str(lateral_correction.get("reason"))
            )
            return {
                "ok": False,
                "reason": record["reason"],
                "record": record,
                "target": relocated_target,
                "measurement": post_measurement,
                "state": post_state,
                "samples": post_samples,
                "trace_poses": [],
                "reposition_trace_poses": reposition_trace_poses,
            }
    round_records_start = len(round_records)
    correction = _run_post_reposition_alignment(
        session=session,
        ego=ego,
        target=relocated_target,
        binding=binding,
        measurement=post_measurement,
        collision_events=collision_events,
        budget=post_budget,
        round_records=round_records,
        trace_poses=alignment_trace_poses,
        host_client=host_client,
        bridge=bridge,
        max_rounds=4,
        region_margin_m=region_margin_m,
        max_lateral_worsening_m=max_lateral_worsening_m,
        operator_abort=operator_abort,
    )
    record["post_reposition_alignment"] = {
        "ok": correction["ok"],
        "reason": correction.get("reason"),
        "loop_status": correction.get("loop_status"),
        "rounds_used": len(round_records) - round_records_start,
        "budget": correction.get("budget") or post_budget.to_metadata(),
        "phases": correction.get("phases") or [],
        "final_measurement": correction.get("final_measurement"),
    }
    if not correction["ok"]:
        record["reason"] = (
            "post_reposition_alignment_failed:" + str(correction.get("reason"))
        )
        # Report the real pose the vehicle actually stopped at, not the state
        # read before the failed phase. run-23 reported a pre-phase pose while
        # the measured phase had ended 1.4 m away.
        actual_measurement, actual_state, actual_samples = _measure(
            session, ego, relocated_target
        )
        record["post_reposition_alignment"]["actual_after_failure"] = {
            "measurement": actual_measurement.to_metadata(),
            "state": {
                "x": actual_state["x"],
                "y": actual_state["y"],
                "yaw_deg": actual_state["yaw_deg"],
                "speed": actual_state["speed"],
            },
        }
        return {
            "ok": False,
            "reason": record["reason"],
            "record": record,
            "target": relocated_target,
            "measurement": actual_measurement,
            "state": actual_state,
            "samples": actual_samples,
            "trace_poses": [],
            "reposition_trace_poses": reposition_trace_poses,
        }
    final_measurement, final_state, final_samples = _measure(
        session, ego, relocated_target
    )
    final_verification = verify_alignment(
        relocated_target,
        binding=binding,
        measurement=final_measurement,
        collision_count=len(collision_events),
    )
    entry_feasibility, evidence_meta = _evaluate_entry_feasibility_live(
        target=relocated_target,
        pose=(final_state["x"], final_state["y"], final_state["yaw_rad"]),
        out_dir=out_dir,
        session=session,
        ego=ego,
        bridge=bridge,
    )
    record["entry_feasibility_after_reposition"] = entry_feasibility.to_metadata()
    record["steering_evidence_after_reposition"] = evidence_meta
    entry_feasibility_decision = classify_post_restage_entry_feasibility(
        entry_feasibility, evidence_meta
    )
    post_authorization_active = not _authorization_inactive()
    post_deadline_expired = _deadline_expired()
    post_execution_gate_reason = None
    if entry_feasibility_decision != POST_RESTAGE_FEASIBILITY_DEFINITIVE_INFEASIBLE:
        if not post_authorization_active:
            post_execution_gate_reason = "alignment_authorization_inactive"
        elif post_deadline_expired:
            post_execution_gate_reason = (
                "telemetry_evidence_expired_after_restage"
            )
    record["entry_feasibility_decision"] = entry_feasibility_decision
    record["post_execution_revalidation"] = {
        "schema": "vln.carla.post_restage_execution_revalidation.v1",
        "measured_pose": {
            "x": final_state["x"],
            "y": final_state["y"],
            "yaw_rad": final_state.get("yaw_rad"),
            "yaw_deg": final_state.get("yaw_deg"),
            "speed": final_state.get("speed"),
            "frame": final_state.get("frame"),
        },
        "fresh_evidence": dict(evidence_meta),
        "feasibility_decision": entry_feasibility_decision,
        "evidence_status": getattr(entry_feasibility, "evidence_status", None),
        "execution_ready": getattr(entry_feasibility, "execution_ready", None),
        "required_steer_deg": getattr(
            entry_feasibility, "required_steer_deg", None
        ),
        "support_envelope_deg": getattr(
            entry_feasibility, "support_envelope_deg", None
        ),
        "authorization_active": post_authorization_active,
        "deadline_expired": post_deadline_expired,
        "gate_reason": post_execution_gate_reason,
    }
    ok, finalize_reason = finalize_restage_recovery(
        loop_status=str(correction.get("loop_status") or ""),
        final_verification_completed=final_verification.completed,
        entry_feasibility_ok=None,
        stopped=(
            final_state["speed"] < relocated_target.tolerances.stop_speed_mps
        ),
        collision_count=len(collision_events),
        entry_feasibility_status=entry_feasibility_decision,
    )
    if ok and post_execution_gate_reason is not None:
        ok = False
        finalize_reason = post_execution_gate_reason
    record["restage_finalize_reason"] = finalize_reason
    record["ok"] = ok
    if not ok:
        if finalize_reason == "final_alignment_verification_failed":
            record["reason"] = (
                "final_verification:"
                + ",".join(final_verification.reasons)
            )
        elif finalize_reason == "vehicle_not_stopped_after_restage":
            record["reason"] = "vehicle_not_stopped_after_reposition"
        elif str(finalize_reason or "").startswith("restage_collision"):
            record["reason"] = str(finalize_reason)
        else:
            record["reason"] = str(finalize_reason or "restage_not_completed")
    return {
        "ok": ok,
        "reason": record["reason"],
        "record": record,
        "target": relocated_target,
        "measurement": final_measurement,
        "state": final_state,
        "samples": final_samples,
        "entry_final": entry_feasibility,
        "trace_poses": alignment_trace_poses,
        "reposition_trace_poses": reposition_trace_poses,
    }


def _run_entry_recovery(
    *,
    session,
    ego,
    target,
    authorization,
    budget: AlignmentBudget,
    reference_measurement,
    measurement,
    state: dict,
    samples: list[dict],
    collision_events: list[dict],
    round_records: list[dict],
    all_trace_poses: list[tuple[float, float, float]],
    host_client,
    bridge,
    max_attempts: int,
    experiment: DriverExperiment | None = None,
) -> dict:
    record = {
        "schema": "vln.parking.entry_recovery.v1",
        "skill": SKILL_ID,
        "enabled": True,
        "max_attempts": max_attempts,
        "attempts": [],
        "ok": False,
        "reason": None,
        "completion_policy": "final_verification_and_entry_feasibility",
        "note": (
            "cumulative alignment improvement is recorded per attempt; for a "
            "recovery it is evidence, not a completion blocker, because the "
            "final verification and production Entry route are authoritative"
        ),
    }
    current_measurement = measurement
    current_state = state
    current_samples = samples
    for attempt_index in range(1, max_attempts + 1):
        before = evaluate_entry_start_feasibility(
            target=target,
            pose=(
                current_state["x"],
                current_state["y"],
                current_state["yaw_rad"],
            ),
            task_id=TASK_ID,
        )
        if before.ok:
            record["ok"] = True
            record["reason"] = "Entry route is feasible at the current pose"
            break
        if not authorization.is_active(
            task_id=TASK_ID,
            target_id=target.target_id,
            bay_id=target.bay_id,
            slot_node_id=target.slot_node_id,
            approach_node_id=target.approach_node_id,
        ):
            record["reason"] = "alignment_authorization_inactive"
            break
        if budget.max_rounds - budget.rounds_used < 2:
            record["reason"] = "recovery_phase_budget_exhausted"
            break
        plan = plan_restage(
            target=target,
            measurement=current_measurement,
            budget=budget,
            reference_measurement=reference_measurement,
            task_id=TASK_ID,
        )
        attempt_record = {
            "attempt": attempt_index,
            "entry_before": before.to_metadata(),
            "restage": plan.to_metadata(),
            "phases": [],
            "entry_after": None,
            "overall_improvement": None,
        }
        record["attempts"].append(attempt_record)
        if not plan.ok:
            record["reason"] = plan.reason
            break

        current_state = _state(session, ego)
        phase_results: list[dict] = []
        for phase_index, planned_phase in enumerate(plan.phases):
            if not budget.can_start_round:
                phase_results.append(
                    {"ok": False, "reason": "recovery_phase_budget_exhausted"}
                )
                break
            phase = planned_phase
            if phase_index == 1:
                phase = plan_forward_phase(
                    target=target,
                    start_pose=(
                        current_state["x"],
                        current_state["y"],
                        current_state["yaw_rad"],
                    ),
                    budget=budget,
                )
                if phase is None:
                    phase_results.append(
                        {
                            "ok": False,
                            "reason": "forward_phase_not_usable_from_actual_pose",
                        }
                    )
                    break
            phase_target = (
                target
                if not phase.reverse
                else replace(
                    target,
                    reference_heading_rad=phase.heading_target_rad,
                )
            )
            result = _execute_restage_phase(
                session=session,
                ego=ego,
                target=target,
                phase=phase,
                phase_target=phase_target,
                round_index=budget.rounds_used + 1,
                budget=budget,
                current_state=current_state,
                collision_events=collision_events,
                all_trace_poses=all_trace_poses,
                host_client=host_client,
                bridge=bridge,
                experiment=experiment,
            )
            attempt_record["phases"].append(
                result.get("phase_record")
                or {
                    "recovery": True,
                    "phase": phase.phase,
                    "ok": False,
                    "reason": result.get("reason"),
                    "plan": result.get("plan"),
                    "preflight": result.get("preflight"),
                }
            )
            if result.get("phase_record"):
                round_records.append(result["phase_record"])
            phase_results.append(result)
            if not result["ok"]:
                break
            budget = result["budget"]
            current_measurement = result["measurement"]
            current_state = result["state"]
            current_samples = result["samples"]

        if phase_results and not phase_results[-1].get("ok"):
            record["reason"] = phase_results[-1].get("reason")
            break

        after = evaluate_entry_start_feasibility(
            target=target,
            pose=(
                current_state["x"],
                current_state["y"],
                current_state["yaw_rad"],
            ),
            task_id=TASK_ID,
        )
        overall_ok, overall_reasons = alignment_overall_improved(
            target,
            initial=reference_measurement,
            final=current_measurement,
        )
        attempt_record["entry_after"] = after.to_metadata()
        attempt_record["overall_improvement"] = {
            "ok": overall_ok,
            "reasons": list(overall_reasons),
        }
        if after.ok:
            record["ok"] = True
            record["overall_improvement_ok"] = overall_ok
            record["reason"] = (
                "restage restored the production Entry route; cumulative "
                "alignment improvement is recorded as evidence"
            )
            break

    if not record["ok"] and record.get("reason") is None:
        record["reason"] = (
            "Entry route remained infeasible after the bounded restage"
        )
    final = evaluate_entry_start_feasibility(
        target=target,
        pose=(
            current_state["x"],
            current_state["y"],
            current_state["yaw_rad"],
        ),
        task_id=TASK_ID,
    )
    record["entry_final"] = final.to_metadata()
    record["budget"] = budget.to_metadata()
    return {
        "ok": record["ok"],
        "reason": record.get("reason"),
        "measurement": current_measurement,
        "state": current_state,
        "samples": current_samples,
        "record": record,
        "budget": budget,
        "entry_final": final,
    }


CALIBRATION_STAGING_POSITION_TOLERANCE_M = 0.25
CALIBRATION_STAGING_HEADING_TOLERANCE_DEG = 5.0


def _calibration_start_pose_request_from_sources(
    cli_value: Any,
    runtime_value: Any,
) -> Any:
    """Resolve the typed calibration start-pose request fail-closed."""

    if cli_value is not None and runtime_value is not None:
        raise cal_start.CalibrationStartPoseError(
            "calibration start pose supplied twice (CLI and runtime)"
        )
    value = cli_value if cli_value is not None else runtime_value
    if value is None:
        return None
    if isinstance(value, cal_start.CalibrationStartPoseRequest):
        return value
    if isinstance(value, Mapping):
        return cal_start.parse_calibration_start_pose_request(value)
    if isinstance(value, (str, Path)):
        return cal_start.load_calibration_start_pose_request(value)
    raise cal_start.CalibrationStartPoseError(
        "calibration start pose must be a JSON request path or mapping"
    )


def _capture_calibration_scene_observation(
    *,
    session,
    ego,
    target,
    request,
    run_id: str,
    phase: str,
):
    """Capture fresh read-only scene + occupancy evidence after/around staging."""

    from vln.carla.alignment_scene_preflight import capture_alignment_scene
    from vln.carla.live_planning import (
        capture_live_occupancy,
        obstacle_points_from_live_grid,
    )

    captured_at = _utc_now()
    scene_capture = capture_alignment_scene(
        session.world,
        carla,
        ego=ego,
        session=session,
        captured_at_utc=captured_at,
        fixed_dt=FIXED_DT,
        controller_parameters=ALIGNMENT_CONTROLLER_PARAMETERS,
        run_id=run_id,
    )
    state = _state(session, ego)
    snapshot = scene_capture.snapshot
    map_name = scene_capture.map_name or str(session.world.get_map().name)
    ego_id = getattr(ego, "id", None)
    ego_actor_id = int(ego_id) if type(ego_id) is int else None
    timestamp = _utc_now()
    live_capture = capture_live_occupancy(
        session.world,
        carla,
        target=target,
        scene_id=f"{map_name}:{snapshot.snapshot_id}",
        run_id=f"{run_id}-{phase}-occupancy",
        timestamp_utc=timestamp,
        ego_x=float(state["x"]),
        ego_y=float(state["y"]),
        ego_yaw_rad=float(state["yaw_rad"]),
        ego_actor_id=ego_actor_id,
    )
    obstacle_geometry = obstacle_points_from_live_grid(
        live_capture.grid,
        ego_pose=(
            float(state["x"]),
            float(state["y"]),
            float(state["yaw_rad"]),
        ),
        ego_footprint=target.footprint,
        ego_margin_m=0.2,
    )
    observation = cal_start.build_calibration_scene_observation(
        request=request,
        ego_state=state,
        scene_capture=scene_capture,
        occupancy_capture=live_capture,
        obstacle_geometry=obstacle_geometry,
        source=(
            "vln.carla.alignment_scene_preflight.capture_alignment_scene + "
            "vln.carla.live_planning.capture_live_occupancy"
        ),
        phase=phase,
    )
    return observation, obstacle_geometry


def _calibration_observation_identities(session, ego) -> tuple[str, str]:
    vehicle_id = str(getattr(ego, "type_id", "") or "")
    try:
        map_name = str(session.world.get_map().name or "")
    except Exception:  # noqa: BLE001 - fail closed
        map_name = ""
    return vehicle_id, map_name


def _calibration_observation_valid(
    observation,
    *,
    request,
    staging_final_frame: int,
    staging_completed_at_utc: str,
    session,
    ego,
    stop_speed_mps: float,
    require_staging_pose: bool = True,
    expected_phase: Optional[str] = None,
) -> tuple[bool, list[str]]:
    vehicle_id, map_name = _calibration_observation_identities(session, ego)
    if not vehicle_id.strip() or not map_name.strip():
        return False, [
            "calibration_expected_identity_unavailable:"
            f"vehicle={vehicle_id!r},map={map_name!r}"
        ]
    try:
        return cal_start.validate_calibration_scene_observation(
            observation,
            request=request,
            staging_final_frame=staging_final_frame,
            staging_completed_at_utc=staging_completed_at_utc,
            expected_vehicle_id=vehicle_id,
            expected_map_name=map_name,
            stop_speed_mps=stop_speed_mps,
            require_staging_pose=require_staging_pose,
            expected_phase=expected_phase,
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return False, [
            f"calibration_observation_validation_exception:"
            f"{type(error).__name__}:{error}"
        ]


def _calibration_non_ego_actor_signature(observation) -> dict:
    """Stable non-ego dynamic actor geometry summary for change detection."""

    actors: dict[str, dict] = {}
    for record in (getattr(observation, "dynamic_actor_geometry", ()) or ()):
        if not isinstance(record, Mapping):
            continue
        if record.get("is_ego") is True:
            continue
        actor_id = record.get("actor_id")
        key = (
            str(actor_id)
            if actor_id is not None
            else str(
                record.get("geometry_ref")
                or record.get("identity_key")
                or "unknown"
            )
        )
        footprint = (
            record.get("ground_footprint_xy_m")
            or record.get("ground_footprint")
            or ()
        )
        points: list[tuple[float, float]] = []
        if isinstance(footprint, (list, tuple)):
            for point in footprint:
                if not isinstance(point, (list, tuple)) or len(point) < 2:
                    continue
                try:
                    points.append(
                        (round(float(point[0]), 3), round(float(point[1]), 3))
                    )
                except (TypeError, ValueError):
                    continue
        actors[key] = {
            "type_id": str(record.get("type_id") or ""),
            "role_name": str(record.get("role_name") or ""),
            "kind": str(record.get("kind") or ""),
            "is_alive": record.get("is_alive"),
            "footprint": tuple(points),
        }
    return actors


def _calibration_dynamic_geometry_changes(
    before_observation,
    after_observation,
) -> tuple[bool, list[str]]:
    """Detect non-ego actor or occupancy geometry changes after calibration."""

    before = _calibration_non_ego_actor_signature(before_observation)
    after = _calibration_non_ego_actor_signature(after_observation)
    reasons: list[str] = []
    for key in sorted(set(before) | set(after)):
        if key not in before:
            reasons.append(f"actor_added:{key}")
        elif key not in after:
            reasons.append(f"actor_removed:{key}")
        elif before[key] != after[key]:
            reasons.append(f"actor_geometry_changed:{key}")
    return bool(reasons), reasons


def _calibration_start_pose_failure(
    *,
    target,
    reason: str,
    out_dir: Path,
    base: dict,
    exit_code: int = 3,
    entry_authorization_id: str = "none",
) -> int:
    return _refusal(
        target=target,
        decision=AlignmentStage.SAFE_STOP,
        reason=reason,
        out_dir=out_dir,
        base=base,
        exit_code=exit_code,
        entry_authorization_id=entry_authorization_id,
    )


def _run_calibration_start_pose_only(
    *,
    session,
    ego,
    target,
    binding,
    request,
    authorization,
    out_dir: Path,
    base: dict,
    host_client,
    bridge,
    collision_events: list[dict],
    operator_abort,
    alignment_handler,
    ensure_kernel_runtime: Callable[[], None],
    continuation: Optional[dict] = None,
    capture_post_calibration_reobservation: bool = False,
) -> int:
    """Safe staging -> fresh reobservation -> unchanged calibration -> terminal.

    Calibration-only: normalization of alignment reference verification is
    deliberately bypassed, but every staging/qualification/authorization gate
    remains in force and Entry/parking completion is never reported.  When
    ``continuation`` is supplied the function stops before the calibration-only
    terminal writes and returns the verified live calibration state/evidence
    in that mapping so the caller can continue in the same production session.
    """

    entry_auth_id = getattr(authorization, "entry_authorization_id", "none")
    base["parking_completed"] = False
    base["entry_executed"] = False
    if continuation is None:
        base["calibration_only_start_pose"] = {
            "enabled": True,
            "request": request.to_metadata(),
            "normal_alignment_reference_bypassed": True,
            "entry_executed": False,
            "parking_completed": False,
        }
    else:
        base["calibration_start_pose_continuous"] = {
            "enabled": True,
            "request": request.to_metadata(),
            "continuous_after_calibration": True,
            "entry_executed": False,
            "parking_completed": False,
        }
    if is_simulation_motion_client(host_client):
        return _calibration_start_pose_failure(
            target=target,
            reason="calibration_start_pose_simulation_mode_forbidden",
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    channel = _validate_operator_abort_channel(operator_abort)
    base["calibration_start_pose_operator_abort_channel"] = channel
    if not channel.get("available"):
        return _calibration_start_pose_failure(
            target=target,
            reason=channel.get("reason")
            or "operator_abort_channel_unavailable",
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    if channel.get("abort_requested"):
        return _calibration_start_pose_failure(
            target=target,
            reason="operator_abort_requested",
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    stop_speed = float(
        getattr(getattr(target, "tolerances", None), "stop_speed_mps", STOP_SPEED_MPS)
    )
    initial_state = _state(session, ego)
    if float(initial_state.get("speed", 0.0)) >= stop_speed:
        return _calibration_start_pose_failure(
            target=target,
            reason=(
                "calibration_start_pose_vehicle_not_stopped:"
                f"{initial_state.get('speed')}>={stop_speed}"
            ),
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    # Fresh pre-staging scene/occupancy observation for safe route planning.
    # It is never reused as post-staging qualification evidence.
    try:
        pre_observation, pre_obstacle_geometry = (
            _capture_calibration_scene_observation(
                session=session,
                ego=ego,
                target=target,
                request=request,
                run_id=out_dir.name,
                phase="pre_staging",
            )
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return _calibration_start_pose_failure(
            target=target,
            reason=(
                "calibration_pre_staging_capture_failed:"
                f"{type(error).__name__}:{error}"
            ),
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    pre_valid, pre_reasons = _calibration_observation_valid(
        pre_observation,
        request=request,
        staging_final_frame=int(initial_state["frame"]),
        staging_completed_at_utc=pre_observation.scene_captured_at_utc,
        session=session,
        ego=ego,
        stop_speed_mps=stop_speed,
        require_staging_pose=False,
    )
    base["calibration_pre_staging_reobservation"] = {
        "observation": pre_observation.to_metadata(),
        "validation_ok": pre_valid,
        "reasons": pre_reasons,
    }
    _write_json(
        out_dir / "calibration_reobservation_pre_staging.json",
        pre_observation.to_metadata(),
    )
    if not pre_valid:
        return _calibration_start_pose_failure(
            target=target,
            reason=(
                "calibration_pre_staging_reobservation_invalid:"
                + ", ".join(pre_reasons)
            ),
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    planning_target = cal_start.with_calibration_scene_target(
        target,
        request=request,
        observation=pre_observation,
        phase_label="calibration_start_pose_staging",
    )
    try:
        pre_dynamic_constraint = cal_start.build_calibration_dynamic_constraint(
            pre_observation
        )
        plan = cal_start.plan_calibration_staging(
            current_pose=(
                float(initial_state["x"]),
                float(initial_state["y"]),
                float(initial_state["yaw_rad"]),
            ),
            request=request,
            target=planning_target,
            observation=pre_observation,
            dynamic_constraint=pre_dynamic_constraint,
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return _calibration_start_pose_failure(
            target=target,
            reason=(
                "calibration_staging_plan_failed:"
                f"{type(error).__name__}:{error}"
            ),
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    staging_record: dict = {
        "schema": "vln.carla.calibration_start_pose.staging.v1",
        "request": request.to_metadata(),
        "pre_staging_reobservation": pre_observation.to_metadata(),
        "pre_obstacle_geometry": pre_obstacle_geometry,
        "plan": plan.to_metadata(),
        "execution": None,
        "final_state": None,
        "staging_completed_at_utc": None,
        "ok": False,
        "reason": None,
    }
    if not getattr(plan, "ok", False):
        staging_record["reason"] = (
            "calibration_staging_route_infeasible:"
            + ",".join(str(item) for item in getattr(plan, "reasons", ()) or ())
        )
        base["calibration_staging"] = staging_record
        _write_json(out_dir / "calibration_staging.json", staging_record)
        return _calibration_start_pose_failure(
            target=target,
            reason=staging_record["reason"],
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    ensure_kernel_runtime()
    try:
        execution = execute_reposition_plan(
            session=session,
            ego=ego,
            target=planning_target,
            plan=plan,
            host_client=host_client,
            bridge=bridge,
            out_dir=out_dir,
            request_prefix=f"{TASK_ID}-calstage",
            session_id=str(SESSION_ID or ""),
            task_id=TASK_ID,
            parking_context={
                "task_id": TASK_ID,
                "session_id": SESSION_ID,
                "stage": "calibration_start_pose_staging",
            },
            collision_events=collision_events,
            terminal_position_tolerance_m=(
                CALIBRATION_STAGING_POSITION_TOLERANCE_M
            ),
            terminal_heading_tolerance_deg=(
                CALIBRATION_STAGING_HEADING_TOLERANCE_DEG
            ),
            operator_abort=operator_abort,
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        execution = {
            "ok": False,
            "reason": f"calibration_staging_execution_exception:{type(error).__name__}:{error}",
            "record": {},
        }
    staging_record["execution"] = execution
    if not execution.get("ok"):
        staging_record["reason"] = (
            "calibration_staging_execution_failed:"
            + str(execution.get("reason"))
        )
        try:
            _, post_state, _, post_error = _post_calibration_alignment_state(
                session=session, ego=ego, target=target
            )
        except Exception as error:  # noqa: BLE001
            post_state, post_error = None, f"{type(error).__name__}:{error}"
        staging_record["post_failure_state"] = post_state
        staging_record["post_failure_error"] = post_error
        base["calibration_staging"] = staging_record
        _write_json(out_dir / "calibration_staging.json", staging_record)
        return _calibration_start_pose_failure(
            target=target,
            reason=staging_record["reason"],
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    staging_completed_at_utc = _utc_now()
    final_state = _state(session, ego)
    if float(final_state.get("speed", 0.0)) >= stop_speed:
        staging_record["reason"] = (
            "calibration_staging_arrival_not_stopped:"
            f"{final_state.get('speed')}>={stop_speed}"
        )
        base["calibration_staging"] = staging_record
        _write_json(out_dir / "calibration_staging.json", staging_record)
        return _calibration_start_pose_failure(
            target=target,
            reason=staging_record["reason"],
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    staging_record["final_state"] = final_state
    staging_record["staging_completed_at_utc"] = staging_completed_at_utc
    staging_record["ok"] = True
    base["calibration_staging"] = staging_record
    _write_json(out_dir / "calibration_staging.json", staging_record)

    # Fresh post-staging reobservation: never reuse pre-staging geometry.
    try:
        post_observation, post_obstacle_geometry = (
            _capture_calibration_scene_observation(
                session=session,
                ego=ego,
                target=target,
                request=request,
                run_id=out_dir.name,
                phase="post_staging",
            )
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return _calibration_start_pose_failure(
            target=target,
            reason=(
                "calibration_post_staging_reobservation_invalid:"
                f"capture_failed:{type(error).__name__}:{error}"
            ),
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    staging_frame = final_state.get("frame")
    post_valid, post_reasons = _calibration_observation_valid(
        post_observation,
        request=request,
        staging_final_frame=(
            int(staging_frame) if type(staging_frame) is int else -1
        ),
        staging_completed_at_utc=staging_completed_at_utc,
        session=session,
        ego=ego,
        stop_speed_mps=stop_speed,
    )
    base["calibration_reobservation"] = {
        "observation": post_observation.to_metadata(),
        "obstacle_geometry": post_obstacle_geometry,
        "validation_ok": post_valid,
        "reasons": post_reasons,
    }
    _write_json(
        out_dir / "calibration_reobservation_post_staging.json",
        post_observation.to_metadata(),
    )
    if not post_valid:
        return _calibration_start_pose_failure(
            target=target,
            reason=(
                "calibration_post_staging_reobservation_invalid:"
                + ", ".join(post_reasons)
            ),
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    live_now = _state(session, ego)
    observed_ego = post_observation.ego_state
    if (
        live_now.get("frame") != observed_ego.get("frame")
        or abs(float(live_now["x"]) - float(observed_ego["x"])) > 1e-3
        or abs(float(live_now["y"]) - float(observed_ego["y"])) > 1e-3
        or abs(
            math.remainder(
                float(live_now["yaw_rad"]) - float(observed_ego["yaw_rad"]),
                2.0 * math.pi,
            )
        )
        > 1e-3
    ):
        return _calibration_start_pose_failure(
            target=target,
            reason="calibration_post_staging_state_changed_before_qualification",
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    qualification_target = cal_start.with_calibration_scene_target(
        target,
        request=request,
        observation=post_observation,
        phase_label="calibration_post_staging_qualification",
    )
    post_dynamic_constraint = cal_start.build_calibration_dynamic_constraint(
        post_observation
    )
    calibration_handler = alignment_handler or make_alignment_handler(
        session=session, ego=ego, out_dir=out_dir
    )
    try:
        acquisition = _ensure_steering_evidence_for_entry(
            session=session,
            ego=ego,
            target=qualification_target,
            target_demand_target=target,
            out_dir=out_dir,
            host_client=host_client,
            bridge=bridge,
            alignment_handler=calibration_handler,
            collision_events=collision_events,
            authorization=authorization,
            operator_abort=operator_abort,
            existing_evidence=None,
            existing_meta={
                "source": "unavailable",
                "error": "calibration_start_pose_requires_calibration",
            },
            existing_validity=None,
            evidence_was_probed=True,
            dynamic_obstacle_constraint=post_dynamic_constraint,
            dynamic_obstacle_observation=post_observation,
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        acquisition = {
            "ok": False,
            "skipped": False,
            "record": {
                "schema": "vln.carla.steering_evidence_acquisition.v1",
                "status": "SAFE_STOP",
                "reasons": [
                    "calibration_acquisition_exception:"
                    f"{type(error).__name__}:{error}"
                ],
            },
        }
    base["steering_calibration"] = acquisition.get("record")
    _write_json(
        out_dir / "steering_calibration.json",
        acquisition.get("record") or {},
    )
    if not acquisition.get("ok"):
        reasons = list(
            (acquisition.get("record") or {}).get("reasons") or ()
        )
        return _calibration_start_pose_failure(
            target=target,
            reason=(
                "steering_calibration_evidence_unavailable:"
                + (", ".join(str(item) for item in reasons) if reasons else "unknown")
            ),
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    calibration_executed = not bool(acquisition.get("skipped"))
    post_calibration_stopped_at_utc = _utc_now()
    post_measurement, post_state, post_samples, post_error = (
        _post_calibration_alignment_state(session=session, ego=ego, target=target)
    )
    if post_error is not None or post_measurement is None:
        return _calibration_start_pose_failure(
            target=target,
            reason=(
                "post_calibration_state_invalid:"
                + str(post_error or "measurement_unavailable")
            ),
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    post_verification = verify_alignment(
        target,
        binding=binding,
        measurement=post_measurement,
        collision_count=len(collision_events),
    )
    base["post_calibration_state_refresh"] = {
        "source": "fresh_carla_read_after_calibration",
        "ok": True,
        "error": None,
        "state_after": post_state,
        "measurement_after": post_measurement.to_metadata(),
    }
    base["post_calibration_verification"] = post_verification.to_metadata()
    base["collision_events"] = list(collision_events)
    post_calibration_reobservation_summary = None
    post_calibration_observation = None
    post_calibration_obstacle_geometry = None
    if continuation is not None or capture_post_calibration_reobservation:
        post_state_frame = (
            post_state.get("frame")
            if isinstance(post_state, Mapping)
            else None
        )
        if type(post_state_frame) is not int:
            return _calibration_start_pose_failure(
                target=target,
                reason="post_calibration_live_scene_frame_unavailable",
                out_dir=out_dir,
                base=base,
                entry_authorization_id=entry_auth_id,
            )
        try:
            (
                post_calibration_observation,
                post_calibration_obstacle_geometry,
            ) = _capture_calibration_scene_observation(
                session=session,
                ego=ego,
                target=target,
                request=request,
                run_id=out_dir.name,
                phase="post_calibration",
            )
        except Exception as error:  # noqa: BLE001 - fail closed
            return _calibration_start_pose_failure(
                target=target,
                reason=(
                    "calibration_post_calibration_reobservation_invalid:"
                    f"capture_failed:{type(error).__name__}:{error}"
                ),
                out_dir=out_dir,
                base=base,
                entry_authorization_id=entry_auth_id,
            )
        post_cal_valid, post_cal_reasons = _calibration_observation_valid(
            post_calibration_observation,
            request=request,
            staging_final_frame=post_state_frame,
            staging_completed_at_utc=post_calibration_stopped_at_utc,
            session=session,
            ego=ego,
            stop_speed_mps=stop_speed,
            require_staging_pose=False,
            expected_phase="post_calibration",
        )
        live_now = _state(session, ego)
        observed_ego = post_calibration_observation.ego_state
        consistency_reasons: list[str] = []
        if live_now.get("frame") != observed_ego.get("frame"):
            consistency_reasons.append(
                f"ego_frame:{live_now.get('frame')}!={observed_ego.get('frame')}"
            )
        if live_now.get("frame") != post_state_frame:
            consistency_reasons.append(
                f"frame:{live_now.get('frame')}!={post_state_frame}"
            )
        try:
            if abs(float(live_now["x"]) - float(observed_ego["x"])) > 1e-3:
                consistency_reasons.append("ego_x")
            if abs(float(live_now["y"]) - float(observed_ego["y"])) > 1e-3:
                consistency_reasons.append("ego_y")
            if (
                abs(
                    math.remainder(
                        float(live_now["yaw_rad"])
                        - float(observed_ego["yaw_rad"]),
                        2.0 * math.pi,
                    )
                )
                > 1e-3
            ):
                consistency_reasons.append("ego_yaw")
        except (KeyError, TypeError, ValueError) as error:
            consistency_reasons.append(
                f"ego_state_invalid:{type(error).__name__}:{error}"
            )
        post_cal_consistent = not consistency_reasons
        dynamic_changed, dynamic_reasons = (
            _calibration_dynamic_geometry_changes(
                post_observation, post_calibration_observation
            )
        )
        base["calibration_post_calibration_reobservation"] = {
            "observation": post_calibration_observation.to_metadata(),
            "obstacle_geometry": post_calibration_obstacle_geometry,
            "validation_ok": post_cal_valid,
            "reasons": list(post_cal_reasons),
            "consistency_ok": post_cal_consistent,
            "consistency_reasons": list(consistency_reasons),
            "dynamic_actor_changed": bool(dynamic_changed),
            "dynamic_change_reasons": list(dynamic_reasons),
        }
        _write_json(
            out_dir / "calibration_reobservation_post_calibration.json",
            post_calibration_observation.to_metadata(),
        )
        if not post_cal_valid:
            return _calibration_start_pose_failure(
                target=target,
                reason=(
                    "calibration_post_calibration_reobservation_invalid:"
                    + ", ".join(post_cal_reasons)
                ),
                out_dir=out_dir,
                base=base,
                entry_authorization_id=entry_auth_id,
            )
        if not post_cal_consistent:
            return _calibration_start_pose_failure(
                target=target,
                reason=(
                    "calibration_post_calibration_state_changed_before_entry_feasibility:"
                    + ",".join(consistency_reasons)
                ),
                out_dir=out_dir,
                base=base,
                entry_authorization_id=entry_auth_id,
            )
        if dynamic_changed:
            return _calibration_start_pose_failure(
                target=target,
                reason=(
                    "calibration_post_occupancy_revalidation_required:"
                    + ",".join(dynamic_reasons)
                ),
                out_dir=out_dir,
                base=base,
                entry_authorization_id=entry_auth_id,
            )
        post_calibration_reobservation_summary = dict(
            base["calibration_post_calibration_reobservation"]
        )
    terminal_conditions, terminal_reasons = (
        _calibration_terminal_conditions(
            acquisition=acquisition,
            post_state=post_state,
            post_measurement=post_measurement,
            post_verification=post_verification,
            post_error=None,
            calibration_executed=calibration_executed,
            target=target,
        )
    )
    if continuation is None:
        base["terminal_conditions"] = terminal_conditions
    else:
        base["calibration_terminal_conditions"] = terminal_conditions
    if terminal_reasons:
        return _calibration_start_pose_failure(
            target=target,
            reason=(
                "calibration_terminal_failed: "
                + ", ".join(terminal_reasons)
            ),
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    if continuation is not None:
        continuation.update(
            {
                "ok": True,
                "acquisition": acquisition,
                "calibration_executed": calibration_executed,
                "post_state": post_state,
                "post_measurement": post_measurement,
                "post_samples": post_samples,
                "post_verification": post_verification,
                "post_error": post_error,
                "terminal_conditions": terminal_conditions,
                "post_calibration_reobservation": (
                    post_calibration_reobservation_summary
                ),
                "post_calibration_observation": post_calibration_observation,
                "post_calibration_obstacle_geometry": (
                    post_calibration_obstacle_geometry
                ),
            }
        )
        return 0
    persisted_ok, persisted_reasons, persisted = (
        _persist_calibration_terminal_artifacts(
            out_dir=out_dir,
            acquisition=acquisition,
            post_state=post_state,
            post_measurement=post_measurement,
            post_verification=post_verification,
            terminal_conditions=terminal_conditions,
        )
    )
    if not persisted_ok or persisted is None:
        return _calibration_start_pose_failure(
            target=target,
            reason=(
                "calibration_terminal_persistence_failed: "
                + ", ".join(persisted_reasons)
            ),
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    finalized_ok, finalized_reasons = (
        _finalize_calibration_terminal_result(
            base=base,
            out_dir=out_dir,
            acquisition=acquisition,
            terminal_conditions=terminal_conditions,
            persisted=persisted,
            post_state=post_state,
            post_measurement=post_measurement,
            post_verification=post_verification,
        )
    )
    if not finalized_ok:
        base.pop("terminal_state", None)
        base.pop("calibration_terminal", None)
        return _calibration_start_pose_failure(
            target=target,
            reason=(
                "calibration_terminal_result_failed: "
                + ", ".join(finalized_reasons)
            ),
            out_dir=out_dir,
            base=base,
            entry_authorization_id=entry_auth_id,
        )
    return 0


def _run_production_reposition_after_calibration(
    *,
    session,
    ego,
    target,
    binding,
    out_dir: Path,
    host_client,
    bridge,
    calibration_evidence,
    calibration_meta: Optional[Mapping[str, Any]],
    post_calibration_observation,
    calibration_start_request,
    collision_events: list[dict],
    operator_abort,
    ensure_kernel_runtime: Callable[[], None],
    alignment_handler,
) -> dict:
    """Plan/execute the production reposition from the real post-calibration pose.

    Every phase runs through the existing ``execute_reposition_plan``
    Agent-Kernel ``parking.move`` path.  The real final CARLA state is read,
    the live scene/occupancy is re-observed, Steering Evidence is re-validated
    and Alignment staging + Entry feasibility are re-evaluated before the
    real terminal pose is handed back to Alignment.
    """

    record: dict[str, Any] = {
        "schema": "vln.carla.production_reposition_stage.v1",
        "ok": False,
        "reason": None,
        "plan": None,
        "execution": None,
        "preflight": None,
        "phases": [],
        "start_state": None,
        "post_state": None,
        "post_measurement": None,
        "post_verification": None,
        "post_entry_feasibility": None,
        "post_reobservation": None,
        "post_observation_validation": None,
        "post_dynamic_change": None,
        "evidence_validity_before": None,
        "evidence_validity_after": None,
        "scene_evidence": None,
        "planned_entry_feasibility": None,
        "joint_terminal_plan": None,
        "selected_terminal_pose": None,
        "alignment_handoff": None,
        "session_id": SESSION_ID,
        "target_reference": {
            "x": target.reference_xy[0],
            "y": target.reference_xy[1],
            "yaw_rad": target.reference_heading_rad,
            "yaw_deg": round(math.degrees(target.reference_heading_rad), 4),
        },
    }

    objects: dict[str, Any] = {}

    def _finish(payload: dict) -> dict:
        record.update(payload)
        persistence_error = None
        try:
            _write_json(
                out_dir / "production_reposition.json",
                _json_safe_state_record(record),
            )
        except Exception as error:  # noqa: BLE001 - record, never hide
            persistence_error = f"{type(error).__name__}:{error}"
            record["production_reposition_persistence_error"] = (
                persistence_error
            )
            print(
                "production_reposition aggregate persistence failed: "
                + persistence_error,
                file=sys.stderr,
            )
            try:
                _write_json(
                    out_dir
                    / "production_reposition_persistence_error.json",
                    {
                        "schema": (
                            "vln.carla.production_reposition_"
                            "persistence_error.v1"
                        ),
                        "ok": False,
                        "artifact": "production_reposition.json",
                        "error": persistence_error,
                        "stage_ok": record.get("ok"),
                        "stage_reason": record.get("reason"),
                        "recorded_at_utc": _utc_now(),
                    },
                )
            except Exception as nested:  # noqa: BLE001 - also report
                print(
                    "production_reposition persistence error record failed: "
                    f"{type(nested).__name__}:{nested}",
                    file=sys.stderr,
                )
        return {
            **record,
            "record": record,
            "persistence_error": persistence_error,
            "state": record.get("post_state"),
            "measurement": objects.get("measurement"),
            "samples": objects.get("samples", []),
            "verification": objects.get("verification"),
            "entry_feasibility": objects.get("entry_feasibility"),
            "entry_evidence_meta": objects.get("entry_evidence_meta"),
            "target": target,
        }

    def _fail(reason: str, **payload) -> dict:
        return _finish({"ok": False, "reason": reason, **payload})

    if post_calibration_observation is None:
        return _fail(
            "production_reposition_post_calibration_observation_missing"
        )
    if calibration_start_request is None:
        return _fail(
            "production_reposition_calibration_start_pose_request_missing"
        )
    tolerances = getattr(target, "tolerances", None)
    if tolerances is None:
        return _fail("production_reposition_target_tolerances_missing")
    stop_speed = float(getattr(tolerances, "stop_speed_mps", STOP_SPEED_MPS))

    # Read the real post-calibration CARLA state; never reuse a cached pose.
    try:
        start_measurement, start_state, start_samples = _measure(
            session, ego, target
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return _fail(
            "production_reposition_start_state_read_failed:"
            f"{type(error).__name__}:{error}"
        )
    if not isinstance(start_state, Mapping):
        return _fail("production_reposition_start_state_invalid")
    start_state = dict(start_state)
    record["start_state"] = _json_safe_state_record(start_state)
    speed_check = check_production_start_speed(
        start_state, stop_speed_mps=stop_speed
    )
    record["start_speed"] = speed_check.to_metadata()
    if not speed_check.ok:
        return _fail(str(speed_check.reason))
    stability = getattr(start_measurement, "stability", None)
    if stability is None or getattr(stability, "stable", None) is not True:
        return _fail(
            "production_reposition_start_stop_stability_not_confirmed"
        )

    # Validate the freshly acquired calibration Steering Evidence.
    try:
        evidence_validity_before = evaluate_steering_evidence_validity(
            calibration_evidence,
            mode=EVIDENCE_MODE_LIVE,
            expectation=_entry_expectation(session, ego),
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return _fail(
            "production_reposition_evidence_validation_failed:"
            f"{type(error).__name__}:{error}"
        )
    record["evidence_validity_before"] = evidence_validity_before.to_metadata()
    if (
        calibration_evidence is None
        or not getattr(evidence_validity_before, "live_eligible", False)
    ):
        return _fail(
            "production_reposition_evidence_invalid:"
            + ",".join(evidence_validity_before.reasons[:6])
        )

    # Fresh live scene + dynamic constraint are required BEFORE any terminal
    # candidate can be evaluated.  The fixed Alignment reference is only the
    # search centre; the joint planner selects a terminal pose that is
    # simultaneously Entry-feasible and Reposition-reachable.
    try:
        live_target = production_reposition_target(
            target,
            obstacle_points=post_calibration_observation.obstacle_points,
            scene_snapshot_id=str(
                post_calibration_observation.scene_snapshot_id
            ),
        )
        dynamic_constraint = (
            cal_start.build_calibration_dynamic_constraint(
                post_calibration_observation
            )
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return _fail(
            "production_reposition_live_scene_evidence_invalid:"
            f"{type(error).__name__}:{error}"
        )
    scene_evidence = {
        "snapshot_id": post_calibration_observation.scene_snapshot_id,
        "scene_frame": post_calibration_observation.scene_frame,
        "scene_captured_at_utc": (
            post_calibration_observation.scene_captured_at_utc
        ),
        "dynamic_occupancy_frame": (
            post_calibration_observation.dynamic_occupancy_frame
        ),
        "dynamic_occupancy_captured_at_utc": (
            post_calibration_observation.dynamic_occupancy_captured_at_utc
        ),
        "obstacle_point_count": len(
            post_calibration_observation.obstacle_points
        ),
        "vehicle_id": post_calibration_observation.vehicle_id,
        "map_name": post_calibration_observation.scene_map_name,
    }
    record["scene_evidence"] = scene_evidence

    search_spec = joint_terminal.JointTerminalSearchSpec(max_poses=12)

    def _joint_entry_evaluator(**kwargs):
        feasibility, _meta = _evaluate_entry_feasibility_live(
            target=kwargs.get("target"),
            pose=kwargs.get("pose"),
            out_dir=out_dir,
            session=session,
            ego=ego,
            bridge=bridge,
            precomputed_evidence=calibration_evidence,
            precomputed_meta=calibration_meta,
            include_alignment_replan=bool(
                kwargs.get("include_alignment_replan", False)
            ),
            evidence_now_utc=kwargs.get("evidence_now_utc"),
            geometry_evaluation_regardless_of_evidence=bool(
                kwargs.get(
                    "geometry_evaluation_regardless_of_evidence", False
                )
            ),
        )
        return feasibility

    try:
        joint_plan = joint_terminal.plan_joint_terminal(
            current_pose=(
                float(start_state["x"]),
                float(start_state["y"]),
                float(start_state["yaw_rad"]),
            ),
            current_state=start_state,
            start_source="fresh_carla_read_after_calibration",
            target=live_target,
            steering_evidence=calibration_evidence,
            evidence_validity=evidence_validity_before,
            evidence_expectation=_entry_expectation(session, ego),
            scene_evidence=scene_evidence,
            dynamic_obstacle_constraint=dynamic_constraint,
            search_spec=search_spec,
            total_budget_m=float(EntryBudget().max_total_distance_m),
            alignment_budget_m=float(DEFAULT_ALIGNMENT_BUDGET_M),
            entry_evaluator=_joint_entry_evaluator,
            reposition_planner=plan_production_reposition,
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return _fail(
            "production_reposition_joint_terminal_planning_failed:"
            f"{type(error).__name__}:{error}"
        )
    record["joint_terminal_plan"] = _json_safe_state_record(joint_plan)
    record["planned_entry_steering_evidence"] = calibration_meta
    try:
        _write_json(
            out_dir / "production_reposition_joint_terminal_plan.json",
            _json_safe_state_record(joint_plan),
        )
    except Exception:  # noqa: BLE001 - evidence must not change flow
        pass
    if not joint_plan.get("ok"):
        reasons = list(joint_plan.get("reasons") or ())
        tag = (
            "UNKNOWN"
            if joint_plan.get("status") == "UNKNOWN"
            else "NO_FEASIBLE_JOINT_TERMINAL"
        )
        record["planned_entry_feasibility"] = {
            "ok": False,
            "reasons": reasons,
            "status": joint_plan.get("status"),
            "candidate_count": joint_plan.get("candidate_count"),
            "feasible_count": joint_plan.get("feasible_count"),
        }
        return _fail(
            f"production_reposition_joint_terminal_{tag}:"
            + (", ".join(str(item) for item in reasons[:8]) or "no_candidate")
        )
    selected_row = joint_plan.get("selected") or {}
    selected_entry = dict(selected_row.get("entry") or {})
    selected_entry["selected_terminal_pose"] = selected_row.get("pose")
    selected_entry["joint_candidate_id"] = selected_row.get("candidate_id")
    record["planned_entry_feasibility"] = selected_entry
    record["selected_terminal_pose"] = selected_row.get("pose")
    selected_pose_meta = selected_row.get("pose") or {}
    terminal_pose = (
        float(selected_pose_meta.get("x")),
        float(selected_pose_meta.get("y")),
        float(selected_pose_meta.get("yaw_rad")),
    )
    relocated_target = joint_terminal.relocate_alignment_target(
        live_target, terminal_pose
    )
    target = relocated_target
    live_target = relocated_target
    record["target_reference"] = {
        "x": float(relocated_target.reference_xy[0]),
        "y": float(relocated_target.reference_xy[1]),
        "yaw_rad": float(relocated_target.reference_heading_rad),
        "yaw_deg": round(
            math.degrees(float(relocated_target.reference_heading_rad)), 4
        ),
        "relocated_from_joint_terminal": True,
        "candidate_id": selected_row.get("candidate_id"),
    }
    route_length_m = selected_entry.get("route_length_m")

    plan_result = plan_production_reposition(
        start_state=start_state,
        start_source="fresh_carla_read_after_calibration",
        target=live_target,
        steering_evidence=calibration_evidence,
        evidence_validity=evidence_validity_before,
        entry_route_length_m=route_length_m,
        scene_evidence=scene_evidence,
        dynamic_obstacle_constraint=dynamic_constraint,
        require_dynamic_constraint=True,
        goal_source="joint_alignment_terminal_pose",
        goal_pose=terminal_pose,
        goal_id=selected_row.get("candidate_id"),
        total_budget_m=float(EntryBudget().max_total_distance_m),
        alignment_budget_m=float(DEFAULT_ALIGNMENT_BUDGET_M),
    )
    record["plan"] = plan_result.to_metadata()
    try:
        _write_json(
            out_dir / "production_reposition_plan.json",
            plan_result.to_metadata(),
        )
    except Exception:  # noqa: BLE001 - evidence must not change flow
        pass
    if not plan_result.ok or plan_result.plan is None:
        return _fail(
            "production_reposition_plan_unavailable:"
            + plan_result.status
            + ":"
            + (", ".join(plan_result.reasons[:4]) or "no_candidate")
        )

    maneuver = plan_result.plan.selected.maneuver
    phases = build_reposition_phases(maneuver)
    preflights = [
        _reposition_preflight(
            session=session, ego=ego, target=live_target, phase=phase
        )
        for phase in phases
    ]
    record["phases"] = [phase.to_metadata() for phase in phases]
    record["preflight"] = preflights
    try:
        _write_json(
            out_dir / "production_reposition_preflight.json",
            {
                "schema": "vln.carla.production_reposition_preflight.v1",
                "ok": bool(
                    phases and all(bool(item.get("ok")) for item in preflights)
                ),
                "phases": record["phases"],
                "preflights": preflights,
            },
        )
    except Exception:  # noqa: BLE001 - evidence must not change flow
        pass
    if not phases or not all(bool(item.get("ok")) for item in preflights):
        reasons = [
            reason
            for item in preflights
            for reason in (item.get("reasons") or ())
        ]
        return _fail(
            "production_reposition_preflight_failed:"
            + (", ".join(reasons[:6]) or "empty_phases")
        )

    execution = {}
    ensure_kernel_runtime()
    try:
        execution = execute_reposition_plan(
            session=session,
            ego=ego,
            target=live_target,
            plan=plan_result.plan,
            host_client=host_client,
            bridge=bridge,
            out_dir=out_dir,
            request_prefix=f"{TASK_ID}-postcal-reposition",
            session_id=str(SESSION_ID or ""),
            task_id=TASK_ID,
            parking_context={
                "task_id": TASK_ID,
                "session_id": SESSION_ID,
                "stage": "production_reposition_after_calibration",
            },
            collision_events=collision_events,
            max_replans=0,
            total_budget_m=float(
                EntryBudget().max_total_distance_m
                + DEFAULT_ALIGNMENT_BUDGET_M
            ),
            terminal_position_tolerance_m=float(
                min(tolerances.longitudinal_m, tolerances.lateral_m)
            ),
            terminal_heading_tolerance_deg=float(tolerances.heading_deg),
            phase_label="production_reposition",
            operator_abort=operator_abort,
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        execution = {
            "ok": False,
            "reason": (
                "production_reposition_execution_exception:"
                f"{type(error).__name__}:{error}"
            ),
            "record": {},
            "attempts": [],
            "unresolved": False,
        }
    finally:
        if bridge is not None:
            try:
                bridge.set_handler(alignment_handler)
            except Exception as error:  # noqa: BLE001 - preserve unresolved
                record["set_handler_refused"] = (
                    f"{type(error).__name__}:{error}"
                )
    record["execution"] = execution.get("record") or execution
    try:
        _write_json(
            out_dir / "production_reposition_execution.json",
            {
                "ok": bool(execution.get("ok")),
                "reason": execution.get("reason"),
                "failure_class": execution.get("failure_class"),
                "unresolved": bool(execution.get("unresolved")),
                "record": execution.get("record"),
                "attempts": execution.get("attempts"),
                "phases": execution.get("phases"),
                "wall_and_sim": execution.get("wall_and_sim"),
            },
        )
    except Exception:  # noqa: BLE001 - evidence must not change flow
        pass

    # Always read the real stopped state after the authorized motion attempt.
    try:
        post_measurement, post_state, post_samples = _measure(
            session, ego, target
        )
        post_state = dict(post_state) if isinstance(post_state, Mapping) else None
        record["post_state"] = _json_safe_state_record(post_state)
        record["post_measurement"] = (
            _json_safe_state_record(post_measurement.to_metadata())
            if hasattr(post_measurement, "to_metadata")
            else None
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return _fail(
            "production_reposition_post_state_read_failed:"
            f"{type(error).__name__}:{error}",
            execution_ok=bool(execution.get("ok")),
        )
    if not execution.get("ok"):
        return _fail(
            "production_reposition_execution_failed:"
            + str(execution.get("reason")),
            execution_failure_class=execution.get("failure_class"),
            execution_unresolved=bool(execution.get("unresolved")),
        )
    if post_state is None:
        return _fail("production_reposition_post_state_invalid")

    # Fresh post-reposition scene + occupancy observation.
    reposition_completed_at_utc = _utc_now()
    try:
        (
            post_observation,
            post_obstacle_geometry,
        ) = _capture_calibration_scene_observation(
            session=session,
            ego=ego,
            target=target,
            request=calibration_start_request,
            run_id=out_dir.name,
            phase="post_reposition",
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return _fail(
            "production_reposition_post_reobservation_failed:"
            f"{type(error).__name__}:{error}"
        )
    post_obs_valid, post_obs_reasons = _calibration_observation_valid(
        post_observation,
        request=calibration_start_request,
        staging_final_frame=(
            int(post_state.get("frame", -1))
            if type(post_state.get("frame")) is int
            else -1
        ),
        staging_completed_at_utc=reposition_completed_at_utc,
        session=session,
        ego=ego,
        stop_speed_mps=stop_speed,
        require_staging_pose=False,
        expected_phase="post_reposition",
    )
    dynamic_changed, dynamic_reasons = (
        _calibration_dynamic_geometry_changes(
            post_calibration_observation, post_observation
        )
    )
    record["post_reobservation"] = {
        "observation": post_observation.to_metadata(),
        "obstacle_geometry": post_obstacle_geometry,
    }
    record["post_observation_validation"] = {
        "ok": bool(post_obs_valid),
        "reasons": list(post_obs_reasons),
    }
    record["post_dynamic_change"] = {
        "changed": bool(dynamic_changed),
        "reasons": list(dynamic_reasons),
    }
    try:
        _write_json(
            out_dir / "production_reposition_post_occupancy.json",
            {
                "schema": "vln.carla.production_reposition_occupancy.v1",
                "phase": getattr(post_observation, "phase", None),
                "scene_snapshot_id": getattr(
                    post_observation, "scene_snapshot_id", None
                ),
                "scene_frame": getattr(post_observation, "scene_frame", None),
                "dynamic_occupancy": {
                    "status": getattr(
                        post_observation, "dynamic_occupancy_status", None
                    ),
                    "frame": getattr(
                        post_observation, "dynamic_occupancy_frame", None
                    ),
                    "captured_at_utc": getattr(
                        post_observation,
                        "dynamic_occupancy_captured_at_utc",
                        None,
                    ),
                    "errors": list(
                        getattr(
                            post_observation,
                            "dynamic_actor_geometry_errors",
                            (),
                        )
                        or ()
                    ),
                },
                "dynamic_actor_geometry": [
                    _json_safe_state_record(dict(record_item))
                    if isinstance(record_item, Mapping)
                    else _json_safe_state_record(record_item)
                    for record_item in (
                        getattr(post_observation, "dynamic_actor_geometry", ())
                        or ()
                    )
                ],
                "obstacle_point_count": len(
                    getattr(post_observation, "obstacle_points", ()) or ()
                ),
                "dynamic_change": record["post_dynamic_change"],
                "source": getattr(post_observation, "source", None),
            },
        )
    except Exception:  # noqa: BLE001 - evidence must not change flow
        pass
    try:
        _write_json(
            out_dir / "production_reposition_post_reobservation.json",
            post_observation.to_metadata(),
        )
    except Exception:  # noqa: BLE001 - evidence must not change flow
        pass
    if not post_obs_valid:
        return _fail(
            "production_reposition_post_observation_invalid:"
            + ", ".join(post_obs_reasons)
        )
    live_now = _state(session, ego)
    observed_ego = post_observation.ego_state
    consistency_reasons: list[str] = []
    if live_now.get("frame") != observed_ego.get("frame"):
        consistency_reasons.append(
            f"frame:{live_now.get('frame')}!={observed_ego.get('frame')}"
        )
    if abs(float(live_now["x"]) - float(observed_ego["x"])) > 1e-3:
        consistency_reasons.append("ego_x")
    if abs(float(live_now["y"]) - float(observed_ego["y"])) > 1e-3:
        consistency_reasons.append("ego_y")
    if (
        abs(
            math.remainder(
                float(live_now["yaw_rad"]) - float(observed_ego["yaw_rad"]),
                2.0 * math.pi,
            )
        )
        > 1e-3
    ):
        consistency_reasons.append("ego_yaw")
    if consistency_reasons:
        return _fail(
            "production_reposition_post_state_changed:"
            + ",".join(consistency_reasons)
        )
    if dynamic_changed:
        return _fail(
            "production_reposition_dynamic_geometry_changed:"
            + ",".join(dynamic_reasons)
        )

    # Re-validate Steering Evidence freshness after the motion.
    try:
        evidence_validity_after = evaluate_steering_evidence_validity(
            calibration_evidence,
            mode=EVIDENCE_MODE_LIVE,
            expectation=_entry_expectation(session, ego),
        )
        record["evidence_validity_after"] = evidence_validity_after.to_metadata()
    except Exception as error:  # noqa: BLE001 - fail closed
        return _fail(
            "production_reposition_evidence_post_validation_failed:"
            f"{type(error).__name__}:{error}"
        )
    if not getattr(evidence_validity_after, "live_eligible", False):
        return _fail(
            "production_reposition_evidence_expired_after_reposition:"
            + ",".join(evidence_validity_after.reasons[:6])
        )

    # Re-evaluate Alignment staging and Entry feasibility at the real pose.
    final_verification = verify_alignment(
        target,
        binding=binding,
        measurement=post_measurement,
        collision_count=len(collision_events),
    )
    record["post_verification"] = {
        "ok": bool(final_verification.completed),
        "stage": final_verification.stage,
        "reasons": list(final_verification.reasons),
        "metadata": final_verification.to_metadata(),
    }
    if not final_verification.completed:
        return _fail(
            "production_reposition_alignment_staging_not_satisfied:"
            + ", ".join(final_verification.reasons)
        )
    try:
        final_entry_feasibility, final_entry_meta = (
            _evaluate_entry_feasibility_live(
                target=target,
                pose=(
                    post_state["x"],
                    post_state["y"],
                    post_state["yaw_rad"],
                ),
                out_dir=out_dir,
                session=session,
                ego=ego,
                bridge=bridge,
                precomputed_evidence=calibration_evidence,
                precomputed_meta=calibration_meta,
            )
        )
        record["post_entry_feasibility"] = (
            final_entry_feasibility.to_metadata()
        )
        record["post_entry_steering_evidence"] = final_entry_meta
    except Exception as error:  # noqa: BLE001 - fail closed
        return _fail(
            "production_reposition_post_entry_feasibility_failed:"
            f"{type(error).__name__}:{error}"
        )
    if not getattr(final_entry_feasibility, "ok", False):
        return _fail(
            "production_reposition_staging_not_entry_feasible:"
            + ", ".join(
                str(item)
                for item in getattr(final_entry_feasibility, "reasons", ())[:6]
            )
        )

    objects.update(
        measurement=post_measurement,
        samples=post_samples,
        verification=final_verification,
        entry_feasibility=final_entry_feasibility,
        entry_evidence_meta=final_entry_meta,
    )
    handoff = {
        "schema": "vln.carla.alignment_handoff.v1",
        "ok": True,
        "source": "fresh_carla_read_after_reposition",
        "state": _json_safe_state_record(post_state),
        "measurement": (
            _json_safe_state_record(post_measurement.to_metadata())
            if hasattr(post_measurement, "to_metadata")
            else None
        ),
        "verification": record["post_verification"],
        "entry_feasibility": record["post_entry_feasibility"],
        "target_reference": record["target_reference"],
        "production_reposition_ok": True,
    }
    record["alignment_handoff"] = handoff
    try:
        _write_json(out_dir / "alignment_handoff.json", handoff)
    except Exception:  # noqa: BLE001 - evidence must not change flow
        pass
    return _finish({"ok": True, "reason": None})


def _refusal(
    *,
    target,
    decision: str,
    reason: str,
    out_dir: Path,
    base: dict,
    exit_code: int,
    entry_authorization_id: str = "none",
) -> int:
    try:
        artifact = alignment_refusal_authorization(
            target,
            decision,
            reason,
            task_id=TASK_ID,
            entry_authorization_id=entry_authorization_id,
        )
        base["alignment_authorization"] = artifact.to_metadata()
        _write_json(
            out_dir / "alignment_authorization.json", artifact.to_metadata()
        )
    except Exception as error:
        base["alignment_authorization"] = {
            "error": f"{type(error).__name__}: {error}"
        }
    base.update(
        {
            "status": "SAFE_STOP" if decision == "SAFE_STOP" else decision,
            "decision": decision,
            "error": reason,
            "parking_executed": False,
            "entry_executed": False,
            "parking_arc_executed": False,
            "entry_execution_authorization_issued": False,
            "finished_utc": _utc_now(),
        }
    )
    _write_json(out_dir / "result.json", base)
    print(json.dumps(base, ensure_ascii=False, indent=2)[:6000])
    return exit_code


def main(argv: list[str] | None = None, runtime: dict | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--approach-result",
        default=str(
            REPO_ROOT / "docs" / "evidence" / "cap07b-01-w4-4096" / "result.json"
        ),
    )
    parser.add_argument(
        "--binding-json",
        default=str(REPO_ROOT / "docs" / "evidence" / "cap07a" / "A" / "binding.json"),
    )
    parser.add_argument(
        "--entry-authorization",
        default=str(
            REPO_ROOT
            / "docs"
            / "evidence"
            / "vln-carla-cap-07b-02"
            / "entry_authorization.json"
        ),
    )
    parser.add_argument(
        "--verification-json",
        default=str(
            REPO_ROOT
            / "docs"
            / "evidence"
            / "vln-carla-cap-07b-02"
            / "verification.json"
        ),
    )
    parser.add_argument(
        "--geometry-probe",
        default=str(
            REPO_ROOT / "docs" / "evidence" / "carla-07a" / "geometry_probe.json"
        ),
    )
    parser.add_argument(
        "--output-dir",
        default=str(REPO_ROOT / "docs" / "evidence" / "vln-carla-cap-07b-03"),
    )
    parser.add_argument("--spawn-z", type=float, default=6.7)
    parser.add_argument("--kernel-host", default=DEFAULT_KERNEL_HOST)
    parser.add_argument("--kernel-exec-timeout-ms", type=int, default=180000)
    parser.add_argument("--max-rounds", type=int, default=4)
    parser.add_argument(
        "--region-margin-m",
        type=float,
        default=0.0,
        help=(
            "tracking margin kept to the measured Alignment region boundary "
            "when planning a phase; the real controller deviates from the "
            "dead-reckoned plan, so a phase ending at the boundary is refused"
        ),
    )
    parser.add_argument(
        "--terminal-kind",
        default=None,
        help=(
            "evaluated joint connector terminal kind (LINE/ARC) the region "
            "margin was derived from; recorded for provenance"
        ),
    )
    parser.add_argument(
        "--max-lateral-worsening-m",
        type=float,
        default=None,
        help=(
            "maximum lateral worsening a phase may accept beyond the "
            "tolerance; omitted means the historical improvement-only policy"
        ),
    )
    parser.add_argument(
        "--experiment-spec",
        default=None,
        help=(
            "path to a vln.carla.steering_experiment spec; enables the "
            "Host-signed experiment path for every Alignment round"
        ),
    )
    parser.add_argument(
        "--experiment-id",
        default=None,
        help="experiment identity override (default: the spec's spec_id)",
    )
    parser.add_argument("--ttl-s", type=float, default=600.0)
    parser.add_argument(
        "--entry-recovery-max-attempts",
        type=int,
        default=2,
        help=(
            "bounded Alignment -> Entry feasibility restage attempts; each "
            "attempt uses one reverse and one forward Kernel-authorized phase"
        ),
    )
    parser.add_argument(
        "--stop-after-calibration",
        action="store_true",
        default=False,
        help=(
            "terminal calibration-only mode: after verified calibration, "
            "fresh post-calibration state refresh and stop verification, "
            "persist CALIBRATION_COMPLETE and exit without Entry"
        ),
    )
    parser.add_argument(
        "--post-calibration-reobservation",
        action="store_true",
        default=False,
        help=(
            "with --calibration-start-pose-request --stop-after-calibration, "
            "also capture and validate one fresh read-only post-calibration "
            "scene/occupancy observation before terminal persistence"
        ),
    )
    parser.add_argument(
        "--calibration-start-pose-request",
        default=None,
        help=(
            "path to a vln.carla.calibration_start_pose.v1 JSON request; "
            "safely stages to the explicit calibration start pose, reobserves "
            "the live scene and runs the unchanged calibration "
            "qualification/execution. With --stop-after-calibration this is "
            "the calibration-only terminal mode; without it the same live "
            "session continues to Entry feasibility/Alignment/Entry."
        ),
    )
    args = parser.parse_args(argv)
    if args.entry_recovery_max_attempts < 0:
        raise SystemExit("--entry-recovery-max-attempts must be non-negative")
    if not math.isfinite(args.region_margin_m) or args.region_margin_m < 0.0:
        raise SystemExit("--region-margin-m must be a non-negative number")
    if args.max_lateral_worsening_m is not None and (
        not math.isfinite(args.max_lateral_worsening_m)
        or args.max_lateral_worsening_m < 0.0
    ):
        raise SystemExit(
            "--max-lateral-worsening-m must be a non-negative number"
        )
    runtime = dict(runtime or {})
    global _FORWARD_EVIDENCE_OVERRIDE
    _FORWARD_EVIDENCE_OVERRIDE = None
    keep_runtime = bool(runtime.get("keep_runtime"))
    provided_session = runtime.get("session")
    provided_ego = runtime.get("ego")
    provided_host = runtime.get("host_client")
    provided_bridge = runtime.get("bridge")
    simulation_motion = is_simulation_motion_client(provided_host)
    if simulation_motion and provided_bridge is None:
        raise SystemExit(
            "simulation_development motion requires the provided simulation bridge"
        )

    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    started = _utc_now()
    base: dict = {
        "schema": "vln.cap07b03.result.v1",
        "skill": SKILL_ID,
        "task_id": TASK_ID,
        "started_utc": started,
        "git": _git_state(),
        "model": {
            "calls": 0,
            "reason": (
                "Alignment is geometry-driven; the real Taichu two-observation "
                "verification is consumed as the CAP-07B-02 precondition artifact"
            ),
        },
        "entry_executed": False,
        "parking_arc_executed": False,
        "parking_executed": False,
        "entry_execution_authorization_issued": False,
        "stop_after_calibration": bool(args.stop_after_calibration),
        "motion": None,
        "rounds": [],
        "kernel_executions": 0,
        "alignment_policy": {
            "region_margin_m": float(args.region_margin_m),
            "max_lateral_worsening_m": (
                None
                if args.max_lateral_worsening_m is None
                else float(args.max_lateral_worsening_m)
            ),
            "terminal_kind": args.terminal_kind,
            "source": (
                "CLI policy; the live joint pipeline passes the measured "
                "terminal tracking margins"
            ),
        },
    }
    try:
        calibration_start_request = _calibration_start_pose_request_from_sources(
            args.calibration_start_pose_request,
            runtime.get("calibration_start_pose_request"),
        )
    except cal_start.CalibrationStartPoseError as error:
        base.update(
            {
                "status": "SAFE_STOP",
                "decision": AlignmentStage.SAFE_STOP,
                "error": f"calibration_start_pose_request_invalid: {error}",
                "calibration_executed": False,
                "entry_executed": False,
                "parking_completed": False,
                "finished_utc": _utc_now(),
            }
        )
        _write_json(out_dir / "result.json", base)
        print(json.dumps(base, ensure_ascii=False, indent=2)[:6000])
        return 3
    base["calibration_start_pose_request"] = (
        None
        if calibration_start_request is None
        else calibration_start_request.to_metadata()
    )

    experiment = None
    try:
        if args.experiment_spec is not None:
            experiment = load_driver_experiment(
                args.experiment_spec, experiment_id=args.experiment_id
            )
            if not SESSION_ID:
                raise ExperimentDriverError(
                    "experiment mode requires the current parking session id"
                )
            if CONTEXT_REVISION is None:
                raise ExperimentDriverError(
                    "experiment mode requires the current context revision"
                )
            base["experiment"] = {
                "mode": "steering_experiment",
                "spec_id": experiment.spec.spec_id,
                "experiment_id": experiment.experiment_id,
                "spec_digest": experiment_spec_digest(experiment.spec),
                "schedule_digest": experiment_schedule_digest(experiment.spec),
                "session_id": SESSION_ID,
                "context_revision": CONTEXT_REVISION,
            }
            if provided_host is None or provided_bridge is None:
                try:
                    resolve_local_authorization_config()
                except AuthorizationConfigError as error:
                    raise ExperimentDriverError(
                        f"experiment authorization configuration invalid: {error}"
                    ) from error
        approach_result = json.loads(
            Path(args.approach_result).read_text(encoding="utf-8")
        )
        binding = load_binding_artifact(args.binding_json)
        approach = approach_state_from_result(approach_result)
        if not approach.matches_binding(binding):
            raise ValueError("approach identity does not match the binding artifact")
        profile = require_target_profile(
            getattr(binding, "bay_id", ""),
            getattr(binding, "slot_node_id", ""),
        )
        goal_spec = approach_result["goal_spec"]
        if goal_spec.get("node_id") != profile.approach_node_id:
            raise ValueError(
                "approach goal_spec is not the bound approach node "
                f"{profile.approach_node_id!r}"
            )
        entry_authorization, verification = _load_entry_precondition(
            Path(args.entry_authorization),
            Path(args.verification_json),
            binding,
        )
        obstacles = _load_obstacles(Path(args.geometry_probe))
        target = profile.alignment_target(
            task_id=TASK_ID, obstacle_points=obstacles
        )
        base["target"] = target.to_metadata()
        try:
            from vln.carla.reverse_staging_evaluation import (
                obstacle_geometry_metadata,
            )

            obstacle_geometry = obstacle_geometry_metadata(
                obstacles,
                source=str(Path(args.geometry_probe).resolve()),
            )
            base["obstacle_geometry"] = obstacle_geometry
            _write_json(out_dir / "obstacle_geometry.json", obstacle_geometry)
        except Exception as error:  # noqa: BLE001 - evidence must not change flow
            base["obstacle_geometry"] = {
                "status": "CAPTURE_ERROR",
                "source": str(args.geometry_probe),
                "error": f"{type(error).__name__}: {error}",
            }
        base["binding"] = binding.to_metadata()
        base["entry_precondition"] = {
            "authorization": entry_authorization.to_metadata(),
            "verification": verification,
            "used_as": (
                "precondition only; its task identity and ENTRY scope are not "
                "modified and it is not consumed"
            ),
        }
        alignment_budget = AlignmentBudget(max_rounds=args.max_rounds)
        authorization = authorize_alignment(
            entry_authorization,
            target,
            binding=binding,
            verification_observation_hashes=verification[
                "observation_image_hashes"
            ],
            task_id=TASK_ID,
            ttl_s=args.ttl_s,
            budget=alignment_budget,
        )
        authorization = consume_alignment_authorization(
            authorization,
            task_id=TASK_ID,
            target_id=target.target_id,
            bay_id=target.bay_id,
            slot_node_id=target.slot_node_id,
            approach_node_id=target.approach_node_id,
        )
        base["alignment_authorization"] = authorization.to_metadata()
        _write_json(
            out_dir / "alignment_authorization.json",
            authorization.to_metadata(),
        )
    except Exception as error:
        base["status"] = "ALIGNMENT_REJECTED"
        base["error"] = f"setup/precondition failed: {type(error).__name__}: {error}"
        base["finished_utc"] = _utc_now()
        _write_json(out_dir / "result.json", base)
        print(json.dumps(base, ensure_ascii=False, indent=2)[:6000])
        return 4

    session = None
    bridge = None
    host_client = None
    collision_events: list[dict] = []
    collision_lock = threading.Lock()
    round_records: list[dict] = []
    all_trace_poses: list[tuple[float, float, float]] = []
    initial_measurement = None
    final_measurement = None
    final_verification = None
    try:
        if provided_session is not None:
            session = provided_session
        else:
            session = nav01b.Session(
                args.host, args.port, str(out_dir), map_name="UndergroundCarPark"
            )
        base["carla"] = {
            "server_version": session.client.get_server_version(),
            "map": session.world.get_map().name,
            "synchronous_mode": session.world.get_settings().synchronous_mode,
        }
        if provided_ego is not None:
            ego = provided_ego
            session.tick(5)
        else:
            leftovers = leftover_actors(session.world)
            if leftovers:
                raise RuntimeError(
                    "world already contains vln_ actors; refusing to run "
                    "alignment on an unknown scene"
                )
            ego = session.spawn_vehicle(
                EGO_ROLE,
                float(approach.pose["x"]),
                float(approach.pose["y"]),
                args.spawn_z,
                float(approach.pose["yaw"]),
            )
            session.tick(40)
        if experiment is not None:
            experiment = capture_driver_configuration(
                experiment,
                session=session,
                ego=ego,
                carla_module=carla,
                fixed_dt=FIXED_DT,
                controller_parameters=ALIGNMENT_CONTROLLER_PARAMETERS,
                run_id=out_dir.name,
            )
            base["experiment"]["vehicle_configuration_hash"] = (
                experiment.vehicle_configuration_hash
            )
        ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
        session.tick(10)
        actual = _state(session, ego)
        base["restored_pose"] = actual
        base["approach_expected_pose"] = dict(approach.pose)
        extent = ego.bounding_box.extent
        base["vehicle"] = {
            "type_id": ego.type_id,
            "half_extent": {
                "x": round(float(extent.x), 4),
                "y": round(float(extent.y), 4),
                "z": round(float(extent.z), 4),
            },
            "footprint_config": target.footprint.to_metadata(),
        }
        if abs(float(extent.x) - target.footprint.half_length) > 0.05 or abs(
            float(extent.y) - target.footprint.half_width
        ) > 0.05:
            return _refusal(
                target=target,
                decision="SAFE_STOP",
                reason=(
                    "vehicle bounding box differs from the measured footprint: "
                    f"extent=({extent.x:.3f},{extent.y:.3f})"
                ),
                out_dir=out_dir,
                base=base,
                exit_code=3,
                entry_authorization_id=authorization.entry_authorization_id,
            )

        spec = GoalSpec(
            node_id=profile.approach_node_id,
            x=float(goal_spec["x"]),
            y=float(goal_spec["y"]),
            heading_rad=float(goal_spec["heading_rad"]),
            distance_tolerance_m=1.5,
            heading_tolerance_rad=math.radians(30.0),
            stop_speed_mps=0.25,
        )
        goal_eval = evaluate_goal(
            spec,
            VehiclePose(
                x=actual["x"],
                y=actual["y"],
                heading=actual["yaw_rad"],
            ),
            speed_mps=actual["speed"],
            stopped=actual["speed"] < 0.25,
        )
        base["approach_gate"] = goal_eval.to_metadata()
        if not goal_eval.ok:
            return _refusal(
                target=target,
                decision="SAFE_STOP",
                reason="restored_pose_not_at_approach: "
                + ", ".join(goal_eval.reasons),
                out_dir=out_dir,
                base=base,
                exit_code=3,
                entry_authorization_id=authorization.entry_authorization_id,
            )
        if not target.region_contains(actual["x"], actual["y"]):
            return _refusal(
                target=target,
                decision="SAFE_STOP",
                reason="restored_pose_outside_alignment_region",
                out_dir=out_dir,
                base=base,
                exit_code=3,
                entry_authorization_id=authorization.entry_authorization_id,
            )

        collision_bp = session.world.get_blueprint_library().find(
            "sensor.other.collision"
        )
        collision_bp.set_attribute("role_name", COLLISION_ROLE)
        collision_sensor = session.world.spawn_actor(
            collision_bp, carla.Transform(), attach_to=ego
        )
        session.actors.append(collision_sensor)

        def _on_collision(event):
            try:
                record = {
                    "frame": int(session.world.get_snapshot().frame),
                    "other_actor_id": int(event.other_actor.id),
                    "other_actor_type": event.other_actor.type_id,
                    "normal_impulse": {
                        "x": round(float(event.normal_impulse.x), 4),
                        "y": round(float(event.normal_impulse.y), 4),
                        "z": round(float(event.normal_impulse.z), 4),
                    },
                }
            except Exception as error:
                record = {"error": f"{type(error).__name__}: {error}"}
            with collision_lock:
                collision_events.append(record)

        collision_sensor.listen(_on_collision)

        forward_evidence_run = runtime.get(
            "forward_steering_evidence_run"
        )
        if forward_evidence_run:
            forward_evidence, forward_meta = (
                steering_cal.load_forward_evidence_from_run(
                    forward_evidence_run,
                    vehicle_id=ego.type_id,
                    map_name=str(session.world.get_map().name),
                    now_utc=datetime.now(timezone.utc),
                    experiment_id=runtime.get(
                        "forward_steering_evidence_experiment_id"
                    ),
                    expectation=_entry_expectation(session, ego),
                )
            )
            base["forward_steering_evidence_loader"] = forward_meta
            _write_json(
                out_dir / "forward_steering_evidence_loader.json",
                forward_meta,
            )
            if forward_evidence is None:
                return _refusal(
                    target=target,
                    decision="SAFE_STOP",
                    reason=(
                        "forward_steering_evidence_unavailable:"
                        + ",".join(forward_meta.get("reasons") or ())
                    ),
                    out_dir=out_dir,
                    base=base,
                    exit_code=3,
                    entry_authorization_id=authorization.entry_authorization_id,
                )
            _FORWARD_EVIDENCE_OVERRIDE = (
                forward_evidence,
                forward_meta,
            )

        initial_measurement, initial_state, initial_samples = _measure(
            session, ego, target
        )
        initial_verification = verify_alignment(
            target,
            binding=binding,
            measurement=initial_measurement,
            collision_count=len(collision_events),
        )
        base["initial_state"] = initial_state
        base["initial_stability_samples"] = initial_samples
        base["initial_measurement"] = initial_measurement.to_metadata()
        base["initial_verification"] = initial_verification.to_metadata()
        _write_json(
            out_dir / "alignment_state_initial.json",
            {
                "state": initial_state,
                "stability_samples": initial_samples,
                "measurement": initial_measurement.to_metadata(),
                "verification": initial_verification.to_metadata(),
            },
        )
        all_trace_poses.append(
            (initial_state["x"], initial_state["y"], initial_state["yaw_rad"])
        )

        def _handle_kernel_execution(permit):
            context = permit.context
            experiment = _experiment_from_permit(permit)
            result = _drive_alignment_phase(
                session,
                ego,
                context["target"],
                context["plan"],
                baseline_collisions=context["baseline_collisions"],
                collision_events=context["collision_events"],
                experiment=experiment,
                association_context={"context_revision": CONTEXT_REVISION},
                telemetry_context=_permit_transaction_provenance(
                    permit, run_id=out_dir.name, stage="alignment"
                ),
                operator_abort=context.get("operator_abort"),
            )
            return steering_telemetry.record_configuration(
                result,
                session=session,
                ego=ego,
                carla_module=carla,
                fixed_dt=FIXED_DT,
                controller_parameters=ALIGNMENT_CONTROLLER_PARAMETERS,
                run_id=out_dir.name,
                experiment=(
                    experiment.configuration_tags()
                    if experiment is not None
                    else None
                ),
            )

        def _verify_fresh_stop(_permit):
            state = _state(session, ego)
            tolerances = getattr(target, "tolerances", None)
            stop_speed = float(
                getattr(tolerances, "stop_speed_mps", STOP_SPEED_MPS)
            )
            return {
                "stopped": bool(state["speed"] < stop_speed),
                "speed_mps": state["speed"],
                "x": state["x"],
                "y": state["y"],
                "frame": state.get("frame"),
                "source": "fresh_carla_state_read",
            }

        def _ensure_kernel_runtime():
            nonlocal bridge, host_client
            host_auth_env: dict[str, str] = {}
            if bridge is None:
                if provided_bridge is not None:
                    bridge = provided_bridge
                else:
                    # Normal Alignment must not depend on operator environment
                    # variables; the process-local signer configuration is
                    # shared with the Kernel Host this runner starts.
                    authorization_key, authorization_key_id = (
                        resolve_local_authorization_config()
                    )
                    bridge = CarlaExecutionBridge(
                        _handle_kernel_execution,
                        request_timeout_s=180.0,
                        authorization_key=authorization_key,
                        authorization_key_id=authorization_key_id,
                        stop_verifier=_verify_fresh_stop,
                    )
                    bridge.start()
                    host_auth_env = authorization_config_environment(
                        authorization_key, authorization_key_id
                    )
            bridge.set_handler(_handle_kernel_execution)
            if host_client is None:
                if provided_host is not None:
                    host_client = provided_host
                else:
                    if not host_auth_env:
                        authorization_key, authorization_key_id = (
                            resolve_local_authorization_config()
                        )
                        host_auth_env = authorization_config_environment(
                            authorization_key, authorization_key_id
                        )
                    host_env = {
                        **os.environ.copy(),
                        **host_auth_env,
                        "VLN_CARLA_EXEC_BRIDGE": bridge.endpoint,
                        "VLN_CARLA_EXEC_TOKEN": bridge.token,
                        "VLN_CARLA_EXEC_TIMEOUT_MS": str(
                            args.kernel_exec_timeout_ms
                        ),
                    }
                    host_client = HostClient([args.kernel_host], env=host_env)
            base["agent_kernel"] = {
                "host_exe": args.kernel_host,
                "bridge_endpoint": bridge.endpoint,
                "capability_id": "parking.move",
                "capability_provider": "vln.parking.carla",
                "single_use_permits": True,
                "token_recorded": False,
                "execution_timeout_ms": args.kernel_exec_timeout_ms,
            }
            if simulation_motion:
                base["agent_kernel"].update(
                    {
                        "host_exe": None,
                        "capability_id": SIMULATION_MOTION_CAPABILITY,
                        "capability_provider": "vln.simulation_motion",
                        "single_use_permits": False,
                        "runtime_mode": "simulation_development",
                        "simulation_motion": True,
                        "production_evidence_allowed": False,
                        "authorization_path": (
                            "explicit simulation_development motion boundary "
                            "(no Kernel session/permit/HMAC)"
                        ),
                    }
                )

        calibration_start_continuation = None
        calibration_operator_abort = (
            runtime.get("operator_abort")
            if isinstance(runtime, Mapping)
            else None
        )
        if calibration_start_request is not None:
            _ensure_kernel_runtime()
            if args.stop_after_calibration:
                return _run_calibration_start_pose_only(
                    session=session,
                    ego=ego,
                    target=target,
                    binding=binding,
                    request=calibration_start_request,
                    authorization=authorization,
                    out_dir=out_dir,
                    base=base,
                    host_client=host_client,
                    bridge=bridge,
                    collision_events=collision_events,
                    operator_abort=calibration_operator_abort,
                    alignment_handler=make_alignment_handler(
                        session=session, ego=ego, out_dir=out_dir
                    ),
                    ensure_kernel_runtime=_ensure_kernel_runtime,
                    capture_post_calibration_reobservation=bool(
                        args.post_calibration_reobservation
                    ),
                )
            continuation_record: dict = {}
            continuation_code = _run_calibration_start_pose_only(
                session=session,
                ego=ego,
                target=target,
                binding=binding,
                request=calibration_start_request,
                authorization=authorization,
                out_dir=out_dir,
                base=base,
                host_client=host_client,
                bridge=bridge,
                collision_events=collision_events,
                operator_abort=calibration_operator_abort,
                alignment_handler=make_alignment_handler(
                    session=session, ego=ego, out_dir=out_dir
                ),
                ensure_kernel_runtime=_ensure_kernel_runtime,
                continuation=continuation_record,
            )
            # Restore the production Alignment permit handler for subsequent
            # rounds; calibration used the same driver via its own handler.
            if bridge is not None:
                bridge.set_handler(_handle_kernel_execution)
            if continuation_code != 0:
                return continuation_code
            calibration_start_continuation = continuation_record
        if (
            calibration_start_continuation is None
            and initial_verification.stage in (
                AlignmentStage.REJECTED,
                AlignmentStage.SAFE_STOP,
            )
        ):
            return _refusal(
                target=target,
                decision=initial_verification.stage,
                reason="initial verification: "
                + ", ".join(initial_verification.reasons),
                out_dir=out_dir,
                base=base,
                exit_code=3
                if initial_verification.stage == AlignmentStage.SAFE_STOP
                else 2,
                entry_authorization_id=authorization.entry_authorization_id,
            )
        calibration_executed = False
        acquisition = None
        post_calibration_error = None
        calibration_evidence_for_entry = None
        calibration_meta_for_entry = None
        if calibration_start_continuation is not None:
            acquisition = (
                calibration_start_continuation.get("acquisition") or {}
            )
            calibration_executed = bool(
                calibration_start_continuation.get("calibration_executed")
            )
            post_calibration_error = calibration_start_continuation.get(
                "post_error"
            )
            post_state = calibration_start_continuation.get("post_state")
            post_measurement = calibration_start_continuation.get(
                "post_measurement"
            )
            post_samples = (
                calibration_start_continuation.get("post_samples") or []
            )
            post_verification = calibration_start_continuation.get(
                "post_verification"
            )
            if (
                not isinstance(post_state, Mapping)
                or post_measurement is None
                or post_verification is None
            ):
                return _refusal(
                    target=target,
                    decision=AlignmentStage.SAFE_STOP,
                    reason="post_calibration_continuation_state_missing",
                    out_dir=out_dir,
                    base=base,
                    exit_code=3,
                    entry_authorization_id=authorization.entry_authorization_id,
                )
            acquisition_evidence = (
                acquisition.get("evidence")
                if isinstance(acquisition, Mapping)
                else None
            )
            acquisition_meta = (
                acquisition.get("meta")
                if isinstance(acquisition, Mapping)
                else None
            )
            if not (
                acquisition_evidence is not None
                and isinstance(acquisition_meta, Mapping)
                and acquisition_meta.get("population_scope")
                == "calibration_only"
            ):
                return _refusal(
                    target=target,
                    decision=AlignmentStage.SAFE_STOP,
                    reason="calibration_start_pose_evidence_unavailable",
                    out_dir=out_dir,
                    base=base,
                    exit_code=3,
                    entry_authorization_id=authorization.entry_authorization_id,
                )
            calibration_evidence_for_entry = acquisition_evidence
            calibration_meta_for_entry = acquisition_meta
            base["pre_calibration_initial_state"] = initial_state
            base["pre_calibration_initial_measurement"] = (
                initial_measurement.to_metadata()
            )
            base["pre_calibration_initial_verification"] = (
                initial_verification.to_metadata()
            )
            initial_state = dict(post_state)
            initial_measurement = post_measurement
            initial_samples = post_samples
            initial_verification = post_verification
            base["post_calibration_state"] = initial_state
            base["post_calibration_measurement"] = (
                initial_measurement.to_metadata()
            )
            base["post_calibration_verification"] = (
                initial_verification.to_metadata()
            )
            base["initial_state"] = initial_state
            base["initial_stability_samples"] = initial_samples
            base["initial_measurement"] = initial_measurement.to_metadata()
            base["initial_verification"] = initial_verification.to_metadata()
            base["calibration_executed"] = bool(calibration_executed)
            all_trace_poses = [
                (
                    initial_state["x"],
                    initial_state["y"],
                    initial_state["yaw_rad"],
                )
            ]
            _write_json(
                out_dir / "alignment_state_initial.json",
                {
                    "state": initial_state,
                    "stability_samples": initial_samples,
                    "measurement": initial_measurement.to_metadata(),
                    "verification": initial_verification.to_metadata(),
                    "post_calibration_refresh": True,
                    "source": "fresh_carla_read_after_calibration",
                },
            )
            if initial_verification.stage in (
                AlignmentStage.REJECTED,
                AlignmentStage.SAFE_STOP,
            ):
                return _refusal(
                    target=target,
                    decision=initial_verification.stage,
                    reason="post-calibration verification: "
                    + ", ".join(initial_verification.reasons),
                    out_dir=out_dir,
                    base=base,
                    exit_code=(
                        3
                        if initial_verification.stage
                        == AlignmentStage.SAFE_STOP
                        else 2
                    ),
                    entry_authorization_id=authorization.entry_authorization_id,
                )
        initial_probe_evidence = None
        initial_probe_meta = {
            "source": "unavailable",
            "error": "calibration_start_pose_continuation",
        }
        initial_probe_validity = None
        if calibration_start_continuation is None:
            initial_probe_evidence, initial_probe_meta = _fresh_steering_evidence(
                out_dir=out_dir,
                session=session,
                ego=ego,
                bridge=provided_bridge,
            )
            if initial_probe_evidence is not None:
                initial_probe_validity = evaluate_steering_evidence_validity(
                    initial_probe_evidence,
                    mode=EVIDENCE_MODE_LIVE,
                    expectation=_entry_expectation(session, ego),
                )
        base["steering_evidence_initial_probe"] = {
            "evidence": initial_probe_meta,
            "validity": (
                None
                if initial_probe_validity is None
                else initial_probe_validity.to_metadata()
            ),
        }
        if simulation_motion:
            base["steering_calibration"] = {
                "schema": "vln.carla.steering_evidence_acquisition.v1",
                "status": "SKIPPED_SIMULATION_DEVELOPMENT",
                "skipped": True,
                "ok": True,
                "calibration_executed": False,
                "experiment_id": None,
                "reasons": [
                    "simulation_development_calibration_not_created"
                ],
                "runtime_mode": "simulation_development",
                "simulation_development": True,
                "production_evidence_allowed": False,
            }
            _write_json(
                out_dir / "steering_calibration.json",
                base["steering_calibration"],
            )
        if (
            calibration_start_continuation is None
            and not simulation_motion
            and initial_verification.completed
            and (
                bool(args.stop_after_calibration)
                or not (
                    initial_probe_validity is not None
                    and getattr(initial_probe_validity, "live_eligible", False)
                )
            )
        ):
            _ensure_kernel_runtime()
            calibration_handler = make_alignment_handler(
                session=session, ego=ego, out_dir=out_dir
            )
            try:
                acquisition = _ensure_steering_evidence_for_entry(
                    session=session,
                    ego=ego,
                    target=target,
                    out_dir=out_dir,
                    host_client=host_client,
                    bridge=bridge,
                    alignment_handler=calibration_handler,
                    collision_events=collision_events,
                    authorization=authorization,
                    operator_abort=calibration_operator_abort,
                    existing_evidence=initial_probe_evidence,
                    existing_meta=initial_probe_meta,
                    existing_validity=initial_probe_validity,
                    evidence_was_probed=True,
                )
            except Exception as error:  # noqa: BLE001 - fail closed
                acquisition = {
                    "ok": False,
                    "skipped": False,
                    "record": {
                        "schema": "vln.carla.steering_evidence_acquisition.v1",
                        "status": "SAFE_STOP",
                        "reasons": [
                            "calibration_acquisition_exception:"
                            f"{type(error).__name__}:{error}"
                        ],
                    },
                }
            base["steering_calibration"] = acquisition.get("record")
            _write_json(
                out_dir / "steering_calibration.json",
                acquisition.get("record") or {},
            )
            if not acquisition.get("ok"):
                calibration_reasons = list(
                    (acquisition.get("record") or {}).get("reasons") or ()
                )
                failure_execution = (
                    acquisition.get("record") or {}
                ).get("execution")
                try:
                    failure_state = _calibration_failure_state_record(
                        session=session,
                        ego=ego,
                        target=target,
                        execution=failure_execution,
                        bridge=bridge,
                    )
                except Exception as error:  # noqa: BLE001 - fail closed
                    failure_state = {
                        "schema": "vln.carla.post_calibration_failure_state.v1",
                        "attempted": True,
                        "ok": False,
                        "stop_verified": False,
                        "state": None,
                        "measurement": None,
                        "state_unavailable": True,
                        "error": (
                            "failure_state_record_exception:"
                            f"{type(error).__name__}:{error}"
                        ),
                        "unresolved": True,
                    }
                base["post_calibration_failure_state"] = failure_state
                if isinstance(failure_state.get("state"), Mapping):
                    base["post_calibration_failure_state_pose"] = {
                        "x": failure_state["state"].get("x"),
                        "y": failure_state["state"].get("y"),
                        "yaw_rad": failure_state["state"].get("yaw_rad"),
                        "speed": failure_state["state"].get("speed"),
                    }
                failure_suffix = ""
                if failure_state.get("attempted"):
                    failure_suffix = (
                        "; post_failure_state_ok="
                        f"{failure_state.get('ok')}"
                        "; stop_verified="
                        f"{failure_state.get('stop_verified')}"
                        "; state_unavailable="
                        f"{failure_state.get('state_unavailable')}"
                    )
                    if failure_state.get("unresolved"):
                        failure_suffix += "; unresolved=true"
                return _refusal(
                    target=target,
                    decision=AlignmentStage.SAFE_STOP,
                    reason=(
                        "steering_calibration_evidence_unavailable:"
                        + (
                            ", ".join(str(item) for item in calibration_reasons)
                            if calibration_reasons
                            else "unknown"
                        )
                        + failure_suffix
                    ),
                    out_dir=out_dir,
                    base=base,
                    exit_code=3,
                    entry_authorization_id=authorization.entry_authorization_id,
                )
            # Restore the production Alignment handler for subsequent rounds;
            # the calibration permit handler was the same production driver.
            bridge.set_handler(_handle_kernel_execution)
            calibration_executed = not bool(acquisition.get("skipped"))
            acquisition_evidence = acquisition.get("evidence")
            acquisition_meta = acquisition.get("meta")
            if (
                acquisition_evidence is not None
                and isinstance(acquisition_meta, Mapping)
                and acquisition_meta.get("population_scope")
                == "calibration_only"
            ):
                calibration_evidence_for_entry = acquisition_evidence
                calibration_meta_for_entry = acquisition_meta
            if calibration_executed:
                # Calibration may have moved the real vehicle.  Never reuse the
                # pre-calibration pose/measurement/samples/verification: confirm
                # stop, re-read CARLA, rebuild measurement/samples and
                # re-evaluate Alignment before any Entry feasibility decision.
                pre_calibration_state = dict(initial_state)
                pre_calibration_measurement = initial_measurement.to_metadata()
                pre_calibration_verification = initial_verification.to_metadata()
                (
                    post_measurement,
                    post_state,
                    post_samples,
                    post_error,
                ) = _post_calibration_alignment_state(
                    session=session, ego=ego, target=target
                )
                post_calibration_error = post_error
                base["post_calibration_state_refresh"] = {
                    "source": "fresh_carla_read_after_calibration",
                    "ok": post_error is None and post_measurement is not None,
                    "error": post_error,
                    "state_before": pre_calibration_state,
                    "measurement_before": pre_calibration_measurement,
                    "verification_before": pre_calibration_verification,
                    "state_after": post_state,
                    "measurement_after": (
                        None
                        if post_measurement is None
                        else post_measurement.to_metadata()
                    ),
                }
                if post_error is not None or post_measurement is None:
                    return _refusal(
                        target=target,
                        decision=AlignmentStage.SAFE_STOP,
                        reason=(
                            "post_calibration_state_invalid:"
                            + str(post_error or "measurement_unavailable")
                        ),
                        out_dir=out_dir,
                        base=base,
                        exit_code=3,
                        entry_authorization_id=(
                            authorization.entry_authorization_id
                        ),
                    )
                base["pre_calibration_initial_state"] = pre_calibration_state
                base["pre_calibration_initial_measurement"] = (
                    pre_calibration_measurement
                )
                base["pre_calibration_initial_verification"] = (
                    pre_calibration_verification
                )
                initial_measurement = post_measurement
                initial_state = post_state
                initial_samples = post_samples
                initial_verification = verify_alignment(
                    target,
                    binding=binding,
                    measurement=initial_measurement,
                    collision_count=len(collision_events),
                )
                base["post_calibration_state"] = initial_state
                base["post_calibration_measurement"] = (
                    initial_measurement.to_metadata()
                )
                base["post_calibration_verification"] = (
                    initial_verification.to_metadata()
                )
                base["initial_state"] = initial_state
                base["initial_stability_samples"] = initial_samples
                base["initial_measurement"] = initial_measurement.to_metadata()
                base["initial_verification"] = (
                    initial_verification.to_metadata()
                )
                all_trace_poses.append(
                    (
                        initial_state["x"],
                        initial_state["y"],
                        initial_state["yaw_rad"],
                    )
                )
                _write_json(
                    out_dir / "alignment_state_initial.json",
                    {
                        "state": initial_state,
                        "stability_samples": initial_samples,
                        "measurement": initial_measurement.to_metadata(),
                        "verification": initial_verification.to_metadata(),
                        "post_calibration_refresh": True,
                        "source": "fresh_carla_read_after_calibration",
                    },
                )
                if initial_verification.stage in (
                    AlignmentStage.REJECTED,
                    AlignmentStage.SAFE_STOP,
                ):
                    return _refusal(
                        target=target,
                        decision=initial_verification.stage,
                        reason="post-calibration verification: "
                        + ", ".join(initial_verification.reasons),
                        out_dir=out_dir,
                        base=base,
                        exit_code=(
                            3
                            if initial_verification.stage
                            == AlignmentStage.SAFE_STOP
                            else 2
                        ),
                        entry_authorization_id=(
                            authorization.entry_authorization_id
                        ),
                    )

        if args.stop_after_calibration:
            terminal_conditions, terminal_reasons = (
                _calibration_terminal_conditions(
                    acquisition=acquisition,
                    post_state=initial_state,
                    post_measurement=initial_measurement,
                    post_verification=initial_verification,
                    post_error=post_calibration_error,
                    calibration_executed=calibration_executed,
                    target=target,
                )
            )
            if terminal_reasons:
                return _refusal(
                    target=target,
                    decision=AlignmentStage.SAFE_STOP,
                    reason=(
                        "calibration_terminal_failed: "
                        + ", ".join(terminal_reasons)
                    ),
                    out_dir=out_dir,
                    base=base,
                    exit_code=3,
                    entry_authorization_id=(
                        authorization.entry_authorization_id
                    ),
                )
            persisted_ok, persisted_reasons, persisted = (
                _persist_calibration_terminal_artifacts(
                    out_dir=out_dir,
                    acquisition=acquisition,
                    post_state=initial_state,
                    post_measurement=initial_measurement,
                    post_verification=initial_verification,
                    terminal_conditions=terminal_conditions,
                )
            )
            if not persisted_ok or persisted is None:
                return _refusal(
                    target=target,
                    decision=AlignmentStage.SAFE_STOP,
                    reason=(
                        "calibration_terminal_persistence_failed: "
                        + ", ".join(persisted_reasons)
                    ),
                    out_dir=out_dir,
                    base=base,
                    exit_code=3,
                    entry_authorization_id=(
                        authorization.entry_authorization_id
                    ),
                )
            base["collision_events"] = list(collision_events)
            finalized_ok, finalized_reasons = (
                _finalize_calibration_terminal_result(
                    base=base,
                    out_dir=out_dir,
                    acquisition=acquisition,
                    terminal_conditions=terminal_conditions,
                    persisted=persisted,
                    post_state=initial_state,
                    post_measurement=initial_measurement,
                    post_verification=initial_verification,
                )
            )
            if not finalized_ok:
                base.pop("terminal_state", None)
                base.pop("calibration_terminal", None)
                return _refusal(
                    target=target,
                    decision=AlignmentStage.SAFE_STOP,
                    reason=(
                        "calibration_terminal_result_failed: "
                        + ", ".join(finalized_reasons)
                    ),
                    out_dir=out_dir,
                    base=base,
                    exit_code=3,
                    entry_authorization_id=(
                        authorization.entry_authorization_id
                    ),
                )
            return 0

        production_reposition_result = None
        if (
            calibration_start_continuation is not None
            and not initial_verification.completed
        ):
            _ensure_kernel_runtime()
            production_reposition_result = (
                _run_production_reposition_after_calibration(
                    session=session,
                    ego=ego,
                    target=target,
                    binding=binding,
                    out_dir=out_dir,
                    host_client=host_client,
                    bridge=bridge,
                    calibration_evidence=calibration_evidence_for_entry,
                    calibration_meta=calibration_meta_for_entry,
                    post_calibration_observation=(
                        calibration_start_continuation.get(
                            "post_calibration_observation"
                        )
                    ),
                    calibration_start_request=calibration_start_request,
                    collision_events=collision_events,
                    operator_abort=calibration_operator_abort,
                    ensure_kernel_runtime=_ensure_kernel_runtime,
                    alignment_handler=_handle_kernel_execution,
                )
            )
            base["production_reposition"] = _json_safe_state_record(
                production_reposition_result["record"]
            )
            try:
                _write_json(
                    out_dir / "production_reposition.json",
                    base["production_reposition"],
                )
            except Exception as error:  # noqa: BLE001 - report, never hide
                persistence_error = f"{type(error).__name__}:{error}"
                base.setdefault("persistence_errors", []).append(
                    {
                        "artifact": "production_reposition.json",
                        "error": persistence_error,
                    }
                )
                print(
                    "production_reposition aggregate persistence failed: "
                    + persistence_error,
                    file=sys.stderr,
                )
            if not production_reposition_result.get("ok"):
                return _refusal(
                    target=target,
                    decision=AlignmentStage.SAFE_STOP,
                    reason=(
                        "production_reposition_failed: "
                        + str(production_reposition_result.get("reason"))
                    ),
                    out_dir=out_dir,
                    base=base,
                    exit_code=3,
                    entry_authorization_id=(
                        authorization.entry_authorization_id
                    ),
                )
            relocated_target = production_reposition_result.get("target")
            if relocated_target is not None:
                target = relocated_target
                try:
                    base["alignment_terminal_target"] = target.to_metadata()
                    base["target"] = target.to_metadata()
                except Exception:  # noqa: BLE001
                    pass
            initial_state = production_reposition_result["state"]
            initial_measurement = production_reposition_result["measurement"]
            initial_samples = production_reposition_result["samples"]
            initial_verification = production_reposition_result[
                "verification"
            ]
            base["post_reposition_state"] = initial_state
            base["post_reposition_measurement"] = (
                initial_measurement.to_metadata()
            )
            base["post_reposition_verification"] = (
                initial_verification.to_metadata()
            )
            base["initial_state"] = initial_state
            base["initial_stability_samples"] = initial_samples
            base["initial_measurement"] = initial_measurement.to_metadata()
            base["initial_verification"] = (
                initial_verification.to_metadata()
            )
            all_trace_poses.append(
                (
                    initial_state["x"],
                    initial_state["y"],
                    initial_state["yaw_rad"],
                )
            )
            _write_json(
                out_dir / "alignment_state_initial.json",
                {
                    "state": initial_state,
                    "stability_samples": initial_samples,
                    "measurement": initial_measurement.to_metadata(),
                    "verification": initial_verification.to_metadata(),
                    "post_reposition_refresh": True,
                    "source": "fresh_carla_read_after_reposition",
                },
            )

        initial_entry_feasibility, initial_evidence_meta = (
            _evaluate_entry_feasibility_live(
                target=target,
                pose=(
                    initial_state["x"],
                    initial_state["y"],
                    initial_state["yaw_rad"],
                ),
                out_dir=out_dir,
                session=session,
                ego=ego,
                # The live bridge holds the real pre-Alignment transactions
                # (path acquisition when the Approach runner was skipped);
                # without it the initial evidence falls back to files that may
                # not exist and claims "no sample_records". The bridge created
                # later in main() is not assigned yet at this point.
                bridge=bridge if bridge is not None else provided_bridge,
                precomputed_evidence=calibration_evidence_for_entry,
                precomputed_meta=calibration_meta_for_entry,
            )
        )
        base["entry_start_feasibility_initial"] = (
            initial_entry_feasibility.to_metadata()
        )
        base["entry_steering_evidence_initial"] = initial_evidence_meta
        if initial_verification.completed and initial_entry_feasibility.ok:
            base["status"] = "PASS"
            base["decision"] = AlignmentStage.COMPLETED
            base["calibration_executed"] = calibration_executed
            base["zero_motion_reason"] = (
                "post-calibration fresh measured pose satisfies every "
                "pre-defined alignment threshold and the stable-stop check"
                if calibration_executed
                else (
                    "the restored real pose already satisfied every "
                    "pre-defined alignment threshold and the stable-stop check"
                )
            )
            base["final_state"] = initial_state
            base["final_measurement"] = initial_measurement.to_metadata()
            base["final_verification"] = initial_verification.to_metadata()
            base["collision_events"] = list(collision_events)
            base["finished_utc"] = _utc_now()
            _write_json(
                out_dir / "alignment_state_final.json",
                {
                    "state": initial_state,
                    "measurement": initial_measurement.to_metadata(),
                    "verification": initial_verification.to_metadata(),
                    "zero_motion": not calibration_executed,
                    "calibration_executed": calibration_executed,
                },
            )
            _write_json(out_dir / "result.json", base)
            return 0
        if (
            initial_verification.completed
            and not initial_entry_feasibility.ok
            and args.entry_recovery_max_attempts == 0
        ):
            return _refusal(
                target=target,
                decision=AlignmentStage.SAFE_STOP,
                reason=(
                    "Entry start is not feasible and recovery is disabled: "
                    + ", ".join(initial_entry_feasibility.reasons)
                ),
                out_dir=out_dir,
                base=base,
                exit_code=3,
                entry_authorization_id=authorization.entry_authorization_id,
            )

        _ensure_kernel_runtime()

        budget = alignment_budget
        measurement = initial_measurement
        stop_reason = None
        phase_safety_stop = False
        for round_index in range(1, args.max_rounds + 1):
            if not authorization.is_active(
                task_id=TASK_ID,
                target_id=target.target_id,
                bay_id=target.bay_id,
                slot_node_id=target.slot_node_id,
                approach_node_id=target.approach_node_id,
            ):
                stop_reason = "alignment_authorization_inactive"
                break
            if not budget.can_start_round:
                stop_reason = "alignment_budget_exhausted"
                break
            current_verification = verify_alignment(
                target,
                binding=binding,
                measurement=measurement,
                collision_count=len(collision_events),
            )
            if current_verification.completed:
                break
            if current_verification.stage in (
                AlignmentStage.REJECTED,
                AlignmentStage.SAFE_STOP,
            ):
                stop_reason = "verification_" + current_verification.stage
                break
            route = plan_alignment_round(
                target,
                measurement,
                budget=budget,
                round_index=round_index,
                region_margin_m=args.region_margin_m,
                max_lateral_worsening_m=args.max_lateral_worsening_m,
            )
            round_record = {
                "round": round_index,
                "pre_state": _state(session, ego),
                "pre_measurement": measurement.to_metadata(),
                "pre_verification": current_verification.to_metadata(),
                "route_arbitration": route.to_metadata(),
                "safety_preflight": None,
                "kernel": None,
                "post_state": None,
                "post_measurement": None,
                "post_verification": None,
                "improvement": None,
                "budget_before": budget.to_metadata(),
            }
            if route.status == AlignmentRouteStatus.ALREADY_ALIGNED:
                stop_reason = "already_aligned_but_not_stable"
                round_records.append(round_record)
                break
            if not route.ok:
                stop_reason = f"route_{route.status}: {route.reason}"
                round_records.append(round_record)
                break
            plan = route.plan
            preflight = _preflight(session, ego, target, plan, budget=budget)
            round_record["safety_preflight"] = preflight
            if not preflight["ok"]:
                stop_reason = "safety_preflight: " + ", ".join(preflight["reasons"])
                round_records.append(round_record)
                break

            before_round_state = _state(session, ego)
            before_round_measurement = measure_alignment(
                target,
                x=before_round_state["x"],
                y=before_round_state["y"],
                yaw_rad=before_round_state["yaw_rad"],
                speed_mps=before_round_state["speed"],
                stopped=before_round_state["speed"]
                < target.tolerances.stop_speed_mps,
                stability=measurement.stability,
            )
            kernel_result = _run_round_via_kernel(
                session=session,
                ego=ego,
                target=target,
                plan=plan,
                host_client=host_client,
                bridge=bridge,
                round_index=round_index,
                baseline_collisions=len(collision_events),
                collision_events=collision_events,
                budget=budget,
                experiment=experiment,
                operator_abort=calibration_operator_abort,
            )
            base["kernel_executions"] += 1
            round_record["kernel"] = kernel_result["kernel"]
            if not kernel_result["ok"]:
                stop_reason = "kernel_execution_failed: " + str(
                    kernel_result["error"]
                )
                round_records.append(round_record)
                break

            post_measurement, post_state, post_samples = _measure(
                session, ego, target
            )
            post_verification = verify_alignment(
                target,
                binding=binding,
                measurement=post_measurement,
                collision_count=len(collision_events),
            )
            execution = kernel_result["execution"] or {}
            moved = float(
                execution.get("travelled_m")
                or execution.get("moved_m")
                or 0.0
            )
            round_record.update(
                {
                    "post_state": post_state,
                    "post_stability_samples": post_samples,
                    "post_measurement": post_measurement.to_metadata(),
                    "post_verification": post_verification.to_metadata(),
                    "execution": {
                        key: execution.get(key)
                        for key in (
                            "status",
                            "phase",
                            "stop_reason",
                            "safety_stop",
                            "phase_success",
                            "stopped",
                            "moved_m",
                            "travelled_m",
                            "wall_seconds",
                            "sim_seconds",
                            "collision_count",
                        )
                    },
                }
            )
            all_trace_poses.append(
                (post_state["x"], post_state["y"], post_state["yaw_rad"])
            )
            stop_records = [
                item
                for item in execution.get("records", []) or []
                if isinstance(item, Mapping)
                and item.get("record_kind") == "dynamic_safety_stop"
            ]
            if stop_records:
                round_record["dynamic_safety_stop_records"] = stop_records
            for record in execution.get("records", []) or []:
                all_trace_poses.append(_execution_record_trace_pose(record))
            improved, improvement_reasons = alignment_round_improved(
                target,
                phase=plan.phase,
                before=before_round_measurement,
                after=post_measurement,
            )
            post_terminal_violations = measurement_terminal_violations(
                target, post_measurement
            )
            round_record["improvement"] = {
                "ok": improved,
                "reasons": list(improvement_reasons),
                "before": before_round_measurement.to_metadata(),
                "after": post_measurement.to_metadata(),
            }
            round_record["terminal_feasibility"] = {
                "ok": not post_terminal_violations,
                "reasons": list(post_terminal_violations),
                "measurement_source": "fresh_observed_pose",
            }
            budget = budget.record_round(moved)
            round_record["budget_after"] = budget.to_metadata()
            round_records.append(round_record)
            _write_json(
                out_dir / "alignment_rounds.json",
                {"rounds": round_records},
            )
            if execution.get("safety_stop") is True:
                phase_safety_stop = True
                stop_reason = "phase_safety_stop:" + str(
                    execution.get("stop_reason") or "unknown"
                )
                break
            if post_terminal_violations:
                if (
                    getattr(plan, "intermediate", False)
                    and post_verification.stage
                    not in (
                        AlignmentStage.REJECTED,
                        AlignmentStage.SAFE_STOP,
                    )
                ):
                    # Intermediate waypoint: continue only if a concrete next
                    # phase planned from the fresh observed pose revalidates
                    # terminal convergence and production preflight.
                    continuation_reasons: list[str] = []
                    if round_index >= args.max_rounds:
                        continuation_reasons.append("round_limit")
                    elif not budget.can_start_round:
                        continuation_reasons.append("budget_exhausted")
                    else:
                        next_route = plan_alignment_restage_round(
                            target,
                            post_measurement,
                            budget=budget,
                            round_index=round_index + 1,
                            region_margin_m=args.region_margin_m,
                            max_lateral_worsening_m=args.max_lateral_worsening_m,
                        )
                        if not next_route.ok:
                            continuation_reasons.append(
                                f"route_{next_route.status}:{next_route.reason}"
                            )
                        else:
                            continuation_reasons.extend(
                                plan_endpoint_admission_violations(
                                    target,
                                    next_route.plan,
                                    budget=budget,
                                )
                            )
                            if not continuation_reasons:
                                next_preflight = _preflight(
                                    session,
                                    ego,
                                    target,
                                    next_route.plan,
                                    budget=budget,
                                )
                                if not next_preflight["ok"]:
                                    continuation_reasons.extend(
                                        str(item)
                                        for item in next_preflight["reasons"]
                                    )
                            round_record["intermediate_continuation"] = {
                                "fresh_observed_pose": True,
                                "next_route": next_route.to_metadata(),
                                "reasons": list(continuation_reasons),
                            }
                    if continuation_reasons:
                        stop_reason = (
                            "post_phase_outside_terminal_tolerance: "
                            + "; ".join(post_terminal_violations)
                            + "; no_validated_continuation: "
                            + "; ".join(continuation_reasons)
                        )
                        break
                    measurement = post_measurement
                    continue
                stop_reason = (
                    "post_phase_outside_terminal_tolerance: "
                    + "; ".join(post_terminal_violations)
                )
                break
            if not improved:
                stop_reason = "phase_did_not_improve: " + ", ".join(
                    improvement_reasons
                )
                break
            if post_verification.stage in (
                AlignmentStage.REJECTED,
                AlignmentStage.SAFE_STOP,
            ):
                stop_reason = "post_verification_" + post_verification.stage
                break
            measurement = post_measurement
            if post_verification.completed:
                break

        session.brake_to_stop(ego, max_ticks=100)
        final_measurement, final_state, final_samples = _measure(
            session, ego, target
        )
        final_verification = verify_alignment(
            target,
            binding=binding,
            measurement=final_measurement,
            collision_count=len(collision_events),
        )
        entry_feasibility, final_evidence_meta = _evaluate_entry_feasibility_live(
            target=target,
            pose=(
                final_state["x"],
                final_state["y"],
                final_state["yaw_rad"],
            ),
            out_dir=out_dir,
            session=session,
            ego=ego,
            bridge=bridge,
            precomputed_evidence=calibration_evidence_for_entry,
            precomputed_meta=calibration_meta_for_entry,
        )
        base["entry_steering_evidence"] = final_evidence_meta
        initial_entry_feasibility_meta = entry_feasibility.to_metadata()
        initial_rejection_reasons = [
            str(item) for item in (entry_feasibility.reasons or ())
        ]
        base["initial_entry_feasibility"] = initial_entry_feasibility_meta
        base["initial_rejection_reasons"] = list(initial_rejection_reasons)
        try:
            _write_json(
                out_dir / "initial_entry_feasibility.json",
                initial_entry_feasibility_meta,
            )
        except Exception:  # noqa: BLE001 - evidence must not change flow
            pass
        recovery_result = None
        recovery_trace_poses: list[tuple[float, float, float]] | None = None
        if final_verification.completed and not entry_feasibility.ok:
            if args.entry_recovery_max_attempts > 0:
                recovery_result = _execute_wide_reposition_recovery(
                    session=session,
                    ego=ego,
                    target=target,
                    binding=binding,
                    authorization=authorization,
                    out_dir=out_dir,
                    measurement=final_measurement,
                    state=final_state,
                    samples=final_samples,
                    collision_events=collision_events,
                    round_records=round_records,
                    all_trace_poses=all_trace_poses,
                    host_client=host_client,
                    bridge=bridge,
                    alignment_handler=_handle_kernel_execution,
                    max_attempts=args.entry_recovery_max_attempts,
                    region_margin_m=args.region_margin_m,
                    max_lateral_worsening_m=args.max_lateral_worsening_m,
                    lateral_offsets=ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
                    longitudinal_offsets=ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
                    heading_offsets_deg=ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG,
                    max_poses=105,
                    operator_abort=calibration_operator_abort,
                    stop_after_calibration=bool(args.stop_after_calibration),
                    initial_entry_feasibility=(
                        initial_entry_feasibility_meta
                    ),
                    initial_rejection_reasons=initial_rejection_reasons,
                    forward_only_staging=bool(simulation_motion),
                )
                _merge_recovery_reporting_fields(
                    base=base,
                    recovery_result=recovery_result,
                    initial_entry_feasibility=(
                        initial_entry_feasibility_meta
                    ),
                    initial_rejection_reasons=initial_rejection_reasons,
                )
                recovery_calibration_record = (
                    recovery_result.get("record") or {}
                ).get("steering_calibration")
                if recovery_calibration_record and not base.get(
                    "steering_calibration"
                ):
                    base["steering_calibration"] = (
                        recovery_calibration_record
                    )
                    if recovery_calibration_record.get(
                        "calibration_executed"
                    ) is True:
                        base["calibration_executed"] = True
                if (
                    recovery_result.get("terminal_state")
                    == "CALIBRATION_TERMINAL_FAILED"
                ):
                    base["entry_recovery"] = recovery_result["record"]
                    base["reposition"] = recovery_result["record"]
                    return _refusal(
                        target=target,
                        decision=AlignmentStage.SAFE_STOP,
                        reason=str(
                            recovery_result.get("reason")
                            or "calibration_terminal_failed"
                        ),
                        out_dir=out_dir,
                        base=base,
                        exit_code=3,
                        entry_authorization_id=(
                            authorization.entry_authorization_id
                        ),
                    )
                if (
                    recovery_result.get("terminal_state")
                    == "CALIBRATION_COMPLETE"
                ):
                    base["entry_recovery"] = recovery_result["record"]
                    base["reposition"] = recovery_result["record"]
                    base["steering_calibration"] = (
                        recovery_result.get("steering_calibration")
                        or base.get("steering_calibration")
                    )
                    base["collision_events"] = list(collision_events)
                    finalized_ok, finalized_reasons = (
                        _finalize_calibration_terminal_result(
                            base=base,
                            out_dir=out_dir,
                            acquisition=recovery_result.get("acquisition"),
                            terminal_conditions=recovery_result.get(
                                "terminal_conditions"
                            )
                            or {},
                            persisted=recovery_result.get("persisted") or {},
                            post_state=recovery_result.get("state"),
                            post_measurement=recovery_result.get(
                                "measurement"
                            ),
                            post_verification=recovery_result.get(
                                "post_verification"
                            ),
                        )
                    )
                    if not finalized_ok:
                        base.pop("terminal_state", None)
                        base.pop("calibration_terminal", None)
                        return _refusal(
                            target=target,
                            decision=AlignmentStage.SAFE_STOP,
                            reason=(
                                "calibration_terminal_result_failed: "
                                + ", ".join(finalized_reasons)
                            ),
                            out_dir=out_dir,
                            base=base,
                            exit_code=3,
                            entry_authorization_id=(
                                authorization.entry_authorization_id
                            ),
                        )
                    return 0
                base["entry_recovery"] = recovery_result["record"]
                base["reposition"] = recovery_result["record"]
                target = recovery_result.get("target", target)
                base["relocated_alignment_target"] = target.to_metadata()
                if (
                    recovery_result.get("measurement") is None
                    or not isinstance(recovery_result.get("state"), Mapping)
                ):
                    base["recovery_result"] = recovery_result.get("record")
                    return _refusal(
                        target=target,
                        decision=AlignmentStage.SAFE_STOP,
                        reason="recovery_post_calibration_state_unavailable",
                        out_dir=out_dir,
                        base=base,
                        exit_code=3,
                        entry_authorization_id=(
                            authorization.entry_authorization_id
                        ),
                    )
                final_measurement = recovery_result["measurement"]
                final_state = recovery_result["state"]
                final_samples = recovery_result["samples"]
                recovery_trace_poses = recovery_result.get("trace_poses")
                if recovery_result.get("entry_final") is not None:
                    entry_feasibility = recovery_result["entry_final"]
                else:
                    recovery_record = recovery_result.get("record") or {}
                    recovery_reason = str(
                        recovery_record.get("reason")
                        or recovery_result.get("reason")
                        or ""
                    )
                    deadline_aborted = _recovery_result_deadline_aborted(
                        recovery_result
                    )
                    if deadline_aborted:
                        # Deadline abort must not start a second unguarded
                        # Entry feasibility/search pass. Fail closed with the
                        # recovery abort reason and no fresh search.
                        entry_feasibility = EntryStartFeasibility(
                            ok=False,
                            reasons=(
                                recovery_reason
                                or "telemetry_evidence_expired_during_recovery_search",
                            ),
                            required_steer_deg=None,
                            max_steer_deg=None,
                            route_length_m=None,
                            min_obstacle_clearance_m=None,
                            terminal_footprint_inside_bay=None,
                            execution_ready=False,
                            evidence_status="EXPIRED",
                            evidence_provenance={
                                "deadline_aborted": True,
                                "recovery_reason": recovery_reason,
                            },
                        )
                    else:
                        entry_feasibility, _ = _evaluate_entry_feasibility_live(
                            target=target,
                            pose=(
                                final_state["x"],
                                final_state["y"],
                                final_state["yaw_rad"],
                            ),
                            out_dir=out_dir,
                            session=session,
                            ego=ego,
                            bridge=bridge,
                            precomputed_evidence=calibration_evidence_for_entry,
                            precomputed_meta=calibration_meta_for_entry,
                        )
                final_verification = verify_alignment(
                    target,
                    binding=binding,
                    measurement=final_measurement,
                    collision_count=len(collision_events),
                )
                if not recovery_result["ok"]:
                    stop_reason = (
                        "entry_feasibility_unrecovered: "
                        + str(recovery_result["reason"])
                        + "; recovery_initial_reasons: "
                        + ", ".join(
                            str(item)
                            for item in (
                                base.get("initial_rejection_reasons") or ()
                            )[:8]
                        )
                    )
            else:
                stop_reason = (
                    "entry_feasibility_failed_no_recovery: "
                    + ", ".join(entry_feasibility.reasons)
                )
        if recovery_result is None:
            base["entry_recovery"] = {
                "schema": "vln.parking.entry_recovery.v1",
                "skill": SKILL_ID,
                "enabled": args.entry_recovery_max_attempts > 0,
                "max_attempts": args.entry_recovery_max_attempts,
                "attempts": [],
                "ok": bool(entry_feasibility.ok),
                "mode": "no_reposition_required",
                "reason": (
                    "Entry route is already execution-ready on fresh evidence"
                    if entry_feasibility.ok
                    else (
                        "alignment did not complete"
                        if not final_verification.completed
                        else "Entry recovery is disabled"
                    )
                ),
            }
        overall_ok, overall_reasons = alignment_overall_improved(
            target,
            initial=initial_measurement,
            final=final_measurement,
        )
        trace_poses_for_validation = (
            recovery_trace_poses
            if recovery_trace_poses is not None
            else all_trace_poses
        )
        trace_violations = validate_alignment_poses(
            target, trace_poses_for_validation
        )
        base["final_state"] = final_state
        base["final_stability_samples"] = final_samples
        base["final_measurement"] = final_measurement.to_metadata()
        base["final_verification"] = final_verification.to_metadata()
        base["entry_start_feasibility"] = entry_feasibility.to_metadata()
        base["final_entry_feasibility"] = entry_feasibility.to_metadata()
        base["overall_improvement"] = {
            "ok": overall_ok,
            "reasons": list(overall_reasons),
        }
        base["trajectory_violations"] = list(trace_violations)
        base["trajectory_pose_count"] = len(all_trace_poses)
        base["budget"] = budget.to_metadata()
        base["collision_events"] = list(collision_events)
        base["stop_reason"] = stop_reason
        base["rounds"] = round_records
        _write_json(
            out_dir / "entry_feasibility.json",
            entry_feasibility.to_metadata(),
        )
        if recovery_result is not None:
            _write_json(
                out_dir / "entry_recovery.json",
                recovery_result["record"],
            )
            _write_json(
                out_dir / "reposition.json",
                recovery_result["record"],
            )
        _write_json(
            out_dir / "alignment_state_final.json",
            {
                "state": final_state,
                "stability_samples": final_samples,
                "measurement": final_measurement.to_metadata(),
                "verification": final_verification.to_metadata(),
                "entry_start_feasibility": entry_feasibility.to_metadata(),
                "overall_improvement": {
                    "ok": overall_ok,
                    "reasons": list(overall_reasons),
                },
                "trajectory_violations": list(trace_violations),
            },
        )
        _write_json(out_dir / "alignment_rounds.json", {"rounds": round_records})

        recovery_used = bool(
            recovery_result is not None and recovery_result["ok"]
        )
        recovery_record = (
            recovery_result.get("record")
            if recovery_result is not None
            else None
        )
        recovery_record = (
            recovery_record if isinstance(recovery_record, dict) else {}
        )
        # A completed Restage defers Entry feasibility to the live
        # post-Reobservation gate. The feasibility probe above is diagnostic;
        # treating it as the final Alignment failure would skip fresh
        # Reobservation and the authoritative measured-pose Entry gate.
        post_reobservation_entry_gate = bool(
            recovery_used
            and recovery_record.get("restage_finalize_reason")
            == "entry_feasibility_deferred_to_post_reobservation"
        )
        entry_gate_ok = bool(
            entry_feasibility.ok or post_reobservation_entry_gate
        )
        entry_authority = bool(recovery_used or entry_gate_ok)
        base["recovery_completion_policy"] = {
            "applied": recovery_used,
            "entry_feasibility_deferred": post_reobservation_entry_gate,
            "overall_improvement_blocking": not entry_authority,
            "authority": (
                "final_verification + production Entry feasibility"
                if entry_gate_ok
                else (
                    "final_verification + completed Restage; Entry gate is "
                    "post-Reobservation"
                    if post_reobservation_entry_gate
                    else "final_verification + cumulative alignment improvement"
                )
            ),
            "overall_improvement": {
                "ok": overall_ok,
                "reasons": list(overall_reasons),
            },
        }
        success = alignment_completion_succeeded(
            final_verification_completed=final_verification.completed,
            entry_feasibility_ok=entry_gate_ok,
            overall_improvement_ok=overall_ok,
            recovery_used=recovery_used,
            recovery_ok=(
                recovery_result is None or recovery_result["ok"]
            ),
            trajectory_violation_count=len(trace_violations),
            collision_count=len(collision_events),
            stopped=(
                final_state["speed"] < target.tolerances.stop_speed_mps
            ),
            stable=final_measurement.stability.stable,
        )
        base["status"] = (
            "PASS"
            if success
            else ("SAFE_STOP" if phase_safety_stop else "PARTIAL")
        )
        base["decision"] = (
            AlignmentStage.SAFE_STOP
            if phase_safety_stop
            or not entry_gate_ok
            or (recovery_result is not None and not recovery_result["ok"])
            else final_verification.stage
        )
        base["finished_utc"] = _utc_now()
        if not success:
            base["error"] = (
                stop_reason
                or (
                    "entry start is not feasible: "
                    + ", ".join(entry_feasibility.reasons)
                    if not entry_feasibility.ok
                    else None
                )
                or "final verification: "
                + ", ".join(final_verification.reasons)
            )
            # A permission that started motion and did not complete is revoked
            # so it cannot fund a later silent attempt.
            try:
                revoked = revoke_alignment_authorization(
                    authorization, base["error"]
                )
                base["alignment_authorization"] = revoked.to_metadata()
                _write_json(
                    out_dir / "alignment_authorization.json",
                    revoked.to_metadata(),
                )
            except Exception:
                pass
        _write_json(out_dir / "result.json", base)
        print(
            json.dumps(
                {
                    "status": base["status"],
                    "decision": base["decision"],
                    "bay_id": target.bay_id,
                    "initial": {
                        "lateral_m": round(
                            initial_measurement.lateral_error_m, 4
                        ),
                        "heading_deg": round(
                            initial_measurement.heading_error_deg, 4
                        ),
                        "longitudinal_m": round(
                            initial_measurement.longitudinal_error_m, 4
                        ),
                        "boundary_m": initial_measurement.boundary_clearance_m,
                    },
                    "final": {
                        "lateral_m": round(final_measurement.lateral_error_m, 4),
                        "heading_deg": round(
                            final_measurement.heading_error_deg, 4
                        ),
                        "longitudinal_m": round(
                            final_measurement.longitudinal_error_m, 4
                        ),
                        "boundary_m": final_measurement.boundary_clearance_m,
                    },
                    "rounds": len(round_records),
                    "collisions": len(collision_events),
                    "final_speed": final_state["speed"],
                    "entry_executed": False,
                    "parking_arc_executed": False,
                    "reason": base.get("error"),
                },
                ensure_ascii=False,
                indent=2,
            )
        )
        return 0 if success else 3
    except Exception as error:
        base["status"] = "SAFE_STOP"
        base["decision"] = AlignmentStage.SAFE_STOP
        base["error"] = f"{type(error).__name__}: {error}"
        base["traceback"] = traceback.format_exc()
        base["finished_utc"] = _utc_now()
        try:
            if initial_measurement is not None:
                base["final_measurement"] = initial_measurement.to_metadata()
            base["collision_events"] = list(collision_events)
        except Exception:
            pass
        try:
            revoked = revoke_alignment_authorization(authorization, base["error"])
            base["alignment_authorization"] = revoked.to_metadata()
            _write_json(
                out_dir / "alignment_authorization.json",
                revoked.to_metadata(),
            )
        except Exception:
            pass
        _write_json(out_dir / "result.json", base)
        print(json.dumps(base, ensure_ascii=False, indent=2)[:6000])
        return 3
    finally:
        if bridge is not None:
            try:
                transactions = list(bridge.transactions)
                # Phase-level qualification in the evidence builder decides
                # which samples count (FORWARD, complete, identity-matched,
                # fresh). The complete same-episode log is persisted so a
                # forward phase is never discarded merely because another
                # phase of the same request is reverse.
                reposition_transactions = [
                    transaction
                    for transaction in transactions
                    if "cap07b-03-rep" in str(
                        transaction.get("request_id") or ""
                    )
                ]
                with (out_dir / "kernel_bridge_transactions.jsonl").open(
                    "w", encoding="utf-8"
                ) as handle:
                    for transaction in transactions:
                        handle.write(
                            json.dumps(transaction, ensure_ascii=False) + "\n"
                        )
                if reposition_transactions:
                    with (out_dir / "reposition_transactions.jsonl").open(
                        "w", encoding="utf-8"
                    ) as handle:
                        for transaction in reposition_transactions:
                            handle.write(
                                json.dumps(transaction, ensure_ascii=False)
                                + "\n"
                            )
            except Exception as error:
                print(
                    f"bridge evidence error: {type(error).__name__}: {error}",
                    file=sys.stderr,
                )
        if host_client is not None and not keep_runtime:
            try:
                stderr_lines = host_client.stderr_lines
                (out_dir / "kernel_host_stderr.log").write_text(
                    "".join(stderr_lines), encoding="utf-8"
                )
                host_client.close()
            except Exception as error:
                print(
                    f"host cleanup error: {type(error).__name__}: {error}",
                    file=sys.stderr,
                )
        unresolved_reason = None
        if bridge is not None:
            unresolved_getter = getattr(
                bridge, "unresolved_execution_reason", None
            )
            if callable(unresolved_getter):
                try:
                    unresolved_reason = unresolved_getter()
                except Exception as error:  # noqa: BLE001
                    unresolved_reason = (
                        "unresolved_state_query_failed:"
                        f"{type(error).__name__}: {error}"
                    )
        if unresolved_reason is not None:
            base["execution_unresolved"] = unresolved_reason
            base["cleanup_skipped_unresolved"] = True
            _write_json(out_dir / "result.json", base)
        if bridge is not None and not keep_runtime:
            try:
                bridge.close()
            except Exception as error:
                print(
                    f"bridge cleanup error: {type(error).__name__}: {error}",
                    file=sys.stderr,
                )
        if session is not None and not keep_runtime:
            if unresolved_reason is not None:
                print(
                    "cleanup skipped while execution unresolved: "
                    f"{unresolved_reason}",
                    file=sys.stderr,
                )
            else:
                try:
                    cleanup = cleanup_session(
                        session.world, session.actors, session.original
                    )
                    session.actors = []
                    base["cleanup"] = {
                        "destroy_errors": cleanup["destroy_errors"],
                        "leftover_vln_actors": cleanup["leftover_vln_actors"],
                    }
                    base["settings"] = {
                        "before": session.original,
                        "after": cleanup["settings_after"],
                        "restored": cleanup["settings_restored"],
                    }
                    _write_json(out_dir / "result.json", base)
                except Exception as error:
                    print(
                        f"cleanup error: {type(error).__name__}: {error}",
                        file=sys.stderr,
                    )
        try:
            log_payload = {
                "started_utc": started,
                "finished_utc": _utc_now(),
                "status": base.get("status"),
                "decision": base.get("decision"),
                "error": base.get("error"),
                "rounds": len(round_records),
                "collision_events": len(collision_events),
                "kernel_executions": base.get("kernel_executions"),
                "initial_measurement": base.get("initial_measurement"),
                "final_measurement": base.get("final_measurement"),
                "budget": base.get("budget"),
                "cleanup": base.get("cleanup"),
            }
            (out_dir / "run.log").write_text(
                json.dumps(log_payload, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
        except Exception as error:
            print(f"run.log error: {type(error).__name__}: {error}", file=sys.stderr)


if __name__ == "__main__":
    sys.exit(main())
