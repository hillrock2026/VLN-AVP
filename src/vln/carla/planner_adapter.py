"""AB-03-02-05: thin Planner Adapter from grounded target to joint planning.

The adapter has exactly two responsibilities:

1. a deterministic readiness gate over the AB-03-02-04 grounding result;
2. one call to the existing :func:`vln.carla.joint_parking.plan_joint_parking`
   when -- and only when -- every hard condition holds.

It does not re-plan, re-bind, re-assess occupancy or create execution
authority. Any blocked result leaves the planner call count at zero.

Inputs that grounding alone cannot provide (the measured AlignmentTarget
geometry, the real vehicle start pose and the runtime occupancy cell grid) are
explicit caller inputs and are validated against the grounding result; they are
never invented here.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.carla.automatic_target_grounding import (
    GROUNDING_AMBIGUOUS,
    GROUNDING_GROUNDED,
    IDENTITY_CONFIRMED_PRODUCTION,
    OCCUPANCY_VACANT,
    PLANNING_READY,
    AutomaticTargetGrounding,
    GroundedTargetCandidate,
)
from vln.carla.joint_parking import (
    JointParkingCandidate,
    JointParkingPlan,
    JointPlanningStatus,
    VehicleStartPose,
    plan_joint_parking,
    require_valid_vehicle_start,
)
from vln.carla.candidate_bay_consistency import (
    assess_candidate_bay_consistency,
)
from vln.carla.north_strip_w6_reassessment import Obstacle
from vln.carla.north_w6_connector_search import CellGrid
from vln.carla.parking_entities import bay_entity
from vln.carla.runtime_scene_state import RuntimeSceneState
from vln.carla.scene_constraints import SceneConstraintSet
from vln.carla.scene_snapshot import COORDINATE_FRAME
from vln.parking.alignment import AlignmentTarget

__all__ = [
    "PLANNER_ADAPTER_SCHEMA_VERSION",
    "GATE_READY_FOR_PLANNER",
    "GATE_NOT_GROUNDED",
    "GATE_AMBIGUOUS",
    "GATE_GROUNDED_NOT_READY",
    "GATE_IDENTITY_UNCONFIRMED",
    "GATE_OCCUPANCY_NOT_CONFIRMED",
    "GATE_EGO_UNAVAILABLE",
    "GATE_RUNTIME_STATE_INVALID",
    "GATE_PLANNER_INPUT_INVALID",
    "STATUS_PLANNED",
    "STATUS_PLANNING_FAILED",
    "PlannerReadinessGate",
    "PlannerAdapterResult",
    "evaluate_planner_readiness",
    "adapt_and_plan_joint_parking",
    "replay_adapter_result_from_joint_plan",
]

PLANNER_ADAPTER_SCHEMA_VERSION = "1"

GATE_READY_FOR_PLANNER = "READY_FOR_PLANNER"
GATE_NOT_GROUNDED = "NOT_GROUNDED"
GATE_AMBIGUOUS = "AMBIGUOUS"
GATE_GROUNDED_NOT_READY = "GROUNDED_NOT_READY"
GATE_IDENTITY_UNCONFIRMED = "IDENTITY_UNCONFIRMED"
GATE_OCCUPANCY_NOT_CONFIRMED = "OCCUPANCY_NOT_CONFIRMED"
GATE_EGO_UNAVAILABLE = "EGO_UNAVAILABLE"
GATE_RUNTIME_STATE_INVALID = "RUNTIME_STATE_INVALID"
GATE_PLANNER_INPUT_INVALID = "PLANNER_INPUT_INVALID"

STATUS_PLANNED = "PLANNED"
STATUS_PLANNING_FAILED = "PLANNING_FAILED"

_GATE_STATUSES = frozenset(
    {
        GATE_READY_FOR_PLANNER,
        GATE_NOT_GROUNDED,
        GATE_AMBIGUOUS,
        GATE_GROUNDED_NOT_READY,
        GATE_IDENTITY_UNCONFIRMED,
        GATE_OCCUPANCY_NOT_CONFIRMED,
        GATE_EGO_UNAVAILABLE,
        GATE_RUNTIME_STATE_INVALID,
        GATE_PLANNER_INPUT_INVALID,
        STATUS_PLANNED,
        STATUS_PLANNING_FAILED,
    }
)

_GEOMETRY_CENTER_TOLERANCE_M = 0.5
_GEOMETRY_OVERLAP_MIN_RATIO = 0.5
_CELLS_COVERAGE_TOLERANCE_M = 1e-6
_EGO_XY_TOLERANCE_M = 1e-3
_EGO_YAWDEG_TOLERANCE = 1e-3


def _nonblank(value: object, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


def _digest(value: object) -> str:
    payload = json.dumps(value, sort_keys=True, ensure_ascii=False).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


@dataclass(frozen=True)
class PlannerReadinessGate:
    """The deterministic decision made before any planner call."""

    status: str
    reasons: tuple[str, ...]
    checks: dict

    def __post_init__(self) -> None:
        if self.status not in _GATE_STATUSES:
            raise ValueError(f"unknown planner gate status {self.status!r}")
        if self.status == GATE_READY_FOR_PLANNER and self.reasons:
            raise ValueError("a ready gate cannot carry blocking reasons")
        if self.status != GATE_READY_FOR_PLANNER and not self.reasons:
            raise ValueError("a blocked gate must carry machine-readable reasons")

    @property
    def ready(self) -> bool:
        return self.status == GATE_READY_FOR_PLANNER

    def to_metadata(self) -> dict:
        return {
            "status": self.status,
            "ready": self.ready,
            "reasons": list(self.reasons),
            "checks": dict(self.checks),
        }


@dataclass(frozen=True)
class PlannerAdapterResult:
    """The gate decision plus at most one real planner result."""

    schema_version: str
    status: str
    task_id: str
    scene_id: str
    grounding_status: str
    grounding_planning_readiness: str
    gate: PlannerReadinessGate
    selected_candidate_key: Optional[str]
    bay_id: Optional[str]
    slot_node_id: Optional[str]
    planner_invoked: bool
    planner_call_count: int
    planner_input: Optional[dict]
    plan: Optional[JointParkingPlan]
    planner_status: Optional[str]
    selected_plan_candidate_id: Optional[str]
    stage_results: dict
    planner_error: Optional[dict]
    blocking_reasons: tuple[str, ...]
    source_references: dict
    provenance: dict
    created_at_utc: str

    def __post_init__(self) -> None:
        if self.schema_version != PLANNER_ADAPTER_SCHEMA_VERSION:
            raise ValueError("unexpected planner adapter schema version")
        if self.status not in _GATE_STATUSES:
            raise ValueError(f"unknown adapter status {self.status!r}")
        if self.status in (STATUS_PLANNED, STATUS_PLANNING_FAILED):
            if not self.planner_invoked or self.planner_call_count != 1:
                raise ValueError(
                    "a planner outcome requires exactly one planner invocation"
                )
        else:
            if self.planner_invoked or self.planner_call_count != 0:
                raise ValueError("a blocked adapter must not invoke the planner")
            if self.plan is not None:
                raise ValueError("a blocked adapter cannot carry a planner plan")
        if self.status == STATUS_PLANNED:
            if self.plan is None or self.plan.status != JointPlanningStatus.FEASIBLE:
                raise ValueError("PLANNED requires a feasible planner plan")
            if self.selected_plan_candidate_id is None:
                raise ValueError("PLANNED requires a selected planner candidate")
        if self.status == STATUS_PLANNING_FAILED and self.plan is not None:
            if self.plan.status == JointPlanningStatus.FEASIBLE:
                raise ValueError(
                    "a FEASIBLE plan cannot be reported as PLANNING_FAILED"
                )
        for key in ("bay_id", "slot_node_id", "selected_candidate_key"):
            value = getattr(self, key)
            if value is not None and (
                not isinstance(value, str) or not value.strip()
            ):
                raise ValueError(f"{key} must be a non-blank str or None")

    def to_metadata(self) -> dict:
        return {
            "schema_version": self.schema_version,
            "task_id": self.task_id,
            "scene_id": self.scene_id,
            "status": self.status,
            "grounding_status": self.grounding_status,
            "grounding_planning_readiness": self.grounding_planning_readiness,
            "gate": self.gate.to_metadata(),
            "selected_candidate_key": self.selected_candidate_key,
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "planner_invoked": self.planner_invoked,
            "planner_call_count": self.planner_call_count,
            "planner_input": (
                None if self.planner_input is None else dict(self.planner_input)
            ),
            "planner_status": self.planner_status,
            "selected_plan_candidate_id": self.selected_plan_candidate_id,
            "stage_results": dict(self.stage_results),
            "planner_plan": (
                None if self.plan is None else self.plan.to_metadata()
            ),
            "planner_error": (
                None if self.planner_error is None else dict(self.planner_error)
            ),
            "blocking_reasons": list(self.blocking_reasons),
            "source_references": dict(self.source_references),
            "provenance": dict(self.provenance),
            "created_at_utc": self.created_at_utc,
            "parking_completed": False,
            "vehicle_executed": False,
            "semantic_note": (
                "planner adaptation only; PLANNED is not vehicle execution or "
                "parking completion"
            ),
        }

    def save(self, path: str | Path) -> Path:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(self.to_metadata(), indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return destination

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "PlannerAdapterResult":
        """Reload a saved result for the production session wiring.

        Only the recorded values are reconstructed; a missing/incomplete plan
        raises instead of being filled in.
        """

        if not isinstance(value, Mapping):
            raise TypeError("planner adapter metadata must be a mapping")
        gate_value = value.get("gate")
        if not isinstance(gate_value, Mapping):
            raise ValueError("planner adapter metadata has no gate")
        gate = PlannerReadinessGate(
            status=str(gate_value["status"]),
            reasons=tuple(str(item) for item in gate_value.get("reasons", ())),
            checks=dict(gate_value.get("checks", {})),
        )
        plan_value = value.get("planner_plan")
        plan = None if plan_value is None else _plan_from_metadata(plan_value)
        return cls(
            schema_version=str(
                value.get("schema_version", PLANNER_ADAPTER_SCHEMA_VERSION)
            ),
            status=str(value["status"]),
            task_id=str(value["task_id"]),
            scene_id=str(value["scene_id"]),
            grounding_status=str(value.get("grounding_status", "INVALID")),
            grounding_planning_readiness=str(
                value.get("grounding_planning_readiness", "INVALID")
            ),
            gate=gate,
            selected_candidate_key=value.get("selected_candidate_key"),
            bay_id=value.get("bay_id"),
            slot_node_id=value.get("slot_node_id"),
            planner_invoked=bool(value.get("planner_invoked", False)),
            planner_call_count=int(value.get("planner_call_count", 0)),
            planner_input=(
                None
                if value.get("planner_input") is None
                else dict(value["planner_input"])
            ),
            plan=plan,
            planner_status=value.get("planner_status"),
            selected_plan_candidate_id=value.get("selected_plan_candidate_id"),
            stage_results=dict(value.get("stage_results", {})),
            planner_error=(
                None
                if value.get("planner_error") is None
                else dict(value["planner_error"])
            ),
            blocking_reasons=tuple(
                str(item) for item in value.get("blocking_reasons", ())
            ),
            source_references=dict(value.get("source_references", {})),
            provenance=dict(value.get("provenance", {})),
            created_at_utc=str(value.get("created_at_utc", "")),
        )

    @classmethod
    def load(cls, path: str | Path) -> "PlannerAdapterResult":
        return cls.from_metadata(
            json.loads(Path(path).read_text(encoding="utf-8"))
        )


def _candidate_from_metadata(value: Mapping[str, Any]) -> JointParkingCandidate:
    return JointParkingCandidate(
        candidate_id=str(value["candidate_id"]),
        connector_planner=str(value["connector_planner"]),
        start_pose=dict(value.get("start_pose", {})),
        connector=dict(value.get("connector", {})),
        staging_pose=dict(value.get("staging_pose", {})),
        approach=dict(value.get("approach", {})),
        alignment=dict(value.get("alignment", {})),
        entry=dict(value.get("entry", {})),
        feasible=bool(value["feasible"]),
        classification=str(value.get("classification", "")),
        rejection_reasons=tuple(
            str(item) for item in value.get("rejection_reasons", ())
        ),
        soft_costs=dict(value.get("soft_costs", {})),
        alignment_reachability=dict(value.get("alignment_reachability", {})),
    )


def _plan_from_metadata(value: Mapping[str, Any]) -> JointParkingPlan:
    start_value = value.get("start_pose")
    if not isinstance(start_value, Mapping):
        raise ValueError("planner plan metadata has no start_pose")
    start = VehicleStartPose(
        x=float(start_value["x"]),
        y=float(start_value["y"]),
        z=float(start_value["z"]),
        yaw_rad=float(start_value["yaw_rad"]),
        speed_mps=float(start_value.get("speed_mps", 0.0)),
        source=str(start_value["source"]),
        captured_at_utc=str(start_value["captured_at_utc"]),
        frame=start_value.get("frame"),
    )
    candidates = tuple(
        _candidate_from_metadata(item)
        for item in value.get("candidates", ())
    )
    selected_value = value.get("selected")
    selected = (
        None if selected_value is None else _candidate_from_metadata(selected_value)
    )
    return JointParkingPlan(
        status=str(value["status"]),
        scene_id=str(value.get("scene_id", "")),
        target_id=str(value.get("target_id", "")),
        start_pose=start,
        selected=selected,
        candidates=candidates,
        reasons=tuple(str(item) for item in value.get("reasons", ())),
        inputs_metadata=dict(value.get("inputs", {})),
        config=dict(value.get("config", {})),
    )


# --------------------------------------------------------------------------- #
# Replay handoff
# --------------------------------------------------------------------------- #

#: The archived joint planner audited exactly these inputs. The live AB-03 gate
#: checks that need a runtime session are not asserted here: they are replaced
#: by an explicit live-state consistency record that the caller must supply.
REPLAY_GATE_CHECKS = (
    "task_link",
    "scene_link",
    "planner_target_present",
    "slot_node_match",
    "candidate_link",
    "geometry_link",
    "geometry_identity",
    "obstacles_valid",
)


def replay_adapter_result_from_joint_plan(
    plan_metadata: Mapping[str, Any],
    *,
    task_id: str,
    scene_id: str,
    bay_id: str,
    slot_node_id: str,
    target_geometry: AlignmentTarget,
    source_path: str,
    created_at_utc: Optional[str] = None,
) -> PlannerAdapterResult:
    """Rebuild a replay-only adapter result from an archived real joint plan.

    This is a handoff reconstruction, not planning: the planner was invoked
    exactly once when the archived plan was produced, and its selected
    candidate, evaluated trajectory and terminal classification are preserved
    verbatim. ``provenance.replay_handoff`` marks the result so that the graph
    adapter requires a live-state consistency record before composition.

    The readiness gate only asserts the facts the archived plan actually
    recorded. Identity/occupancy/runtime checks that require a live AB-03
    grounding session are deliberately *not* invented; they are replaced by
    ``replay_consistency`` at graph composition time.
    """

    if not isinstance(plan_metadata, Mapping):
        raise TypeError("plan_metadata must be a mapping")
    if not isinstance(target_geometry, AlignmentTarget):
        raise TypeError("target_geometry must be an AlignmentTarget")
    if type(source_path) is not str or not source_path.strip():
        raise ValueError("source_path must be a non-blank string")

    plan = _plan_from_metadata(plan_metadata)
    if plan.status != JointPlanningStatus.FEASIBLE or plan.selected is None:
        raise ValueError(
            "the archived joint plan is not FEASIBLE; it cannot be replayed"
        )
    if plan.target_id != bay_id:
        raise ValueError(
            f"archived plan target {plan.target_id!r} does not match {bay_id!r}"
        )
    if plan.selected.feasible is not True:
        raise ValueError("the archived selected candidate is not feasible")

    target_meta = dict(target_geometry.to_metadata())
    if (
        target_meta.get("bay_id") != bay_id
        or target_meta.get("slot_node_id") != slot_node_id
    ):
        raise ValueError(
            "target geometry identity "
            f"{target_meta.get('bay_id')}/{target_meta.get('slot_node_id')} does "
            f"not match {bay_id}/{slot_node_id}"
        )
    if target_meta.get("geometry_status") != "valid":
        raise ValueError("target geometry is not measured-valid")

    reassessment = dict(
        (plan.inputs_metadata or {}).get("reassessment") or {}
    )
    planner_input = {
        "scene_id": scene_id,
        "task_id": task_id,
        "target": target_meta,
        "start": plan.start_pose.to_metadata(),
        "known_obstacle_count": int(
            reassessment.get("known_obstacle_count") or 0
        ),
        "unknown_obstacle_count": int(
            reassessment.get("unknown_obstacle_count") or 0
        ),
        "evidence_dir": str(Path(source_path).parent),
        "config": dict(plan.config),
        "source_bay_id": bay_id,
        "source_slot_node_id": slot_node_id,
        "replay_source_path": source_path,
    }
    gate = PlannerReadinessGate(
        status=GATE_READY_FOR_PLANNER,
        reasons=(),
        checks={key: True for key in REPLAY_GATE_CHECKS},
    )
    return PlannerAdapterResult(
        schema_version=PLANNER_ADAPTER_SCHEMA_VERSION,
        status=STATUS_PLANNED,
        task_id=task_id,
        scene_id=scene_id,
        grounding_status="REPLAY_ARCHIVED",
        grounding_planning_readiness="REPLAY_ARCHIVED",
        gate=gate,
        selected_candidate_key=f"replay:{plan.selected.candidate_id}",
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        planner_invoked=True,
        planner_call_count=1,
        planner_input=planner_input,
        plan=plan,
        planner_status=plan.status,
        selected_plan_candidate_id=plan.selected.candidate_id,
        stage_results=_stage_results(plan),
        planner_error=None,
        blocking_reasons=(),
        source_references={"replay_plan": source_path},
        provenance={
            "adapter": (
                "vln.carla.planner_adapter."
                "replay_adapter_result_from_joint_plan"
            ),
            "adapter_version": PLANNER_ADAPTER_SCHEMA_VERSION,
            "planner_function": "vln.carla.joint_parking.plan_joint_parking",
            "planner_invoked": True,
            "replay_handoff": True,
            "replay_source": "ARCHIVED_JOINT_PLAN",
            "source_path": source_path,
            "archived_scene_id": plan.scene_id,
            "archived_target_id": plan.target_id,
            "archived_start_captured_at_utc": plan.start_pose.captured_at_utc,
            "read_only": True,
            "live_planning": False,
            "identity_reconstructed": False,
            "occupancy_reassessed": False,
            "ego_fabricated": False,
        },
        created_at_utc=created_at_utc or _utc_now(),
    )


# --------------------------------------------------------------------------- #
# Gate
# --------------------------------------------------------------------------- #


def _selected_candidate(
    grounding: AutomaticTargetGrounding,
) -> Optional[GroundedTargetCandidate]:
    if grounding.selected_candidate_key is None:
        return None
    try:
        return grounding.candidate(grounding.selected_candidate_key)
    except KeyError:
        return None


def _identity_reasons(
    grounding: AutomaticTargetGrounding,
    selected: Optional[GroundedTargetCandidate],
    checks: dict,
    reasons: list[str],
) -> None:
    if selected is None:
        checks["identity_confirmed"] = False
        reasons.append("SELECTED_CANDIDATE_MISSING")
        return
    confirmed = (
        selected.production_identity_status == IDENTITY_CONFIRMED_PRODUCTION
        and selected.production_bay_id is not None
        and selected.slot_node_id is not None
    )
    checks["identity_confirmed"] = confirmed
    if not confirmed:
        reasons.append(
            "IDENTITY_NOT_CONFIRMED:" + selected.production_identity_status
        )
        return
    try:
        entity = bay_entity(selected.production_bay_id)
    except KeyError:
        checks["identity_registered"] = False
        reasons.append(
            f"PRODUCTION_BAY_UNREGISTERED:{selected.production_bay_id}"
        )
        return
    checks["identity_registered"] = True
    if entity.slot_node_id != selected.slot_node_id:
        reasons.append(
            "SLOT_NODE_MISMATCH:"
            f"{selected.slot_node_id}!={entity.slot_node_id}"
        )
        checks["slot_node_match"] = False
    else:
        checks["slot_node_match"] = True
    evidence = selected.identity_evidence
    evidence_ok = (
        evidence.get("status") == IDENTITY_CONFIRMED_PRODUCTION
        and evidence.get("bay_id") == selected.production_bay_id
        and evidence.get("slot_node_id") == selected.slot_node_id
        and bool(str(evidence.get("source", "")).strip())
        and bool(str(evidence.get("evidence_ref", "")).strip())
    )
    checks["identity_evidence"] = evidence_ok
    if not evidence_ok:
        reasons.append("IDENTITY_EVIDENCE_INVALID")
    planner_target = grounding.planner_target or {}
    target_ok = (
        planner_target.get("bay_id") == selected.production_bay_id
        and planner_target.get("slot_node_id") == selected.slot_node_id
        and planner_target.get("source_constraint_candidate_key")
        == selected.constraint_candidate_key
    )
    checks["planner_target_matches_selection"] = target_ok
    if not target_ok:
        reasons.append("PLANNER_TARGET_MISMATCH")


def _occupancy_reasons(
    selected: Optional[GroundedTargetCandidate],
    checks: dict,
    reasons: list[str],
) -> None:
    if selected is None:
        checks["occupancy_vacant"] = False
        return
    vacant = selected.occupancy_status == OCCUPANCY_VACANT
    checks["occupancy_vacant"] = vacant
    if not vacant:
        reasons.append(f"OCCUPANCY_NOT_VACANT:{selected.occupancy_status}")
    visual = (selected.occupancy_evidence or {}).get("visual") or {}
    assessment = visual.get("assessment") or {}
    sufficient = (
        visual.get("status") == OCCUPANCY_VACANT
        and assessment.get("sufficient") is True
        and assessment.get("target_bay_id") == selected.production_bay_id
        and assessment.get("target_slot_node_id") == selected.slot_node_id
    )
    checks["visual_vacancy_sufficient"] = sufficient
    if not sufficient:
        reasons.append("VISUAL_VACANCY_EVIDENCE_INSUFFICIENT")
    runtime = (selected.occupancy_evidence or {}).get("runtime") or {}
    runtime_status = runtime.get("status")
    runtime_conflict = runtime_status == "CONFLICT" or "CONFLICT_CELL_INTERSECTED" in (
        runtime.get("issues") or ()
    )
    runtime_ok = not runtime_conflict and runtime_status not in (
        "OCCUPIED",
        "CONFLICT",
    )
    checks["runtime_occupancy_not_conflicting"] = runtime_ok
    if not runtime_ok:
        reasons.append(f"RUNTIME_OCCUPANCY_CONFLICTS:{runtime_status}")


def _runtime_reasons(
    grounding: AutomaticTargetGrounding,
    runtime: Optional[RuntimeSceneState],
    cells: Optional[CellGrid],
    checks: dict,
    reasons: list[str],
) -> None:
    if runtime is None:
        checks["runtime_state_valid"] = False
        reasons.append("RUNTIME_STATE_UNAVAILABLE")
        return
    valid = runtime.is_valid_runtime_state
    checks["runtime_state_valid"] = valid
    if not valid:
        reasons.append(f"RUNTIME_STATE_INVALID:{runtime.association_status}")
    if grounding.runtime_scene_id != runtime.runtime_scene_id:
        reasons.append(
            "RUNTIME_ID_MISMATCH:"
            f"{grounding.runtime_scene_id}!={runtime.runtime_scene_id}"
        )
        checks["runtime_id_match"] = False
    else:
        checks["runtime_id_match"] = True
    if cells is None:
        checks["cells_match_runtime"] = False
        reasons.append("CELLS_MISSING")
        return
    expected = runtime.occupancy.coverage_bounds_m
    actual = cells.coverage_bounds
    match = len(expected) == 4 and all(
        abs(float(a) - float(b)) <= _CELLS_COVERAGE_TOLERANCE_M
        for a, b in zip(expected, actual)
    )
    checks["cells_match_runtime"] = match
    if not match:
        reasons.append("CELLS_COVERAGE_MISMATCH")


def _ego_reasons(
    runtime: Optional[RuntimeSceneState],
    ego_start: Optional[VehicleStartPose],
    *,
    now_utc: Optional[datetime],
    max_start_age_s: Optional[float],
    checks: dict,
    reasons: list[str],
) -> None:
    ego_available = runtime is not None and runtime.ego.available
    checks["ego_available"] = ego_available
    if not ego_available:
        reasons.append("EGO_UNAVAILABLE")
        return
    if ego_start is None:
        checks["ego_start_matches_runtime"] = False
        reasons.append("EGO_START_MISSING")
        return
    if runtime is None or runtime.ego.location_xyz_m is None or (
        runtime.ego.yaw_deg is None
    ):
        checks["ego_start_matches_runtime"] = False
        reasons.append("EGO_START_MISSING")
        return
    x, y, z = runtime.ego.location_xyz_m
    position_ok = (
        abs(ego_start.x - x) <= _EGO_XY_TOLERANCE_M
        and abs(ego_start.y - y) <= _EGO_XY_TOLERANCE_M
        and abs(ego_start.z - z) <= _EGO_XY_TOLERANCE_M
    )
    expected_yaw = math.radians(runtime.ego.yaw_deg)
    yaw_ok = abs(math.remainder(ego_start.yaw_rad - expected_yaw, 2 * math.pi)) <= (
        math.radians(_EGO_YAWDEG_TOLERANCE)
    )
    frame_ok = (
        runtime.ego.frame is None
        or ego_start.frame is None
        or ego_start.frame == runtime.ego.frame
    )
    match = position_ok and yaw_ok and frame_ok
    checks["ego_start_matches_runtime"] = match
    if not match:
        reasons.append("EGO_START_MISMATCH")
    try:
        require_valid_vehicle_start(
            ego_start,
            now_utc=now_utc,
            max_age_s=max_start_age_s,
        )
        checks["ego_start_valid"] = True
    except Exception as exc:  # InvalidVehicleStartError is a ValueError
        checks["ego_start_valid"] = False
        code = getattr(exc, "code", type(exc).__name__)
        reasons.append(f"EGO_START_INVALID:{code}")


def _geometry_reasons(
    grounding: AutomaticTargetGrounding,
    constraints: SceneConstraintSet,
    selected: Optional[GroundedTargetCandidate],
    target_geometry: Optional[AlignmentTarget],
    checks: dict,
    reasons: list[str],
) -> None:
    # The production bay constants are expressed in the CARLA world frame; a
    # scene declared in any other frame cannot be compared against them.
    if getattr(constraints, "coordinate_frame", None) != COORDINATE_FRAME:
        checks["geometry_frame"] = False
        checks["geometry_link"] = False
        reasons.append("TARGET_GEOMETRY_FRAME_MISMATCH")
        return
    checks["geometry_frame"] = True
    if selected is None:
        checks["candidate_link"] = False
        return
    try:
        candidate = constraints.candidate_by_key(selected.constraint_candidate_key)
    except KeyError:
        checks["candidate_link"] = False
        reasons.append(
            "CANDIDATE_LINK_MISSING:" + selected.constraint_candidate_key
        )
        return
    link = candidate.original_candidate_id == selected.original_candidate_id
    checks["candidate_link"] = link
    if not link:
        reasons.append("CANDIDATE_ID_MISMATCH")
    if target_geometry is None:
        checks["geometry_link"] = False
        reasons.append("TARGET_GEOMETRY_MISSING")
        return
    if not isinstance(target_geometry, AlignmentTarget):
        checks["geometry_link"] = False
        reasons.append("TARGET_GEOMETRY_INVALID_TYPE")
        return
    identity_ok = (
        target_geometry.bay_id == selected.production_bay_id
        and target_geometry.slot_node_id == selected.slot_node_id
        and target_geometry.target_id == selected.production_bay_id
    )
    checks["geometry_identity"] = identity_ok
    if not identity_ok:
        reasons.append("TARGET_GEOMETRY_IDENTITY_MISMATCH")
        checks["geometry_link"] = False
        return
    # The candidate is the *measured parking region* while the production bay
    # polygon is the *complete declared bay boundary*; their centroids need not
    # coincide. Compare the candidate against the shared measured region (the
    # intersection of the two polygons) with the unchanged 0.5 m tolerance, and
    # require the candidate centroid to lie inside the declared bay. This rejects
    # a candidate that only partially overlaps an adjacent bay or is displaced
    # out of the declared bay, without comparing against the parking-pose anchor.
    consistency = assess_candidate_bay_consistency(
        candidate.polygon_xy_m,
        target_geometry.bay_polygon,
        center_tolerance_m=_GEOMETRY_CENTER_TOLERANCE_M,
        min_candidate_coverage=_GEOMETRY_OVERLAP_MIN_RATIO,
    )
    checks["geometry_coverage"] = consistency.coverage_sufficient
    checks["geometry_polygon"] = consistency.coverage_sufficient
    if not consistency.coverage_sufficient:
        reasons.append(
            "TARGET_GEOMETRY_OVERLAP_LOW:"
            f"{consistency.candidate_coverage_ratio:.3f}"
        )
    checks["geometry_centroid_inside"] = consistency.centroid_inside_bay
    if not consistency.centroid_inside_bay:
        reasons.append("TARGET_GEOMETRY_CENTROID_OUTSIDE_BAY")
    checks["geometry_center"] = (
        consistency.center_consistent and consistency.centroid_inside_bay
    )
    if consistency.centroid_offset_m is None:
        reasons.append("TARGET_GEOMETRY_NO_SHARED_REGION")
    elif not consistency.center_consistent:
        reasons.append(
            "TARGET_GEOMETRY_CENTER_MISMATCH:"
            f"{consistency.centroid_offset_m:.3f}"
        )
    checks["geometry_link"] = (
        checks.get("geometry_polygon", False)
        and checks.get("geometry_center", False)
    )


def evaluate_planner_readiness(
    task: Any,
    grounding: Any,
    constraints: Any,
    runtime_state: Optional[RuntimeSceneState],
    *,
    target_geometry: Optional[AlignmentTarget] = None,
    ego_start: Optional[VehicleStartPose] = None,
    cells: Optional[CellGrid] = None,
    known_obstacles: Sequence[Obstacle] = (),
    unknown_obstacles: Sequence[Obstacle] = (),
    now_utc: Optional[datetime] = None,
    max_start_age_s: Optional[float] = None,
) -> PlannerReadinessGate:
    """Evaluate every hard precondition without calling the planner."""

    checks: dict = {}
    reasons: list[str] = []

    if not isinstance(grounding, AutomaticTargetGrounding):
        return PlannerReadinessGate(
            status=GATE_PLANNER_INPUT_INVALID,
            reasons=("GROUNDING_RESULT_INVALID_TYPE",),
            checks={"grounding_result_type": False},
        )
    if not isinstance(constraints, SceneConstraintSet):
        return PlannerReadinessGate(
            status=GATE_PLANNER_INPUT_INVALID,
            reasons=("SCENE_CONSTRAINTS_INVALID_TYPE",),
            checks={"constraints_type": False},
        )
    if getattr(task, "task_id", None) != grounding.task_id:
        reasons.append("TASK_ID_MISMATCH")
        checks["task_link"] = False
    else:
        checks["task_link"] = True
    if constraints.scene_id != grounding.scene_id:
        reasons.append("SCENE_ID_MISMATCH")
        checks["scene_link"] = False
    else:
        checks["scene_link"] = True

    selected = _selected_candidate(grounding)
    qualified = [item for item in grounding.candidates if item.target_qualified]
    unique = (
        len(qualified) == 1
        and selected is not None
        and qualified[0].constraint_candidate_key
        == selected.constraint_candidate_key
    )
    checks["unique_qualified_target"] = unique
    if not unique:
        reasons.append(f"TARGET_NOT_UNIQUE:{len(qualified)}")
    planner_target_present = grounding.planner_target is not None
    checks["planner_target_present"] = planner_target_present
    if not planner_target_present:
        reasons.append("PLANNER_TARGET_MISSING")
    ready_flag = grounding.planning_readiness == PLANNING_READY
    checks["grounding_ready_flag"] = ready_flag
    if not ready_flag:
        reasons.append(
            f"GROUNDING_NOT_READY:{grounding.planning_readiness}"
        )

    if grounding.grounding_status != GROUNDING_GROUNDED:
        checks["grounding_status"] = False
        grounding_blockers = [
            f"GROUNDING_BLOCKER:{item}"
            for item in getattr(grounding, "blocking_reasons", ())
        ]
        if grounding.grounding_status == GROUNDING_AMBIGUOUS:
            return PlannerReadinessGate(
                status=GATE_AMBIGUOUS,
                reasons=tuple(
                    dict.fromkeys(
                        reasons + grounding_blockers + ["GROUNDING_AMBIGUOUS"]
                    )
                ),
                checks=checks,
            )
        return PlannerReadinessGate(
            status=GATE_NOT_GROUNDED,
            reasons=tuple(
                dict.fromkeys(
                    reasons
                    + grounding_blockers
                    + [f"GROUNDING_NOT_GROUNDED:{grounding.grounding_status}"]
                )
            ),
            checks=checks,
        )
    checks["grounding_status"] = True

    _identity_reasons(grounding, selected, checks, reasons)
    _occupancy_reasons(selected, checks, reasons)
    _runtime_reasons(grounding, runtime_state, cells, checks, reasons)
    _ego_reasons(
        runtime_state,
        ego_start,
        now_utc=now_utc,
        max_start_age_s=max_start_age_s,
        checks=checks,
        reasons=reasons,
    )
    _geometry_reasons(
        grounding, constraints, selected, target_geometry, checks, reasons
    )

    obstacles_ok = all(
        isinstance(item, Obstacle)
        for item in tuple(known_obstacles) + tuple(unknown_obstacles)
    )
    checks["obstacles_valid"] = obstacles_ok
    if not obstacles_ok:
        reasons.append("OBSTACLE_INPUT_INVALID")

    identity_keys = (
        "identity_confirmed",
        "identity_registered",
        "slot_node_match",
        "identity_evidence",
    )
    occupancy_keys = (
        "occupancy_vacant",
        "visual_vacancy_sufficient",
        "runtime_occupancy_not_conflicting",
    )
    runtime_keys = ("runtime_state_valid", "runtime_id_match")
    ego_keys = (
        "ego_available",
        "ego_start_matches_runtime",
        "ego_start_valid",
    )
    input_keys = (
        "task_link",
        "scene_link",
        "planner_target_present",
        "planner_target_matches_selection",
        "candidate_link",
        "geometry_link",
        "geometry_identity",
        "cells_match_runtime",
        "obstacles_valid",
    )
    if not all(checks.get(key, False) for key in identity_keys):
        status = GATE_IDENTITY_UNCONFIRMED
    elif not all(checks.get(key, False) for key in occupancy_keys):
        status = GATE_OCCUPANCY_NOT_CONFIRMED
    elif not all(checks.get(key, False) for key in runtime_keys):
        status = GATE_RUNTIME_STATE_INVALID
    elif not all(checks.get(key, False) for key in ego_keys):
        status = GATE_EGO_UNAVAILABLE
    elif not all(checks.get(key, False) for key in input_keys):
        status = GATE_PLANNER_INPUT_INVALID
    elif not checks.get("unique_qualified_target", False):
        status = GATE_GROUNDED_NOT_READY
    elif not ready_flag:
        status = GATE_GROUNDED_NOT_READY
    else:
        status = GATE_READY_FOR_PLANNER
        reasons = []

    if status == GATE_READY_FOR_PLANNER:
        return PlannerReadinessGate(
            status=status, reasons=(), checks=checks
        )
    return PlannerReadinessGate(
        status=status,
        reasons=tuple(dict.fromkeys(reasons)),
        checks=checks,
    )


# --------------------------------------------------------------------------- #
# Adapter
# --------------------------------------------------------------------------- #


def _planner_input_summary(
    grounding: AutomaticTargetGrounding,
    target: AlignmentTarget,
    start: VehicleStartPose,
    cells: CellGrid,
    known_obstacles: Sequence[Obstacle],
    unknown_obstacles: Sequence[Obstacle],
    evidence_dir: str,
    planner_config: Mapping[str, Any],
) -> dict:
    return {
        "scene_id": grounding.scene_id,
        "task_id": grounding.task_id,
        "target": target.to_metadata(),
        "start": start.to_metadata(),
        "cells": cells.to_metadata(),
        "known_obstacle_count": len(known_obstacles),
        "unknown_obstacle_count": len(unknown_obstacles),
        "evidence_dir": evidence_dir,
        "config": dict(planner_config),
        "source_constraint_candidate_key": grounding.selected_candidate_key,
        "source_bay_id": grounding.selected_bay_id,
        "source_slot_node_id": grounding.selected_slot_node_id,
    }


def _stage_results(plan: Optional[JointParkingPlan]) -> dict:
    if plan is None:
        return {}
    selected = plan.selected
    if selected is None:
        return {
            "selected": None,
            "connector": None,
            "alignment": None,
            "entry": None,
            "candidate_count": len(plan.candidates),
        }
    return {
        "selected_candidate_id": selected.candidate_id,
        "connector": dict(selected.connector),
        "alignment": dict(selected.alignment),
        "entry": dict(selected.entry),
        "staging_pose": dict(selected.staging_pose),
        "classification": selected.classification,
        "candidate_count": len(plan.candidates),
        "feasible_count": sum(1 for item in plan.candidates if item.feasible),
    }


def adapt_and_plan_joint_parking(
    task: Any,
    grounding: Any,
    constraints: Any,
    runtime_state: Optional[RuntimeSceneState],
    *,
    target_geometry: Optional[AlignmentTarget] = None,
    ego_start: Optional[VehicleStartPose] = None,
    cells: Optional[CellGrid] = None,
    known_obstacles: Sequence[Obstacle] = (),
    unknown_obstacles: Sequence[Obstacle] = (),
    evidence_dir: str | Path = ".",
    max_endpoints: int = 5,
    max_candidates: int = 60,
    topology_search: bool = False,
    include_short_dubins: bool = True,
    store_poses: bool = False,
    now_utc: Optional[datetime] = None,
    max_start_age_s: Optional[float] = None,
    task_path: Optional[str] = None,
    grounding_path: Optional[str] = None,
    constraints_path: Optional[str] = None,
    runtime_path: Optional[str] = None,
    ego_self_exclusion: bool = False,
    entry_maneuver_search: bool = False,
) -> PlannerAdapterResult:
    """Gate the grounding result and call the unchanged joint planner at most once."""

    gate = evaluate_planner_readiness(
        task,
        grounding,
        constraints,
        runtime_state,
        target_geometry=target_geometry,
        ego_start=ego_start,
        cells=cells,
        known_obstacles=known_obstacles,
        unknown_obstacles=unknown_obstacles,
        now_utc=now_utc,
        max_start_age_s=max_start_age_s,
    )
    task_id = (
        str(getattr(task, "task_id", ""))
        if getattr(task, "task_id", None)
        else ""
    )
    scene_id = (
        str(getattr(grounding, "scene_id", ""))
        if getattr(grounding, "scene_id", None)
        else (
            constraints.scene_id
            if isinstance(constraints, SceneConstraintSet)
            else ""
        )
    )
    base = {
        "schema_version": PLANNER_ADAPTER_SCHEMA_VERSION,
        "task_id": task_id or "unknown-task",
        "scene_id": scene_id or "unknown-scene",
        "grounding_status": str(
            getattr(grounding, "grounding_status", "INVALID")
        ),
        "grounding_planning_readiness": str(
            getattr(grounding, "planning_readiness", "INVALID")
        ),
        "gate": gate,
        "selected_candidate_key": getattr(grounding, "selected_candidate_key", None),
        "bay_id": getattr(grounding, "selected_bay_id", None),
        "slot_node_id": getattr(grounding, "selected_slot_node_id", None),
        "planner_invoked": False,
        "planner_call_count": 0,
        "planner_input": None,
        "plan": None,
        "planner_status": None,
        "selected_plan_candidate_id": None,
        "stage_results": {},
        "planner_error": None,
        "blocking_reasons": gate.reasons,
        "source_references": {
            "task": task_path,
            "grounding": grounding_path,
            "constraints": constraints_path,
            "runtime_state": runtime_path,
        },
        "provenance": {
            "adapter": "vln.carla.planner_adapter.adapt_and_plan_joint_parking",
            "adapter_version": PLANNER_ADAPTER_SCHEMA_VERSION,
            "planner_function": "vln.carla.joint_parking.plan_joint_parking",
            "planner_invoked": False,
            "read_only": True,
            "identity_reconstructed": False,
            "occupancy_reassessed": False,
            "ego_fabricated": False,
            "ego_self_exclusion": bool(ego_self_exclusion),
            "gate_reasons": list(gate.reasons),
            "gate_digest": _digest(gate.to_metadata()),
        },
        "created_at_utc": _utc_now(),
    }
    if not gate.ready:
        return PlannerAdapterResult(status=gate.status, **base)

    assert target_geometry is not None
    assert ego_start is not None
    assert cells is not None
    planner_config = {
        "max_endpoints": max_endpoints,
        "max_candidates": max_candidates,
        "topology_search": topology_search,
        "include_short_dubins": include_short_dubins,
        "store_poses": store_poses,
        "max_start_age_s": max_start_age_s,
        "entry_maneuver_search": entry_maneuver_search,
    }
    planner_input = _planner_input_summary(
        grounding,
        target_geometry,
        ego_start,
        cells,
        known_obstacles,
        unknown_obstacles,
        str(evidence_dir),
        planner_config,
    )
    try:
        plan = plan_joint_parking(
            target_geometry,
            ego_start,
            cells,
            known_obstacles=known_obstacles,
            unknown_obstacles=unknown_obstacles,
            evidence_dir=evidence_dir,
            scene_id=grounding.scene_id,
            max_endpoints=max_endpoints,
            max_candidates=max_candidates,
            topology_search=topology_search,
            include_short_dubins=include_short_dubins,
            store_poses=store_poses,
            now_utc=now_utc,
            max_start_age_s=max_start_age_s,
            ego_self_exclusion=ego_self_exclusion,
            entry_maneuver_search=entry_maneuver_search,
        )
    except Exception as exc:  # noqa: BLE001 - recorded with diagnostics
        return PlannerAdapterResult(
            status=STATUS_PLANNING_FAILED,
            **{
                **base,
                "planner_invoked": True,
                "planner_call_count": 1,
                "planner_input": planner_input,
                "planner_error": {
                    "type": type(exc).__name__,
                    "message": str(exc)[:1024],
                },
                "blocking_reasons": (
                    f"PLANNER_EXCEPTION:{type(exc).__name__}",
                ),
                "provenance": {
                    **base["provenance"],
                    "planner_invoked": True,
                },
            },
        )

    planned = (
        plan.status == JointPlanningStatus.FEASIBLE and plan.selected is not None
    )
    selected_plan_id = None if plan.selected is None else plan.selected.candidate_id
    planning_reasons = () if planned else tuple(plan.reasons)
    return PlannerAdapterResult(
        status=STATUS_PLANNED if planned else STATUS_PLANNING_FAILED,
        **{
            **base,
            "planner_invoked": True,
            "planner_call_count": 1,
            "planner_input": planner_input,
            "plan": plan,
            "planner_status": plan.status,
            "selected_plan_candidate_id": selected_plan_id,
            "stage_results": _stage_results(plan),
            "blocking_reasons": planning_reasons,
            "provenance": {
                **base["provenance"],
                "planner_invoked": True,
                "planner_status": plan.status,
                "planner_reasons": list(plan.reasons),
            },
        },
    )


def _utc_now() -> str:
    from datetime import timezone

    return datetime.now(timezone.utc).isoformat()