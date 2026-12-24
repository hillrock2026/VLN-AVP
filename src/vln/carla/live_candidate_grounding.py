"""CAP-15-05-05-01: candidate-first, two-stage live Grounding.

The live planner runs *after* the AB-03 grounding gate, so the current live
path grounds a target before any candidate trajectory exists and Entry
Clearance can only be assessed on a replayed/precomputed plan. This module
removes that ordering dependency without re-planning and without a new
runtime:

Stage A (preliminary grounding)
    ``build_live_runtime_state`` + ``ground_targets`` on the current capture.
    It records identity/occupancy/envelope/floor evidence and never grants
    execution readiness (the script's planner gate is unchanged).

Stage B (candidate generation)
    The unchanged production ``adapt_and_plan_joint_parking`` /
    ``plan_joint_parking`` result is passed in. No candidate, trajectory or
    pose is constructed here.

Stage C (candidate-specific evidence)
    For each genuinely planner-generated feasible candidate, the existing
    CAP-15-05-04 chain is run on the *same* capture:
    ``entry_trajectory_from_joint_candidate`` ->
    ``build_live_runtime_state(entry_trajectory=...)`` -> ``ground_targets``.
    That reuses the final parking envelope, runtime floor evidence, candidate
    region evidence, Entry swept region and identity/direction checks already
    implemented in the runtime association and grounding modules.

Stage D (final readiness)
    Ready only when the candidate's grounding is ``GROUNDED``, its planning
    readiness is ``PLANNING_READY`` and its Entry Clearance is ``CLEAR``.
    BLOCKED/UNKNOWN/INFEASIBLE/conflict stay unresolved and block readiness.
    If the planner's selected candidate fails but another candidate from the
    same planner enumeration passes, ``compose_adapter_result_for_candidate``
    reselects that candidate (no re-plan; planner_call_count is unchanged) so
    downstream composition executes the candidate that was actually assessed.

Evidence consistency: the plan must have been generated on the capture grid
being assessed (grid geometry equality); the candidate trajectory carries the
current observation revision/frame and the association fails closed on a
mismatch. A stale plan therefore cannot become a clearance claim.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.carla.automatic_target_grounding import (
    GROUNDING_GROUNDED,
    PLANNING_NOT_READY,
    PLANNING_READY,
    AutomaticTargetGrounding,
    ProductionIdentityMapping,
    ground_targets,
)
from vln.carla.entry_clearance import (
    ENTRY_CLEARANCE_CLEAR,
    EntryClearanceAssessment,
    EntrySweptTrajectory,
    entry_trajectory_from_joint_candidate,
)
from vln.carla.joint_parking import JointParkingPlan
from vln.carla.live_planning import (
    LiveOccupancyCapture,
    build_live_runtime_state,
)
from vln.carla.planner_adapter import (
    STATUS_PLANNED,
    PlannerAdapterResult,
    _stage_results,
)
from vln.carla.runtime_scene_state import RuntimeSceneState
from vln.carla.scene_constraints import SceneConstraintSet
from vln.carla.scene_snapshot import SceneSnapshot
from vln.nav.binding_recovery import (
    TargetIdentityObservation,
    TargetOccupancyEvidence,
)

__all__ = [
    "LIVE_CANDIDATE_GROUNDING_SCHEMA",
    "EVALUATION_EVALUATED",
    "EVALUATION_REJECTED_BY_PLANNER",
    "EVALUATION_TRAJECTORY_UNAVAILABLE",
    "CANDIDATE_GROUNDING_RECORD_SCHEMA",
    "CandidateGroundingEvaluation",
    "LiveCandidateGrounding",
    "compose_adapter_result_for_candidate",
    "evaluate_live_candidate_grounding",
]

LIVE_CANDIDATE_GROUNDING_SCHEMA = "vln.carla.live_candidate_grounding.v1"
CANDIDATE_GROUNDING_RECORD_SCHEMA = "vln.carla.candidate_grounding_record.v1"

EVALUATION_EVALUATED = "EVALUATED"
EVALUATION_REJECTED_BY_PLANNER = "REJECTED_BY_PLANNER"
EVALUATION_TRAJECTORY_UNAVAILABLE = "TRAJECTORY_UNAVAILABLE"

_ROUND = 6


def _nonblank(value: object, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


@dataclass(frozen=True)
class CandidateGroundingEvaluation:
    """One candidate's complete candidate-specific assessment."""

    candidate_id: str
    evaluation_status: str
    planner_feasible: bool
    planner_reasons: tuple[str, ...]
    entry_clearance_status: Optional[str]
    entry_clearance: Optional[EntryClearanceAssessment]
    entry_trajectory: Optional[EntrySweptTrajectory]
    runtime_state: Optional[RuntimeSceneState]
    grounding: Optional[AutomaticTargetGrounding]
    planning_readiness: str
    final_ready: bool
    blocking_reasons: tuple[str, ...]
    evidence_consistent: bool

    def __post_init__(self) -> None:
        _nonblank(self.candidate_id, "candidate_id")
        if self.evaluation_status not in (
            EVALUATION_EVALUATED,
            EVALUATION_REJECTED_BY_PLANNER,
            EVALUATION_TRAJECTORY_UNAVAILABLE,
        ):
            raise ValueError(
                f"unknown evaluation status {self.evaluation_status!r}"
            )
        if self.planning_readiness not in (PLANNING_READY, PLANNING_NOT_READY):
            raise ValueError("unknown planning readiness")
        if self.final_ready and self.planning_readiness != PLANNING_READY:
            raise ValueError("final_ready requires PLANNING_READY")
        if self.final_ready and self.entry_clearance_status != ENTRY_CLEARANCE_CLEAR:
            raise ValueError("final_ready requires a CLEAR entry clearance")

    def to_metadata(self) -> dict:
        return {
            "schema": CANDIDATE_GROUNDING_RECORD_SCHEMA,
            "candidate_id": self.candidate_id,
            "evaluation_status": self.evaluation_status,
            "planner_feasible": self.planner_feasible,
            "planner_reasons": list(self.planner_reasons),
            "entry_clearance_status": self.entry_clearance_status,
            "entry_clearance": (
                None
                if self.entry_clearance is None
                else self.entry_clearance.to_summary()
            ),
            "entry_trajectory": (
                None
                if self.entry_trajectory is None
                else self.entry_trajectory.to_metadata()
            ),
            "runtime_state": (
                None
                if self.runtime_state is None
                else self.runtime_state.to_metadata()
            ),
            "grounding": (
                None if self.grounding is None else self.grounding.to_metadata()
            ),
            "planning_readiness": self.planning_readiness,
            "final_ready": self.final_ready,
            "blocking_reasons": list(self.blocking_reasons),
            "evidence_consistent": self.evidence_consistent,
        }


@dataclass(frozen=True)
class LiveCandidateGrounding:
    """Preliminary grounding + per-candidate evaluation + final readiness."""

    schema_version: str
    task_id: str
    scene_id: str
    runtime_scene_id: str
    bay_id: str
    slot_node_id: str
    constraint_candidate_key: str
    observation_revision: str
    observation_frame: Optional[int]
    plan_status: str
    plan_grid_consistent: bool
    plan_grid_issues: tuple[str, ...]
    preliminary_grounding: AutomaticTargetGrounding
    preliminary_planning_readiness: str
    evaluations: tuple[CandidateGroundingEvaluation, ...]
    selected_candidate_id: Optional[str]
    planning_readiness: str
    blocking_reasons: tuple[str, ...]
    provenance: Mapping[str, Any]

    def __post_init__(self) -> None:
        if self.schema_version != LIVE_CANDIDATE_GROUNDING_SCHEMA:
            raise ValueError("unexpected live candidate grounding schema")
        _nonblank(self.task_id, "task_id")
        _nonblank(self.scene_id, "scene_id")
        _nonblank(self.runtime_scene_id, "runtime_scene_id")
        _nonblank(self.constraint_candidate_key, "constraint_candidate_key")
        if self.planning_readiness not in (PLANNING_READY, PLANNING_NOT_READY):
            raise ValueError("unknown final planning readiness")
        if (self.planning_readiness == PLANNING_READY) != (
            self.selected_candidate_id is not None
        ):
            raise ValueError(
                "PLANNING_READY requires exactly one selected candidate"
            )
        selected = [
            item
            for item in self.evaluations
            if item.candidate_id == self.selected_candidate_id
        ]
        if self.selected_candidate_id is not None:
            if len(selected) != 1 or not selected[0].final_ready:
                raise ValueError(
                    "the selected candidate must be a final-ready evaluation"
                )

    @property
    def ready(self) -> bool:
        return self.planning_readiness == PLANNING_READY

    def to_metadata(self) -> dict:
        return {
            "schema": self.schema_version,
            "task_id": self.task_id,
            "scene_id": self.scene_id,
            "runtime_scene_id": self.runtime_scene_id,
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "constraint_candidate_key": self.constraint_candidate_key,
            "observation_revision": self.observation_revision,
            "observation_frame": self.observation_frame,
            "plan_status": self.plan_status,
            "plan_grid_consistent": self.plan_grid_consistent,
            "plan_grid_issues": list(self.plan_grid_issues),
            "preliminary_grounding": self.preliminary_grounding.to_metadata(),
            "preliminary_planning_readiness": (
                self.preliminary_planning_readiness
            ),
            "evaluations": [item.to_metadata() for item in self.evaluations],
            "selected_candidate_id": self.selected_candidate_id,
            "planning_readiness": self.planning_readiness,
            "blocking_reasons": list(self.blocking_reasons),
            "provenance": dict(self.provenance),
            "semantic_note": (
                "preliminary grounding never grants execution readiness; "
                "final readiness requires candidate-specific Entry Clearance"
            ),
        }

    def save(self, path: str | Path) -> Path:
        target = Path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(
            json.dumps(self.to_metadata(), indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return target


def _grid_signature(cells: Any) -> tuple[float, float, float, int, int]:
    return (
        round(float(cells.origin_x), _ROUND),
        round(float(cells.origin_y), _ROUND),
        round(float(cells.step_m), _ROUND),
        int(cells.nx),
        int(cells.ny),
    )


def _plan_grid_consistency(
    plan: JointParkingPlan, capture: LiveOccupancyCapture
) -> tuple[bool, tuple[str, ...]]:
    """The plan must have been generated on the capture grid being assessed."""

    metadata = dict(plan.inputs_metadata or {})
    cells = metadata.get("cells") or {}
    required = ("origin_xy_m", "step_m", "nx", "ny")
    missing = [name for name in required if cells.get(name) is None]
    if missing:
        return False, (f"PLAN_GRID_METADATA_MISSING:{','.join(missing)}",)
    origin = cells["origin_xy_m"]
    try:
        plan_signature = (
            round(float(origin[0]), _ROUND),
            round(float(origin[1]), _ROUND),
            round(float(cells["step_m"]), _ROUND),
            int(cells["nx"]),
            int(cells["ny"]),
        )
    except (TypeError, ValueError, IndexError):
        return False, ("PLAN_GRID_METADATA_INVALID",)
    if plan_signature != _grid_signature(capture.grid):
        return False, (
            "CANDIDATE_EVIDENCE_GRID_MISMATCH:"
            f"{plan_signature}!={_grid_signature(capture.grid)}",
        )
    return True, ()


def _ordered_candidates(plan: JointParkingPlan) -> tuple[Any, ...]:
    """Planner-selected first, then the remaining feasible, then rejected.

    Feasible candidates must reach the independent clearance assessment before
    non-feasible records consume the bounded evidence budget. Enumeration order
    alone can otherwise drop a planner-feasible candidate (for example a second
    connector family at the same staging pose) before it is ever swept.
    """

    ordered: list[Any] = []
    seen: set[str] = set()

    def add(candidate: Any) -> None:
        if candidate.candidate_id in seen:
            return
        seen.add(candidate.candidate_id)
        ordered.append(candidate)

    if plan.selected is not None:
        add(plan.selected)
    for candidate in plan.candidates:
        if candidate.feasible:
            add(candidate)
    for candidate in plan.candidates:
        if not candidate.feasible:
            add(candidate)
    return tuple(ordered)


def _evaluation_candidates(
    plan: JointParkingPlan, max_candidates: int
) -> tuple[Any, ...]:
    """Every feasible candidate, plus a bounded number of rejected records.

    ``max_candidates`` bounds how many planner-rejected records are retained
    for traceability; it never drops a planner-feasible candidate from the
    Entry clearance sweep.
    """

    ordered = _ordered_candidates(plan)
    feasible = tuple(item for item in ordered if item.feasible)
    rejected = tuple(item for item in ordered if not item.feasible)
    rejected_budget = max(0, max_candidates - len(feasible))
    return feasible + rejected[:rejected_budget]


def evaluate_live_candidate_grounding(
    *,
    task: Any,
    constraints: SceneConstraintSet,
    snapshot: SceneSnapshot,
    capture: LiveOccupancyCapture,
    target: Any,
    candidate_key: str,
    runtime_scene_id: str,
    source_paths: Mapping[str, str],
    identity_mappings: Sequence[ProductionIdentityMapping] = (),
    occupancy_evidence: Sequence[TargetOccupancyEvidence] = (),
    identity_observations: Sequence[TargetIdentityObservation] = (),
    current_frame: Optional[int] = None,
    min_views: int = 2,
    joint_plan: JointParkingPlan,
    dynamic_obstacle_constraint: Any = None,
    constraints_path: Optional[str] = None,
    runtime_path: Optional[str] = None,
    max_candidates: int = 8,
) -> LiveCandidateGrounding:
    """Stage A + C + D over one planner result and one live capture.

    Every planner-feasible candidate receives its own complete Entry sweep.
    ``max_candidates`` bounds how many planner-rejected records are retained
    for traceability; it never drops a feasible candidate from the assessment.
    """

    if not isinstance(constraints, SceneConstraintSet):
        raise TypeError("constraints must be a SceneConstraintSet")
    if not isinstance(snapshot, SceneSnapshot):
        raise TypeError("snapshot must be a SceneSnapshot")
    if not isinstance(capture, LiveOccupancyCapture):
        raise TypeError("capture must be a LiveOccupancyCapture")
    if not isinstance(joint_plan, JointParkingPlan):
        raise TypeError("joint_plan must be a JointParkingPlan")
    if type(max_candidates) is not int or max_candidates < 1:
        raise ValueError("max_candidates must be a positive int")
    _nonblank(candidate_key, "candidate_key")
    _nonblank(runtime_scene_id, "runtime_scene_id")

    preliminary_state = build_live_runtime_state(
        constraints,
        snapshot,
        capture,
        target=target,
        candidate_key=candidate_key,
        runtime_scene_id=runtime_scene_id,
        source_paths=source_paths,
    )
    preliminary = ground_targets(
        task,
        constraints,
        preliminary_state,
        identity_mappings=identity_mappings,
        occupancy_evidence=occupancy_evidence,
        identity_observations=identity_observations,
        current_frame=current_frame,
        min_views=min_views,
        dynamic_obstacle_constraint=dynamic_obstacle_constraint,
        constraints_path=constraints_path,
        runtime_path=runtime_path,
    )

    grid_consistent, grid_issues = _plan_grid_consistency(joint_plan, capture)
    evaluations: list[CandidateGroundingEvaluation] = []
    selected_id: Optional[str] = None
    if grid_consistent:
        for candidate in _evaluation_candidates(joint_plan, max_candidates):
            if not candidate.feasible:
                evaluations.append(
                    CandidateGroundingEvaluation(
                        candidate_id=candidate.candidate_id,
                        evaluation_status=EVALUATION_REJECTED_BY_PLANNER,
                        planner_feasible=False,
                        planner_reasons=tuple(candidate.rejection_reasons),
                        entry_clearance_status=None,
                        entry_clearance=None,
                        entry_trajectory=None,
                        runtime_state=None,
                        grounding=None,
                        planning_readiness=PLANNING_NOT_READY,
                        final_ready=False,
                        blocking_reasons=tuple(
                            f"PLANNER_REJECTED:{reason}"
                            for reason in candidate.rejection_reasons
                        )
                        or ("PLANNER_REJECTED",),
                        evidence_consistent=False,
                    )
                )
                continue
            try:
                trajectory = entry_trajectory_from_joint_candidate(
                    candidate,
                    target,
                    plan_target_id=joint_plan.target_id,
                    plan_status=joint_plan.status,
                    scene_id=runtime_scene_id,
                    observation_revision=capture.captured_at_utc,
                    observation_frame=capture.frame_after,
                    task_id=getattr(task, "task_id", "live-candidate-grounding"),
                    evidence_refs=(
                        "live_occupancy",
                        "live_scene_constraints",
                        "joint_candidate",
                    ),
                    constraint_candidate_key=candidate_key,
                )
            except (TypeError, ValueError) as error:
                evaluations.append(
                    CandidateGroundingEvaluation(
                        candidate_id=candidate.candidate_id,
                        evaluation_status=EVALUATION_TRAJECTORY_UNAVAILABLE,
                        planner_feasible=True,
                        planner_reasons=(),
                        entry_clearance_status=None,
                        entry_clearance=None,
                        entry_trajectory=None,
                        runtime_state=None,
                        grounding=None,
                        planning_readiness=PLANNING_NOT_READY,
                        final_ready=False,
                        blocking_reasons=(
                            "ENTRY_TRAJECTORY_UNAVAILABLE:"
                            f"{type(error).__name__}:{error}",
                        ),
                        evidence_consistent=False,
                    )
                )
                continue

            state = build_live_runtime_state(
                constraints,
                snapshot,
                capture,
                target=target,
                candidate_key=candidate_key,
                runtime_scene_id=runtime_scene_id,
                source_paths=source_paths,
                entry_trajectory=trajectory,
            )
            grounding = ground_targets(
                task,
                constraints,
                state,
                identity_mappings=identity_mappings,
                occupancy_evidence=occupancy_evidence,
                identity_observations=identity_observations,
                current_frame=current_frame,
                min_views=min_views,
                dynamic_obstacle_constraint=dynamic_obstacle_constraint,
                constraints_path=constraints_path,
                runtime_path=runtime_path,
            )
            association = (
                state.candidate_associations[0]
                if state.candidate_associations
                else None
            )
            assessment = (
                None if association is None else association.entry_clearance
            )
            entry_status = (
                None if assessment is None else assessment.status
            )
            consistent = bool(
                assessment is not None
                and assessment.identity_status == "MATCH"
                and assessment.revision_status == "MATCH"
            )
            blocks = list(grounding.blocking_reasons)
            if assessment is None:
                blocks.append("ENTRY_CLEARANCE_NOT_ASSESSED")
            elif entry_status != ENTRY_CLEARANCE_CLEAR:
                blocks.append(
                    f"ENTRY_CLEARANCE_NOT_CLEAR:{entry_status}"
                )
            if not consistent:
                blocks.append("CANDIDATE_EVIDENCE_REVISION_MISMATCH")
            final_ready = bool(
                consistent
                and assessment is not None
                and entry_status == ENTRY_CLEARANCE_CLEAR
                and grounding.grounding_status == GROUNDING_GROUNDED
                and grounding.planning_readiness == PLANNING_READY
            )
            evaluations.append(
                CandidateGroundingEvaluation(
                    candidate_id=candidate.candidate_id,
                    evaluation_status=EVALUATION_EVALUATED,
                    planner_feasible=True,
                    planner_reasons=(),
                    entry_clearance_status=entry_status,
                    entry_clearance=assessment,
                    entry_trajectory=trajectory,
                    runtime_state=state,
                    grounding=grounding,
                    planning_readiness=(
                        PLANNING_READY if final_ready else PLANNING_NOT_READY
                    ),
                    final_ready=final_ready,
                    blocking_reasons=tuple(dict.fromkeys(blocks)),
                    evidence_consistent=consistent,
                )
            )
            if final_ready and selected_id is None:
                # Keep sweeping the remaining feasible candidates: each one
                # needs its own complete Entry clearance record. The first
                # ready candidate in planner priority order stays selected.
                selected_id = candidate.candidate_id

    if selected_id is not None:
        final_readiness = PLANNING_READY
        final_blocks: tuple[str, ...] = ()
    else:
        final_readiness = PLANNING_NOT_READY
        if not grid_consistent:
            final_blocks = grid_issues
        elif not evaluations:
            final_blocks = tuple(
                dict.fromkeys(
                    (
                        "NO_GENERATED_CANDIDATE",
                        *joint_plan.reasons,
                    )
                )
            )
        else:
            final_blocks = tuple(
                dict.fromkeys(
                    block
                    for evaluation in evaluations
                    for block in evaluation.blocking_reasons
                )
            )

    return LiveCandidateGrounding(
        schema_version=LIVE_CANDIDATE_GROUNDING_SCHEMA,
        task_id=str(getattr(task, "task_id", "")),
        scene_id=constraints.scene_id,
        runtime_scene_id=runtime_scene_id,
        bay_id=str(getattr(target, "bay_id", "") or ""),
        slot_node_id=str(getattr(target, "slot_node_id", "") or ""),
        constraint_candidate_key=candidate_key,
        observation_revision=capture.captured_at_utc,
        observation_frame=capture.frame_after,
        plan_status=joint_plan.status,
        plan_grid_consistent=grid_consistent,
        plan_grid_issues=grid_issues,
        preliminary_grounding=preliminary,
        preliminary_planning_readiness=preliminary.planning_readiness,
        evaluations=tuple(evaluations),
        selected_candidate_id=selected_id,
        planning_readiness=final_readiness,
        blocking_reasons=final_blocks,
        provenance={
            "source": "vln.carla.live_candidate_grounding",
            "planner_call_count": None,
            "planner_selected_candidate_id": (
                None
                if joint_plan.selected is None
                else joint_plan.selected.candidate_id
            ),
            "candidate_evaluation_order": [
                item.candidate_id for item in evaluations
            ],
            "max_candidates": max_candidates,
            "note": (
                "candidate reselection never re-plans; it only chooses among "
                "candidates the production planner already generated and "
                "marked feasible"
            ),
        },
    )


def compose_adapter_result_for_candidate(
    adapter_result: PlannerAdapterResult,
    candidate_id: str,
) -> PlannerAdapterResult:
    """Reselect one already-planned feasible candidate for execution.

    The planner was invoked exactly once; this only changes which candidate of
    that same plan the downstream composition consumes, after candidate-
    specific grounding selected it. The planner call count is preserved and
    the returned status stays ``PLANNED``.
    """

    if not isinstance(adapter_result, PlannerAdapterResult):
        raise TypeError("adapter_result must be a PlannerAdapterResult")
    _nonblank(candidate_id, "candidate_id")
    plan = adapter_result.plan
    if plan is None or plan.status != "FEASIBLE":
        raise ValueError("adapter result carries no feasible plan")
    if adapter_result.status != STATUS_PLANNED:
        raise ValueError("only a PLANNED adapter result can be reselected")
    if plan.selected is not None and plan.selected.candidate_id == candidate_id:
        return adapter_result
    candidate = next(
        (
            item
            for item in plan.candidates
            if item.candidate_id == candidate_id
        ),
        None,
    )
    if candidate is None:
        raise ValueError(
            f"candidate {candidate_id!r} is not in the planner enumeration"
        )
    if not candidate.feasible:
        raise ValueError(
            f"candidate {candidate_id!r} is not planner-feasible"
        )
    new_plan = replace(plan, selected=candidate)
    return replace(
        adapter_result,
        plan=new_plan,
        selected_plan_candidate_id=candidate.candidate_id,
        stage_results=_stage_results(new_plan),
        provenance={
            **dict(adapter_result.provenance),
            "candidate_reselection": {
                "previous_candidate_id": (
                    None
                    if plan.selected is None
                    else plan.selected.candidate_id
                ),
                "selected_candidate_id": candidate.candidate_id,
                "reason": (
                    "candidate-specific grounding selected this candidate "
                    "from the same planner enumeration"
                ),
                "planner_call_count": adapter_result.planner_call_count,
            },
        },
    )