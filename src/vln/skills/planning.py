"""Structured planner verdicts consumed by the composer and the validator.

The composer must not decide that a scene is executable from coarse facts
alone: the production planners return concrete candidate verdicts (how many
staging poses were generated, how many survived the joint Alignment/Entry
audit, which classifier rejected the rest). This module turns those real
planner results into the bounded, immutable records the composer and validator
consume.

The adapters only *read* production results. They do not plan, move a vehicle,
or promote an estimated candidate to a feasible one.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Mapping, Optional

from vln.carla.approach_feasibility import (
    ApproachEndpointPlan,
    ApproachPlanStatus,
)
from vln.carla.scene_approach_planning import CLASS_FEASIBLE, SceneApproachPlan
from vln.carla.target_entry_geometry import GEOMETRY_STATUS_PRODUCTION

from .candidate_contract import CandidateContract
from .entry_candidate_binding import EntryCandidateBinding

__all__ = [
    "JointCandidateEvidence",
    "PlanVerdict",
    "PlanningEvidence",
    "approach_verdict_from_endpoint_plan",
    "connector_verdict_from_scene_plan",
    "geometry_verdict_from_entry_plan",
]

_MAX_REASONS = 12


def _bounded(reasons: Any, limit: int = _MAX_REASONS) -> tuple[str, ...]:
    unique = [str(item) for item in dict.fromkeys(reasons)]
    return tuple(unique[:limit])


@dataclass(frozen=True)
class PlanVerdict:
    """One planner's bounded result over one candidate set."""

    planner: str
    status: str
    candidate_count: int
    feasible_count: int
    feasible_ids: tuple[str, ...] = ()
    selected_id: Optional[str] = None
    blocking_reasons: tuple[str, ...] = ()
    #: Set for Approach verdicts: the selected staging pose survived the
    #: production Alignment prediction *and* the production Entry route audit.
    joint_entry_ok: Optional[bool] = None
    metrics: Mapping[str, Any] = field(default_factory=dict)
    source: str = ""

    def __post_init__(self) -> None:
        for name in ("planner", "status"):
            value = getattr(self, name)
            if type(value) is not str or not value.strip():
                raise ValueError(f"{name} must be a non-blank string")
        if type(self.candidate_count) is not int or self.candidate_count < 0:
            raise ValueError("candidate_count must be a non-negative int")
        if type(self.feasible_count) is not int or self.feasible_count < 0:
            raise ValueError("feasible_count must be a non-negative int")
        if self.feasible_count > self.candidate_count:
            raise ValueError("feasible_count cannot exceed candidate_count")
        if len(self.feasible_ids) > self.feasible_count:
            raise ValueError("more feasible ids than feasible_count")
        if any(type(item) is not str or not item.strip() for item in self.feasible_ids):
            raise ValueError("feasible_ids must be non-blank strings")
        if self.selected_id is not None and (
            type(self.selected_id) is not str or not self.selected_id.strip()
        ):
            raise ValueError("selected_id must be a non-blank string")
        if self.joint_entry_ok is not None and type(self.joint_entry_ok) is not bool:
            raise ValueError("joint_entry_ok must be a bool or None")
        if type(self.source) is not str:
            raise ValueError("source must be a string")

    @property
    def feasible(self) -> bool:
        return self.feasible_count > 0

    def to_dict(self) -> dict:
        return {
            "planner": self.planner,
            "status": self.status,
            "candidate_count": self.candidate_count,
            "feasible_count": self.feasible_count,
            "feasible_ids": list(self.feasible_ids),
            "selected_id": self.selected_id,
            "blocking_reasons": list(self.blocking_reasons),
            "joint_entry_ok": self.joint_entry_ok,
            "metrics": dict(self.metrics),
            "source": self.source,
        }


@dataclass(frozen=True)
class JointCandidateEvidence:
    """One complete start -> connector -> Alignment -> Entry candidate."""

    candidate_id: str
    feasible: bool
    start_pose: Mapping[str, Any]
    connector: Mapping[str, Any]
    staging_pose: Mapping[str, Any]
    approach: Mapping[str, Any]
    alignment: Mapping[str, Any]
    entry: Mapping[str, Any]
    rejection_reasons: tuple[str, ...] = ()
    soft_costs: Mapping[str, Any] = field(default_factory=dict)
    connector_planner: str = ""
    source: str = ""
    #: CAP-17.02-03-01 candidate identity / parameter / geometry evidence.
    generation_round: int = 1
    parent_candidate_ids: tuple[str, ...] = ()
    source_rejection_ids: tuple[str, ...] = ()
    regeneration_strategy: Optional[str] = None
    connector_family: Optional[str] = None
    staging_endpoint_id: Optional[str] = None
    turn_radius_m: Optional[float] = None
    entry_direction_deg: Optional[float] = None
    entry_route: Optional[Mapping[str, Any]] = None
    geometry_sha256: Optional[str] = None
    evidence: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if type(self.candidate_id) is not str or not self.candidate_id.strip():
            raise ValueError("candidate_id must be a non-blank string")
        if type(self.feasible) is not bool:
            raise ValueError("feasible must be a bool")
        for name in ("start_pose", "connector", "staging_pose", "approach", "alignment", "entry"):
            if not isinstance(getattr(self, name), Mapping):
                raise TypeError(f"{name} must be a mapping")
        if self.feasible and self.rejection_reasons:
            raise ValueError("a feasible candidate cannot carry rejection reasons")
        if not self.feasible and not self.rejection_reasons:
            raise ValueError("an infeasible candidate must carry rejection reasons")
        if type(self.connector_planner) is not str:
            raise ValueError("connector_planner must be a string")
        if type(self.source) is not str:
            raise ValueError("source must be a string")
        if type(self.generation_round) is not int or not 1 <= self.generation_round <= 2:
            raise ValueError("generation_round must be 1 or 2")
        for name in ("parent_candidate_ids", "source_rejection_ids"):
            values = getattr(self, name)
            if any(type(item) is not str or not item for item in values):
                raise ValueError(f"{name} must contain non-blank strings")
        if self.turn_radius_m is not None:
            if type(self.turn_radius_m) not in (int, float):
                raise ValueError("turn_radius_m must be a number or None")
            if self.turn_radius_m <= 0.0:
                raise ValueError("turn_radius_m must be positive")
        if self.entry_route is not None and not isinstance(self.entry_route, Mapping):
            raise TypeError("entry_route must be a mapping or None")
        if self.geometry_sha256 is not None and (
            type(self.geometry_sha256) is not str or not self.geometry_sha256.strip()
        ):
            raise ValueError("geometry_sha256 must be a non-blank string or None")

    @property
    def complete(self) -> bool:
        return bool(
            self.candidate_id
            and self.start_pose
            and self.connector
            and self.staging_pose
            and self.approach
            and self.alignment
            and self.entry
        )

    def to_dict(self) -> dict:
        return {
            "candidate_id": self.candidate_id,
            "feasible": self.feasible,
            "connector_planner": self.connector_planner,
            "start_pose": dict(self.start_pose),
            "connector": dict(self.connector),
            "staging_pose": dict(self.staging_pose),
            "approach": dict(self.approach),
            "alignment": dict(self.alignment),
            "entry": dict(self.entry),
            "rejection_reasons": list(self.rejection_reasons),
            "soft_costs": dict(self.soft_costs),
            "source": self.source,
            "generation_round": self.generation_round,
            "parent_candidate_ids": list(self.parent_candidate_ids),
            "source_rejection_ids": list(self.source_rejection_ids),
            "regeneration_strategy": self.regeneration_strategy,
            "connector_family": self.connector_family,
            "staging_endpoint_id": self.staging_endpoint_id,
            "turn_radius_m": self.turn_radius_m,
            "entry_direction_deg": self.entry_direction_deg,
            "entry_route": (
                None if self.entry_route is None else dict(self.entry_route)
            ),
            "geometry_sha256": self.geometry_sha256,
            "evidence": dict(self.evidence),
        }


@dataclass(frozen=True)
class PlanningEvidence:
    """The real planner verdicts available at composition time."""

    approach: Optional[PlanVerdict] = None
    connectors: Mapping[str, PlanVerdict] = field(default_factory=dict)
    geometry: Optional[PlanVerdict] = None
    joint: Optional[JointCandidateEvidence] = None
    #: The final candidate's typed parameter/geometry/provenance contract.
    candidate_contract: Optional[CandidateContract] = None
    #: The final candidate's production evidence, kept even when the joint
    #: verdict is infeasible/pending (``joint`` is then None so the composer
    #: cannot claim readiness).
    candidate_source: Optional[JointCandidateEvidence] = None
    #: CAP-45 production EntryCandidate -> SkillGraph binding (geometry,
    #: steering, terminal tolerances, stop conditions and provenance).
    entry_candidate_binding: Optional[EntryCandidateBinding] = None

    def __post_init__(self) -> None:
        if self.approach is not None and not isinstance(self.approach, PlanVerdict):
            raise TypeError("approach must be a PlanVerdict or None")
        if self.geometry is not None and not isinstance(self.geometry, PlanVerdict):
            raise TypeError("geometry must be a PlanVerdict or None")
        if self.joint is not None and not isinstance(
            self.joint, JointCandidateEvidence
        ):
            raise TypeError("joint must be a JointCandidateEvidence or None")
        if self.candidate_contract is not None and not isinstance(
            self.candidate_contract, CandidateContract
        ):
            raise TypeError(
                "candidate_contract must be a CandidateContract or None"
            )
        if self.candidate_source is not None and not isinstance(
            self.candidate_source, JointCandidateEvidence
        ):
            raise TypeError(
                "candidate_source must be a JointCandidateEvidence or None"
            )
        if self.entry_candidate_binding is not None and not isinstance(
            self.entry_candidate_binding, EntryCandidateBinding
        ):
            raise TypeError(
                "entry_candidate_binding must be an EntryCandidateBinding or None"
            )
        for key, verdict in self.connectors.items():
            if type(key) is not str or not key.strip():
                raise ValueError("connector keys must be non-blank skill ids")
            if not isinstance(verdict, PlanVerdict):
                raise TypeError("connector verdicts must be PlanVerdict values")

    @property
    def feasible_connectors(self) -> tuple[PlanVerdict, ...]:
        return tuple(
            verdict
            for _, verdict in sorted(self.connectors.items())
            if verdict.feasible
        )

    def to_dict(self) -> dict:
        return {
            "approach": None if self.approach is None else self.approach.to_dict(),
            "connectors": {
                key: verdict.to_dict()
                for key, verdict in sorted(self.connectors.items())
            },
            "geometry": None if self.geometry is None else self.geometry.to_dict(),
            "joint": None if self.joint is None else self.joint.to_dict(),
            "candidate_contract": (
                None
                if self.candidate_contract is None
                else self.candidate_contract.to_metadata()
            ),
            "candidate_source": (
                None
                if self.candidate_source is None
                else self.candidate_source.to_dict()
            ),
            "entry_candidate_binding": (
                None
                if self.entry_candidate_binding is None
                else self.entry_candidate_binding.to_metadata()
            ),
        }


def approach_verdict_from_endpoint_plan(
    plan: ApproachEndpointPlan,
    *,
    planner: str,
    source: str = "vln.carla.approach_feasibility:plan_approach_endpoint",
) -> PlanVerdict:
    """Adapt the production Approach/Alignment/Entry joint planner."""

    if not isinstance(plan, ApproachEndpointPlan):
        raise TypeError("plan must be an ApproachEndpointPlan")
    feasible = tuple(
        evaluation.endpoint.endpoint_id
        for evaluation in plan.evaluations
        if evaluation.ok
    )
    selected = plan.selected
    reasons: list[str] = []
    for evaluation in plan.evaluations:
        if evaluation.ok:
            continue
        for reason in evaluation.reasons:
            reasons.append(f"{evaluation.endpoint.endpoint_id}:{reason}")
    metrics: dict[str, Any] = {}
    if selected is not None:
        selected_metrics = selected.metrics
        metrics = {
            "selected_endpoint": selected.endpoint.to_metadata(),
            "alignment_status": selected.alignment_status,
            "alignment_phase": selected.alignment_phase,
            "entry_required_steer_deg": selected_metrics.get(
                "entry_required_steer_deg"
            ),
            "entry_steer_margin_deg": selected_metrics.get("entry_steer_margin_deg"),
            "entry_route_length_m": selected_metrics.get("entry_route_length_m"),
            "entry_terminal_footprint_inside_bay": selected_metrics.get(
                "entry_terminal_footprint_inside_bay"
            ),
            "entry_terminal_boundary_clearance_m": selected_metrics.get(
                "entry_terminal_boundary_clearance_m"
            ),
        }
    return PlanVerdict(
        planner=planner,
        status=plan.status,
        candidate_count=len(plan.evaluations),
        feasible_count=len(feasible),
        feasible_ids=feasible,
        selected_id=(
            None
            if plan.status != ApproachPlanStatus.SELECTED or selected is None
            else selected.endpoint.endpoint_id
        ),
        blocking_reasons=_bounded(reasons),
        joint_entry_ok=(False if selected is None else bool(selected.ok)),
        metrics=metrics,
        source=source,
    )


def connector_verdict_from_scene_plan(
    plan: SceneApproachPlan,
    *,
    planner: str,
    source: str = "vln.carla.scene_approach_planning:plan_scene_approach",
) -> PlanVerdict:
    """Adapt the production scene connector evaluation."""

    if not isinstance(plan, SceneApproachPlan):
        raise TypeError("plan must be a SceneApproachPlan")
    feasible = tuple(plan.feasible_candidate_ids)
    reasons: list[str] = []
    for item in plan.evaluations:
        if item.get("classification") == CLASS_FEASIBLE:
            continue
        for reason in item.get("blocking_reasons") or ():
            reasons.append(str(reason))
    topology_statuses = tuple(
        {
            str(result.get("status"))
            for result in plan.topology_results
            if result.get("status") is not None
        }
    )
    return PlanVerdict(
        planner=planner,
        status="FEASIBLE" if feasible else "NO_FEASIBLE_CANDIDATE",
        candidate_count=len(plan.evaluations),
        feasible_count=len(feasible),
        feasible_ids=feasible,
        selected_id=None,
        blocking_reasons=_bounded(reasons),
        joint_entry_ok=None,
        metrics={
            "classification_counts": dict(plan.classification_counts),
            "topology_search": bool(plan.topology_search),
            "topology_statuses": list(topology_statuses),
            "truncated": bool(plan.truncated),
            "searched_endpoint_ids": [
                endpoint.endpoint_id for endpoint in plan.searched_endpoints
            ],
        },
        source=source,
    )


def geometry_verdict_from_entry_plan(
    entry_plan: Any,
    *,
    planner: str = "vln.geometry.entry_plan",
    source: str = "vln.carla.target_entry_geometry:derive_entry_plan",
) -> PlanVerdict:
    """Record whether the derived Entry geometry is production-ready."""

    candidates = tuple(getattr(entry_plan, "candidates", ()) or ())
    production = tuple(
        candidate
        for candidate in candidates
        if getattr(candidate, "geometry_status", None) == GEOMETRY_STATUS_PRODUCTION
    )
    statuses = tuple(
        str(getattr(candidate, "geometry_status", "unknown"))
        for candidate in candidates
    )
    status = (
        "PRODUCTION"
        if candidates and len(production) == len(candidates)
        else ("NO_CANDIDATE" if not candidates else "NON_PRODUCTION")
    )
    return PlanVerdict(
        planner=planner,
        status=status,
        candidate_count=len(candidates),
        feasible_count=len(production),
        feasible_ids=tuple(
            str(getattr(candidate, "candidate_id", "")) for candidate in production
        ),
        selected_id=None,
        blocking_reasons=_bounded(
            status for status in statuses if status != GEOMETRY_STATUS_PRODUCTION
        ),
        joint_entry_ok=None,
        metrics={"geometry_statuses": list(statuses)},
        source=source,
    )