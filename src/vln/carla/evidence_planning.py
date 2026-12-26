"""CAP-17.02-03-02E: evidence-driven production planning integration.

The production planning entry points already exist:

* :func:`vln.carla.scene_adaptive_planning.integrate_pose_conditioned_skills`
  builds the SkillGraph, runs the production validator and the evidence-gap
  analyzer;
* :func:`vln.carla.rejection_regeneration.plan_rejection_driven_regeneration`
  runs the bounded geometric regeneration.

This module connects the real 02A/02B/02C evidence and the 02D revalidation to
those entry points. It never creates another planner or validator:

* the integration calls 02D automatically when a real evidence bundle exists;
* a per-round gate turns the production ``CandidateEvidenceDecision`` into the
  existing ``CandidateRejection`` vocabulary;
* the existing regeneration loop decides the termination from those classes.

No CARLA, Kernel session, permit, motion or parking completion is created.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.approach_feasibility import ApproachEndpoint
from vln.carla.evidence_fusion import FusionResult, OccupancyFrame
from vln.carla.evidence_revalidation import (
    CandidateEvidenceDecision,
    EvidenceRevalidationBundle,
    GraphRevalidationResult,
    SceneRevisionCompatibility,
    build_revision_proofs_from_observations,
)
from vln.carla.rejection_regeneration import (
    TERMINATION_ALL_REJECTED,
    TERMINATION_EVIDENCE_CONFLICT,
    TERMINATION_EVIDENCE_INCOMPATIBLE,
    TERMINATION_FEASIBLE_FOUND,
    TERMINATION_INVALID_INPUT,
    TERMINATION_LIMIT_REACHED,
    TERMINATION_NO_STRATEGY,
    TERMINATION_PENDING_EVIDENCE,
    CandidateRejection,
    RegenerationResult,
    plan_rejection_driven_regeneration,
)
from vln.carla.scene_adaptive_planning import (
    INTEGRATION_EVIDENCE_PENDING,
    INTEGRATION_INTEGRATED,
    INTEGRATION_NO_CANDIDATE,
    INTEGRATION_SAFE_STOP,
    INTEGRATION_TARGET_CONFLICT,
    EgoObservation,
    OccupancyEvidence,
    PoseConditionedPlan,
    PoseSkillIntegration,
    integrate_pose_conditioned_skills,
)
from vln.carla.scene_understanding import (
    SceneEvidenceBundle,
    TaichuSceneUnderstanding,
)
from vln.skills.evidence_gap import (
    EvidenceGapReport,
    ReobservationRequest,
)
from vln.skills.reobservation import AssociationStatus, ObservationResult
from vln.skills.registry import SkillRegistry

__all__ = [
    "BundleBuildStatus",
    "EVIDENCE_TASK_SCHEMA",
    "EvidenceBundleBuildResult",
    "EvidenceTaskInput",
    "EvidenceTaskResult",
    "EvidenceTaskStatus",
    "build_evidence_revalidation_bundle",
    "build_evidence_round_gate",
    "plan_evidence_driven_regeneration",
    "run_evidence_parking_task",
]

EVIDENCE_TASK_SCHEMA = "vln.carla.evidence_task_orchestration.v1"


class BundleBuildStatus:
    BUILT = "BUILT"
    NO_EVIDENCE = "NO_EVIDENCE"
    REJECTED = "REJECTED"


class EvidenceTaskStatus:
    NO_EVIDENCE = "NO_EVIDENCE"
    EVIDENCE_SUFFICIENT = "EVIDENCE_SUFFICIENT"
    EVIDENCE_PENDING = "EVIDENCE_PENDING"
    REOBSERVATION_REQUIRED = "REOBSERVATION_REQUIRED"
    REVISION_INCOMPATIBLE = "REVISION_INCOMPATIBLE"
    EVIDENCE_CONFLICT = "EVIDENCE_CONFLICT"
    CANDIDATE_REJECTED = "CANDIDATE_REJECTED"
    CANDIDATE_ACCEPTED_BY_VALIDATOR = "CANDIDATE_ACCEPTED_BY_VALIDATOR"
    REGENERATION_EXHAUSTED = "REGENERATION_EXHAUSTED"
    SAFE_STOP = "SAFE_STOP"
    BLOCKED = "BLOCKED"
    INFEASIBLE = "INFEASIBLE"


_EXECUTION_CLASSES = frozenset(
    {
        "OFFLINE",
        "OFFLINE_PLANNING_ONLY",
        "REAL_CARLA_STATIC_OBSERVATION",
    }
)


def _candidate_geometry(candidate: Any) -> dict:
    return {
        "candidate_id": candidate.candidate_id,
        "classification": candidate.classification,
        "staging_endpoint_id": candidate.staging_pose.get("endpoint_id"),
        "staging_x": candidate.staging_pose.get("x"),
        "staging_y": candidate.staging_pose.get("y"),
        "staging_yaw_rad": candidate.staging_pose.get("yaw_rad"),
        "connector_family": candidate.connector.get("family_id"),
        "path_length_m": candidate.connector.get("path_length_m"),
        "entry_status": (candidate.entry or {}).get("status"),
        "entry_ok": (candidate.entry or {}).get("ok"),
    }


def _evidence_rejection(
    *,
    plan: PoseConditionedPlan,
    round_index: int,
    decision: Optional[CandidateEvidenceDecision],
    integration_status: str,
    integration_reasons: Sequence[str],
    force_classes: Sequence[str] = (),
) -> Optional[CandidateRejection]:
    candidate = plan.selected or plan.focus
    if candidate is None:
        return None
    classes = tuple(
        dict.fromkeys(
            force_classes
            or (
                ()
                if decision is None
                else decision.rejection_codes
            )
        )
    )
    if not classes:
        return None
    evidence: dict[str, Any] = {
        "integration_status": integration_status,
        "integration_reasons": list(integration_reasons),
    }
    if decision is not None:
        evidence["candidate_evidence_decision"] = decision.to_metadata()
    return CandidateRejection(
        rejection_id=(
            f"E{round_index}:{candidate.candidate_id}:"
            + "+".join(classes)
        ),
        candidate_id=candidate.candidate_id,
        generation_round=round_index,
        production_classification=(
            "EVIDENCE_REJECTED"
            if decision is None
            else decision.validation_status
        ),
        classes=classes,
        rejection_reasons=(
            ()
            if decision is None
            else decision.reasons
        ),
        evidence=evidence,
        candidate_geometry=_candidate_geometry(candidate),
        source="EVIDENCE_REVALIDATION",
    )


def build_evidence_round_gate(
    *,
    bundle: Any,
    understanding: Any,
    evidence_revalidation: Optional[EvidenceRevalidationBundle],
    instruction: str,
    registry: Optional[SkillRegistry] = None,
    advisor: bool = True,
) -> Optional[
    Callable[[PoseConditionedPlan, int], Optional[CandidateRejection]]
]:
    """Return the production evidence gate used inside the existing loop.

    The gate deliberately calls ``integrate_pose_conditioned_skills``; that is
    where the graph, production validator, 02D revalidation and candidate
    decision are created. A missing bundle keeps the old path unchanged.
    """

    if evidence_revalidation is None:
        return None

    def gate(
        plan: PoseConditionedPlan, round_index: int
    ) -> Optional[CandidateRejection]:
        try:
            integration = integrate_pose_conditioned_skills(
                plan,
                bundle,
                understanding,
                instruction=instruction,
                registry=registry,
                advisor=advisor,
                evidence_revalidation=evidence_revalidation,
            )
        except Exception as error:  # noqa: BLE001 - fail closed
            return _evidence_rejection(
                plan=plan,
                round_index=round_index,
                decision=None,
                integration_status="REVALIDATION_FAILED",
                integration_reasons=(
                    f"{type(error).__name__}: {error}",
                ),
                force_classes=("EVIDENCE_REVALIDATION_FAILED",),
            )
        decision = integration.candidate_evidence_decision
        if decision is not None and decision.accepted:
            if integration.status == INTEGRATION_INTEGRATED:
                return None
            return _evidence_rejection(
                plan=plan,
                round_index=round_index,
                decision=decision,
                integration_status=integration.status,
                integration_reasons=integration.reasons,
                force_classes=("CANDIDATE_NOT_READY",),
            )
        if decision is None:
            return _evidence_rejection(
                plan=plan,
                round_index=round_index,
                decision=None,
                integration_status=integration.status,
                integration_reasons=integration.reasons,
                force_classes=("CANDIDATE_NOT_READY",),
            )
        return _evidence_rejection(
            plan=plan,
            round_index=round_index,
            decision=decision,
            integration_status=integration.status,
            integration_reasons=integration.reasons,
        )

    return gate


def plan_evidence_driven_regeneration(
    target: Any,
    ego: EgoObservation,
    occupancy: OccupancyEvidence,
    *,
    bundle: Any,
    understanding: Any,
    evidence_revalidation: Optional[EvidenceRevalidationBundle],
    instruction: str,
    scene_id: str,
    task_id: str,
    registry: Optional[SkillRegistry] = None,
    advisor: bool = True,
    max_rounds: int = 2,
    round1_max_endpoints: int = 3,
    max_candidates: int = 24,
    round1_endpoints: Optional[Sequence[ApproachEndpoint]] = None,
    round1_include_short_dubins: bool = True,
    known_obstacles: Sequence[Any] = (),
    unknown_obstacles: Sequence[Any] = (),
    image_association: Optional[Mapping[str, Any]] = None,
) -> RegenerationResult:
    """Run the existing bounded regeneration with the 02D evidence gate."""

    gate = build_evidence_round_gate(
        bundle=bundle,
        understanding=understanding,
        evidence_revalidation=evidence_revalidation,
        instruction=instruction,
        registry=registry,
        advisor=advisor,
    )
    return plan_rejection_driven_regeneration(
        target,
        ego,
        occupancy,
        scene_id=scene_id,
        task_id=task_id,
        max_rounds=max_rounds,
        round1_max_endpoints=round1_max_endpoints,
        max_candidates=max_candidates,
        round1_endpoints=round1_endpoints,
        round1_include_short_dubins=round1_include_short_dubins,
        known_obstacles=known_obstacles,
        unknown_obstacles=unknown_obstacles,
        image_association=image_association,
        round_gate=gate,
    )

def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _digest(value: Any) -> str:
    return hashlib.sha256(
        json.dumps(
            value,
            sort_keys=True,
            separators=(",", ":"),
            ensure_ascii=False,
            default=str,
        ).encode("utf-8")
    ).hexdigest()


def _sha256_file(path: str | Path) -> Optional[str]:
    try:
        digest = hashlib.sha256()
        with open(path, "rb") as handle:
            for chunk in iter(lambda: handle.read(1024 * 1024), b""):
                digest.update(chunk)
        return digest.hexdigest()
    except OSError:
        return None


def _resolve_path(path: str | Path, repo_root: Optional[Path]) -> Path:
    value = Path(path)
    if not value.is_absolute() and repo_root is not None:
        return Path(repo_root) / value
    return value


@dataclass(frozen=True)
class EvidenceBundleBuildResult:
    status: str
    bundle: Optional[EvidenceRevalidationBundle]
    reasons: tuple[str, ...]
    fusion_id: str = ""
    report_graph_id: str = ""
    report_graph_fingerprint: str = ""
    candidate_id: str = ""
    contract_id: str = ""
    scene_id: str = ""
    scene_revision: str = ""
    gap_ids: tuple[str, ...] = ()
    request_ids: tuple[str, ...] = ()
    observation_ids: tuple[str, ...] = ()
    source_sha256: Mapping[str, str] = field(default_factory=dict)
    reobservation_requests: tuple[ReobservationRequest, ...] = ()

    @property
    def built(self) -> bool:
        return self.status == BundleBuildStatus.BUILT and self.bundle is not None

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.evidence_bundle_build.v1",
            "status": self.status,
            "reasons": list(self.reasons),
            "fusion_id": self.fusion_id,
            "report_graph_id": self.report_graph_id,
            "report_graph_fingerprint": self.report_graph_fingerprint,
            "candidate_id": self.candidate_id,
            "contract_id": self.contract_id,
            "scene_id": self.scene_id,
            "scene_revision": self.scene_revision,
            "gap_ids": list(self.gap_ids),
            "request_ids": list(self.request_ids),
            "observation_ids": list(self.observation_ids),
            "source_sha256": dict(self.source_sha256),
            "reobservation_requests": [
                request.to_dict() for request in self.reobservation_requests
            ],
            "bundle": (
                None if self.bundle is None else self.bundle.to_metadata()
            ),
        }


def build_evidence_revalidation_bundle(
    *,
    task_id: str,
    instruction: str,
    report: Optional[EvidenceGapReport],
    fusion: Optional[FusionResult],
    observations: Sequence[ObservationResult],
    requests: Optional[Sequence[ReobservationRequest]] = None,
    occupancy_frames: Sequence[OccupancyFrame] = (),
    revision_proofs: Sequence[SceneRevisionCompatibility] = (),
    graph: Any = None,
    contract: Any = None,
    scene_revision: str = "",
    repo_root: Optional[Path] = None,
    verify_files: bool = True,
) -> EvidenceBundleBuildResult:
    """Build the production evidence bundle or refuse it explicitly.

    This is the only production Bundle Builder. It validates the real records;
    it never fills missing fields from a fixture or rewrites a revision.
    """

    if type(task_id) is not str or not task_id.strip():
        raise ValueError("task_id must be non-blank")
    if type(instruction) is not str or not instruction.strip():
        raise ValueError("instruction must be non-blank")
    observations = tuple(observations)
    for observation in observations:
        if not isinstance(observation, ObservationResult):
            raise TypeError(
                "observations must contain ObservationResult records"
            )
    all_requests = tuple(
        requests
        if requests is not None
        else (() if report is None else report.reobservation_requests)
    )
    for request in all_requests:
        if not isinstance(request, ReobservationRequest):
            raise TypeError(
                "requests must contain ReobservationRequest records"
            )
    for frame in occupancy_frames:
        if not isinstance(frame, OccupancyFrame):
            raise TypeError(
                "occupancy_frames must contain OccupancyFrame records"
            )
    for proof in revision_proofs:
        if not isinstance(proof, SceneRevisionCompatibility):
            raise TypeError(
                "revision_proofs must contain SceneRevisionCompatibility "
                "records"
            )

    missing = []
    if report is None:
        missing.append("REPORT")
    if fusion is None:
        missing.append("FUSION")
    if not observations:
        missing.append("OBSERVATIONS")
    if not missing:
        pass
    elif len(missing) == 3:
        return EvidenceBundleBuildResult(
            status=BundleBuildStatus.NO_EVIDENCE,
            bundle=None,
            reasons=("NO_EVIDENCE_RECORDS",),
            reobservation_requests=all_requests,
        )
    else:
        return EvidenceBundleBuildResult(
            status=BundleBuildStatus.REJECTED,
            bundle=None,
            reasons=tuple(f"MISSING_EVIDENCE_INPUT:{item}" for item in missing),
            reobservation_requests=all_requests,
        )

    reasons: list[str] = []
    if not isinstance(report, EvidenceGapReport):
        raise TypeError("report must be an EvidenceGapReport")
    if not isinstance(fusion, FusionResult):
        raise TypeError("fusion must be a FusionResult")
    if report.analysis_status != "COMPLETE":
        reasons.append(f"REPORT_NOT_COMPLETE:{report.analysis_status}")
    observation_ids = tuple(item.observation_id for item in observations)
    if len(set(observation_ids)) != len(observation_ids):
        reasons.append("DUPLICATE_OBSERVATION_ID")
    if set(observation_ids) != set(fusion.input_observation_ids):
        reasons.append("FUSION_OBSERVATION_SET_MISMATCH")
    if len(set(fusion.input_observation_ids)) != len(
        fusion.input_observation_ids
    ):
        reasons.append("DUPLICATE_FUSION_OBSERVATION_ID")
    if fusion.candidate_id != (report.candidate_id or ""):
        reasons.append("FUSION_CANDIDATE_MISMATCH")
    if fusion.scene_id != report.scene_id:
        reasons.append("FUSION_SCENE_ID_MISMATCH")
    if (
        fusion.source_report_fingerprint
        and report.graph_fingerprint
        and fusion.source_report_fingerprint != report.graph_fingerprint
    ):
        reasons.append("FUSION_REPORT_FINGERPRINT_MISMATCH")
    if scene_revision and scene_revision != report.scene_revision:
        reasons.append("TASK_SCENE_REVISION_MISMATCH")

    request_map: dict[str, ReobservationRequest] = {}
    for request in all_requests:
        if request.request_id in request_map:
            reasons.append(f"DUPLICATE_REQUEST_ID:{request.request_id}")
        request_map[request.request_id] = request
    if not fusion.input_request_ids:
        reasons.append("FUSION_REQUEST_IDS_MISSING")
    if not set(fusion.input_request_ids) <= set(request_map):
        reasons.append("FUSION_REQUEST_NOT_IN_REPORT")

    for observation in observations:
        if observation.request_id not in request_map:
            reasons.append(
                f"OBSERVATION_REQUEST_NOT_IN_REPORT:"
                f"{observation.observation_id}"
            )
        else:
            request = request_map[observation.request_id]
            if not set(observation.gap_ids).issubset(set(request.gap_ids)):
                reasons.append(
                    f"OBSERVATION_GAP_NOT_IN_REQUEST:"
                    f"{observation.observation_id}"
                )
            if request.candidate_id and (
                request.candidate_id != observation.candidate_id
            ):
                reasons.append(
                    f"REQUEST_CANDIDATE_MISMATCH:"
                    f"{observation.observation_id}"
                )
            if request.scene_revision != observation.source_scene_revision:
                reasons.append(
                    f"REQUEST_SOURCE_REVISION_MISMATCH:"
                    f"{observation.observation_id}"
                )
        if observation.association_status != AssociationStatus.ASSOCIATED:
            reasons.append(
                f"OBSERVATION_NOT_ASSOCIATED:"
                f"{observation.observation_id}"
            )
        if observation.scene_id != report.scene_id:
            reasons.append(
                f"OBSERVATION_SCENE_ID_MISMATCH:"
                f"{observation.observation_id}"
            )
        if observation.source_scene_revision != report.scene_revision:
            reasons.append(
                f"OBSERVATION_SOURCE_REVISION_MISMATCH:"
                f"{observation.observation_id}"
            )
        if observation.target_id and (
            observation.target_id != fusion.target_id
        ):
            reasons.append(
                f"OBSERVATION_TARGET_MISMATCH:"
                f"{observation.observation_id}"
            )
        if observation.candidate_id != (report.candidate_id or ""):
            reasons.append(
                f"OBSERVATION_CANDIDATE_MISMATCH:"
                f"{observation.observation_id}"
            )
        failed_checks = sorted(
            key
            for key, value in observation.association_checks.items()
            if value is False
        )
        if failed_checks:
            reasons.append(
                "OBSERVATION_ASSOCIATION_CHECK_FAILED:"
                + ",".join(failed_checks)
            )
        if observation.ego_actor_id is None:
            reasons.append(
                f"OBSERVATION_EGO_MISSING:{observation.observation_id}"
            )
        if observation.source_frame is None:
            reasons.append(
                f"OBSERVATION_SOURCE_FRAME_MISSING:"
                f"{observation.observation_id}"
            )
        if not observation.captured_frames:
            reasons.append(
                f"OBSERVATION_FRAMES_MISSING:"
                f"{observation.observation_id}"
            )

    gap_map = {
        gap.gap_id: gap
        for gap in (*report.gaps, *report.unresolvable_gaps)
    }
    if not fusion.input_gap_ids:
        reasons.append("FUSION_GAP_IDS_MISSING")
    if not set(fusion.input_gap_ids) <= set(gap_map):
        reasons.append("FUSION_GAP_NOT_IN_REPORT")
    observation_gap_ids = {
        gap for observation in observations for gap in observation.gap_ids
    }
    if observation_gap_ids and observation_gap_ids != set(
        fusion.input_gap_ids
    ):
        reasons.append("FUSION_OBSERVATION_GAP_MISMATCH")

    if graph is not None:
        graph_candidate = str(graph.metadata.get("candidate_id", ""))
        graph_contract = str(
            graph.metadata.get("candidate_contract_id", "")
        )
        if graph.graph_id != report.graph_id:
            reasons.append("GRAPH_ID_MISMATCH")
        if graph_candidate != (report.candidate_id or ""):
            reasons.append("GRAPH_CANDIDATE_MISMATCH")
        if report.contract_id and graph_contract != report.contract_id:
            reasons.append("GRAPH_CONTRACT_MISMATCH")
        if getattr(graph, "task_id", "") and graph.task_id != task_id:
            reasons.append("GRAPH_TASK_ID_MISMATCH")
        if graph.fingerprint() != report.graph_fingerprint:
            reasons.append("GRAPH_FINGERPRINT_MISMATCH")
    if contract is not None:
        if getattr(contract, "contract_id", "") != report.contract_id:
            reasons.append("CANDIDATE_CONTRACT_ID_MISMATCH")
        if getattr(contract, "candidate_id", "") != (
            report.candidate_id or ""
        ):
            reasons.append("CANDIDATE_CONTRACT_CANDIDATE_MISMATCH")

    proofs = tuple(revision_proofs)
    if not proofs:
        proofs = build_revision_proofs_from_observations(
            report, observations
        )
    observed_revisions = {
        observation.scene_revision for observation in observations
    }
    if observed_revisions - {report.scene_revision} and not proofs:
        reasons.append("SCENE_REVISION_COMPATIBILITY_PROOF_MISSING")
    for request in all_requests:
        if request.completion_criteria.get(
            "requires_scene_revision_compatibility_proof"
        ) and not proofs:
            reasons.append(
                f"SCENE_REVISION_COMPATIBILITY_PROOF_MISSING:"
                f"{request.request_id}"
            )

    source_sha256: dict[str, str] = {}
    inputs = fusion.provenance.get("inputs") or {}
    if isinstance(inputs, Mapping) and isinstance(
        inputs.get("files_sha256"), Mapping
    ):
        source_sha256 = {
            str(path): str(value)
            for path, value in inputs["files_sha256"].items()
        }
    if verify_files:
        for path, declared in source_sha256.items():
            actual = _sha256_file(_resolve_path(path, repo_root))
            if actual is None:
                reasons.append(f"SOURCE_FILE_MISSING:{path}")
            elif actual != declared:
                reasons.append(f"SOURCE_SHA256_MISMATCH:{path}")
        for observation in observations:
            for captured in observation.captured_frames:
                if not isinstance(captured, Mapping):
                    continue
                path = captured.get("path")
                declared = captured.get("file_sha256")
                if not path or not declared:
                    reasons.append(
                        f"OBSERVATION_FRAME_PROVENANCE_MISSING:"
                        f"{observation.observation_id}"
                    )
                    continue
                actual = _sha256_file(_resolve_path(path, repo_root))
                if actual is None:
                    reasons.append(f"OBSERVATION_FRAME_FILE_MISSING:{path}")
                elif actual != declared:
                    reasons.append(
                        f"OBSERVATION_FRAME_SHA256_MISMATCH:{path}"
                    )

    if reasons:
        return EvidenceBundleBuildResult(
            status=BundleBuildStatus.REJECTED,
            bundle=None,
            reasons=tuple(dict.fromkeys(reasons)),
            fusion_id=fusion.fusion_id,
            report_graph_id=report.graph_id,
            report_graph_fingerprint=report.graph_fingerprint,
            candidate_id=report.candidate_id or "",
            contract_id=report.contract_id or "",
            scene_id=report.scene_id,
            scene_revision=report.scene_revision,
            gap_ids=tuple(sorted(fusion.input_gap_ids)),
            request_ids=tuple(sorted(fusion.input_request_ids)),
            observation_ids=observation_ids,
            source_sha256=source_sha256,
            reobservation_requests=all_requests,
        )

    bundle = EvidenceRevalidationBundle(
        report=report,
        fusion=fusion,
        observations=observations,
        requests=all_requests,
        occupancy_frames=tuple(occupancy_frames),
        revision_proofs=proofs,
        repo_root=repo_root,
        verify_files=verify_files,
        source_paths={key: key for key in source_sha256},
        task_id=task_id,
        instruction=instruction,
        graph_id=report.graph_id,
        candidate_id=report.candidate_id or "",
        contract_id=report.contract_id or "",
        scene_revision=report.scene_revision,
    )
    return EvidenceBundleBuildResult(
        status=BundleBuildStatus.BUILT,
        bundle=bundle,
        reasons=(),
        fusion_id=fusion.fusion_id,
        report_graph_id=report.graph_id,
        report_graph_fingerprint=report.graph_fingerprint,
        candidate_id=report.candidate_id or "",
        contract_id=report.contract_id or "",
        scene_id=report.scene_id,
        scene_revision=report.scene_revision,
        gap_ids=tuple(sorted(fusion.input_gap_ids)),
        request_ids=tuple(sorted(fusion.input_request_ids)),
        observation_ids=observation_ids,
        source_sha256=source_sha256,
        reobservation_requests=all_requests,
    )


@dataclass(frozen=True)
class EvidenceTaskInput:
    task_id: str
    instruction: str
    target: Any
    ego: EgoObservation
    occupancy: OccupancyEvidence
    scene_bundle: SceneEvidenceBundle
    understanding: TaichuSceneUnderstanding
    report: Optional[EvidenceGapReport] = None
    fusion: Optional[FusionResult] = None
    observations: tuple[ObservationResult, ...] = ()
    requests: tuple[ReobservationRequest, ...] = ()
    occupancy_frames: tuple[OccupancyFrame, ...] = ()
    revision_proofs: tuple[SceneRevisionCompatibility, ...] = ()
    repo_root: Optional[Path] = None
    verify_files: bool = True
    planning_scene_id: str = ""
    metadata: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if type(self.task_id) is not str or not self.task_id.strip():
            raise ValueError("task_id must be non-blank")
        if type(self.instruction) is not str or not self.instruction.strip():
            raise ValueError("instruction must be non-blank")
        if not isinstance(self.ego, EgoObservation):
            raise TypeError("ego must be an EgoObservation")
        if not isinstance(self.occupancy, OccupancyEvidence):
            raise TypeError("occupancy must be an OccupancyEvidence")
        if not isinstance(self.scene_bundle, SceneEvidenceBundle):
            raise TypeError("scene_bundle must be a SceneEvidenceBundle")
        if not isinstance(self.understanding, TaichuSceneUnderstanding):
            raise TypeError(
                "understanding must be a TaichuSceneUnderstanding"
            )


@dataclass(frozen=True)
class EvidenceTaskResult:
    status: str
    episode_id: str
    task_id: str
    instruction: str
    scene_id: str
    scene_revision: str
    target_id: str
    candidate_id: str
    contract_id: str
    graph_id: str
    bundle_build: EvidenceBundleBuildResult
    regeneration: Optional[RegenerationResult]
    integration: Optional[PoseSkillIntegration]
    revalidation: Optional[GraphRevalidationResult]
    decision: Optional[CandidateEvidenceDecision]
    required_evidence: tuple[str, ...]
    rejection_codes: tuple[str, ...]
    reasons: tuple[str, ...]
    reobservation_requests: tuple[ReobservationRequest, ...]
    execution_class: str
    metadata: Mapping[str, Any]
    created_at_utc: str
    parking_completed: bool = False
    motion: str = "NONE"
    kernel_session_id: Optional[str] = None

    def to_metadata(self) -> dict:
        return {
            "schema": EVIDENCE_TASK_SCHEMA,
            "status": self.status,
            "episode_id": self.episode_id,
            "task_id": self.task_id,
            "instruction": self.instruction,
            "scene_id": self.scene_id,
            "scene_revision": self.scene_revision,
            "target_id": self.target_id,
            "candidate_id": self.candidate_id,
            "contract_id": self.contract_id,
            "graph_id": self.graph_id,
            "execution_class": self.execution_class,
            "created_at_utc": self.created_at_utc,
            "bundle_build": self.bundle_build.to_metadata(),
            "regeneration": (
                None
                if self.regeneration is None
                else {
                    "summary": self.regeneration.summary(),
                    "metadata": self.regeneration.to_metadata(
                        include_candidates=False
                    ),
                }
            ),
            "integration": (
                None
                if self.integration is None
                else self.integration.to_metadata()
            ),
            "revalidation": (
                None
                if self.revalidation is None
                else self.revalidation.to_metadata()
            ),
            "candidate_evidence_decision": (
                None
                if self.decision is None
                else self.decision.to_metadata()
            ),
            "required_evidence": list(self.required_evidence),
            "rejection_codes": list(self.rejection_codes),
            "reasons": list(self.reasons),
            "reobservation_requests": [
                request.to_dict()
                for request in self.reobservation_requests
            ],
            "metadata": dict(self.metadata),
            "safety": {
                "parking_completed": self.parking_completed,
                "motion": self.motion,
                "kernel_session_id": self.kernel_session_id,
                "kernel_authorization": "ABSENT_BY_DESIGN",
                "parking_move_called": False,
            },
            "semantic_note": (
                "production planning/evidence decision only; no Kernel "
                "authorization, motion or parking completion is created"
            ),
        }

    def save(self, path: str | Path) -> Path:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(self.to_metadata(), indent=1, ensure_ascii=False)
            + "\n",
            encoding="utf-8",
        )
        return destination


def _task_status(
    *,
    bundle_build: EvidenceBundleBuildResult,
    regeneration: RegenerationResult,
    integration: Optional[PoseSkillIntegration],
    decision: Optional[CandidateEvidenceDecision],
) -> tuple[str, tuple[str, ...], tuple[str, ...]]:
    termination = regeneration.summary().get("termination")
    reasons: list[str] = [] if not termination else [str(termination)]
    required = set(regeneration.required_evidence)
    codes: set[str] = set()
    if integration is not None:
        reasons.extend(integration.reasons)
        if integration.status == INTEGRATION_SAFE_STOP:
            return (
                EvidenceTaskStatus.SAFE_STOP,
                (),
                tuple(dict.fromkeys(str(item) for item in reasons if item)),
            )
        if integration.status == INTEGRATION_TARGET_CONFLICT:
            return (
                EvidenceTaskStatus.BLOCKED,
                (),
                tuple(dict.fromkeys(str(item) for item in reasons if item)),
            )
        if integration.status == INTEGRATION_NO_CANDIDATE:
            return (
                EvidenceTaskStatus.INFEASIBLE,
                (),
                tuple(dict.fromkeys(str(item) for item in reasons if item)),
            )
    if decision is not None:
        required.update(decision.required_evidence)
        codes.update(decision.rejection_codes)
        reasons.extend(decision.reasons)
    if regeneration.selected is not None:
        if (
            decision is not None
            and decision.accepted
            and integration is not None
            and integration.status == INTEGRATION_INTEGRATED
        ):
            return (
                EvidenceTaskStatus.CANDIDATE_ACCEPTED_BY_VALIDATOR,
                tuple(sorted(required)),
                tuple(dict.fromkeys(str(item) for item in reasons if item)),
            )
        return (
            EvidenceTaskStatus.CANDIDATE_REJECTED,
            tuple(sorted(required)),
            tuple(dict.fromkeys(str(item) for item in reasons if item)),
        )
    if decision is not None and not decision.rejection_codes:
        return (
            EvidenceTaskStatus.EVIDENCE_SUFFICIENT,
            tuple(sorted(required)),
            tuple(dict.fromkeys(str(item) for item in reasons if item)),
        )
    if "EVIDENCE_CONFLICT" in codes:
        status = EvidenceTaskStatus.EVIDENCE_CONFLICT
    elif regeneration.termination == TERMINATION_EVIDENCE_CONFLICT:
        status = EvidenceTaskStatus.EVIDENCE_CONFLICT
    elif regeneration.termination == TERMINATION_EVIDENCE_INCOMPATIBLE:
        status = EvidenceTaskStatus.REVISION_INCOMPATIBLE
    elif regeneration.termination == TERMINATION_PENDING_EVIDENCE:
        status = EvidenceTaskStatus.REOBSERVATION_REQUIRED
    elif regeneration.termination in (
        TERMINATION_LIMIT_REACHED,
        TERMINATION_NO_STRATEGY,
    ):
        status = EvidenceTaskStatus.REGENERATION_EXHAUSTED
    elif regeneration.termination == TERMINATION_ALL_REJECTED:
        status = EvidenceTaskStatus.INFEASIBLE
    elif regeneration.termination == TERMINATION_INVALID_INPUT:
        status = EvidenceTaskStatus.BLOCKED
    elif regeneration.termination == TERMINATION_FEASIBLE_FOUND:
        status = EvidenceTaskStatus.CANDIDATE_REJECTED
    else:
        status = EvidenceTaskStatus.EVIDENCE_PENDING
    return (
        status,
        tuple(sorted(required)),
        tuple(dict.fromkeys(str(item) for item in reasons if item)),
    )


def run_evidence_parking_task(
    task: EvidenceTaskInput,
    *,
    registry: Optional[SkillRegistry] = None,
    advisor: bool = True,
    max_rounds: int = 2,
    round1_max_endpoints: int = 3,
    max_candidates: int = 24,
    round1_endpoints: Optional[Sequence[ApproachEndpoint]] = None,
    round1_include_short_dubins: bool = True,
    known_obstacles: Sequence[Any] = (),
    unknown_obstacles: Sequence[Any] = (),
    image_association: Optional[Mapping[str, Any]] = None,
    execution_class: str = "OFFLINE_PLANNING_ONLY",
    created_at_utc: Optional[str] = None,
) -> EvidenceTaskResult:
    """Run the real top-level evidence task orchestration (planning only).

    It builds the production bundle, runs the existing bounded regeneration
    with the 02E gate, then obtains the production skill graph/Validator
    decision for the final candidate. It never executes motion.
    """

    if not isinstance(task, EvidenceTaskInput):
        raise TypeError("task must be an EvidenceTaskInput")
    if execution_class not in _EXECUTION_CLASSES:
        raise ValueError(
            "execution_class must be OFFLINE, OFFLINE_PLANNING_ONLY or "
            "REAL_CARLA_STATIC_OBSERVATION"
        )
    registry = registry or _production_registry()
    created_at = created_at_utc or _utc_now()
    scene_id = task.planning_scene_id or task.scene_bundle.scene_id
    scene_revision = (
        task.report.scene_revision
        if task.report is not None
        else task.occupancy.captured_at_utc
    )
    target_id = str(getattr(task.target, "bay_id", ""))
    if task.understanding.safe_stop:
        return EvidenceTaskResult(
            status=EvidenceTaskStatus.SAFE_STOP,
            episode_id="ep-" + _digest(
                {
                    "task_id": task.task_id,
                    "scene_id": scene_id,
                    "safe_stop": True,
                }
            )[:20],
            task_id=task.task_id,
            instruction=task.instruction,
            scene_id=scene_id,
            scene_revision=scene_revision,
            target_id=target_id,
            candidate_id="",
            contract_id="",
            graph_id="",
            bundle_build=EvidenceBundleBuildResult(
                status=BundleBuildStatus.NO_EVIDENCE,
                bundle=None,
                reasons=("MODEL_SAFE_STOP",),
            ),
            regeneration=None,
            integration=None,
            revalidation=None,
            decision=None,
            required_evidence=(),
            rejection_codes=("MODEL_SAFE_STOP",),
            reasons=("MODEL_SAFE_STOP",),
            reobservation_requests=task.report.reobservation_requests
            if task.report is not None
            else (),
            execution_class=execution_class,
            metadata=dict(task.metadata),
            created_at_utc=created_at,
        )

    build = build_evidence_revalidation_bundle(
        task_id=task.task_id,
        instruction=task.instruction,
        report=task.report,
        fusion=task.fusion,
        observations=task.observations,
        requests=task.requests or None,
        occupancy_frames=task.occupancy_frames,
        revision_proofs=task.revision_proofs,
        scene_revision=scene_revision,
        repo_root=task.repo_root,
        verify_files=task.verify_files,
    )
    if build.status == BundleBuildStatus.REJECTED:
        revision_blocked = any(
            "REVISION" in reason for reason in build.reasons
        )
        status = (
            EvidenceTaskStatus.REVISION_INCOMPATIBLE
            if revision_blocked
            else EvidenceTaskStatus.BLOCKED
        )
        return EvidenceTaskResult(
            status=status,
            episode_id="ep-" + _digest(
                {
                    "task_id": task.task_id,
                    "scene_id": scene_id,
                    "bundle": build.to_metadata(),
                }
            )[:20],
            task_id=task.task_id,
            instruction=task.instruction,
            scene_id=build.scene_id or scene_id,
            scene_revision=build.scene_revision or scene_revision,
            target_id=target_id,
            candidate_id=build.candidate_id,
            contract_id=build.contract_id,
            graph_id=build.report_graph_id,
            bundle_build=build,
            regeneration=None,
            integration=None,
            revalidation=None,
            decision=None,
            required_evidence=(),
            rejection_codes=build.reasons,
            reasons=build.reasons,
            reobservation_requests=build.reobservation_requests,
            execution_class=execution_class,
            metadata=dict(task.metadata),
            created_at_utc=created_at,
        )

    evidence_bundle = build.bundle
    regeneration = plan_evidence_driven_regeneration(
        task.target,
        task.ego,
        task.occupancy,
        bundle=task.scene_bundle,
        understanding=task.understanding,
        evidence_revalidation=evidence_bundle,
        instruction=task.instruction,
        scene_id=scene_id,
        task_id=task.task_id,
        registry=registry,
        advisor=advisor,
        max_rounds=max_rounds,
        round1_max_endpoints=round1_max_endpoints,
        max_candidates=max_candidates,
        round1_endpoints=round1_endpoints,
        round1_include_short_dubins=round1_include_short_dubins,
        known_obstacles=known_obstacles,
        unknown_obstacles=unknown_obstacles,
        image_association=image_association,
    )
    integration: Optional[PoseSkillIntegration] = None
    try:
        integration = integrate_pose_conditioned_skills(
            regeneration.final_plan,
            task.scene_bundle,
            task.understanding,
            instruction=task.instruction,
            registry=registry,
            advisor=advisor,
            evidence_revalidation=evidence_bundle,
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        reasons = (
            f"INTEGRATION_FAILED:{type(error).__name__}: {error}",
        )
        return EvidenceTaskResult(
            status=EvidenceTaskStatus.BLOCKED,
            episode_id="ep-" + _digest(
                {
                    "task_id": task.task_id,
                    "scene_id": scene_id,
                    "integration_error": reasons,
                }
            )[:20],
            task_id=task.task_id,
            instruction=task.instruction,
            scene_id=scene_id,
            scene_revision=scene_revision,
            target_id=target_id,
            candidate_id="",
            contract_id=build.contract_id,
            graph_id=build.report_graph_id,
            bundle_build=build,
            regeneration=regeneration,
            integration=None,
            revalidation=None,
            decision=None,
            required_evidence=tuple(sorted(regeneration.required_evidence)),
            rejection_codes=reasons,
            reasons=reasons,
            reobservation_requests=build.reobservation_requests,
            execution_class=execution_class,
            metadata=dict(task.metadata),
            created_at_utc=created_at,
        )

    decision = integration.candidate_evidence_decision
    revalidation = integration.graph_revalidation
    status, required, reasons = _task_status(
        bundle_build=build,
        regeneration=regeneration,
        integration=integration,
        decision=decision,
    )
    if build.status == BundleBuildStatus.NO_EVIDENCE and status not in (
        EvidenceTaskStatus.SAFE_STOP,
        EvidenceTaskStatus.BLOCKED,
    ):
        status = EvidenceTaskStatus.NO_EVIDENCE
        reasons = tuple(
            dict.fromkeys(
                (*reasons, "NO_EVIDENCE_RECORDS", "CANDIDATE_NOT_ACCEPTED")
            )
        )
    if status == EvidenceTaskStatus.REOBSERVATION_REQUIRED:
        matching = tuple(
            request
            for request in build.reobservation_requests
            if (
                request.request_type == "VERIFY_TARGET_BOUNDARY"
                and "target_boundary_verification" in required
            )
            or (
                request.request_type == "OBSERVE_OCCUPANCY_REGION"
                and "new_occupancy_observation" in required
            )
        )
        if not matching:
            status = EvidenceTaskStatus.EVIDENCE_PENDING
    final_candidate = regeneration.final_plan.selected or regeneration.final_plan.focus
    candidate_id = (
        "" if final_candidate is None else final_candidate.candidate_id
    )
    graph = (
        None
        if integration.scene_graph_result is None
        else integration.scene_graph_result.composition.graph
    )
    graph_id = "" if graph is None else graph.graph_id
    contract = integration.candidate_contract
    contract_id = (
        build.contract_id
        if contract is None
        else contract.contract_id
    )
    episode_id = "ep-" + _digest(
        {
            "task_id": task.task_id,
            "scene_id": scene_id,
            "scene_revision": scene_revision,
            "candidate_id": candidate_id,
            "contract_id": contract_id,
            "graph_id": graph_id,
            "fusion_id": build.fusion_id,
            "revalidation_id": (
                None if revalidation is None else revalidation.revalidation_id
            ),
            "execution_class": execution_class,
        }
    )[:20]
    return EvidenceTaskResult(
        status=status,
        episode_id=episode_id,
        task_id=task.task_id,
        instruction=task.instruction,
        scene_id=scene_id,
        scene_revision=scene_revision,
        target_id=target_id,
        candidate_id=candidate_id,
        contract_id=contract_id,
        graph_id=graph_id,
        bundle_build=build,
        regeneration=regeneration,
        integration=integration,
        revalidation=revalidation,
        decision=decision,
        required_evidence=required,
        rejection_codes=(
            ()
            if decision is None
            else decision.rejection_codes
        ),
        reasons=reasons,
        reobservation_requests=build.reobservation_requests,
        execution_class=execution_class,
        metadata=dict(task.metadata),
        created_at_utc=created_at,
    )


def _production_registry() -> SkillRegistry:
    from vln.skills.production_stages import build_production_registry

    return build_production_registry()
