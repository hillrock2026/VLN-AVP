"""CAP-17.02-03-02D: fusion evidence driven SkillGraph revalidation.

This module is the production adapter between the real 02C ``FusionResult`` and
the production ``SkillGraphValidator``. It does four things and nothing else:

1. builds an explicit, traceable association
   Gap -> Request -> Observation -> Fusion -> Target/Candidate -> Graph
   Node/Edge -> ValidationResult;
2. refuses evidence whose scene revision, occupancy grid geometry or
   GRID_FALLBACK provenance is not proven compatible;
3. normalises only the evidence that is actually proven (a verified edge, a
   CLEAR cell inside the associated region) into scoped
   :class:`EvidenceRequirement` records;
4. updates only the affected graph nodes, re-checks the affected edges, and
   then calls the *production* ``SkillGraphValidator`` for the full graph
   verdict.

The original ``ValidationResult`` is never modified and no graph readiness,
request completion, Agent-Kernel authorization or vehicle motion is created
here.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.skills.evidence_gap import (
    EvidenceGap,
    EvidenceGapReport,
    GapType,
    ReobservationRequest,
)
from vln.skills.evidence_requirement import (
    EvidenceRequirement,
    EvidenceRequirementStatus,
    EvidenceRequirementType,
    merge_requirement_status,
)
from vln.skills.graph import BindingKind, SkillGraph, SkillNode
from vln.skills.planning import PlanningEvidence
from vln.skills.registry import SkillRegistry
from vln.skills.reobservation import AssociationStatus, ObservationResult
from vln.skills.validator import (
    NodeReadiness,
    SkillGraphValidator,
    VALIDATOR_VERSION,
    ValidationResult,
)

from .evidence_fusion import (
    BoundaryEdgeStatus,
    BoundaryStatus,
    FusionResult,
    FusionStatus,
    OccupancyCellStatus,
    OccupancyFrame,
)

__all__ = [
    "REVALIDATION_SCHEMA",
    "CandidateEvidenceDecision",
    "EdgeRevalidation",
    "EvidenceAssociation",
    "EvidenceRevalidationBundle",
    "GraphRevalidationResult",
    "NodeRevalidation",
    "NormalizedFusionEvidence",
    "RevalidationStatus",
    "SceneRevisionCompatibility",
    "associate_fusion_to_graph",
    "build_revision_proofs_from_observations",
    "decide_candidate_evidence",
    "normalize_fusion_evidence",
    "revalidate_graph_with_fusion",
]

REVALIDATION_SCHEMA = "vln.skills.graph_revalidation.v1"

#: The scene namespace the production composer prepends to the report scene id.
GRAPH_SCENE_NAMESPACES = ("cap17-02:",)

_EPS = 1e-9


class RevalidationStatus:
    APPLIED = "APPLIED"
    PARTIAL = "PARTIAL"
    CONFLICT = "CONFLICT"
    REJECTED = "REJECTED"
    FAILED = "FAILED"

    ALL = frozenset({APPLIED, PARTIAL, CONFLICT, REJECTED, FAILED})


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


def _rounded_point(value: Sequence[float]) -> tuple[float, float]:
    return (round(float(value[0]), 6), round(float(value[1]), 6))


def _scene_id_matches(graph_scene_id: str, report_scene_id: str) -> bool:
    if graph_scene_id == report_scene_id:
        return True
    return any(
        graph_scene_id == prefix + report_scene_id
        for prefix in GRAPH_SCENE_NAMESPACES
    )


def _bbox_equal(left: Any, right: Any, tolerance: float = 1e-6) -> bool:
    if not isinstance(left, (list, tuple)) or not isinstance(
        right, (list, tuple)
    ):
        return False
    if len(left) != 4 or len(right) != 4:
        return False
    return all(
        abs(float(a) - float(b)) <= tolerance for a, b in zip(left, right)
    )


# --------------------------------------------------------------------------- #
# Scene revision compatibility
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class SceneRevisionCompatibility:
    """An explicit, scoped proof that a new scene revision may be used.

    A caller may only supply this after a trusted mechanism has established
    compatibility. The record's scope names the evidence kinds it covers.
    """

    scene_id: str
    source_revision: str
    observed_revision: str
    proof: str
    trusted: bool = True
    scope: tuple[str, ...] = ("boundary", "occupancy")

    def __post_init__(self) -> None:
        for name in ("scene_id", "source_revision", "observed_revision", "proof"):
            value = getattr(self, name)
            if type(value) is not str or not value.strip():
                raise ValueError(f"{name} must be non-blank")

    def covers(self, kind: str) -> bool:
        return self.trusted and (
            kind in self.scope or "all" in self.scope
        )

    def to_metadata(self) -> dict:
        return {
            "scene_id": self.scene_id,
            "source_revision": self.source_revision,
            "observed_revision": self.observed_revision,
            "proof": self.proof,
            "trusted": self.trusted,
            "scope": list(self.scope),
        }


@dataclass(frozen=True)
class EvidenceRevalidationBundle:
    """The real records one production planning call may revalidate with."""

    report: EvidenceGapReport
    fusion: FusionResult
    observations: tuple[ObservationResult, ...]
    requests: tuple[ReobservationRequest, ...] = ()
    occupancy_frames: tuple[OccupancyFrame, ...] = ()
    revision_proofs: tuple[SceneRevisionCompatibility, ...] = ()
    repo_root: Optional[Path] = None
    verify_files: bool = True
    source_paths: Mapping[str, str] = field(default_factory=dict)
    task_id: str = ""
    instruction: str = ""
    graph_id: str = ""
    candidate_id: str = ""
    contract_id: str = ""
    scene_revision: str = ""

    def __post_init__(self) -> None:
        if not isinstance(self.report, EvidenceGapReport):
            raise TypeError("report must be an EvidenceGapReport")
        if not isinstance(self.fusion, FusionResult):
            raise TypeError("fusion must be a FusionResult")
        for observation in self.observations:
            if not isinstance(observation, ObservationResult):
                raise TypeError(
                    "observations must contain ObservationResult records"
                )
        for request in self.requests:
            if not isinstance(request, ReobservationRequest):
                raise TypeError(
                    "requests must contain ReobservationRequest records"
                )
        for frame in self.occupancy_frames:
            if not isinstance(frame, OccupancyFrame):
                raise TypeError(
                    "occupancy_frames must contain OccupancyFrame records"
                )
        for proof in self.revision_proofs:
            if not isinstance(proof, SceneRevisionCompatibility):
                raise TypeError(
                    "revision_proofs must contain "
                    "SceneRevisionCompatibility records"
                )

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.evidence_revalidation_bundle.v1",
            "fusion_id": self.fusion.fusion_id,
            "report_graph_id": self.report.graph_id,
            "report_graph_fingerprint": self.report.graph_fingerprint,
            "scene_id": self.report.scene_id,
            "scene_revision": self.scene_revision or self.report.scene_revision,
            "task_id": self.task_id,
            "instruction": self.instruction,
            "graph_id": self.graph_id,
            "candidate_id": self.candidate_id,
            "contract_id": self.contract_id,
            "observation_ids": [
                observation.observation_id
                for observation in self.observations
            ],
            "request_ids": [
                request.request_id for request in self.requests
            ],
            "occupancy_frame_labels": [
                frame.label for frame in self.occupancy_frames
            ],
            "revision_proofs": [
                proof.to_metadata() for proof in self.revision_proofs
            ],
            "source_paths": dict(self.source_paths),
            "verify_files": self.verify_files,
            "semantic_note": (
                "real fusion/re-observation records supplied to production "
                "planning; no evidence is fabricated or upgraded"
            ),
        }


def build_revision_proofs_from_observations(
    report: EvidenceGapReport,
    observations: Sequence[ObservationResult],
) -> tuple[SceneRevisionCompatibility, ...]:
    """Read explicit compatibility proofs emitted by the observation stage.

    Historical observations without the explicit proof record produce no
    proof. This function never infers compatibility from names or timestamps.
    """

    if not isinstance(report, EvidenceGapReport):
        raise TypeError("report must be an EvidenceGapReport")
    proofs: list[SceneRevisionCompatibility] = []
    for observation in observations:
        if not isinstance(observation, ObservationResult):
            raise TypeError(
                "observations must contain ObservationResult records"
            )
        record = observation.capture_provenance.get(
            "scene_revision_compatibility"
        )
        if not isinstance(record, Mapping):
            continue
        if record.get("schema") not in (
            None,
            "vln.skills.scene_revision_compatibility.v1",
        ):
            continue
        checks = record.get("association_checks")
        if not isinstance(checks, Mapping) or not checks or not all(
            bool(value) for value in checks.values()
        ):
            continue
        if record.get("trusted") is not True:
            continue
        if str(record.get("scene_id") or "") != report.scene_id:
            continue
        if str(record.get("source_revision") or "") != report.scene_revision:
            continue
        if (
            str(record.get("observed_revision") or "")
            != observation.scene_revision
        ):
            continue
        if str(record.get("vehicle_motion") or "") != "NONE":
            continue
        if record.get("control_applied") is not False:
            continue
        if record.get("set_transform_called") is not False:
            continue
        if observation.association_status != AssociationStatus.ASSOCIATED:
            continue
        if observation.source_scene_revision != report.scene_revision:
            continue
        scope = tuple(str(item) for item in record.get("scope", ()))
        if not scope:
            continue
        proofs.append(
            SceneRevisionCompatibility(
                scene_id=report.scene_id,
                source_revision=report.scene_revision,
                observed_revision=observation.scene_revision,
                proof=str(
                    record.get("proof")
                    or "observer_association_same_scene_new_frame"
                ),
                trusted=True,
                scope=scope,
            )
        )
    return tuple(
        {
            (
                proof.scene_id,
                proof.source_revision,
                proof.observed_revision,
                proof.proof,
            ): proof
            for proof in proofs
        }.values()
    )


# --------------------------------------------------------------------------- #
# Association
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class EvidenceAssociation:
    graph_id: str
    graph_fingerprint: str
    graph_scene_id: str
    graph_candidate_id: str
    graph_candidate_contract_id: str
    report_graph_id: str
    report_graph_fingerprint: str
    report_scene_id: str
    report_scene_revision: str
    report_candidate_id: str
    report_contract_id: str
    fusion_id: str
    fusion_status: str
    fusion_target_id: str
    fusion_scene_revisions: tuple[str, ...]
    gap_ids: tuple[str, ...]
    request_ids: tuple[str, ...]
    observation_ids: tuple[str, ...]
    observations: tuple[Mapping[str, Any], ...]
    sensor_frames: tuple[Mapping[str, Any], ...]
    source_sha256: Mapping[str, str]
    affected_node_ids: tuple[str, ...]
    affected_edge_ids: tuple[str, ...]
    edge_records: tuple[Mapping[str, Any], ...]
    scene_revision_compatible: bool
    scene_revision_reasons: tuple[str, ...]
    graph_fingerprint_reproduced: bool
    chain_valid: bool
    issues: tuple[str, ...]
    warnings: tuple[str, ...] = ()

    @property
    def applicable(self) -> bool:
        return (
            self.chain_valid
            and self.scene_revision_compatible
            and self.fusion_status != FusionStatus.FAILED
        )

    def to_metadata(self) -> dict:
        return {
            "graph_id": self.graph_id,
            "graph_fingerprint": self.graph_fingerprint,
            "graph_scene_id": self.graph_scene_id,
            "graph_candidate_id": self.graph_candidate_id,
            "graph_candidate_contract_id": self.graph_candidate_contract_id,
            "report_graph_id": self.report_graph_id,
            "report_graph_fingerprint": self.report_graph_fingerprint,
            "report_scene_id": self.report_scene_id,
            "report_scene_revision": self.report_scene_revision,
            "report_candidate_id": self.report_candidate_id,
            "report_contract_id": self.report_contract_id,
            "fusion_id": self.fusion_id,
            "fusion_status": self.fusion_status,
            "fusion_target_id": self.fusion_target_id,
            "fusion_scene_revisions": list(self.fusion_scene_revisions),
            "gap_ids": list(self.gap_ids),
            "request_ids": list(self.request_ids),
            "observation_ids": list(self.observation_ids),
            "observations": [dict(item) for item in self.observations],
            "sensor_frames": [dict(item) for item in self.sensor_frames],
            "source_sha256": dict(self.source_sha256),
            "affected_node_ids": list(self.affected_node_ids),
            "affected_edge_ids": list(self.affected_edge_ids),
            "edge_records": [
                {
                    **dict(item),
                    "ports": list(item.get("ports", ())),
                }
                for item in self.edge_records
            ],
            "scene_revision_compatible": self.scene_revision_compatible,
            "scene_revision_reasons": list(self.scene_revision_reasons),
            "graph_fingerprint_reproduced": self.graph_fingerprint_reproduced,
            "chain_valid": self.chain_valid,
            "applicable": self.applicable,
            "issues": list(self.issues),
            "warnings": list(self.warnings),
        }

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "EvidenceAssociation":
        return cls(
            graph_id=str(payload.get("graph_id", "")),
            graph_fingerprint=str(payload.get("graph_fingerprint", "")),
            graph_scene_id=str(payload.get("graph_scene_id", "")),
            graph_candidate_id=str(payload.get("graph_candidate_id", "")),
            graph_candidate_contract_id=str(
                payload.get("graph_candidate_contract_id", "")
            ),
            report_graph_id=str(payload.get("report_graph_id", "")),
            report_graph_fingerprint=str(
                payload.get("report_graph_fingerprint", "")
            ),
            report_scene_id=str(payload.get("report_scene_id", "")),
            report_scene_revision=str(
                payload.get("report_scene_revision", "")
            ),
            report_candidate_id=str(payload.get("report_candidate_id", "")),
            report_contract_id=str(payload.get("report_contract_id", "")),
            fusion_id=str(payload.get("fusion_id", "")),
            fusion_status=str(payload.get("fusion_status", "")),
            fusion_target_id=str(payload.get("fusion_target_id", "")),
            fusion_scene_revisions=tuple(
                str(item) for item in payload.get("fusion_scene_revisions", ())
            ),
            gap_ids=tuple(str(item) for item in payload.get("gap_ids", ())),
            request_ids=tuple(
                str(item) for item in payload.get("request_ids", ())
            ),
            observation_ids=tuple(
                str(item) for item in payload.get("observation_ids", ())
            ),
            observations=tuple(
                dict(item)
                for item in payload.get("observations", ())
                if isinstance(item, Mapping)
            ),
            sensor_frames=tuple(
                dict(item)
                for item in payload.get("sensor_frames", ())
                if isinstance(item, Mapping)
            ),
            source_sha256={
                str(key): str(value)
                for key, value in (payload.get("source_sha256") or {}).items()
            },
            affected_node_ids=tuple(
                str(item) for item in payload.get("affected_node_ids", ())
            ),
            affected_edge_ids=tuple(
                str(item) for item in payload.get("affected_edge_ids", ())
            ),
            edge_records=tuple(
                dict(item)
                for item in payload.get("edge_records", ())
                if isinstance(item, Mapping)
            ),
            scene_revision_compatible=bool(
                payload.get("scene_revision_compatible", False)
            ),
            scene_revision_reasons=tuple(
                str(item) for item in payload.get("scene_revision_reasons", ())
            ),
            graph_fingerprint_reproduced=bool(
                payload.get("graph_fingerprint_reproduced", False)
            ),
            chain_valid=bool(payload.get("chain_valid", False)),
            issues=tuple(str(item) for item in payload.get("issues", ())),
            warnings=tuple(str(item) for item in payload.get("warnings", ())),
        )


def _report_gaps(report: EvidenceGapReport) -> tuple[EvidenceGap, ...]:
    return tuple(report.gaps) + tuple(report.unresolvable_gaps)


def _request_map(
    report: EvidenceGapReport,
    requests: Optional[Sequence[ReobservationRequest]],
) -> tuple[dict[str, ReobservationRequest], list[str]]:
    issues: list[str] = []
    values = tuple(requests) if requests is not None else tuple(
        report.reobservation_requests
    )
    mapping: dict[str, ReobservationRequest] = {}
    for request in values:
        if not isinstance(request, ReobservationRequest):
            raise TypeError(
                "requests must contain ReobservationRequest records"
            )
        if not request.request_id:
            issues.append("REQUEST_ID_BLANK")
            continue
        if request.request_id in mapping:
            issues.append(f"DUPLICATE_REQUEST_ID:{request.request_id}")
            continue
        mapping[request.request_id] = request
    return mapping, issues


def _request_criteria(request: ReobservationRequest) -> Mapping[str, Any]:
    return dict(request.completion_criteria or {})


def _requests_require_revision_match(
    requests: Sequence[ReobservationRequest],
) -> bool:
    for request in requests:
        criteria = _request_criteria(request)
        if criteria.get("requires_scene_revision_match", True):
            return True
    return False


def _find_revision_proof(
    proofs: Sequence[SceneRevisionCompatibility],
    *,
    scene_id: str,
    source_revision: str,
    observed_revision: str,
    kind: str,
) -> Optional[SceneRevisionCompatibility]:
    for proof in proofs:
        if (
            proof.scene_id == scene_id
            and proof.source_revision == source_revision
            and proof.observed_revision == observed_revision
            and proof.covers(kind)
        ):
            return proof
    return None


def _fusion_evidence_kinds(fusion: FusionResult) -> tuple[str, ...]:
    kinds: list[str] = []
    if fusion.boundary is not None and fusion.boundary.requested:
        kinds.append("boundary")
    if fusion.occupancy is not None and fusion.occupancy.requested:
        kinds.append("occupancy")
    return tuple(kinds or ("all",))


def _find_revision_proof_for_fusion(
    proofs: Sequence[SceneRevisionCompatibility],
    *,
    scene_id: str,
    source_revision: str,
    observed_revision: str,
    fusion: FusionResult,
) -> Optional[SceneRevisionCompatibility]:
    required = _fusion_evidence_kinds(fusion)
    for proof in proofs:
        if (
            proof.scene_id == scene_id
            and proof.source_revision == source_revision
            and proof.observed_revision == observed_revision
            and all(proof.covers(kind) for kind in required)
        ):
            return proof
    return None


def _sensor_frames(observations: Sequence[ObservationResult]) -> tuple[Mapping[str, Any], ...]:
    frames: list[Mapping[str, Any]] = []
    for observation in observations:
        for captured in observation.captured_frames:
            if not isinstance(captured, Mapping):
                continue
            frames.append(
                {
                    "observation_id": observation.observation_id,
                    "request_id": observation.request_id,
                    "view": captured.get("view"),
                    "frame_id": captured.get("frame_id"),
                    "sim_frame": captured.get("sim_frame"),
                    "timestamp_s": captured.get("timestamp_s"),
                    "sha256": captured.get("sha256"),
                    "file_sha256": captured.get("file_sha256"),
                    "path": captured.get("path"),
                    "ego_actor_id": observation.ego_actor_id,
                    "source_ego_actor_id": observation.source_ego_actor_id,
                    "scene_id": observation.scene_id,
                    "scene_revision": observation.scene_revision,
                    "source_scene_revision": observation.source_scene_revision,
                }
            )
    return tuple(frames)


def _affected_edges(
    graph: SkillGraph, node_ids: Sequence[str]
) -> tuple[tuple[str, ...], tuple[Mapping[str, Any], ...]]:
    records: dict[str, dict[str, Any]] = {}

    def add(source: str, target: str, kind: str, port: Optional[str] = None) -> None:
        edge_id = f"{source}->{target}"
        existing = records.get(edge_id)
        if existing is not None:
            if port and port not in existing.get("ports", ()):
                existing["ports"] = tuple(existing.get("ports", ())) + (port,)
            return
        records[edge_id] = {
            "edge_id": edge_id,
            "source_node_id": source,
            "target_node_id": target,
            "kind": kind,
            "ports": (() if port is None else (port,)),
        }

    for node_id in node_ids:
        if node_id not in graph.node_ids:
            continue
        node = graph.node(node_id)
        for dependency in node.depends_on:
            add(dependency, node_id, "dependency")
        for binding in node.inputs:
            if binding.kind == BindingKind.NODE and binding.source_node_id:
                add(binding.source_node_id, node_id, "binding", binding.port)
        for dependent in graph.dependents_of(node_id):
            dependent_node = graph.node(dependent)
            if node_id in dependent_node.depends_on:
                add(node_id, dependent, "dependency")
            for binding in dependent_node.inputs:
                if (
                    binding.kind == BindingKind.NODE
                    and binding.source_node_id == node_id
                ):
                    add(node_id, dependent, "binding", binding.port)
    ordered = tuple(records[key] for key in sorted(records))
    return tuple(item["edge_id"] for item in ordered), ordered


def _resolve_evidence_path(
    path: str | Path, repo_root: Optional[Path]
) -> Path:
    value = Path(path)
    if not value.is_absolute() and repo_root is not None:
        return Path(repo_root) / value
    return value


def _frame_file_issues(
    *,
    observations: Sequence[ObservationResult],
    source_sha256: Mapping[str, str],
    verify_files: bool,
    repo_root: Optional[Path],
) -> list[str]:
    issues: list[str] = []
    seen: set[str] = set()
    for observation in observations:
        for captured in observation.captured_frames:
            if not isinstance(captured, Mapping):
                continue
            frame_sha = captured.get("sha256") or captured.get("file_sha256")
            if not frame_sha:
                issues.append(
                    f"OBSERVATION_FRAME_SHA256_MISSING:"
                    f"{observation.observation_id}"
                )
                continue
            if str(frame_sha) in seen:
                issues.append(
                    f"DUPLICATE_OBSERVATION_FRAME_SHA256:{frame_sha}"
                )
            seen.add(str(frame_sha))
            path = captured.get("path")
            if not path:
                if verify_files:
                    issues.append(
                        f"OBSERVATION_FRAME_PATH_MISSING:"
                        f"{observation.observation_id}"
                    )
                continue
            if verify_files:
                resolved = _resolve_evidence_path(path, repo_root)
                actual = _sha256_file(resolved)
                if actual is None:
                    issues.append(
                        f"OBSERVATION_FRAME_FILE_MISSING:{path}"
                    )
                elif (
                    captured.get("file_sha256")
                    and str(captured["file_sha256"]) != actual
                ):
                    issues.append(
                        f"OBSERVATION_FRAME_SHA256_MISMATCH:{path}"
                    )
    if verify_files:
        for path, declared in source_sha256.items():
            resolved = _resolve_evidence_path(path, repo_root)
            actual = _sha256_file(resolved)
            if actual is None:
                issues.append(f"SOURCE_FILE_MISSING:{path}")
            elif actual != declared:
                issues.append(f"SOURCE_SHA256_MISMATCH:{path}")
    return issues


def associate_fusion_to_graph(
    *,
    graph: SkillGraph,
    report: EvidenceGapReport,
    fusion: FusionResult,
    observations: Sequence[ObservationResult],
    requests: Optional[Sequence[ReobservationRequest]] = None,
    revision_proofs: Sequence[SceneRevisionCompatibility] = (),
    verify_files: bool = True,
    repo_root: Optional[Path] = None,
) -> EvidenceAssociation:
    """Build and validate the explicit fusion-to-graph association chain."""

    if not isinstance(graph, SkillGraph):
        raise TypeError("graph must be a SkillGraph")
    if not isinstance(report, EvidenceGapReport):
        raise TypeError("report must be an EvidenceGapReport")
    if not isinstance(fusion, FusionResult):
        raise TypeError("fusion must be a FusionResult")
    observations = tuple(observations)
    for observation in observations:
        if not isinstance(observation, ObservationResult):
            raise TypeError(
                "observations must contain ObservationResult records"
            )

    issues: list[str] = []
    warnings: list[str] = []
    gaps = _report_gaps(report)
    gap_map: dict[str, EvidenceGap] = {}
    for gap in gaps:
        if gap.gap_id in gap_map:
            issues.append(f"DUPLICATE_GAP_ID:{gap.gap_id}")
        gap_map[gap.gap_id] = gap
    request_map, request_issues = _request_map(report, requests)
    issues.extend(request_issues)

    graph_candidate_id = str(graph.metadata.get("candidate_id", ""))
    graph_contract_id = str(graph.metadata.get("candidate_contract_id", ""))
    report_candidate_id = str(report.candidate_id or "")
    report_contract_id = str(report.contract_id or "")

    if not fusion.fusion_id:
        issues.append("FUSION_ID_MISSING")
    if (
        fusion.source_report_fingerprint
        and report.graph_fingerprint
        and fusion.source_report_fingerprint != report.graph_fingerprint
    ):
        issues.append(
            "FUSION_REPORT_FINGERPRINT_MISMATCH:"
            f"{fusion.source_report_fingerprint}!={report.graph_fingerprint}"
        )
    if report.analysis_status != "COMPLETE":
        issues.append(f"REPORT_NOT_COMPLETE:{report.analysis_status}")
    if fusion.status == FusionStatus.FAILED:
        issues.extend(
            f"FUSION_INPUT_ERROR:{item}" for item in fusion.input_errors
        )
    if graph.graph_id != report.graph_id:
        issues.append(
            f"GRAPH_ID_MISMATCH:{graph.graph_id}!={report.graph_id}"
        )
    if not graph_candidate_id or graph_candidate_id != report_candidate_id:
        issues.append(
            "CANDIDATE_ASSOCIATION_MISMATCH:"
            f"graph={graph_candidate_id!r},report={report_candidate_id!r}"
        )
    if fusion.candidate_id != report_candidate_id:
        issues.append(
            "FUSION_CANDIDATE_MISMATCH:"
            f"{fusion.candidate_id!r}!={report_candidate_id!r}"
        )
    if not graph_contract_id or graph_contract_id != report_contract_id:
        issues.append(
            "CONTRACT_ASSOCIATION_MISMATCH:"
            f"graph={graph_contract_id!r},report={report_contract_id!r}"
        )
    if fusion.scene_id != report.scene_id:
        issues.append(
            f"FUSION_SCENE_ID_MISMATCH:{fusion.scene_id}!={report.scene_id}"
        )
    if not _scene_id_matches(graph.scene_id, report.scene_id):
        issues.append(
            f"GRAPH_SCENE_ID_MISMATCH:{graph.scene_id}!={report.scene_id}"
        )

    # -- gap / request / observation identity chain --------------------
    if not fusion.input_gap_ids:
        issues.append("FUSION_GAP_IDS_MISSING")
    fusion_gaps = set(fusion.input_gap_ids)
    unknown_fusion_gaps = sorted(fusion_gaps - set(gap_map))
    if unknown_fusion_gaps:
        issues.append(
            "FUSION_GAP_NOT_IN_REPORT:" + ",".join(unknown_fusion_gaps)
        )
    if not fusion.input_request_ids:
        issues.append("FUSION_REQUEST_IDS_MISSING")
    unknown_requests = sorted(
        set(fusion.input_request_ids) - set(request_map)
    )
    if unknown_requests:
        issues.append(
            "FUSION_REQUEST_NOT_IN_REPORT:" + ",".join(unknown_requests)
        )

    observation_ids = [item.observation_id for item in observations]
    if len(set(observation_ids)) != len(observation_ids):
        issues.append("DUPLICATE_OBSERVATION_ID")
    if set(observation_ids) != set(fusion.input_observation_ids):
        issues.append(
            "FUSION_OBSERVATION_SET_MISMATCH:"
            f"{sorted(set(observation_ids))}!="
            f"{sorted(set(fusion.input_observation_ids))}"
        )
    if len(set(fusion.input_request_ids)) != len(fusion.input_request_ids):
        issues.append("DUPLICATE_FUSION_REQUEST_ID")
    if len(set(fusion.input_gap_ids)) != len(fusion.input_gap_ids):
        issues.append("DUPLICATE_FUSION_GAP_ID")
    if len(set(fusion.input_observation_ids)) != len(
        fusion.input_observation_ids
    ):
        issues.append("DUPLICATE_FUSION_OBSERVATION_ID")

    observation_gap_ids: set[str] = set()
    observation_request_ids: set[str] = set()
    for observation in observations:
        observation_gap_ids.update(observation.gap_ids)
        observation_request_ids.add(observation.request_id)
        if not observation.observation_id:
            issues.append("OBSERVATION_ID_BLANK")
        if not observation.request_id:
            issues.append(
                f"OBSERVATION_REQUEST_ID_BLANK:{observation.observation_id}"
            )
        if observation.request_id not in request_map:
            issues.append(
                f"OBSERVATION_REQUEST_NOT_IN_REPORT:"
                f"{observation.observation_id}:{observation.request_id}"
            )
        else:
            request = request_map[observation.request_id]
            if observation.request_id not in set(fusion.input_request_ids):
                issues.append(
                    f"OBSERVATION_REQUEST_NOT_IN_FUSION:"
                    f"{observation.observation_id}"
                )
            if not set(observation.gap_ids).issubset(set(request.gap_ids)):
                issues.append(
                    f"OBSERVATION_GAP_NOT_IN_REQUEST:"
                    f"{observation.observation_id}"
                )
            if (
                request.target_entity.get("target_id")
                and str(request.target_entity["target_id"])
                != fusion.target_id
            ):
                issues.append(
                    f"REQUEST_TARGET_MISMATCH:"
                    f"{request.request_id}:{request.target_entity.get('target_id')}"
                )
        if observation.association_status != AssociationStatus.ASSOCIATED:
            issues.append(
                f"OBSERVATION_NOT_ASSOCIATED:"
                f"{observation.observation_id}:{observation.association_status}"
            )
        if observation.scene_id != report.scene_id:
            issues.append(
                f"OBSERVATION_SCENE_ID_MISMATCH:"
                f"{observation.observation_id}:{observation.scene_id}"
            )
        if observation.source_scene_revision != report.scene_revision:
            issues.append(
                f"OBSERVATION_SOURCE_REVISION_MISMATCH:"
                f"{observation.observation_id}:"
                f"{observation.source_scene_revision}"
            )
        if observation.target_id != fusion.target_id:
            issues.append(
                f"OBSERVATION_TARGET_MISMATCH:"
                f"{observation.observation_id}:{observation.target_id}"
            )
        if observation.candidate_id != report_candidate_id:
            issues.append(
                f"OBSERVATION_CANDIDATE_MISMATCH:"
                f"{observation.observation_id}:{observation.candidate_id}"
            )
        failed_checks = sorted(
            key
            for key, value in observation.association_checks.items()
            if value is False
        )
        if failed_checks:
            issues.append(
                "OBSERVATION_ASSOCIATION_CHECK_FAILED:"
                + ",".join(failed_checks)
            )
        if observation.ego_actor_id is None:
            issues.append(
                f"OBSERVATION_EGO_MISSING:{observation.observation_id}"
            )
        if observation.source_ego_actor_id is None:
            issues.append(
                f"OBSERVATION_SOURCE_EGO_MISSING:"
                f"{observation.observation_id}"
            )
        if observation.source_frame is None:
            issues.append(
                f"OBSERVATION_SOURCE_FRAME_MISSING:"
                f"{observation.observation_id}"
            )
        if not observation.captured_frames:
            issues.append(
                f"OBSERVATION_FRAMES_MISSING:"
                f"{observation.observation_id}"
            )
        if observation.source_frame is not None:
            after = [
                int(captured.get("sim_frame", 0))
                for captured in observation.captured_frames
                if isinstance(captured, Mapping)
            ]
            if after and max(after) <= observation.source_frame:
                issues.append(
                    f"OBSERVATION_STALE:{observation.observation_id}"
                )

    if not observation_gap_ids:
        issues.append("OBSERVATION_GAP_IDS_MISSING")
    elif observation_gap_ids != fusion_gaps:
        issues.append(
            "FUSION_OBSERVATION_GAP_MISMATCH:"
            f"{sorted(observation_gap_ids)}!={sorted(fusion_gaps)}"
        )
    if not observation_request_ids <= set(fusion.input_request_ids):
        issues.append("FUSION_OBSERVATION_REQUEST_MISMATCH")

    # -- scene revision compatibility ----------------------------------
    revision_reasons: list[str] = []
    relevant_requests = [
        request_map[item]
        for item in sorted(set(fusion.input_request_ids))
        if item in request_map
    ]
    require_match = _requests_require_revision_match(relevant_requests)
    observed_revisions = {
        observation.scene_revision for observation in observations
    }
    if require_match:
        for observation in observations:
            if observation.scene_revision != report.scene_revision:
                revision_reasons.append(
                    "SCENE_REVISION_MISMATCH:"
                    f"{observation.observation_id}:"
                    f"{observation.scene_revision}!={report.scene_revision}"
                )
        allowed_revisions = {report.scene_revision}
    else:
        allowed_revisions = {report.scene_revision, *observed_revisions}
        for observed_revision in sorted(observed_revisions):
            proof = _find_revision_proof_for_fusion(
                revision_proofs,
                scene_id=report.scene_id,
                source_revision=report.scene_revision,
                observed_revision=observed_revision,
                fusion=fusion,
            )
            if proof is None:
                revision_reasons.append(
                    "SCENE_REVISION_PROOF_MISSING:"
                    f"{report.scene_revision}->{observed_revision}"
                )
    extra_revisions = sorted(
        set(fusion.scene_revisions) - allowed_revisions
    )
    if extra_revisions:
        revision_reasons.append(
            "FUSION_CROSS_REVISION:" + ",".join(extra_revisions)
        )
    scene_revision_compatible = not revision_reasons

    # -- affected scope -------------------------------------------------
    affected_nodes: set[str] = set()
    for gap_id in sorted(fusion_gaps):
        gap = gap_map.get(gap_id)
        if gap is None:
            continue
        affected_nodes.update(gap.affected_node_ids)
    request_ids_for_scope = set(fusion.input_request_ids)
    request_ids_for_scope.update(observation_request_ids)
    for request_id in sorted(request_ids_for_scope):
        request = request_map.get(request_id)
        if request is None:
            continue
        affected_nodes.update(request.blocking_nodes)
    unknown_nodes = sorted(affected_nodes - set(graph.node_ids))
    if unknown_nodes:
        issues.append(
            "AFFECTED_NODE_NOT_IN_GRAPH:" + ",".join(unknown_nodes)
        )
    affected_nodes -= set(unknown_nodes)
    if not affected_nodes:
        issues.append("AFFECTED_NODES_UNDETERMINED")
    affected_node_ids = tuple(sorted(affected_nodes))
    affected_edge_ids, edge_records = _affected_edges(
        graph, affected_node_ids
    )

    # -- source provenance ---------------------------------------------
    source_sha256: dict[str, str] = {}
    inputs = fusion.provenance.get("inputs") or {}
    if isinstance(inputs, Mapping) and isinstance(
        inputs.get("files_sha256"), Mapping
    ):
        source_sha256.update(
            {
                str(path): str(value)
                for path, value in inputs["files_sha256"].items()
            }
        )
    if not fusion.provenance.get("boundary_frame_sha256") and (
        fusion.boundary is not None and fusion.boundary.requested
    ):
        issues.append("FUSION_BOUNDARY_FRAME_PROVENANCE_MISSING")
    if not fusion.provenance.get("occupancy_evidence_sha256") and (
        fusion.occupancy is not None and fusion.occupancy.requested
    ):
        issues.append("FUSION_OCCUPANCY_EVIDENCE_PROVENANCE_MISSING")
    issues.extend(
        _frame_file_issues(
            observations=observations,
            source_sha256=source_sha256,
            verify_files=verify_files,
            repo_root=repo_root,
        )
    )

    graph_fingerprint_reproduced = (
        graph.fingerprint() == report.graph_fingerprint
    )
    if not graph_fingerprint_reproduced:
        warnings.append(
            "GRAPH_FINGERPRINT_NOT_REPRODUCIBLE_FROM_SERIALISED_GRAPH"
        )

    return EvidenceAssociation(
        graph_id=graph.graph_id,
        graph_fingerprint=graph.fingerprint(),
        graph_scene_id=graph.scene_id,
        graph_candidate_id=graph_candidate_id,
        graph_candidate_contract_id=graph_contract_id,
        report_graph_id=report.graph_id,
        report_graph_fingerprint=report.graph_fingerprint,
        report_scene_id=report.scene_id,
        report_scene_revision=report.scene_revision,
        report_candidate_id=report_candidate_id,
        report_contract_id=report_contract_id,
        fusion_id=fusion.fusion_id,
        fusion_status=fusion.status,
        fusion_target_id=fusion.target_id,
        fusion_scene_revisions=tuple(fusion.scene_revisions),
        gap_ids=tuple(sorted(fusion_gaps)),
        request_ids=tuple(sorted(fusion.input_request_ids)),
        observation_ids=tuple(sorted(observation_ids)),
        observations=tuple(
            {
                "observation_id": observation.observation_id,
                "request_id": observation.request_id,
                "gap_ids": list(observation.gap_ids),
                "target_id": observation.target_id,
                "candidate_id": observation.candidate_id,
                "scene_id": observation.scene_id,
                "scene_revision": observation.scene_revision,
                "source_scene_revision": observation.source_scene_revision,
                "status": observation.status,
                "association_status": observation.association_status,
                "source_frame": observation.source_frame,
                "ego_actor_id": observation.ego_actor_id,
                "source_ego_actor_id": observation.source_ego_actor_id,
                "captured_frame_count": len(observation.captured_frames),
            }
            for observation in observations
        ),
        sensor_frames=_sensor_frames(observations),
        source_sha256=source_sha256,
        affected_node_ids=affected_node_ids,
        affected_edge_ids=affected_edge_ids,
        edge_records=edge_records,
        scene_revision_compatible=scene_revision_compatible,
        scene_revision_reasons=tuple(revision_reasons),
        graph_fingerprint_reproduced=graph_fingerprint_reproduced,
        chain_valid=not issues,
        issues=tuple(issues),
        warnings=tuple(warnings),
    )


# --------------------------------------------------------------------------- #
# Normalisation
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class NormalizedFusionEvidence:
    fusion_id: str
    target_id: str
    applied: bool
    requirements: tuple[EvidenceRequirement, ...]
    boundary: Mapping[str, Any]
    occupancy: Mapping[str, Any]
    conflicts: tuple[Mapping[str, Any], ...]
    fallback: Mapping[str, Any]
    geometry: Mapping[str, Any]
    scene_revision: Mapping[str, Any]
    unresolved: tuple[str, ...]
    reasons: tuple[str, ...]

    def to_metadata(self) -> dict:
        return {
            "fusion_id": self.fusion_id,
            "target_id": self.target_id,
            "applied": self.applied,
            "requirements": [
                item.to_metadata() for item in self.requirements
            ],
            "boundary": dict(self.boundary),
            "occupancy": dict(self.occupancy),
            "conflicts": [dict(item) for item in self.conflicts],
            "fallback": dict(self.fallback),
            "geometry": dict(self.geometry),
            "scene_revision": dict(self.scene_revision),
            "unresolved": list(self.unresolved),
            "reasons": list(self.reasons),
        }

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "NormalizedFusionEvidence":
        return cls(
            fusion_id=str(payload.get("fusion_id", "")),
            target_id=str(payload.get("target_id", "")),
            applied=bool(payload.get("applied", False)),
            requirements=tuple(
                EvidenceRequirement.from_metadata(item)
                for item in payload.get("requirements", ())
                if isinstance(item, Mapping)
            ),
            boundary=dict(payload.get("boundary") or {}),
            occupancy=dict(payload.get("occupancy") or {}),
            conflicts=tuple(
                dict(item)
                for item in payload.get("conflicts", ())
                if isinstance(item, Mapping)
            ),
            fallback=dict(payload.get("fallback") or {}),
            geometry=dict(payload.get("geometry") or {}),
            scene_revision=dict(payload.get("scene_revision") or {}),
            unresolved=tuple(
                str(item) for item in payload.get("unresolved", ())
            ),
            reasons=tuple(str(item) for item in payload.get("reasons", ())),
        )


def _gap_node_ids(
    gap: EvidenceGap,
    request_map: Mapping[str, ReobservationRequest],
) -> tuple[str, ...]:
    nodes = set(gap.affected_node_ids)
    for request in request_map.values():
        if gap.gap_id in request.gap_ids:
            nodes.update(request.blocking_nodes)
    return tuple(sorted(nodes))


def _gap_request_ids(
    gap: EvidenceGap,
    request_map: Mapping[str, ReobservationRequest],
) -> tuple[str, ...]:
    return tuple(
        sorted(
            request.request_id
            for request in request_map.values()
            if gap.gap_id in request.gap_ids
        )
    )


def _boundary_region_matches(
    gap: EvidenceGap, fusion: FusionResult
) -> bool:
    if fusion.boundary is None:
        return False
    expected = tuple(
        _rounded_point(item) for item in fusion.boundary.polygon
    )
    for region in gap.affected_regions:
        polygon = region.get("polygon_m")
        if not isinstance(polygon, (list, tuple)) or len(polygon) != len(expected):
            continue
        try:
            actual = tuple(_rounded_point(item) for item in polygon)
        except (TypeError, ValueError, IndexError):
            continue
        if actual == expected:
            return True
    return False


def _boundary_assessment(
    gap: EvidenceGap,
    fusion: FusionResult,
    requests: Sequence[ReobservationRequest],
) -> tuple[str, tuple[str, ...], dict]:
    boundary = fusion.boundary
    summary: dict[str, Any] = {
        "status": None if boundary is None else boundary.status,
        "edge_count": 0 if boundary is None else len(boundary.edges),
        "verified_edge_indices": [],
        "partial_edge_indices": [],
        "unverified_edge_indices": [],
        "conflict_edge_indices": [],
        "region_matched": False,
    }
    if fusion.status == FusionStatus.FAILED:
        return (
            EvidenceRequirementStatus.UNRESOLVED,
            ("BOUNDARY_FUSION_FAILED",),
            summary,
        )
    if boundary is None:
        return (
            EvidenceRequirementStatus.UNRESOLVED,
            ("NO_BOUNDARY_FUSION",),
            summary,
        )
    summary["verified_edge_indices"] = list(boundary.verified_edge_indices)
    summary["partial_edge_indices"] = list(boundary.partial_edge_indices)
    summary["unverified_edge_indices"] = list(boundary.unverified_edge_indices)
    summary["conflict_edge_indices"] = list(boundary.conflict_edge_indices)
    summary["region_matched"] = _boundary_region_matches(gap, fusion)
    if boundary.status == BoundaryStatus.CONFLICT or boundary.conflict_edge_indices:
        return (
            EvidenceRequirementStatus.CONFLICT,
            ("BOUNDARY_EVIDENCE_CONFLICT",),
            summary,
        )
    if not summary["region_matched"]:
        return (
            EvidenceRequirementStatus.UNRESOLVED,
            ("BOUNDARY_REGION_NOT_ASSOCIATED",),
            summary,
        )
    total = len(boundary.edges)
    verified = [
        edge
        for edge in boundary.edges
        if edge.status == BoundaryEdgeStatus.VERIFIED
        and bool(edge.new_verified_frame_ids)
        and edge.occlusion_verified
    ]
    summary["verified_with_new_frame"] = len(verified)
    count_reason = (
        "BOUNDARY_NOT_FULLY_VERIFIED:"
        f"{len(verified)}/{total}:status={boundary.status}"
    )
    must_not_promote_estimated = any(
        bool(
            _request_criteria(request).get(
                "must_not_promote_estimated_geometry", False
            )
        )
        for request in requests
    )
    if must_not_promote_estimated and not boundary.source_verified_boundary:
        return (
            EvidenceRequirementStatus.UNRESOLVED,
            (
                "ESTIMATED_BOUNDARY_NOT_PROMOTED:"
                f"source_verified_boundary="
                f"{boundary.source_verified_boundary}",
                count_reason,
            ),
            summary,
        )
    if (
        total > 0
        and len(verified) == total
        and boundary.status == BoundaryStatus.VERIFIED
        and boundary.source_verified_boundary
    ):
        return EvidenceRequirementStatus.SATISFIED, (), summary
    return (
        EvidenceRequirementStatus.UNRESOLVED,
        (count_reason,),
        summary,
    )


def _occupancy_geometry(
    fusion: FusionResult,
    occupancy_frames: Sequence[OccupancyFrame],
) -> dict:
    observations: list[Mapping[str, Any]] = []
    if fusion.occupancy is not None:
        observations.extend(fusion.occupancy.observations)
    frames = [
        {
            "label": frame.label,
            "origin_xy": tuple(frame.origin_xy),
            "step_m": frame.step_m,
            "nx": frame.nx,
            "ny": frame.ny,
            "coordinate_frame": frame.provenance.get("coordinate_frame"),
        }
        for frame in occupancy_frames
    ]
    reasons: list[str] = []
    geometry: dict[str, Any] = {
        "fusion_observations": observations,
        "raw_frames": frames,
        "consistent": True,
        "reasons": reasons,
    }
    values: list[dict] = []
    for item in observations:
        origin = item.get("origin_xy_m")
        values.append(
            {
                "origin_xy": (
                    None
                    if not isinstance(origin, (list, tuple))
                    else (float(origin[0]), float(origin[1]))
                ),
                "step_m": item.get("step_m"),
                "nx": item.get("nx"),
                "ny": item.get("ny"),
                "coordinate_frame": (
                    item.get("provenance") or {}
                ).get("coordinate_frame"),
            }
        )
    for item in frames:
        values.append(item)
    if fusion.occupancy is not None and observations and not frames:
        # A persisted fusion must at least carry a non-blank coordinate frame.
        for item in values:
            if not item.get("coordinate_frame"):
                reasons.append("OCCUPANCY_COORDINATE_FRAME_MISSING")
    if values:
        first = values[0]
        for item in values[1:]:
            if (
                first.get("origin_xy") is None
                or item.get("origin_xy") is None
                or abs(first["origin_xy"][0] - item["origin_xy"][0]) > _EPS
                or abs(first["origin_xy"][1] - item["origin_xy"][1]) > _EPS
            ):
                reasons.append("OCCUPANCY_ORIGIN_MISMATCH")
            if (
                first.get("step_m") is None
                or item.get("step_m") is None
                or abs(float(first["step_m"]) - float(item["step_m"])) > _EPS
            ):
                reasons.append("OCCUPANCY_STEP_MISMATCH")
            if first.get("nx") != item.get("nx"):
                reasons.append("OCCUPANCY_NX_MISMATCH")
            if first.get("ny") != item.get("ny"):
                reasons.append("OCCUPANCY_NY_MISMATCH")
            if (
                item.get("coordinate_frame")
                and first.get("coordinate_frame")
                and item["coordinate_frame"] != first["coordinate_frame"]
            ):
                reasons.append("OCCUPANCY_COORDINATE_FRAME_MISMATCH")
    geometry["reasons"] = list(dict.fromkeys(reasons))
    geometry["consistent"] = not geometry["reasons"]
    return geometry


def _fallback_provenance(
    fusion: FusionResult,
    occupancy_frames: Sequence[OccupancyFrame],
) -> dict:
    records: list[dict[str, Any]] = []
    total = 0
    trusted = True
    if fusion.occupancy is not None and fusion.occupancy.requested:
        if not occupancy_frames:
            return {
                "attested": False,
                "fallback_cell_count": None,
                "trusted": False,
                "frames": [],
                "reasons": ["GRID_FALLBACK_PROVENANCE_MISSING"],
            }
    for frame in occupancy_frames:
        fallback_cells = [
            cell
            for cell in frame.cells.values()
            if "GRID_FALLBACK" in str(cell.capture_status)
        ]
        declared_trusted = frame.provenance.get("grid_fallback_trusted")
        # No production mechanism currently proves a fallback cell is trusted.
        # Preserve the declared state for audit but fail closed: a fallback
        # cell is never promoted to a trusted CLEAR by this adapter.
        if fallback_cells:
            total += len(fallback_cells)
            trusted = False
        records.append(
            {
                "label": frame.label,
                "observation_id": frame.observation_id,
                "source_run_id": frame.source_run_id,
                "scene_revision": frame.scene_revision,
                "fallback_source": frame.provenance.get(
                    "grid_fallback_source"
                ),
                "fallback_reason": frame.provenance.get(
                    "grid_fallback_reason"
                ),
                "declared_trusted": declared_trusted,
                "trust_state": "UNTRUSTED" if fallback_cells else "NO_FALLBACK",
                "allowed_into_validator": not fallback_cells,
                "fallback_cell_count": len(fallback_cells),
                "fallback_cells": [
                    {
                        "evidence_id": cell.evidence_id,
                        "frame_id": cell.frame_id,
                        "status": cell.status,
                        "capture_status": cell.capture_status,
                        "cause": cell.cause,
                    }
                    for cell in fallback_cells
                ],
                "sensor_provenance": dict(frame.provenance),
            }
        )
    return {
        "attested": True,
        "fallback_cell_count": total,
        "trusted": trusted,
        "frames": records,
        "reasons": (
            []
            if trusted
            else ["GRID_FALLBACK_UNTRUSTED"]
        ),
    }


def _local_requirement_status(
    *,
    gap: EvidenceGap,
    fusion: FusionResult,
    geometry: Mapping[str, Any],
    fallback: Mapping[str, Any],
    revision_ok: bool,
) -> tuple[str, tuple[str, ...], dict]:
    occupancy = fusion.occupancy
    summary: dict[str, Any] = {
        "status": None if occupancy is None else occupancy.status,
        "request_bbox_xy": (
            None if occupancy is None else occupancy.request_bbox_xy
        ),
        "inside_request_cells": (
            0 if occupancy is None else occupancy.inside_request_cells
        ),
        "inside_status_counts": (
            {} if occupancy is None else dict(occupancy.inside_status_counts)
        ),
        "gap_cell_count": 0,
        "gap_cells_covered": 0,
        "gap_cells_clear": 0,
        "gap_cells_occupied": 0,
        "gap_cells_unknown": 0,
    }
    if occupancy is None:
        return (
            EvidenceRequirementStatus.UNRESOLVED,
            ("NO_OCCUPANCY_FUSION",),
            summary,
        )
    # Record the real spatial result before any compatibility decision. A
    # rejected evidence set must still show exactly which cells were clear.
    gap_cell_ids: set[str] = set()
    for region in gap.affected_regions:
        for key in ("clearance_unknown_cell_ids", "cell_ids"):
            for item in region.get(key, ()) or ():
                gap_cell_ids.add(str(item))
    cells_by_id = {
        f"x{cell.ix}_y{cell.iy}": cell
        for cell in occupancy.cells
        if cell.inside_request_region
    }
    summary["gap_cell_count"] = len(gap_cell_ids)
    covered = gap_cell_ids & set(cells_by_id)
    statuses = {
        cell_id: cells_by_id[cell_id].status for cell_id in covered
    }
    summary["gap_cells_covered"] = len(covered)
    summary["gap_cells_clear"] = sum(
        1 for value in statuses.values() if value == OccupancyCellStatus.CLEAR
    )
    summary["gap_cells_occupied"] = sum(
        1
        for value in statuses.values()
        if value == OccupancyCellStatus.OCCUPIED
    )
    summary["gap_cells_unknown"] = sum(
        1
        for value in statuses.values()
        if value == OccupancyCellStatus.UNKNOWN
    )
    summary["gap_cells_non_clear"] = sum(
        1
        for value in statuses.values()
        if value != OccupancyCellStatus.CLEAR
    )
    summary["gap_cells_occupied_ids"] = sorted(
        cell_id
        for cell_id, value in statuses.items()
        if value == OccupancyCellStatus.OCCUPIED
    )
    summary["gap_cells_unknown_ids"] = sorted(
        cell_id
        for cell_id, value in statuses.items()
        if value == OccupancyCellStatus.UNKNOWN
    )
    summary["gap_cells_conflict_ids"] = sorted(
        cell_id
        for cell_id, value in statuses.items()
        if value == OccupancyCellStatus.CONFLICT
    )
    summary["gap_cells_missing"] = len(gap_cell_ids - set(cells_by_id))
    if not revision_ok:
        return (
            EvidenceRequirementStatus.UNRESOLVED,
            ("SCENE_REVISION_INCOMPATIBLE",),
            summary,
        )
    if not geometry.get("consistent", False):
        return (
            EvidenceRequirementStatus.UNRESOLVED,
            tuple(geometry.get("reasons") or ("OCCUPANCY_GEOMETRY_INCOMPATIBLE",)),
            summary,
        )
    if not fallback.get("attested", False):
        return (
            EvidenceRequirementStatus.UNTRUSTED_CLEAR,
            tuple(fallback.get("reasons") or ("GRID_FALLBACK_PROVENANCE_MISSING",)),
            summary,
        )
    if not fallback.get("trusted", False):
        return (
            EvidenceRequirementStatus.UNTRUSTED_CLEAR,
            tuple(fallback.get("reasons") or ("GRID_FALLBACK_UNTRUSTED",)),
            summary,
        )
    if occupancy.status == FusionStatus.CONFLICT:
        return (
            EvidenceRequirementStatus.CONFLICT,
            ("OCCUPANCY_FUSION_CONFLICT",),
            summary,
        )
    if occupancy.status == FusionStatus.INSUFFICIENT_EVIDENCE:
        return (
            EvidenceRequirementStatus.UNRESOLVED,
            ("OCCUPANCY_INSUFFICIENT_EVIDENCE",),
            summary,
        )
    if not occupancy.new_observation_present:
        return (
            EvidenceRequirementStatus.UNRESOLVED,
            ("NO_NEW_ASSOCIATED_OCCUPANCY_OBSERVATION",),
            summary,
        )
    if gap_cell_ids:
        if covered != gap_cell_ids:
            return (
                EvidenceRequirementStatus.UNRESOLVED,
                ("LOCAL_REGION_NOT_COVERED:"
                 f"{len(covered)}/{len(gap_cell_ids)}",),
                summary,
            )
        if summary["gap_cells_occupied"]:
            return (
                EvidenceRequirementStatus.UNRESOLVED,
                ("OCCUPIED_CELLS_PRESENT",),
                summary,
            )
        if any(
            value == OccupancyCellStatus.CONFLICT
            for value in statuses.values()
        ):
            return (
                EvidenceRequirementStatus.CONFLICT,
                ("OCCUPANCY_CELL_CONFLICT",),
                summary,
            )
        if summary["gap_cells_unknown"]:
            return (
                EvidenceRequirementStatus.UNRESOLVED,
                ("UNKNOWN_CELLS_PRESENT",),
                summary,
            )
        if summary["gap_cells_non_clear"]:
            return (
                EvidenceRequirementStatus.UNRESOLVED,
                ("NON_CLEAR_CELLS_PRESENT",),
                summary,
            )
    else:
        gap_bboxes = [
            region.get("bbox_xy_m")
            for region in gap.affected_regions
            if region.get("bbox_xy_m") is not None
        ]
        if not any(
            _bbox_equal(occupancy.request_bbox_xy, bbox)
            for bbox in gap_bboxes
        ):
            return (
                EvidenceRequirementStatus.UNRESOLVED,
                ("REQUEST_REGION_NOT_ASSOCIATED_WITH_GAP",),
                summary,
            )
    if set(occupancy.inside_status_counts) - {
        OccupancyCellStatus.CLEAR,
        OccupancyCellStatus.OUTSIDE,
        OccupancyCellStatus.EGO_SELF,
    }:
        return (
            EvidenceRequirementStatus.UNRESOLVED,
            ("REQUEST_REGION_NOT_FULLY_CLEAR",),
            summary,
        )
    return EvidenceRequirementStatus.SATISFIED, (), summary


def _global_requirement_status(
    *,
    fusion: FusionResult,
    geometry: Mapping[str, Any],
    fallback: Mapping[str, Any],
    revision_ok: bool,
) -> tuple[str, tuple[str, ...], dict]:
    occupancy = fusion.occupancy
    summary: dict[str, Any] = {
        "status": None if occupancy is None else occupancy.status,
        "unknown_preserved": (
            None if occupancy is None else occupancy.unknown_preserved
        ),
        "status_counts": (
            {} if occupancy is None else dict(occupancy.status_counts)
        ),
    }
    if occupancy is None:
        return (
            EvidenceRequirementStatus.UNRESOLVED,
            ("NO_OCCUPANCY_FUSION",),
            summary,
        )
    if not revision_ok:
        return (
            EvidenceRequirementStatus.UNRESOLVED,
            ("SCENE_REVISION_INCOMPATIBLE",),
            summary,
        )
    if not geometry.get("consistent", False):
        return (
            EvidenceRequirementStatus.UNRESOLVED,
            tuple(geometry.get("reasons") or ("OCCUPANCY_GEOMETRY_INCOMPATIBLE",)),
            summary,
        )
    if not fallback.get("attested", False):
        return (
            EvidenceRequirementStatus.UNTRUSTED_CLEAR,
            tuple(fallback.get("reasons") or ("GRID_FALLBACK_PROVENANCE_MISSING",)),
            summary,
        )
    if not fallback.get("trusted", False):
        return (
            EvidenceRequirementStatus.UNTRUSTED_CLEAR,
            tuple(fallback.get("reasons") or ("GRID_FALLBACK_UNTRUSTED",)),
            summary,
        )
    if occupancy.status == FusionStatus.CONFLICT:
        return (
            EvidenceRequirementStatus.CONFLICT,
            ("OCCUPANCY_FUSION_CONFLICT",),
            summary,
        )
    if occupancy.status == FusionStatus.INSUFFICIENT_EVIDENCE:
        return (
            EvidenceRequirementStatus.UNRESOLVED,
            ("OCCUPANCY_INSUFFICIENT_EVIDENCE",),
            summary,
        )
    if not occupancy.new_observation_present:
        return (
            EvidenceRequirementStatus.UNRESOLVED,
            ("NO_NEW_ASSOCIATED_OCCUPANCY_OBSERVATION",),
            summary,
        )
    if occupancy.unknown_preserved or occupancy.status_counts.get(
        OccupancyCellStatus.UNKNOWN, 0
    ):
        return (
            EvidenceRequirementStatus.UNRESOLVED,
            (
                "GLOBAL_UNKNOWN_PRESERVED:"
                f"{occupancy.unknown_preserved}",
            ),
            summary,
        )
    return EvidenceRequirementStatus.SATISFIED, (), summary


def _is_local_occupancy_requirement(code: str) -> bool:
    upper = code.upper()
    return "CLEAR_FOR_CANDIDATE_ROUTE" in upper or "CLEARANCE_FOR_CANDIDATE_ROUTE" in upper


def _merge_requirements(
    requirements: Sequence[EvidenceRequirement],
) -> tuple[EvidenceRequirement, ...]:
    grouped: dict[str, list[EvidenceRequirement]] = {}
    order: list[str] = []
    for requirement in requirements:
        if requirement.requirement_id not in grouped:
            grouped[requirement.requirement_id] = []
            order.append(requirement.requirement_id)
        grouped[requirement.requirement_id].append(requirement)
    merged: list[EvidenceRequirement] = []
    for requirement_id in order:
        items = grouped[requirement_id]
        first = items[0]
        merged.append(
            EvidenceRequirement(
                requirement_id=requirement_id,
                status=merge_requirement_status(
                    [item.status for item in items]
                ),
                node_ids=tuple(
                    sorted({node for item in items for node in item.node_ids})
                ),
                requirement_type=first.requirement_type,
                gap_ids=tuple(
                    sorted({gap for item in items for gap in item.gap_ids})
                ),
                request_ids=tuple(
                    sorted(
                        {
                            request
                            for item in items
                            for request in item.request_ids
                        }
                    )
                ),
                required_evidence=tuple(
                    dict.fromkeys(
                        evidence
                        for item in items
                        for evidence in item.required_evidence
                    )
                ),
                reasons=tuple(
                    dict.fromkeys(
                        reason for item in items for reason in item.reasons
                    )
                ),
                region=(
                    first.region
                    if len(items) == 1
                    else {
                        "merged_requirement_ids": [requirement_id],
                        "sources": [item.region for item in items],
                    }
                ),
                supporting_evidence_ids=tuple(
                    sorted(
                        {
                            evidence
                            for item in items
                            for evidence in item.supporting_evidence_ids
                        }
                    )
                ),
                provenance=(
                    first.provenance
                    if len(items) == 1
                    else {"sources": [dict(item.provenance) for item in items]}
                ),
            )
        )
    return tuple(merged)


def normalize_fusion_evidence(
    *,
    graph: SkillGraph,
    report: EvidenceGapReport,
    fusion: FusionResult,
    observations: Sequence[ObservationResult],
    association: EvidenceAssociation,
    requests: Optional[Sequence[ReobservationRequest]] = None,
    occupancy_frames: Sequence[OccupancyFrame] = (),
) -> NormalizedFusionEvidence:
    """Turn a fusion result into scoped evidence requirements.

    Association or compatibility failures yield a single blocking requirement;
    the caller must not apply evidence in that case.
    """

    if not isinstance(association, EvidenceAssociation):
        raise TypeError("association must be an EvidenceAssociation")
    request_map, _ = _request_map(report, requests)
    conflicts = tuple(item.to_metadata() for item in fusion.conflicts)
    geometry = _occupancy_geometry(fusion, occupancy_frames)
    fallback = _fallback_provenance(fusion, occupancy_frames)
    scene_revision = {
        "report_scene_id": report.scene_id,
        "report_scene_revision": report.scene_revision,
        "fusion_scene_revisions": list(fusion.scene_revisions),
        "observation_revisions": sorted(
            {observation.scene_revision for observation in observations}
        ),
        "compatible": association.scene_revision_compatible,
        "reasons": list(association.scene_revision_reasons),
    }
    reasons: list[str] = []
    if not association.chain_valid:
        requirement = EvidenceRequirement(
            requirement_id="ASSOCIATION_REJECTED",
            status=EvidenceRequirementStatus.UNRESOLVED,
            requirement_type=EvidenceRequirementType.OTHER,
            gap_ids=association.gap_ids,
            request_ids=association.request_ids,
            reasons=association.issues,
            provenance={"fusion_id": fusion.fusion_id},
        )
        return NormalizedFusionEvidence(
            fusion_id=fusion.fusion_id,
            target_id=fusion.target_id,
            applied=False,
            requirements=(requirement,),
            boundary={},
            occupancy={},
            conflicts=conflicts,
            fallback=fallback,
            geometry=geometry,
            scene_revision=scene_revision,
            unresolved=association.issues,
            reasons=association.issues,
        )
    if fusion.status == FusionStatus.FAILED:
        requirement = EvidenceRequirement(
            requirement_id="FUSION_INPUT_ERRORS",
            status=EvidenceRequirementStatus.UNRESOLVED,
            gap_ids=association.gap_ids,
            request_ids=association.request_ids,
            reasons=fusion.input_errors,
            provenance={"fusion_id": fusion.fusion_id},
        )
        return NormalizedFusionEvidence(
            fusion_id=fusion.fusion_id,
            target_id=fusion.target_id,
            applied=False,
            requirements=(requirement,),
            boundary={},
            occupancy={},
            conflicts=conflicts,
            fallback=fallback,
            geometry=geometry,
            scene_revision=scene_revision,
            unresolved=fusion.input_errors,
            reasons=fusion.input_errors,
        )

    revision_ok = association.scene_revision_compatible
    requirements: list[EvidenceRequirement] = []
    boundary_summary: dict[str, Any] = {}
    occupancy_summary: dict[str, Any] = {}
    for gap_id in association.gap_ids:
        gap = next(
            (
                item
                for item in _report_gaps(report)
                if item.gap_id == gap_id
            ),
            None,
        )
        if gap is None:
            requirements.append(
                EvidenceRequirement(
                    requirement_id=f"GAP_ASSOCIATION:{gap_id}",
                    status=EvidenceRequirementStatus.UNRESOLVED,
                    reasons=("GAP_NOT_IN_REPORT",),
                    provenance={"fusion_id": fusion.fusion_id},
                )
            )
            continue
        node_ids = _gap_node_ids(gap, request_map)
        request_ids = _gap_request_ids(gap, request_map)
        linked_requests = [
            request_map[item]
            for item in request_ids
            if item in request_map
        ]
        common = {
            "node_ids": node_ids,
            "gap_ids": (gap.gap_id,),
            "request_ids": request_ids,
            "provenance": {
                "fusion_id": fusion.fusion_id,
                "gap_type": gap.gap_type,
                "reason_codes": list(gap.reason_codes),
                "scene_revision_compatible": revision_ok,
            },
        }
        if gap.gap_type == GapType.TARGET_BOUNDARY_UNVERIFIED:
            status, reasons_for, summary = _boundary_assessment(
                gap, fusion, linked_requests
            )
            boundary_summary = summary
            requirement_id = (
                gap.required_evidence[0]
                if gap.required_evidence
                else "VERIFIED_TARGET_BOUNDARY"
            )
            if not revision_ok:
                status = EvidenceRequirementStatus.UNRESOLVED
                reasons_for = reasons_for + (
                    "SCENE_REVISION_INCOMPATIBLE",
                )
            requirements.append(
                EvidenceRequirement(
                    requirement_id=requirement_id,
                    status=status,
                    requirement_type=EvidenceRequirementType.BOUNDARY,
                    required_evidence=gap.required_evidence,
                    reasons=reasons_for,
                    region={
                        "target_id": list(gap.affected_target_ids),
                        "boundary": summary,
                    },
                    supporting_evidence_ids=_boundary_evidence_ids(fusion),
                    **common,
                )
            )
        elif gap.gap_type == GapType.OCCUPANCY_UNKNOWN:
            local_status, local_reasons, local_summary = (
                _local_requirement_status(
                    gap=gap,
                    fusion=fusion,
                    geometry=geometry,
                    fallback=fallback,
                    revision_ok=revision_ok,
                )
            )
            global_status, global_reasons, global_summary = (
                _global_requirement_status(
                    fusion=fusion,
                    geometry=geometry,
                    fallback=fallback,
                    revision_ok=revision_ok,
                )
            )
            occupancy_summary = {
                "local": local_summary,
                "global": global_summary,
            }
            codes = gap.required_evidence or ("OCCUPANCY_UNKNOWN",)
            for code in codes:
                if _is_local_occupancy_requirement(code):
                    status = local_status
                    reasons_for = local_reasons
                    summary = local_summary
                    requirement_type = EvidenceRequirementType.ROUTE_CLEARANCE
                else:
                    status = global_status
                    reasons_for = global_reasons
                    summary = global_summary
                    requirement_type = EvidenceRequirementType.OCCUPANCY
                requirements.append(
                    EvidenceRequirement(
                        requirement_id=code,
                        status=status,
                        requirement_type=requirement_type,
                        required_evidence=(code,),
                        reasons=reasons_for,
                        region={
                            "target_id": list(gap.affected_target_ids),
                            "occupancy": summary,
                        },
                        supporting_evidence_ids=_occupancy_evidence_ids(
                            fusion
                        ),
                        **common,
                    )
                )
        elif gap.gap_type == GapType.EVIDENCE_CONFLICT:
            requirements.append(
                EvidenceRequirement(
                    requirement_id=(
                        gap.required_evidence[0]
                        if gap.required_evidence
                        else f"EVIDENCE_CONFLICT:{gap.gap_id}"
                    ),
                    status=EvidenceRequirementStatus.CONFLICT,
                    requirement_type=EvidenceRequirementType.EVIDENCE_CONFLICT,
                    required_evidence=gap.required_evidence,
                    reasons=gap.reason_codes or ("EVIDENCE_CONFLICT",),
                    region={
                        "regions": [
                            dict(item) for item in gap.affected_regions
                        ]
                    },
                    **common,
                )
            )
        else:
            requirements.append(
                EvidenceRequirement(
                    requirement_id=(
                        gap.required_evidence[0]
                        if gap.required_evidence
                        else f"UNRESOLVED_GAP:{gap.gap_id}"
                    ),
                    status=EvidenceRequirementStatus.UNRESOLVED,
                    requirement_type=EvidenceRequirementType.OTHER,
                    required_evidence=gap.required_evidence,
                    reasons=(
                        "FUSION_NOT_APPLICABLE_TO_GAP_TYPE:"
                        f"{gap.gap_type}",
                    ),
                    **common,
                )
            )

    # Preserve every fusion conflict as a blocking requirement. The 02C
    # "overall CONFLICT" may never disappear because one region became clear.
    for conflict in fusion.conflicts:
        gap_id = str((conflict.region or {}).get("gap_id", ""))
        gap = next(
            (item for item in _report_gaps(report) if item.gap_id == gap_id),
            None,
        )
        requirements.append(
            EvidenceRequirement(
                requirement_id=f"FUSION_CONFLICT:{conflict.conflict_id}",
                status=EvidenceRequirementStatus.CONFLICT,
                requirement_type=EvidenceRequirementType.EVIDENCE_CONFLICT,
                node_ids=(
                    () if gap is None else _gap_node_ids(gap, request_map)
                ),
                gap_ids=((gap_id,) if gap_id else ()),
                request_ids=(
                    () if gap is None else _gap_request_ids(gap, request_map)
                ),
                reasons=(conflict.kind,),
                region={"conflict": conflict.to_metadata()},
                provenance={"fusion_id": fusion.fusion_id},
            )
        )
    if fusion.status == FusionStatus.CONFLICT:
        requirements.append(
            EvidenceRequirement(
                requirement_id=f"FUSION_OVERALL_CONFLICT:{fusion.fusion_id}",
                status=EvidenceRequirementStatus.CONFLICT,
                requirement_type=EvidenceRequirementType.EVIDENCE_CONFLICT,
                reasons=("FUSION_STATUS_CONFLICT",),
                provenance={"fusion_id": fusion.fusion_id},
            )
        )

    merged = _merge_requirements(requirements)
    unresolved = tuple(
        requirement.requirement_id
        for requirement in merged
        if requirement.status != EvidenceRequirementStatus.SATISFIED
    )
    reasons.extend(unresolved)
    applied = revision_ok
    return NormalizedFusionEvidence(
        fusion_id=fusion.fusion_id,
        target_id=fusion.target_id,
        applied=applied,
        requirements=merged,
        boundary=boundary_summary,
        occupancy=occupancy_summary,
        conflicts=conflicts,
        fallback=fallback,
        geometry=geometry,
        scene_revision=scene_revision,
        unresolved=unresolved,
        reasons=tuple(dict.fromkeys(reasons)),
    )


def _boundary_evidence_ids(fusion: FusionResult) -> tuple[str, ...]:
    if fusion.boundary is None:
        return ()
    values: list[str] = []
    for edge in fusion.boundary.edges:
        values.extend(edge.evidence_ids)
    return tuple(sorted(set(values)))


def _occupancy_evidence_ids(fusion: FusionResult) -> tuple[str, ...]:
    if fusion.occupancy is None:
        return ()
    values: list[str] = []
    for cell in fusion.occupancy.cells:
        values.extend(cell.evidence_ids)
    return tuple(sorted(set(values)))


# --------------------------------------------------------------------------- #
# Revalidation
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class NodeRevalidation:
    node_id: str
    status_before: Optional[str]
    status_after: Optional[str]
    requirement_ids: tuple[str, ...]
    reasons: tuple[str, ...]

    def to_metadata(self) -> dict:
        return {
            "node_id": self.node_id,
            "status_before": self.status_before,
            "status_after": self.status_after,
            "requirement_ids": list(self.requirement_ids),
            "reasons": list(self.reasons),
        }

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "NodeRevalidation":
        return cls(
            node_id=str(payload.get("node_id", "")),
            status_before=payload.get("status_before"),
            status_after=payload.get("status_after"),
            requirement_ids=tuple(
                str(item) for item in payload.get("requirement_ids", ())
            ),
            reasons=tuple(str(item) for item in payload.get("reasons", ())),
        )


@dataclass(frozen=True)
class EdgeRevalidation:
    edge_id: str
    source_node_id: str
    target_node_id: str
    kind: str
    ports: tuple[str, ...]
    status: str
    requirement_ids: tuple[str, ...]
    reasons: tuple[str, ...]

    def to_metadata(self) -> dict:
        return {
            "edge_id": self.edge_id,
            "source_node_id": self.source_node_id,
            "target_node_id": self.target_node_id,
            "kind": self.kind,
            "ports": list(self.ports),
            "status": self.status,
            "requirement_ids": list(self.requirement_ids),
            "reasons": list(self.reasons),
        }

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "EdgeRevalidation":
        return cls(
            edge_id=str(payload.get("edge_id", "")),
            source_node_id=str(payload.get("source_node_id", "")),
            target_node_id=str(payload.get("target_node_id", "")),
            kind=str(payload.get("kind", "")),
            ports=tuple(str(item) for item in payload.get("ports", ())),
            status=str(payload.get("status", "")),
            requirement_ids=tuple(
                str(item) for item in payload.get("requirement_ids", ())
            ),
            reasons=tuple(str(item) for item in payload.get("reasons", ())),
        )


@dataclass(frozen=True)
class GraphRevalidationResult:
    schema: str
    revalidation_id: str
    status: str
    graph_id: str
    scene_id: str
    scene_revision: str
    scene_revisions: tuple[str, ...]
    previous_validation_id: str
    previous_validation: ValidationResult
    final_validation: ValidationResult
    fusion_ids: tuple[str, ...]
    gap_ids: tuple[str, ...]
    request_ids: tuple[str, ...]
    observation_ids: tuple[str, ...]
    sensor_frames: tuple[Mapping[str, Any], ...]
    source_sha256: Mapping[str, str]
    affected_node_ids: tuple[str, ...]
    affected_edge_ids: tuple[str, ...]
    association: EvidenceAssociation
    normalization: NormalizedFusionEvidence
    node_revalidations: tuple[NodeRevalidation, ...]
    edge_revalidations: tuple[EdgeRevalidation, ...]
    validator_version: str
    applied: bool
    reasons: tuple[str, ...]
    created_at_utc: str = field(default_factory=_utc_now)

    def __post_init__(self) -> None:
        if self.status not in RevalidationStatus.ALL:
            raise ValueError(f"unknown revalidation status {self.status!r}")

    def to_metadata(self) -> dict:
        return {
            "schema": self.schema,
            "revalidation_id": self.revalidation_id,
            "status": self.status,
            "graph_id": self.graph_id,
            "scene_id": self.scene_id,
            "scene_revision": self.scene_revision,
            "scene_revisions": list(self.scene_revisions),
            "previous_validation_id": self.previous_validation_id,
            "previous_validation": self.previous_validation.to_dict(),
            "final_validation": self.final_validation.to_dict(),
            "fusion_ids": list(self.fusion_ids),
            "gap_ids": list(self.gap_ids),
            "request_ids": list(self.request_ids),
            "observation_ids": list(self.observation_ids),
            "sensor_frames": [dict(item) for item in self.sensor_frames],
            "source_sha256": dict(self.source_sha256),
            "affected_node_ids": list(self.affected_node_ids),
            "affected_edge_ids": list(self.affected_edge_ids),
            "association": self.association.to_metadata(),
            "normalization": self.normalization.to_metadata(),
            "node_revalidations": [
                item.to_metadata() for item in self.node_revalidations
            ],
            "edge_revalidations": [
                item.to_metadata() for item in self.edge_revalidations
            ],
            "validator_version": self.validator_version,
            "applied": self.applied,
            "reasons": list(self.reasons),
            "created_at_utc": self.created_at_utc,
            "semantic_note": (
                "evidence revalidation only; the original validation is "
                "preserved, readiness is decided by the production "
                "SkillGraphValidator, and no Kernel authorization, request "
                "completion or motion is created"
            ),
        }

    def save(self, path: str | Path) -> Path:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(
                self.to_metadata(), indent=1, ensure_ascii=False
            )
            + "\n",
            encoding="utf-8",
        )
        return destination

    @classmethod
    def load(cls, path: str | Path) -> "GraphRevalidationResult":
        return cls.from_metadata(
            json.loads(Path(path).read_text(encoding="utf-8"))
        )

    @classmethod
    def from_metadata(
        cls, payload: Mapping[str, Any]
    ) -> "GraphRevalidationResult":
        if payload.get("schema") not in (None, REVALIDATION_SCHEMA):
            raise ValueError(
                f"unexpected revalidation schema {payload.get('schema')!r}"
            )
        return cls(
            schema=str(payload.get("schema", REVALIDATION_SCHEMA)),
            revalidation_id=str(payload["revalidation_id"]),
            status=str(payload["status"]),
            graph_id=str(payload["graph_id"]),
            scene_id=str(payload.get("scene_id", "")),
            scene_revision=str(payload.get("scene_revision", "")),
            scene_revisions=tuple(
                str(item) for item in payload.get("scene_revisions", ())
            ),
            previous_validation_id=str(payload["previous_validation_id"]),
            previous_validation=ValidationResult.from_dict(
                payload["previous_validation"]
            ),
            final_validation=ValidationResult.from_dict(
                payload["final_validation"]
            ),
            fusion_ids=tuple(
                str(item) for item in payload.get("fusion_ids", ())
            ),
            gap_ids=tuple(str(item) for item in payload.get("gap_ids", ())),
            request_ids=tuple(
                str(item) for item in payload.get("request_ids", ())
            ),
            observation_ids=tuple(
                str(item) for item in payload.get("observation_ids", ())
            ),
            sensor_frames=tuple(
                dict(item)
                for item in payload.get("sensor_frames", ())
                if isinstance(item, Mapping)
            ),
            source_sha256={
                str(key): str(value)
                for key, value in (payload.get("source_sha256") or {}).items()
            },
            affected_node_ids=tuple(
                str(item) for item in payload.get("affected_node_ids", ())
            ),
            affected_edge_ids=tuple(
                str(item) for item in payload.get("affected_edge_ids", ())
            ),
            association=EvidenceAssociation.from_metadata(
                payload["association"]
            ),
            normalization=NormalizedFusionEvidence.from_metadata(
                payload["normalization"]
            ),
            node_revalidations=tuple(
                NodeRevalidation.from_metadata(item)
                for item in payload.get("node_revalidations", ())
                if isinstance(item, Mapping)
            ),
            edge_revalidations=tuple(
                EdgeRevalidation.from_metadata(item)
                for item in payload.get("edge_revalidations", ())
                if isinstance(item, Mapping)
            ),
            validator_version=str(payload.get("validator_version", "")),
            applied=bool(payload.get("applied", False)),
            reasons=tuple(str(item) for item in payload.get("reasons", ())),
            created_at_utc=str(payload.get("created_at_utc", "")),
        )


@dataclass(frozen=True)
class CandidateEvidenceDecision:
    """Planning-facing verdict derived from one production revalidation."""

    candidate_id: str
    graph_id: str
    revalidation_id: str
    revalidation_status: str
    validation_status: str
    validation_ok: bool
    execution_ready: bool
    evidence_applied: bool
    accepted: bool
    executable: bool
    blocking_node_ids: tuple[str, ...]
    blocking_edge_ids: tuple[str, ...]
    unresolved_requirement_ids: tuple[str, ...]
    required_evidence: tuple[str, ...]
    rejection_codes: tuple[str, ...]
    conflict_ids: tuple[str, ...]
    scene_revision_incompatible: bool
    geometry_incompatible: bool
    swept_path_required: bool
    reasons: tuple[str, ...]
    final_validation_id: str
    identity_matched: bool = True

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.candidate_evidence_decision.v1",
            "candidate_id": self.candidate_id,
            "graph_id": self.graph_id,
            "revalidation_id": self.revalidation_id,
            "revalidation_status": self.revalidation_status,
            "validation_status": self.validation_status,
            "validation_ok": self.validation_ok,
            "execution_ready": self.execution_ready,
            "evidence_applied": self.evidence_applied,
            "accepted": self.accepted,
            "executable": self.executable,
            "blocking_node_ids": list(self.blocking_node_ids),
            "blocking_edge_ids": list(self.blocking_edge_ids),
            "unresolved_requirement_ids": list(
                self.unresolved_requirement_ids
            ),
            "required_evidence": list(self.required_evidence),
            "rejection_codes": list(self.rejection_codes),
            "conflict_ids": list(self.conflict_ids),
            "scene_revision_incompatible": self.scene_revision_incompatible,
            "geometry_incompatible": self.geometry_incompatible,
            "swept_path_required": self.swept_path_required,
            "reasons": list(self.reasons),
            "final_validation_id": self.final_validation_id,
            "identity_matched": self.identity_matched,
            "semantic_note": (
                "derived from the production SkillGraphValidator result; "
                "accepted never grants Kernel authorization or motion"
            ),
        }


def decide_candidate_evidence(
    revalidation: GraphRevalidationResult,
    *,
    candidate_id: str,
) -> CandidateEvidenceDecision:
    """Map a real revalidation result onto the existing planning decision.

    Only ``final_validation.execution_ready`` may accept a candidate. Node
    readiness, edge-adapter status and a successful local region are never
    sufficient on their own.
    """

    if not isinstance(revalidation, GraphRevalidationResult):
        raise TypeError("revalidation must be a GraphRevalidationResult")
    if not candidate_id:
        raise ValueError("candidate_id must be non-blank")
    final = revalidation.final_validation
    requirements = revalidation.normalization.requirements
    codes: set[str] = set()
    required: set[str] = set()
    reasons: list[str] = list(revalidation.reasons)

    graph_candidate_id = str(
        revalidation.association.graph_candidate_id or ""
    )
    identity_matched = bool(
        graph_candidate_id and candidate_id == graph_candidate_id
    )
    if not identity_matched:
        codes.add("CANDIDATE_REVALIDATION_IDENTITY_MISMATCH")
        required.add("candidate_revalidation_identity")
        reasons.append(
            "CANDIDATE_REVALIDATION_IDENTITY_MISMATCH:"
            f"{candidate_id}!={graph_candidate_id or 'MISSING'}"
        )

    scene_revision_incompatible = bool(
        revalidation.association.scene_revision_reasons
    )
    geometry_reasons = tuple(
        revalidation.normalization.geometry.get("reasons") or ()
    )
    geometry_incompatible = bool(geometry_reasons)
    if scene_revision_incompatible:
        codes.add("SCENE_REVISION_INCOMPATIBLE")
        required.add("scene_revision_compatible_observation")
        reasons.extend(revalidation.association.scene_revision_reasons)
    if geometry_incompatible:
        codes.add("OCCUPANCY_GEOMETRY_INCOMPATIBLE")
        required.add("occupancy_grid_geometry_reconciliation")
        reasons.extend(geometry_reasons)

    boundary_unresolved = [
        requirement
        for requirement in requirements
        if requirement.requirement_type
        == EvidenceRequirementType.BOUNDARY
        and requirement.status != EvidenceRequirementStatus.SATISFIED
    ]
    occupancy_unresolved = [
        requirement
        for requirement in requirements
        if requirement.requirement_type
        in (
            EvidenceRequirementType.OCCUPANCY,
            EvidenceRequirementType.ROUTE_CLEARANCE,
        )
        and requirement.status != EvidenceRequirementStatus.SATISFIED
    ]
    conflict_requirements = [
        requirement
        for requirement in requirements
        if requirement.requirement_type
        == EvidenceRequirementType.EVIDENCE_CONFLICT
        or requirement.status == EvidenceRequirementStatus.CONFLICT
    ]
    if boundary_unresolved:
        codes.add("PENDING_BOUNDARY")
        required.add("target_boundary_verification")
        reasons.extend(
            reason
            for requirement in boundary_unresolved
            for reason in requirement.reasons
        )
    if occupancy_unresolved:
        codes.add("UNKNOWN_CLEARANCE")
        required.add("new_occupancy_observation")
        reasons.extend(
            reason
            for requirement in occupancy_unresolved
            for reason in requirement.reasons
        )
    if conflict_requirements:
        codes.add("EVIDENCE_CONFLICT")
        required.add("conflict_resolution")
        reasons.extend(
            requirement.requirement_id
            for requirement in conflict_requirements
        )
    swept = [
        edge
        for edge in revalidation.edge_revalidations
        if edge.status == "BLOCKED_SAFETY"
    ]
    if swept:
        codes.add("SWEPT_PATH_REQUIRED")
        required.add("entry_swept_path_verification")
        reasons.extend(
            reason for edge in swept for reason in edge.reasons
        )

    if revalidation.status == RevalidationStatus.REJECTED:
        # A rejected revalidation can never be rescued by the previous
        # ValidationResult being READY. The rejection is the new fact.
        codes.add("EVIDENCE_REJECTED")
        required.add(
            "valid_evidence_association"
            if not revalidation.association.chain_valid
            else "corrected_evidence_provenance"
        )
    if revalidation.normalization.fusion_id and revalidation.association.fusion_status == FusionStatus.FAILED:
        codes.add("EVIDENCE_REVALIDATION_FAILED")
        required.add("valid_fusion_result")
    if not codes and not final.execution_ready:
        if requirements or revalidation.edge_revalidations:
            codes.add("BLOCKED_EVIDENCE")
            required.add("unresolved_evidence_requirements")
        else:
            codes.add("CANDIDATE_NOT_READY")
            required.add("complete_production_validation")

    blocking_nodes = tuple(
        sorted(
            node_id
            for node_id, status in final.node_statuses.items()
            if status != NodeReadiness.READY
        )
    )
    blocking_edges = tuple(
        sorted(
            edge.edge_id
            for edge in revalidation.edge_revalidations
            if edge.status != NodeReadiness.READY
        )
    )
    unresolved_requirements = tuple(
        requirement.requirement_id
        for requirement in requirements
        if requirement.status != EvidenceRequirementStatus.SATISFIED
    )
    allowed = (
        revalidation.status != RevalidationStatus.REJECTED
        and identity_matched
        and bool(final.execution_ready)
        and not swept
    )
    if revalidation.status == RevalidationStatus.REJECTED or not identity_matched:
        validation_status = "REJECTED"
    elif swept:
        validation_status = "BLOCKED_SAFETY"
    elif final.execution_ready:
        validation_status = "READY"
    elif final.ok:
        validation_status = "BLOCKED_DEPENDENCY"
    else:
        validation_status = "BLOCKED"
    return CandidateEvidenceDecision(
        candidate_id=candidate_id,
        graph_id=final.graph_id,
        revalidation_id=revalidation.revalidation_id,
        revalidation_status=revalidation.status,
        validation_status=validation_status,
        validation_ok=bool(final.ok),
        execution_ready=bool(final.execution_ready),
        evidence_applied=bool(revalidation.applied),
        accepted=allowed,
        executable=allowed,
        blocking_node_ids=blocking_nodes,
        blocking_edge_ids=blocking_edges,
        unresolved_requirement_ids=tuple(sorted(set(unresolved_requirements))),
        required_evidence=tuple(sorted(required)),
        rejection_codes=tuple(sorted(codes)),
        conflict_ids=tuple(
            sorted(
                requirement.requirement_id
                for requirement in conflict_requirements
            )
        ),
        scene_revision_incompatible=scene_revision_incompatible,
        geometry_incompatible=geometry_incompatible,
        swept_path_required=bool(swept),
        reasons=tuple(dict.fromkeys(str(item) for item in reasons)),
        final_validation_id=final.validation_id,
        identity_matched=identity_matched,
    )


def _revalidation_id(
    *,
    previous_validation_id: str,
    fusion_id: str,
    graph_fingerprint: str,
    requirements: Sequence[EvidenceRequirement],
) -> str:
    return "reval-" + _digest(
        {
            "previous_validation_id": previous_validation_id,
            "fusion_id": fusion_id,
            "graph_fingerprint": graph_fingerprint,
            "requirements": [
                item.to_metadata() for item in requirements
            ],
        }
    )[:20]


def _updated_graph(
    graph: SkillGraph,
    *,
    revalidation_id: str,
    affected_node_ids: Sequence[str],
    requirements: Sequence[EvidenceRequirement],
    fusion_id: str,
) -> SkillGraph:
    requirements_by_node: dict[str, list[EvidenceRequirement]] = {}
    for requirement in requirements:
        for node_id in requirement.node_ids:
            requirements_by_node.setdefault(node_id, []).append(requirement)
    metadata = dict(graph.metadata)
    existing_unknowns = list(metadata.get("unresolved_unknowns", ()))
    unresolved_ids = [
        requirement.requirement_id
        for requirement in requirements
        if requirement.status != EvidenceRequirementStatus.SATISFIED
    ]
    metadata["unresolved_unknowns"] = list(
        dict.fromkeys([*existing_unknowns, *unresolved_ids])
    )
    metadata["evidence_requirements"] = [
        requirement.to_metadata() for requirement in requirements
    ]
    metadata["evidence_revalidation"] = {
        "revalidation_id": revalidation_id,
        "fusion_ids": [fusion_id],
        "affected_node_ids": list(affected_node_ids),
        "unresolved_requirement_ids": unresolved_ids,
    }
    metadata["evidence_revalidation_id"] = revalidation_id
    nodes: list[SkillNode] = []
    affected = set(affected_node_ids)
    for node in graph.nodes:
        if node.node_id not in affected:
            nodes.append(node)
            continue
        node_requirements = requirements_by_node.get(node.node_id, ())
        node_metadata = dict(node.metadata)
        node_metadata["evidence_revalidation"] = {
            "revalidation_id": revalidation_id,
            "fusion_ids": [fusion_id],
            "requirements": [
                item.to_metadata() for item in node_requirements
            ],
        }
        nodes.append(replace(node, metadata=node_metadata))
    return replace(graph, nodes=tuple(nodes), metadata=metadata)


def _is_entry_node(node: SkillNode) -> bool:
    value = f"{node.node_id} {node.skill_id}".lower()
    return "entry" in value


def _edge_revalidations(
    *,
    graph: SkillGraph,
    association: EvidenceAssociation,
    final_validation: ValidationResult,
    requirements: Sequence[EvidenceRequirement],
) -> tuple[EdgeRevalidation, ...]:
    requirements_by_node: dict[str, list[EvidenceRequirement]] = {}
    for requirement in requirements:
        for node_id in requirement.node_ids:
            requirements_by_node.setdefault(node_id, []).append(requirement)
    records: list[EdgeRevalidation] = []
    for record in association.edge_records:
        source_id = str(record["source_node_id"])
        target_id = str(record["target_node_id"])
        related = requirements_by_node.get(source_id, []) + (
            requirements_by_node.get(target_id, [])
        )
        unresolved = [
            requirement
            for requirement in related
            if requirement.status != EvidenceRequirementStatus.SATISFIED
        ]
        reasons: list[str] = []
        status = NodeReadiness.READY
        source_status = final_validation.node_statuses.get(source_id)
        target_status = final_validation.node_statuses.get(target_id)
        if source_status != NodeReadiness.READY:
            status = "BLOCKED_DEPENDENCY"
            reasons.append(f"source_node_status:{source_status or 'missing'}")
        if target_status != NodeReadiness.READY:
            status = "BLOCKED_DEPENDENCY"
            reasons.append(f"target_node_status:{target_status or 'missing'}")
        if unresolved:
            status = "BLOCKED_EVIDENCE"
            reasons.extend(
                f"unresolved_requirement:{item.requirement_id}"
                for item in unresolved
            )
        source_node = graph.node(source_id)
        target_node = graph.node(target_id)
        if (
            _is_entry_node(source_node)
            or _is_entry_node(target_node)
        ):
            swept = [
                item
                for item in related
                if "SWEPT_PATH" in " ".join(item.required_evidence).upper()
                and item.status == EvidenceRequirementStatus.SATISFIED
            ]
            if not swept:
                status = "BLOCKED_SAFETY"
                reasons.append("SWEPT_PATH_CLEARANCE_NOT_EVIDENCED")
        records.append(
            EdgeRevalidation(
                edge_id=str(record["edge_id"]),
                source_node_id=source_id,
                target_node_id=target_id,
                kind=str(record["kind"]),
                ports=tuple(str(item) for item in record.get("ports", ())),
                status=status,
                requirement_ids=tuple(
                    sorted({item.requirement_id for item in related})
                ),
                reasons=tuple(dict.fromkeys(reasons)),
            )
        )
    return tuple(records)


def revalidate_graph_with_fusion(
    *,
    graph: SkillGraph,
    registry: SkillRegistry,
    report: EvidenceGapReport,
    fusion: FusionResult,
    observations: Sequence[ObservationResult],
    previous_validation: ValidationResult,
    requests: Optional[Sequence[ReobservationRequest]] = None,
    revision_proofs: Sequence[SceneRevisionCompatibility] = (),
    occupancy_frames: Sequence[OccupancyFrame] = (),
    facts: Optional[Mapping[str, str]] = None,
    context_types: Optional[Mapping[str, str]] = None,
    planning: Optional[PlanningEvidence] = None,
    require_executable: bool = True,
    require_completion_gate: bool = True,
    verify_files: bool = True,
    repo_root: Optional[Path] = None,
    created_at_utc: Optional[str] = None,
) -> GraphRevalidationResult:
    """Revalidate one graph with one real FusionResult.

    The production validator is always the final authority. When association or
    compatibility fails, no graph change is made and the previous validation is
    returned unchanged.
    """

    if not isinstance(previous_validation, ValidationResult):
        raise TypeError("previous_validation must be a ValidationResult")
    association = associate_fusion_to_graph(
        graph=graph,
        report=report,
        fusion=fusion,
        observations=observations,
        requests=requests,
        revision_proofs=revision_proofs,
        verify_files=verify_files,
        repo_root=repo_root,
    )
    normalization = normalize_fusion_evidence(
        graph=graph,
        report=report,
        fusion=fusion,
        observations=observations,
        association=association,
        requests=requests,
        occupancy_frames=occupancy_frames,
    )
    previous_validation_id = previous_validation.validation_id
    reasons: list[str] = list(association.issues)
    reasons.extend(association.scene_revision_reasons)
    reasons.extend(normalization.unresolved)

    valid_previous = (
        previous_validation.graph_id == graph.graph_id
        and previous_validation.graph_fingerprint
        in (graph.fingerprint(), report.graph_fingerprint)
    )
    if not valid_previous:
        reasons.append(
            "PREVIOUS_VALIDATION_ASSOCIATION_FAILED:"
            f"validation_fingerprint="
            f"{previous_validation.graph_fingerprint}"
        )
        association = replace(association, chain_valid=False)

    revalidation_id = _revalidation_id(
        previous_validation_id=previous_validation_id,
        fusion_id=fusion.fusion_id,
        graph_fingerprint=graph.fingerprint(),
        requirements=normalization.requirements,
    )

    if not association.chain_valid or not valid_previous:
        return GraphRevalidationResult(
            schema=REVALIDATION_SCHEMA,
            revalidation_id=revalidation_id,
            status=RevalidationStatus.REJECTED,
            graph_id=graph.graph_id,
            scene_id=report.scene_id,
            scene_revision=report.scene_revision,
            scene_revisions=tuple(fusion.scene_revisions),
            previous_validation_id=previous_validation_id,
            previous_validation=previous_validation,
            final_validation=previous_validation,
            fusion_ids=(fusion.fusion_id,),
            gap_ids=association.gap_ids,
            request_ids=association.request_ids,
            observation_ids=association.observation_ids,
            sensor_frames=association.sensor_frames,
            source_sha256=association.source_sha256,
            affected_node_ids=association.affected_node_ids,
            affected_edge_ids=association.affected_edge_ids,
            association=association,
            normalization=normalization,
            node_revalidations=(),
            edge_revalidations=(),
            validator_version=VALIDATOR_VERSION,
            applied=False,
            reasons=tuple(dict.fromkeys(reasons)),
            created_at_utc=created_at_utc or _utc_now(),
        )

    if not association.scene_revision_compatible:
        return GraphRevalidationResult(
            schema=REVALIDATION_SCHEMA,
            revalidation_id=revalidation_id,
            status=RevalidationStatus.REJECTED,
            graph_id=graph.graph_id,
            scene_id=report.scene_id,
            scene_revision=report.scene_revision,
            scene_revisions=tuple(fusion.scene_revisions),
            previous_validation_id=previous_validation_id,
            previous_validation=previous_validation,
            final_validation=previous_validation,
            fusion_ids=(fusion.fusion_id,),
            gap_ids=association.gap_ids,
            request_ids=association.request_ids,
            observation_ids=association.observation_ids,
            sensor_frames=association.sensor_frames,
            source_sha256=association.source_sha256,
            affected_node_ids=association.affected_node_ids,
            affected_edge_ids=association.affected_edge_ids,
            association=association,
            normalization=normalization,
            node_revalidations=(),
            edge_revalidations=(),
            validator_version=VALIDATOR_VERSION,
            applied=False,
            reasons=tuple(dict.fromkeys(reasons)),
            created_at_utc=created_at_utc or _utc_now(),
        )

    updated = _updated_graph(
        graph,
        revalidation_id=revalidation_id,
        affected_node_ids=association.affected_node_ids,
        requirements=normalization.requirements,
        fusion_id=fusion.fusion_id,
    )
    base_facts = (
        dict(facts)
        if facts is not None
        else dict(graph.metadata.get("facts") or {})
    )
    final_validation = SkillGraphValidator(
        registry,
        context_types=context_types,
        facts=base_facts,
        planning=planning,
        evidence_requirements=normalization.requirements,
        require_executable=require_executable,
        require_completion_gate=require_completion_gate,
    ).validate(updated)

    node_revalidations = tuple(
        NodeRevalidation(
            node_id=node_id,
            status_before=previous_validation.node_statuses.get(node_id),
            status_after=final_validation.node_statuses.get(node_id),
            requirement_ids=tuple(
                requirement.requirement_id
                for requirement in normalization.requirements
                if node_id in requirement.node_ids
            ),
            reasons=tuple(
                reason
                for requirement in normalization.requirements
                if node_id in requirement.node_ids
                for reason in requirement.reasons
            ),
        )
        for node_id in association.affected_node_ids
    )
    edge_revalidations = _edge_revalidations(
        graph=graph,
        association=association,
        final_validation=final_validation,
        requirements=normalization.requirements,
    )
    statuses = {item.status for item in normalization.requirements}
    if EvidenceRequirementStatus.CONFLICT in statuses:
        status = RevalidationStatus.CONFLICT
    elif any(
        item.status != EvidenceRequirementStatus.SATISFIED
        for item in normalization.requirements
    ):
        status = RevalidationStatus.PARTIAL
    else:
        status = RevalidationStatus.APPLIED
    if fusion.status == FusionStatus.CONFLICT:
        status = RevalidationStatus.CONFLICT
        reasons.append("FUSION_OVERALL_CONFLICT")
    return GraphRevalidationResult(
        schema=REVALIDATION_SCHEMA,
        revalidation_id=revalidation_id,
        status=status,
        graph_id=graph.graph_id,
        scene_id=report.scene_id,
        scene_revision=report.scene_revision,
        scene_revisions=tuple(fusion.scene_revisions),
        previous_validation_id=previous_validation_id,
        previous_validation=previous_validation,
        final_validation=final_validation,
        fusion_ids=(fusion.fusion_id,),
        gap_ids=association.gap_ids,
        request_ids=association.request_ids,
        observation_ids=association.observation_ids,
        sensor_frames=association.sensor_frames,
        source_sha256=association.source_sha256,
        affected_node_ids=association.affected_node_ids,
        affected_edge_ids=association.affected_edge_ids,
        association=association,
        normalization=normalization,
        node_revalidations=node_revalidations,
        edge_revalidations=edge_revalidations,
        validator_version=VALIDATOR_VERSION,
        applied=True,
        reasons=tuple(dict.fromkeys(reasons)),
        created_at_utc=created_at_utc or _utc_now(),
    )