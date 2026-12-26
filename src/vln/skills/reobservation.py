"""CAP-17.02-03-02B: consume 02A re-observation requests and record results.

This module is the non-CARLA production half of the re-observation stage:

* :class:`ReobservationRequestConsumer` reads a real persisted
  :class:`~vln.skills.evidence_gap.EvidenceGapReport`, recovers every gap by
  ``gap_id`` and validates request/target/candidate/scene identity.
* :func:`associate_capture` checks new evidence against the request (new frame,
  scene identity, coordinate frame, modalities, Ego actor, SHA-256, provenance).
* :class:`ObservationResult` is the persisted record of what was actually
  observed. It never marks a request complete and never upgrades UNKNOWN.

No CARLA import, camera spawn, vehicle control or model call is made here.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any, Mapping, Optional, Sequence

from .evidence_gap import (
    EvidenceGap,
    EvidenceGapReport,
    GapType,
    ObservationFeasibility,
    ReobservationRequest,
    RequestStatus,
)

__all__ = [
    "ASSOCIATION_SCHEMA",
    "CONSUMED_REQUEST_SCHEMA",
    "OBSERVATION_RESULT_SCHEMA",
    "AssociationStatus",
    "ConsumedReobservationRequest",
    "ObservationResult",
    "ObservationStatus",
    "RejectedReobservationRequest",
    "ReobservationRequestConsumer",
    "RequestConsumptionReport",
    "associate_capture",
    "observation_source_frame",
]

CONSUMED_REQUEST_SCHEMA = "vln.skills.reobservation.consumed_request.v1"
ASSOCIATION_SCHEMA = "vln.skills.reobservation.association.v1"
OBSERVATION_RESULT_SCHEMA = "vln.skills.reobservation.observation_result.v1"


class AssociationStatus:
    ASSOCIATED = "ASSOCIATED"
    UNASSOCIATED = "UNASSOCIATED"
    CONFLICT = "CONFLICT"

    ALL = frozenset({ASSOCIATED, UNASSOCIATED, CONFLICT})


class ObservationStatus:
    OBSERVED = "OBSERVED"
    PARTIAL = "PARTIAL"
    UNOBSERVABLE = "UNOBSERVABLE"
    FAILED = "FAILED"
    REQUIRES_VIEWPOINT_CHANGE = "REQUIRES_VIEWPOINT_CHANGE"

    ALL = frozenset(
        {
            OBSERVED,
            PARTIAL,
            UNOBSERVABLE,
            FAILED,
            REQUIRES_VIEWPOINT_CHANGE,
        }
    )


_REQUEST_TYPE_GAP = {
    "VERIFY_TARGET_BOUNDARY": GapType.TARGET_BOUNDARY_UNVERIFIED,
    "OBSERVE_OCCUPANCY_REGION": GapType.OCCUPANCY_UNKNOWN,
    "VERIFY_TARGET_POSE": GapType.TARGET_POSE_UNCERTAIN,
    "VERIFY_TARGET_IDENTITY": GapType.TARGET_IDENTITY_UNVERIFIED,
    "REFRESH_EGO_EVIDENCE": GapType.EGO_EVIDENCE_STALE_OR_UNASSOCIATED,
    "RESOLVE_OCCLUSION": GapType.OBSTACLE_OCCLUSION,
    "INVESTIGATE_EVIDENCE_CONFLICT": GapType.EVIDENCE_CONFLICT,
}

_OBSERVABLE_REQUEST_STATUSES = frozenset(
    {RequestStatus.PENDING, RequestStatus.READY_FOR_OBSERVATION}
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


def _is_sha256(value: Any) -> bool:
    if type(value) is not str or len(value) != 64:
        return False
    return all(character in "0123456789abcdef" for character in value.lower())


def observation_source_frame(request: ReobservationRequest) -> Optional[int]:
    """The newest known source frame this request requires new evidence after."""

    values: list[int] = []
    if type(request.ego_frame_reference) is int:
        values.append(request.ego_frame_reference)
    criteria = request.completion_criteria or {}
    required_after = criteria.get("requires_new_observation_after")
    if isinstance(required_after, Mapping):
        for key in ("ego_frame", "occupancy_frame_after"):
            value = required_after.get(key)
            if type(value) is int:
                values.append(value)
    return max(values) if values else None


def _grid_geometry(grid: Any) -> Optional[tuple[float, float, float]]:
    if grid is None:
        return None
    if isinstance(grid, Mapping):
        origin = (
            grid.get("origin_xy_m")
            or grid.get("origin_xy")
            or (grid.get("origin_x"), grid.get("origin_y"))
        )
        step = grid.get("step_m")
    else:
        origin = getattr(grid, "origin_xy", None)
        if origin is None:
            ox = getattr(grid, "origin_x", None)
            oy = getattr(grid, "origin_y", None)
            origin = None if ox is None or oy is None else (ox, oy)
        step = getattr(grid, "step_m", None)
    if (
        not isinstance(origin, (list, tuple))
        or len(origin) != 2
        or type(step) not in (int, float)
    ):
        return None
    return (float(origin[0]), float(origin[1]), float(step))


def _cell_xy(
    cell_id: Any, geometry: tuple[float, float, float]
) -> Optional[tuple[float, float]]:
    if type(cell_id) is not str or not cell_id.startswith("x"):
        return None
    try:
        ix_text, iy_text = cell_id[1:].split("_y", 1)
        ix = int(ix_text)
        iy = int(iy_text)
    except (ValueError, TypeError):
        return None
    origin_x, origin_y, step_m = geometry
    return (
        round(origin_x + ix * step_m, 6),
        round(origin_y + iy * step_m, 6),
    )


def _bbox_of_points(points: Sequence[Sequence[float]]) -> Optional[list[float]]:
    if not points:
        return None
    xs = [float(point[0]) for point in points]
    ys = [float(point[1]) for point in points]
    return [min(xs), max(xs), min(ys), max(ys)]


def _recover_observation_region(
    request: ReobservationRequest,
    gaps: Sequence[EvidenceGap],
    source_occupancy_grid: Any,
) -> tuple[Mapping[str, Any], Mapping[str, Any]]:
    """Rebuild a usable observation region from the complete Gap records.

    The 02A request's flat ``target_region`` is authoritative when it carries
    geometry. A planning-derived occupancy gap can carry the source grid cell
    ids but an empty bbox; in that case the real source occupancy grid converts
    those ids to world coordinates. Nothing is invented: without the grid or
    any cell ids the request stays unrecoverable and the planner fails closed.
    """

    occupancy_gaps = [
        gap for gap in gaps if gap.gap_type == GapType.OCCUPANCY_UNKNOWN
    ]
    if not occupancy_gaps:
        return dict(request.target_region), {
            "status": "REQUEST_REGION_USED",
            "source": "request.target_region",
        }
    geometry = _grid_geometry(source_occupancy_grid)
    points: list[tuple[float, float]] = []
    cell_ids: list[str] = []
    region_details: list[dict] = []
    for gap in occupancy_gaps:
        for region in gap.affected_regions:
            bbox = region.get("bbox_xy_m")
            if (
                isinstance(bbox, (list, tuple))
                and len(bbox) == 4
                and float(bbox[0]) != float(bbox[1])
                and float(bbox[2]) != float(bbox[3])
            ):
                points.extend(
                    [
                        (float(bbox[0]), float(bbox[2])),
                        (float(bbox[1]), float(bbox[3])),
                    ]
                )
                region_details.append(
                    {"gap_id": gap.gap_id, "source": "bbox_xy_m"}
                )
                continue
            raw_cells = (
                region.get("clearance_unknown_cell_ids")
                or region.get("cell_ids")
                or ()
            )
            if geometry is None:
                continue
            converted = [
                point
                for point in (
                    _cell_xy(item, geometry) for item in raw_cells
                )
                if point is not None
            ]
            if converted:
                points.extend(converted)
                cell_ids.extend(str(item) for item in raw_cells)
                region_details.append(
                    {
                        "gap_id": gap.gap_id,
                        "source": "gap_cell_ids_with_source_grid",
                        "cell_count": len(converted),
                    }
                )
    bbox = _bbox_of_points(points)
    if bbox is None:
        return dict(request.target_region), {
            "status": "NOT_RECOVERED",
            "reason": "NO_GAP_GEOMETRY_OR_SOURCE_GRID",
            "gap_ids": [gap.gap_id for gap in occupancy_gaps],
        }
    coordinate_frame = (
        (request.target_region or {}).get("coordinate_frame")
        or (request.required_provenance or {}).get("coordinate_frame")
        or ""
    )
    region = {
        "coordinate_frame": coordinate_frame,
        "region_status": "RECOVERED_FROM_FULL_GAP",
        "kind": "occupancy_cells",
        "bbox_xy_m": [round(value, 6) for value in bbox],
        "cell_count": len(cell_ids) if cell_ids else None,
        "cell_ids": cell_ids[:200],
        "cell_ids_truncated": len(cell_ids) > 200,
        "source_gap_ids": [gap.gap_id for gap in occupancy_gaps],
        "recovery_details": region_details,
        "request_target_region": dict(request.target_region),
    }
    return region, {
        "status": "RECOVERED_FROM_FULL_GAP",
        "source": "gap.affected_regions + source_occupancy_grid",
        "gap_ids": [gap.gap_id for gap in occupancy_gaps],
        "bbox_xy_m": region["bbox_xy_m"],
    }


@dataclass(frozen=True)
class ConsumedReobservationRequest:
    """One validated request with its complete gap records recovered."""

    request_id: str
    request_type: str
    gap_ids: tuple[str, ...]
    gaps: tuple[EvidenceGap, ...]
    target_id: str
    target_entity: Mapping[str, Any]
    target_region: Mapping[str, Any]
    candidate_id: str
    scene_revision: str
    scene_id: Optional[str]
    coordinate_frame: Optional[str]
    blocking_nodes: tuple[str, ...]
    required_sensor_modalities: tuple[str, ...]
    required_provenance: Mapping[str, Any]
    completion_criteria: Mapping[str, Any]
    priority: str
    original_status: str
    source_frame: Optional[int]
    source_frame_known: bool
    conflict_gap_ids: tuple[str, ...]
    capture_allowed: bool
    prior_frame_ids: tuple[int, ...]
    #: Region used by the observation planner. For a planning-derived
    #: occupancy gap the flat request region can be empty; this is rebuilt
    #: from the full Gap's cell ids and the real source occupancy grid.
    observation_region: Mapping[str, Any] = field(default_factory=dict)
    region_recovery: Mapping[str, Any] = field(default_factory=dict)
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "schema": CONSUMED_REQUEST_SCHEMA,
            "request_id": self.request_id,
            "request_type": self.request_type,
            "gap_ids": list(self.gap_ids),
            "gaps": [gap.to_dict() for gap in self.gaps],
            "target_id": self.target_id,
            "target_entity": dict(self.target_entity),
            "target_region": dict(self.target_region),
            "candidate_id": self.candidate_id,
            "scene_revision": self.scene_revision,
            "scene_id": self.scene_id,
            "coordinate_frame": self.coordinate_frame,
            "blocking_nodes": list(self.blocking_nodes),
            "required_sensor_modalities": list(
                self.required_sensor_modalities
            ),
            "required_provenance": dict(self.required_provenance),
            "completion_criteria": dict(self.completion_criteria),
            "priority": self.priority,
            "original_status": self.original_status,
            "source_frame": self.source_frame,
            "source_frame_known": self.source_frame_known,
            "conflict_gap_ids": list(self.conflict_gap_ids),
            "capture_allowed": self.capture_allowed,
            "prior_frame_ids": list(self.prior_frame_ids),
            "observation_region": dict(self.observation_region),
            "region_recovery": dict(self.region_recovery),
            "provenance": dict(self.provenance),
        }


@dataclass(frozen=True)
class RejectedReobservationRequest:
    request_id: str
    reasons: tuple[str, ...]
    request: Mapping[str, Any]

    def to_metadata(self) -> dict:
        return {
            "request_id": self.request_id,
            "reasons": list(self.reasons),
            "request": dict(self.request),
        }


@dataclass(frozen=True)
class RequestConsumptionReport:
    source_report_schema: str
    source_report_scene_id: str
    source_report_scene_revision: str
    source_report_candidate_id: Optional[str]
    consumed: tuple[ConsumedReobservationRequest, ...]
    rejected: tuple[RejectedReobservationRequest, ...]
    duplicate_request_ids: tuple[str, ...] = ()
    missing_gap_ids: tuple[str, ...] = ()
    warnings: tuple[str, ...] = ()
    generated_at_utc: str = field(default_factory=_utc_now)

    @property
    def summary(self) -> dict:
        return {
            "request_count": len(self.consumed) + len(self.rejected),
            "consumed_count": len(self.consumed),
            "rejected_count": len(self.rejected),
            "duplicate_request_ids": len(self.duplicate_request_ids),
            "missing_gap_ids": len(self.missing_gap_ids),
            "capture_allowed_count": sum(
                1 for item in self.consumed if item.capture_allowed
            ),
        }

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.skills.reobservation.consumption.v1",
            "source_report_schema": self.source_report_schema,
            "source_report_scene_id": self.source_report_scene_id,
            "source_report_scene_revision": (
                self.source_report_scene_revision
            ),
            "source_report_candidate_id": self.source_report_candidate_id,
            "consumed": [item.to_metadata() for item in self.consumed],
            "rejected": [item.to_metadata() for item in self.rejected],
            "duplicate_request_ids": list(self.duplicate_request_ids),
            "missing_gap_ids": list(self.missing_gap_ids),
            "warnings": list(self.warnings),
            "summary": self.summary,
            "generated_at_utc": self.generated_at_utc,
        }


class ReobservationRequestConsumer:
    """Validate and index 02A requests against their complete gaps."""

    def __init__(
        self,
        *,
        expected_candidate_id: Optional[str] = None,
        expected_scene_id: Optional[str] = None,
        expected_scene_revision: Optional[str] = None,
        expected_target_id: Optional[str] = None,
    ) -> None:
        self.expected_candidate_id = expected_candidate_id
        self.expected_scene_id = expected_scene_id
        self.expected_scene_revision = expected_scene_revision
        self.expected_target_id = expected_target_id

    def consume(
        self,
        report: EvidenceGapReport | Mapping[str, Any],
        *,
        source_occupancy_grid: Any = None,
    ) -> RequestConsumptionReport:
        if isinstance(report, EvidenceGapReport):
            parsed = report
        elif isinstance(report, Mapping):
            parsed = EvidenceGapReport.from_metadata(report)
        else:
            raise TypeError(
                "report must be an EvidenceGapReport or its persisted mapping"
            )

        observable_by_id = {gap.gap_id: gap for gap in parsed.gaps}
        unresolvable_by_id = {
            gap.gap_id: gap for gap in parsed.unresolvable_gaps
        }
        all_by_id = {**unresolvable_by_id, **observable_by_id}

        consumed: list[ConsumedReobservationRequest] = []
        rejected: list[RejectedReobservationRequest] = []
        duplicate_ids: set[str] = set()
        missing_gaps: set[str] = set()
        warnings: list[str] = []
        seen_request_payload: dict[str, str] = {}

        for request in parsed.reobservation_requests:
            payload = request.to_dict()
            canonical = _digest(payload)
            if request.request_id in seen_request_payload:
                duplicate_ids.add(request.request_id)
                if seen_request_payload[request.request_id] == canonical:
                    warnings.append(
                        f"DUPLICATE_REQUEST_ID:{request.request_id}"
                    )
                    continue
                rejected.append(
                    RejectedReobservationRequest(
                        request_id=request.request_id,
                        reasons=("DUPLICATE_REQUEST_ID_CONFLICT",),
                        request=payload,
                    )
                )
                continue
            seen_request_payload[request.request_id] = canonical

            reasons: list[str] = []
            if not request.request_id.strip():
                reasons.append("REQUEST_ID_MISSING")
            if request.status not in _OBSERVABLE_REQUEST_STATUSES:
                reasons.append(f"REQUEST_NOT_OBSERVABLE:{request.status}")
            if not request.gap_ids:
                reasons.append("GAP_IDS_MISSING")
            gaps: list[EvidenceGap] = []
            for gap_id in request.gap_ids:
                gap = all_by_id.get(gap_id)
                if gap is None:
                    missing_gaps.add(gap_id)
                    reasons.append(f"GAP_NOT_FOUND:{gap_id}")
                    continue
                if gap_id in unresolvable_by_id:
                    reasons.append(f"GAP_NOT_OBSERVABLE:{gap_id}")
                    continue
                gaps.append(gap)
            if not gaps and not reasons:
                reasons.append("NO_OBSERVABLE_GAP")

            expected_gap_type = _REQUEST_TYPE_GAP.get(request.request_type)
            if expected_gap_type is None:
                reasons.append(
                    f"UNKNOWN_REQUEST_TYPE:{request.request_type}"
                )
            elif gaps and not any(
                gap.gap_type == expected_gap_type for gap in gaps
            ):
                reasons.append("REQUEST_TYPE_GAP_MISMATCH")

            target_id = str(
                (request.target_entity or {}).get("target_id") or ""
            )
            if not target_id:
                reasons.append("TARGET_ID_MISSING")
            if (
                self.expected_target_id is not None
                and target_id != self.expected_target_id
            ):
                reasons.append(
                    "TARGET_ID_MISMATCH:"
                    f"{target_id}!={self.expected_target_id}"
                )
            if any(
                gap.affected_target_ids
                and target_id not in gap.affected_target_ids
                for gap in gaps
            ):
                reasons.append("GAP_TARGET_MISMATCH")

            if (
                self.expected_candidate_id is not None
                and request.candidate_id != self.expected_candidate_id
            ):
                reasons.append(
                    "CANDIDATE_ID_MISMATCH:"
                    f"{request.candidate_id}!={self.expected_candidate_id}"
                )
            if any(
                gap.affected_candidate_ids
                and request.candidate_id
                not in gap.affected_candidate_ids
                for gap in gaps
            ):
                reasons.append("GAP_CANDIDATE_MISMATCH")

            provenance = request.required_provenance or {}
            scene_id = (
                None
                if provenance.get("scene_id") in (None, "")
                else str(provenance["scene_id"])
            )
            coordinate_frame = (
                None
                if provenance.get("coordinate_frame") in (None, "")
                else str(provenance["coordinate_frame"])
            )
            if scene_id is None:
                reasons.append("REQUIRED_SCENE_ID_MISSING")
            elif (
                self.expected_scene_id is not None
                and scene_id != self.expected_scene_id
            ):
                reasons.append(
                    f"SCENE_ID_MISMATCH:{scene_id}!={self.expected_scene_id}"
                )
            if (
                self.expected_scene_revision is not None
                and request.scene_revision
                != self.expected_scene_revision
            ):
                reasons.append(
                    "SCENE_REVISION_MISMATCH:"
                    f"{request.scene_revision}!="
                    f"{self.expected_scene_revision}"
                )
            if coordinate_frame is None:
                reasons.append("COORDINATE_FRAME_MISSING")

            criteria = request.completion_criteria or {}
            if not criteria.get("required_evidence_type"):
                reasons.append("COMPLETION_CRITERIA_MISSING")
            conflict_gap_ids = tuple(
                gap.gap_id
                for gap in gaps
                if gap.gap_type == GapType.EVIDENCE_CONFLICT
            )
            capture_allowed = not conflict_gap_ids
            modalities = tuple(
                str(item) for item in request.required_sensor_modalities
            )
            if capture_allowed and not modalities:
                reasons.append("SENSOR_MODALITY_MISSING")

            source_frame = observation_source_frame(request)
            source_frame_known = source_frame is not None
            if not source_frame_known:
                warnings.append(
                    f"SOURCE_FRAME_UNKNOWN:{request.request_id}"
                )

            if reasons:
                rejected.append(
                    RejectedReobservationRequest(
                        request_id=request.request_id,
                        reasons=tuple(dict.fromkeys(reasons)),
                        request=payload,
                    )
                )
                continue

            prior_frames: set[int] = set()
            for value in (
                request.ego_frame_reference,
                *(
                    (criteria.get("requires_new_observation_after") or {})
                    .get("ego_frame"),
                    (criteria.get("requires_new_observation_after") or {})
                    .get("occupancy_frame_after"),
                ),
            ):
                if type(value) is int:
                    prior_frames.add(value)
            observation_region, region_recovery = _recover_observation_region(
                request, gaps, source_occupancy_grid
            )
            consumed.append(
                ConsumedReobservationRequest(
                    request_id=request.request_id,
                    request_type=request.request_type,
                    gap_ids=tuple(request.gap_ids),
                    gaps=tuple(gaps),
                    target_id=target_id,
                    target_entity=dict(request.target_entity),
                    target_region=dict(request.target_region),
                    candidate_id=request.candidate_id,
                    scene_revision=request.scene_revision,
                    scene_id=scene_id,
                    coordinate_frame=coordinate_frame,
                    blocking_nodes=tuple(request.blocking_nodes),
                    required_sensor_modalities=modalities,
                    required_provenance=dict(provenance),
                    completion_criteria=dict(criteria),
                    priority=request.priority,
                    original_status=request.status,
                    source_frame=source_frame,
                    source_frame_known=source_frame_known,
                    conflict_gap_ids=conflict_gap_ids,
                    capture_allowed=capture_allowed,
                    prior_frame_ids=tuple(sorted(prior_frames)),
                    observation_region=observation_region,
                    region_recovery=region_recovery,
                    provenance={
                        "source_report_scene_id": parsed.scene_id,
                        "source_report_scene_revision": (
                            parsed.scene_revision
                        ),
                        "source_report_candidate_id": parsed.candidate_id,
                        "gap_types": sorted(
                            {gap.gap_type for gap in gaps}
                        ),
                        "conflict_gap_ids": list(conflict_gap_ids),
                    },
                )
            )

        return RequestConsumptionReport(
            source_report_schema=str(
                parsed.provenance.get("schema", "")
            ),
            source_report_scene_id=parsed.scene_id,
            source_report_scene_revision=parsed.scene_revision,
            source_report_candidate_id=parsed.candidate_id,
            consumed=tuple(consumed),
            rejected=tuple(rejected),
            duplicate_request_ids=tuple(sorted(duplicate_ids)),
            missing_gap_ids=tuple(sorted(missing_gaps)),
            warnings=tuple(warnings),
        )


@dataclass(frozen=True)
class AssociationReport:
    status: str
    checks: Mapping[str, bool]
    failures: tuple[str, ...]
    source_frame: Optional[int]
    captured_frames: tuple[Mapping[str, Any], ...]
    evidence_sha256: tuple[str, ...]
    scene_id: str
    scene_revision: str
    coordinate_frame: str
    observed_modalities: tuple[str, ...]
    missing_modalities: tuple[str, ...]
    ego_actor_id: Optional[int]
    source_ego_actor_id: Optional[int]
    conflict_gap_ids: tuple[str, ...]
    generated_at_utc: str = field(default_factory=_utc_now)

    def to_metadata(self) -> dict:
        return {
            "schema": ASSOCIATION_SCHEMA,
            "status": self.status,
            "checks": dict(sorted(self.checks.items())),
            "failures": list(self.failures),
            "source_frame": self.source_frame,
            "captured_frames": [dict(item) for item in self.captured_frames],
            "evidence_sha256": list(self.evidence_sha256),
            "scene_id": self.scene_id,
            "scene_revision": self.scene_revision,
            "coordinate_frame": self.coordinate_frame,
            "observed_modalities": list(self.observed_modalities),
            "missing_modalities": list(self.missing_modalities),
            "ego_actor_id": self.ego_actor_id,
            "source_ego_actor_id": self.source_ego_actor_id,
            "conflict_gap_ids": list(self.conflict_gap_ids),
            "generated_at_utc": self.generated_at_utc,
        }


def associate_capture(
    consumed: ConsumedReobservationRequest,
    *,
    expected_ego_actor_id: Optional[int],
    captured_ego_actor_id: Optional[int],
    source_ego_actor_id: Optional[int],
    source_scene_id: str,
    captured_scene_id: str,
    source_scene_revision: str,
    captured_scene_revision: str,
    coordinate_frame: str,
    observed_modalities: Sequence[str],
    captured_frames: Sequence[Mapping[str, Any]],
    prior_evidence_sha256: Sequence[str] = (),
    file_sha256_check: Optional[Mapping[str, bool]] = None,
    captured_target_id: Optional[str] = None,
    captured_candidate_id: Optional[str] = None,
) -> AssociationReport:
    """Check new evidence against the request; never repairs a mismatch."""

    if not isinstance(consumed, ConsumedReobservationRequest):
        raise TypeError("consumed must be a ConsumedReobservationRequest")
    checks: dict[str, bool] = {}
    failures: list[str] = []

    def check(name: str, ok: bool, failure: str) -> None:
        checks[name] = bool(ok)
        if not ok:
            failures.append(failure)

    check(
        "conflict_gaps_absent",
        not consumed.conflict_gap_ids,
        "EVIDENCE_CONFLICT_UNRESOLVED",
    )
    check(
        "scene_id_matches",
        bool(source_scene_id) and captured_scene_id == source_scene_id,
        f"SCENE_ID_MISMATCH:{captured_scene_id}!={source_scene_id}",
    )
    check(
        "scene_revision_is_new",
        bool(captured_scene_revision)
        and captured_scene_revision != source_scene_revision,
        "SOURCE_SCENE_REVISION_REUSED",
    )
    check(
        "coordinate_frame_matches",
        bool(consumed.coordinate_frame)
        and coordinate_frame == consumed.coordinate_frame,
        f"COORDINATE_FRAME_MISMATCH:{coordinate_frame}!="
        f"{consumed.coordinate_frame}",
    )
    observed = tuple(dict.fromkeys(str(item) for item in observed_modalities))
    missing = tuple(
        item
        for item in consumed.required_sensor_modalities
        if item not in observed
    )
    check(
        "required_modalities_observed",
        not missing,
        "MISSING_MODALITY:" + ",".join(missing),
    )
    check(
        "ego_actor_expected",
        expected_ego_actor_id is not None,
        "EXPECTED_EGO_ACTOR_UNKNOWN",
    )
    check(
        "ego_actor_matches",
        expected_ego_actor_id is not None
        and captured_ego_actor_id == expected_ego_actor_id,
        f"EGO_ACTOR_MISMATCH:{captured_ego_actor_id}!="
        f"{expected_ego_actor_id}",
    )
    if consumed.target_id:
        check(
            "target_id_matches",
            captured_target_id in (None, consumed.target_id),
            f"CAPTURED_TARGET_MISMATCH:{captured_target_id}!="
            f"{consumed.target_id}",
        )
    if consumed.candidate_id:
        check(
            "candidate_id_matches",
            captured_candidate_id in (None, consumed.candidate_id),
            f"CAPTURED_CANDIDATE_MISMATCH:{captured_candidate_id}!="
            f"{consumed.candidate_id}",
        )

    frames = tuple(dict(item) for item in captured_frames)
    check("captured_frames_present", bool(frames), "NO_CAPTURED_FRAMES")
    sim_frames: list[int] = []
    timestamps: list[float] = []
    for frame in frames:
        sim_frame = frame.get("sim_frame")
        timestamp = frame.get("timestamp_s")
        if type(sim_frame) is not int or sim_frame < 0:
            failures.append("CAPTURED_FRAME_INVALID")
            checks["captured_frame_fields"] = False
            continue
        if type(timestamp) not in (int, float) or float(timestamp) < 0.0:
            failures.append("CAPTURED_TIMESTAMP_INVALID")
            checks["captured_frame_fields"] = False
            continue
        sim_frames.append(int(sim_frame))
        timestamps.append(float(timestamp))
    checks.setdefault("captured_frame_fields", True)
    newest = max(sim_frames) if sim_frames else None
    source_frame = consumed.source_frame
    check(
        "source_frame_known",
        source_frame is not None,
        "SOURCE_FRAME_UNKNOWN",
    )
    check(
        "new_frame_after_source",
        source_frame is not None
        and newest is not None
        and newest > source_frame,
        f"FRAME_NOT_NEWER:{newest}!={source_frame}",
    )
    check(
        "prior_frames_not_reused",
        all(
            frame not in set(consumed.prior_frame_ids)
            for frame in sim_frames
        ),
        "PRIOR_FRAME_REUSED",
    )
    check(
        "frame_ids_unique",
        len(set(sim_frames)) == len(sim_frames),
        "DUPLICATE_CAPTURED_FRAME",
    )
    check(
        "timestamps_monotonic",
        all(
            later >= earlier
            for earlier, later in zip(timestamps, timestamps[1:])
        ),
        "TIMESTAMP_DISORDERED",
    )

    evidence_sha = tuple(
        str(frame.get("sha256") or "") for frame in frames
    )
    check(
        "evidence_sha256_present",
        bool(evidence_sha) and all(_is_sha256(item) for item in evidence_sha),
        "EVIDENCE_SHA256_MISSING_OR_INVALID",
    )
    check(
        "evidence_sha256_unique",
        len(set(evidence_sha)) == len(evidence_sha),
        "DUPLICATE_EVIDENCE_WITHIN_CAPTURE",
    )
    check(
        "prior_evidence_not_reused",
        not (set(evidence_sha) & set(prior_evidence_sha256)),
        "DUPLICATE_EVIDENCE",
    )
    if file_sha256_check is not None:
        check(
            "file_sha256_matches",
            all(bool(value) for value in file_sha256_check.values()),
            "SHA256_MISMATCH",
        )

    status = (
        AssociationStatus.CONFLICT
        if consumed.conflict_gap_ids
        else (
            AssociationStatus.ASSOCIATED
            if not failures
            else AssociationStatus.UNASSOCIATED
        )
    )
    return AssociationReport(
        status=status,
        checks=checks,
        failures=tuple(dict.fromkeys(failures)),
        source_frame=source_frame,
        captured_frames=frames,
        evidence_sha256=evidence_sha,
        scene_id=captured_scene_id,
        scene_revision=captured_scene_revision,
        coordinate_frame=coordinate_frame,
        observed_modalities=observed,
        missing_modalities=missing,
        ego_actor_id=captured_ego_actor_id,
        source_ego_actor_id=source_ego_actor_id,
        conflict_gap_ids=consumed.conflict_gap_ids,
    )


@dataclass(frozen=True)
class ObservationResult:
    observation_id: str
    request_id: str
    gap_ids: tuple[str, ...]
    gap_metadata: tuple[Mapping[str, Any], ...]
    target_id: str
    candidate_id: str
    scene_id: str
    scene_revision: str
    source_scene_revision: str
    status: str
    observed_modalities: tuple[str, ...]
    missing_modalities: tuple[str, ...]
    source_frame: Optional[int]
    captured_frames: tuple[Mapping[str, Any], ...]
    ego_actor_id: Optional[int]
    source_ego_actor_id: Optional[int]
    ego_pose_before: Mapping[str, Any]
    ego_pose_after: Mapping[str, Any]
    sensor_provenance: tuple[Mapping[str, Any], ...]
    evidence_refs: tuple[Mapping[str, Any], ...]
    association_status: str
    association_checks: Mapping[str, bool]
    failure_reasons: tuple[str, ...]
    observation_plan: Mapping[str, Any]
    capture_provenance: Mapping[str, Any]
    created_at_utc: str = field(default_factory=_utc_now)

    def __post_init__(self) -> None:
        if self.status not in ObservationStatus.ALL:
            raise ValueError(f"unknown observation status {self.status!r}")
        if self.association_status not in AssociationStatus.ALL:
            raise ValueError(
                f"unknown association status {self.association_status!r}"
            )

    def to_metadata(self) -> dict:
        return {
            "schema": OBSERVATION_RESULT_SCHEMA,
            "observation_id": self.observation_id,
            "request_id": self.request_id,
            "gap_ids": list(self.gap_ids),
            "gap_metadata": [dict(item) for item in self.gap_metadata],
            "target_id": self.target_id,
            "candidate_id": self.candidate_id,
            "scene_id": self.scene_id,
            "scene_revision": self.scene_revision,
            "source_scene_revision": self.source_scene_revision,
            "status": self.status,
            "observed_modalities": list(self.observed_modalities),
            "missing_modalities": list(self.missing_modalities),
            "source_frame": self.source_frame,
            "captured_frames": [
                dict(item) for item in self.captured_frames
            ],
            "ego_actor_id": self.ego_actor_id,
            "source_ego_actor_id": self.source_ego_actor_id,
            "ego_pose_before": dict(self.ego_pose_before),
            "ego_pose_after": dict(self.ego_pose_after),
            "sensor_provenance": [
                dict(item) for item in self.sensor_provenance
            ],
            "evidence_refs": [dict(item) for item in self.evidence_refs],
            "association_status": self.association_status,
            "association_checks": dict(
                sorted(self.association_checks.items())
            ),
            "failure_reasons": list(self.failure_reasons),
            "observation_plan": dict(self.observation_plan),
            "capture_provenance": dict(self.capture_provenance),
            "created_at_utc": self.created_at_utc,
            "semantic_note": (
                "real re-observation record; not a request completion, not "
                "evidence fusion, not a boundary/occupancy verification"
            ),
        }

    def save(self, path: str | Any) -> Any:
        from pathlib import Path

        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(self.to_metadata(), indent=1, ensure_ascii=False)
            + "\n",
            encoding="utf-8",
        )
        return destination

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "ObservationResult":
        if payload.get("schema") not in (None, OBSERVATION_RESULT_SCHEMA):
            raise ValueError("unexpected observation result schema")
        return cls(
            observation_id=str(payload["observation_id"]),
            request_id=str(payload["request_id"]),
            gap_ids=tuple(str(item) for item in payload.get("gap_ids", ())),
            gap_metadata=tuple(
                dict(item)
                for item in payload.get("gap_metadata", ())
                if isinstance(item, Mapping)
            ),
            target_id=str(payload.get("target_id", "")),
            candidate_id=str(payload.get("candidate_id", "")),
            scene_id=str(payload.get("scene_id", "")),
            scene_revision=str(payload.get("scene_revision", "")),
            source_scene_revision=str(
                payload.get("source_scene_revision", "")
            ),
            status=str(payload["status"]),
            observed_modalities=tuple(
                str(item) for item in payload.get("observed_modalities", ())
            ),
            missing_modalities=tuple(
                str(item) for item in payload.get("missing_modalities", ())
            ),
            source_frame=(
                None
                if payload.get("source_frame") is None
                else int(payload["source_frame"])
            ),
            captured_frames=tuple(
                dict(item)
                for item in payload.get("captured_frames", ())
                if isinstance(item, Mapping)
            ),
            ego_actor_id=(
                None
                if payload.get("ego_actor_id") is None
                else int(payload["ego_actor_id"])
            ),
            source_ego_actor_id=(
                None
                if payload.get("source_ego_actor_id") is None
                else int(payload["source_ego_actor_id"])
            ),
            ego_pose_before=dict(payload.get("ego_pose_before") or {}),
            ego_pose_after=dict(payload.get("ego_pose_after") or {}),
            sensor_provenance=tuple(
                dict(item)
                for item in payload.get("sensor_provenance", ())
                if isinstance(item, Mapping)
            ),
            evidence_refs=tuple(
                dict(item)
                for item in payload.get("evidence_refs", ())
                if isinstance(item, Mapping)
            ),
            association_status=str(payload["association_status"]),
            association_checks={
                str(key): bool(value)
                for key, value in (
                    payload.get("association_checks") or {}
                ).items()
            },
            failure_reasons=tuple(
                str(item) for item in payload.get("failure_reasons", ())
            ),
            observation_plan=dict(payload.get("observation_plan") or {}),
            capture_provenance=dict(payload.get("capture_provenance") or {}),
            created_at_utc=str(payload.get("created_at_utc", "")),
        )

    @classmethod
    def load(cls, path: str | Any) -> "ObservationResult":
        from pathlib import Path

        return cls.from_metadata(
            json.loads(Path(path).read_text(encoding="utf-8"))
        )


def _scene_revision_compatibility_proof(
    *,
    association: AssociationReport,
    capture_provenance: Mapping[str, Any],
    scene_id: str,
    scene_revision: str,
    source_scene_revision: str,
    ego_actor_id: Optional[int],
    source_ego_actor_id: Optional[int],
) -> Optional[dict]:
    """Derive an explicit same-scene/new-frame compatibility proof.

    The proof is emitted only from real association evidence: same scene id,
    the request's source revision, a newer frame, all association checks true,
    and a capture that did not move or reset the Ego. It is scoped to the
    boundary/occupancy evidence and never changes either revision value.
    """

    if association.status != AssociationStatus.ASSOCIATED:
        return None
    if not association.checks or not all(association.checks.values()):
        return None
    if not scene_id or not scene_revision or not source_scene_revision:
        return None
    if scene_revision == source_scene_revision:
        return None
    if ego_actor_id is None or source_ego_actor_id is None:
        return None
    if association.source_frame is None:
        return None
    if association.conflict_gap_ids:
        return None
    if str(capture_provenance.get("scene_id") or "") != scene_id:
        return None
    if (
        str(capture_provenance.get("source_scene_revision") or "")
        != source_scene_revision
    ):
        return None
    if str(capture_provenance.get("scene_revision") or "") != scene_revision:
        return None
    if str(capture_provenance.get("vehicle_motion") or "") != "NONE":
        return None
    if capture_provenance.get("control_applied") is not False:
        return None
    if capture_provenance.get("set_transform_called") is not False:
        return None
    frame_ids = sorted(
        {
            int(item["sim_frame"])
            for item in association.captured_frames
            if type(item.get("sim_frame")) is int
        }
    )
    if not frame_ids or max(frame_ids) <= association.source_frame:
        return None
    return {
        "schema": "vln.skills.scene_revision_compatibility.v1",
        "scene_id": scene_id,
        "source_revision": source_scene_revision,
        "observed_revision": scene_revision,
        "proof": "observer_association_same_scene_new_frame",
        "trusted": True,
        "scope": ["boundary", "occupancy"],
        "source_frame": association.source_frame,
        "captured_frame_ids": frame_ids,
        "source_ego_actor_id": source_ego_actor_id,
        "ego_actor_id": ego_actor_id,
        "association_status": association.status,
        "association_checks": dict(sorted(association.checks.items())),
        "vehicle_motion": "NONE",
        "control_applied": False,
        "set_transform_called": False,
        "semantic_note": (
            "explicit same-scene/new-frame compatibility proof derived from "
            "real association checks; neither revision is rewritten"
        ),
    }


def build_observation_result(
    consumed: ConsumedReobservationRequest,
    *,
    plan_metadata: Mapping[str, Any],
    plan_status: str,
    capture: Mapping[str, Any],
    association: AssociationReport,
    ego_pose_before: Mapping[str, Any],
    ego_pose_after: Mapping[str, Any],
    scene_id: str,
    scene_revision: str,
    source_scene_revision: str,
    ego_actor_id: Optional[int],
    source_ego_actor_id: Optional[int],
) -> ObservationResult:
    """Assemble the persisted result; status is derived, never upgraded."""

    capture_failed = bool(capture.get("failed"))
    evidence_refs = tuple(
        dict(item) for item in capture.get("evidence_refs", ())
    )
    captured_frames = tuple(
        dict(item) for item in capture.get("captured_frames", ())
    )
    observed_modalities = tuple(
        str(item) for item in capture.get("observed_modalities", ())
    )
    missing_modalities = tuple(
        str(item)
        for item in capture.get("missing_modalities", ())
    )
    failure_reasons: list[str] = []
    failure_reasons.extend(str(item) for item in capture.get("failures", ()))
    failure_reasons.extend(association.failures)

    if plan_status in (
        "UNOBSERVABLE",
        "FAILED",
        "REQUIRES_VIEWPOINT_CHANGE",
    ):
        status = plan_status
    elif capture_failed:
        status = ObservationStatus.FAILED
    elif association.status == AssociationStatus.CONFLICT:
        status = ObservationStatus.UNOBSERVABLE
        failure_reasons.append("EVIDENCE_CONFLICT_UNRESOLVED")
    elif association.status == AssociationStatus.UNASSOCIATED:
        status = (
            ObservationStatus.PARTIAL
            if evidence_refs
            else ObservationStatus.FAILED
        )
    elif (
        plan_status == "OBSERVATION_FEASIBLE"
        and not missing_modalities
        and not capture.get("partial")
    ):
        status = ObservationStatus.OBSERVED
    else:
        status = ObservationStatus.PARTIAL

    payload = {
        "request_id": consumed.request_id,
        "gap_ids": list(consumed.gap_ids),
        "captured_frames": [
            {
                "sim_frame": item.get("sim_frame"),
                "frame_id": item.get("frame_id"),
                "sha256": item.get("sha256"),
            }
            for item in captured_frames
        ],
        "scene_revision": scene_revision,
        "modalities": list(observed_modalities),
    }
    observation_id = "obs-" + _digest(payload)[:16]
    capture_provenance = dict(capture.get("provenance") or {})
    compatibility = _scene_revision_compatibility_proof(
        association=association,
        capture_provenance=capture_provenance,
        scene_id=scene_id,
        scene_revision=scene_revision,
        source_scene_revision=source_scene_revision,
        ego_actor_id=ego_actor_id,
        source_ego_actor_id=source_ego_actor_id,
    )
    if compatibility is not None:
        capture_provenance["scene_revision_compatibility"] = compatibility

    return ObservationResult(
        observation_id=observation_id,
        request_id=consumed.request_id,
        gap_ids=consumed.gap_ids,
        gap_metadata=tuple(gap.to_dict() for gap in consumed.gaps),
        target_id=consumed.target_id,
        candidate_id=consumed.candidate_id,
        scene_id=scene_id,
        scene_revision=scene_revision,
        source_scene_revision=source_scene_revision,
        status=status,
        observed_modalities=observed_modalities,
        missing_modalities=missing_modalities,
        source_frame=association.source_frame,
        captured_frames=captured_frames,
        ego_actor_id=ego_actor_id,
        source_ego_actor_id=source_ego_actor_id,
        ego_pose_before=dict(ego_pose_before),
        ego_pose_after=dict(ego_pose_after),
        sensor_provenance=tuple(
            dict(item) for item in capture.get("sensor_provenance", ())
        ),
        evidence_refs=evidence_refs,
        association_status=association.status,
        association_checks=association.checks,
        failure_reasons=tuple(dict.fromkeys(failure_reasons)),
        observation_plan=dict(plan_metadata),
        capture_provenance=capture_provenance,
    )