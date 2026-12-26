"""CAP-15-06-03-05: Planner UNKNOWN footprint -> observation requirements.

The joint planner certifies a connector by auditing the occupancy grid under
every sampled footprint (:func:`vln.carla.scene_approach_planning._cell_audit`).
When those cells are ``UNKNOWN`` the connector is blocked even though its
geometry is fine. This module turns the planner's real per-pose footprint
audit into an explicit **observation requirement** so the system can decide
*which* missing evidence is worth acquiring instead of guessing.

Two things are deliberately separated:

* **observable** UNKNOWN cells -- causes that a fresh production probe from a
  different origin (or a larger capture) can plausibly resolve;
* **structural** UNKNOWN cells -- causes that are *not* resolvable by adding
  viewpoints (e.g. an unresolved object mesh, an ambiguous confirmed-object
  bbox, an unattributed ground hit). These stay ``UNKNOWN`` and are reported
  with the evidence they actually need. They are never promoted to ``CLEAR``.

The module is pure: it reads a ``JointParkingPlan`` metadata dict plus a
:class:`~vln.carla.runtime_occupancy.RuntimeOccupancySnapshot` and returns
plain records. It never imports CARLA, never fabricates a status and never
picks a bay-specific coordinate; region/target selection is derived from the
planner's own sampled footprints.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

from vln.carla.north_w6_f_merge import merge_cell_status
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)

__all__ = [
    "CATEGORY_COVERAGE_GAP",
    "CATEGORY_OBSERVABLE_REPROBE",
    "CATEGORY_STRUCTURAL_GEOMETRY",
    "CATEGORY_UNCLASSIFIED",
    "CandidateObservationRequirement",
    "ObservationMergeResult",
    "PlannerObservationRequirements",
    "UnknownCauseClass",
    "build_planner_observation_requirements",
    "classify_unknown_cause",
    "focused_region_polygon",
    "merge_observation_into_grid",
]

CATEGORY_OBSERVABLE_REPROBE = "OBSERVABLE_REPROBE"
CATEGORY_COVERAGE_GAP = "COVERAGE_GAP"
CATEGORY_STRUCTURAL_GEOMETRY = "STRUCTURAL_GEOMETRY"
CATEGORY_UNCLASSIFIED = "UNCLASSIFIED_CONSERVATIVE"

#: Conservative category ordering used when one cell carries several causes.
_CATEGORY_PRIORITY = {
    CATEGORY_STRUCTURAL_GEOMETRY: 3,
    CATEGORY_UNCLASSIFIED: 2,
    CATEGORY_COVERAGE_GAP: 1,
    CATEGORY_OBSERVABLE_REPROBE: 0,
}

_AREA_STEP_EPS = 1e-9


@dataclass(frozen=True)
class UnknownCauseClass:
    """How one UNKNOWN cause may (not) be resolved."""

    cause: str
    category: str
    observable: bool
    camera_relevant: bool
    required_evidence: str

    def to_metadata(self) -> dict:
        return {
            "cause": self.cause,
            "category": self.category,
            "observable": self.observable,
            "camera_relevant": self.camera_relevant,
            "required_evidence": self.required_evidence,
        }


def classify_unknown_cause(cause: Optional[str]) -> UnknownCauseClass:
    """Classify a production occupancy UNKNOWN cause.

    The connector grid is measured by the production read-only ray-cast
    capture, so ``camera_relevant`` is ``False`` for every geometric cause:
    an RGB frame plus a language model cannot add measured occupancy evidence
    to that grid. Only the capture/probe evidence can, and the caller must
    still run it through the production fusion. Unknown vocabulary stays
    ``UNCLASSIFIED_CONSERVATIVE`` so it can never be silently cleared.
    """

    text = "" if cause is None else str(cause)
    if text == "DYNAMIC_ACTOR_OVERLAP_UNVERIFIED_STATIC_SPACE":
        return UnknownCauseClass(
            text,
            CATEGORY_OBSERVABLE_REPROBE,
            True,
            False,
            "re-probe the cell once the overlapping dynamic actor no longer "
            "occupies it",
        )
    if text == "DUPLICATE_PROBE_CONFLICT":
        return UnknownCauseClass(
            text,
            CATEGORY_OBSERVABLE_REPROBE,
            True,
            False,
            "re-probe the cell to resolve a duplicate-probe disagreement",
        )
    if text in (
        "QUERY_ORIGIN_INSIDE_GEOMETRY",
        "GROUND_EVIDENCE_INVALID:QUERY_ORIGIN_INSIDE_GEOMETRY",
        "HORIZONTAL_EVIDENCE_UNKNOWN:HORIZONTAL_QUERY_ERROR_OR_ORIGIN_INSIDE_GEOMETRY",
    ):
        return UnknownCauseClass(
            text,
            CATEGORY_OBSERVABLE_REPROBE,
            True,
            False,
            "re-probe from a probe origin that is not inside scene geometry",
        )
    if text == "HORIZONTAL_EVIDENCE_UNKNOWN:TARGETED_OBJECT_MESH_UNRESOLVED":
        return UnknownCauseClass(
            text,
            CATEGORY_STRUCTURAL_GEOMETRY,
            False,
            False,
            "production object-mesh / geometric evidence; a new viewpoint "
            "cannot resolve an unparsed mesh",
        )
    if text == "HORIZONTAL_EVIDENCE_UNKNOWN:CONFIRMED_OBJECT_BBOX_OVERLAPS_CELL_SQUARE":
        return UnknownCauseClass(
            text,
            CATEGORY_STRUCTURAL_GEOMETRY,
            False,
            False,
            "resolve whether the confirmed object's bbox actually occupies the "
            "cell (mesh/volume evidence)",
        )
    if text in (
        "GROUND_EVIDENCE_INVALID:UNATTRIBUTED_GROUND_HIT",
        "GROUND_EVIDENCE_INVALID:GROUND_MISS",
    ):
        return UnknownCauseClass(
            text,
            CATEGORY_STRUCTURAL_GEOMETRY,
            False,
            False,
            "attributed ground-surface evidence",
        )
    if text in (
        "BODY_HIT_UNATTRIBUTED_OR_NON_VOLUMETRIC",
        "VERTICAL_COLUMN_NOT_CLEAR",
        "NOT_PROCESSED",
        "TARGETED_BODY_HEIGHT_HIT_IN_CELL",
    ) or text.startswith("VERTICAL_") or text.startswith("ENVELOPE_"):
        return UnknownCauseClass(
            text,
            CATEGORY_STRUCTURAL_GEOMETRY,
            False,
            False,
            "attributed structural geometry evidence",
        )
    return UnknownCauseClass(
        text,
        CATEGORY_UNCLASSIFIED,
        False,
        False,
        "unclassified cause kept UNKNOWN until production evidence explains it",
    )


@dataclass(frozen=True)
class CandidateObservationRequirement:
    """Observation requirement derived from one connector's pose audit."""

    candidate_id: str
    family_id: Optional[str]
    endpoint_id: Optional[str]
    classification: str
    path_length_m: Optional[float]
    pose_count: Optional[int]
    unknown_pose_count: int
    outside_coverage_pose_count: int
    known_obstacle_pose_count: int
    endpoint_footprint_status: Optional[str]
    unknown_cells: tuple[tuple[int, int], ...]
    cause_classes: tuple[UnknownCauseClass, ...]
    cause_cells: Mapping[str, tuple[tuple[int, int], ...]]
    category_cells: Mapping[str, tuple[tuple[int, int], ...]]
    world_bounds_m: Optional[tuple[float, float, float, float]]
    unknown_pose_refs: tuple[Mapping[str, Any], ...]
    actionable: bool
    reasons: tuple[str, ...] = ()

    def to_metadata(self) -> dict:
        return {
            "candidate_id": self.candidate_id,
            "family_id": self.family_id,
            "endpoint_id": self.endpoint_id,
            "classification": self.classification,
            "path_length_m": self.path_length_m,
            "pose_count": self.pose_count,
            "unknown_pose_count": self.unknown_pose_count,
            "outside_coverage_pose_count": self.outside_coverage_pose_count,
            "known_obstacle_pose_count": self.known_obstacle_pose_count,
            "endpoint_footprint_status": self.endpoint_footprint_status,
            "unknown_cell_count": len(self.unknown_cells),
            "unknown_cells": [[ix, iy] for ix, iy in self.unknown_cells],
            "cause_classes": [item.to_metadata() for item in self.cause_classes],
            "cause_cells": {
                cause: [[ix, iy] for ix, iy in cells]
                for cause, cells in self.cause_cells.items()
            },
            "category_cells": {
                category: [[ix, iy] for ix, iy in cells]
                for category, cells in self.category_cells.items()
            },
            "world_bounds_m": (
                None
                if self.world_bounds_m is None
                else [round(value, 6) for value in self.world_bounds_m]
            ),
            "unknown_pose_refs": [dict(ref) for ref in self.unknown_pose_refs],
            "actionable": self.actionable,
            "reasons": list(self.reasons),
        }


@dataclass(frozen=True)
class PlannerObservationRequirements:
    """All per-candidate requirements plus a deterministic primary choice."""

    requirements: tuple[CandidateObservationRequirement, ...]
    primary_candidate_id: Optional[str]
    cause_summary: Mapping[str, Any]
    category_summary: Mapping[str, int]
    reasons: tuple[str, ...] = ()

    @property
    def has_actionable(self) -> bool:
        return any(item.actionable for item in self.requirements)

    def primary(self) -> Optional[CandidateObservationRequirement]:
        for item in self.requirements:
            if item.candidate_id == self.primary_candidate_id:
                return item
        return None

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.planner_observation_requirements.v1",
            "primary_candidate_id": self.primary_candidate_id,
            "has_actionable": self.has_actionable,
            "cause_summary": dict(self.cause_summary),
            "category_summary": dict(self.category_summary),
            "requirements": [item.to_metadata() for item in self.requirements],
            "reasons": list(self.reasons),
        }


def _cell_cause(
    snapshot: Any, ix: int, iy: int
) -> tuple[str, ...]:
    causes: list[str] = []
    for evidence in snapshot.evidence_for(ix, iy):
        if evidence.status != STATUS_UNKNOWN:
            continue
        if evidence.cause is None:
            continue
        if evidence.cause not in causes:
            causes.append(str(evidence.cause))
    return tuple(causes)


def _worst_category(categories: Sequence[str]) -> Optional[str]:
    if not categories:
        return None
    return max(categories, key=lambda item: _CATEGORY_PRIORITY.get(item, 2))


def _decode_cells(
    connector: Mapping[str, Any], grid: CellGrid
) -> tuple[tuple[int, int], ...]:
    cells: set[tuple[int, int]] = set()
    for value in connector.get("unknown_cell_indices") or ():
        index = int(value)
        if 0 <= index < grid.nx * grid.ny:
            cells.add((index % grid.nx, index // grid.nx))
    for record in connector.get("pose_checks") or ():
        for name in record.get("unknown_cells") or ():
            text = str(name)
            if not text.startswith("x") or "_y" not in text:
                continue
            left, right = text[1:].split("_y", 1)
            try:
                ix, iy = int(left), int(right)
            except ValueError:
                continue
            if 0 <= ix < grid.nx and 0 <= iy < grid.ny:
                cells.add((ix, iy))
    return tuple(sorted(cells))


def _unknown_pose_refs(
    connector: Mapping[str, Any], limit: int
) -> tuple[Mapping[str, Any], ...]:
    refs: list[Mapping[str, Any]] = []
    for record in connector.get("pose_checks") or ():
        if str(record.get("cell_status")) != STATUS_UNKNOWN:
            continue
        refs.append(
            {
                "index": record.get("index"),
                "station_m": record.get("station_m"),
                "x_m": record.get("x_m"),
                "y_m": record.get("y_m"),
                "yaw_deg": record.get("yaw_deg"),
                "unknown_cells": list(record.get("unknown_cells") or ()),
            }
        )
        if len(refs) >= limit:
            break
    return tuple(refs)


def build_planner_observation_requirements(
    plan_metadata: Mapping[str, Any],
    occupancy_snapshot: Any,
    *,
    max_unknown_pose_refs: int = 25,
) -> PlannerObservationRequirements:
    """Extract observation requirements from a joint plan's pose audit."""

    grid = occupancy_snapshot.cells
    origin_x = grid.origin_x
    origin_y = grid.origin_y
    step = grid.step_m
    requirements: list[CandidateObservationRequirement] = []
    cause_counts: dict[str, int] = {}
    cause_class_map: dict[str, UnknownCauseClass] = {}
    category_counts: dict[str, int] = {}
    reasons: list[str] = []

    for candidate in plan_metadata.get("candidates") or ():
        connector = candidate.get("connector") or {}
        unknown_cells = _decode_cells(connector, grid)
        if not unknown_cells:
            continue
        cause_cells: dict[str, list[tuple[int, int]]] = {}
        category_cells: dict[str, set[tuple[int, int]]] = {}
        cause_classes: list[UnknownCauseClass] = []
        seen_causes: set[str] = set()
        for ix, iy in unknown_cells:
            causes = _cell_cause(occupancy_snapshot, ix, iy)
            if not causes:
                causes = ("UNATTRIBUTED_UNKNOWN",)
            categories = []
            for cause in causes:
                info = cause_class_map.get(cause)
                if info is None:
                    info = classify_unknown_cause(cause)
                    cause_class_map[cause] = info
                categories.append(info.category)
                cause_cells.setdefault(cause, []).append((ix, iy))
                cause_counts[cause] = cause_counts.get(cause, 0) + 1
                if cause not in seen_causes:
                    cause_classes.append(info)
                    seen_causes.add(cause)
            worst = _worst_category(categories) or CATEGORY_UNCLASSIFIED
            category_cells.setdefault(worst, set()).add((ix, iy))
            category_counts[worst] = category_counts.get(worst, 0) + 1

        categories_present = set(category_cells)
        structural = CATEGORY_STRUCTURAL_GEOMETRY in categories_present or (
            CATEGORY_UNCLASSIFIED in categories_present
        )
        outside = int(connector.get("outside_coverage_pose_count") or 0)
        coverage_gap = outside > 0
        # A cell is only actionable when nothing structural/unclassified
        # explains it. Coverage gaps (poses outside the captured grid) are
        # actionable only when they are the sole remaining blocker.
        actionable = (not structural) and (
            CATEGORY_OBSERVABLE_REPROBE in categories_present or coverage_gap
        )

        xs: list[float] = []
        ys: list[float] = []
        for ix, iy in unknown_cells:
            xs.extend(
                (
                    origin_x + ix * step - 0.5 * step,
                    origin_x + ix * step + 0.5 * step,
                )
            )
            ys.extend(
                (
                    origin_y + iy * step - 0.5 * step,
                    origin_y + iy * step + 0.5 * step,
                )
            )
        world_bounds = (
            (min(xs), max(xs), min(ys), max(ys)) if xs else None
        )
        req_reasons: list[str] = []
        if structural:
            req_reasons.append("structural_geometry_unknown")
        if coverage_gap:
            req_reasons.append("poses_outside_occupancy_coverage")
        requirements.append(
            CandidateObservationRequirement(
                candidate_id=str(candidate.get("candidate_id")),
                family_id=connector.get("family_id"),
                endpoint_id=(candidate.get("staging_pose") or {}).get("endpoint_id"),
                classification=str(candidate.get("classification") or ""),
                path_length_m=connector.get("path_length_m"),
                pose_count=connector.get("pose_count"),
                unknown_pose_count=int(
                    connector.get("unknown_pose_count") or 0
                ),
                outside_coverage_pose_count=outside,
                known_obstacle_pose_count=int(
                    connector.get("known_obstacle_pose_count") or 0
                ),
                endpoint_footprint_status=connector.get(
                    "endpoint_footprint_status"
                ),
                unknown_cells=unknown_cells,
                cause_classes=tuple(cause_classes),
                cause_cells={
                    cause: tuple(cells)
                    for cause, cells in cause_cells.items()
                },
                category_cells={
                    category: tuple(sorted(cells))
                    for category, cells in category_cells.items()
                },
                world_bounds_m=world_bounds,
                unknown_pose_refs=_unknown_pose_refs(
                    connector, max_unknown_pose_refs
                ),
                actionable=actionable,
                reasons=tuple(req_reasons),
            )
        )

    primary = _select_primary(requirements)
    if not requirements:
        reasons.append("no_planner_candidate_reported_unknown_cells")
    summary = {
        cause: {
            "count": cause_counts.get(cause, 0),
            "category": cause_class_map[cause].category,
            "observable": cause_class_map[cause].observable,
            "required_evidence": cause_class_map[cause].required_evidence,
        }
        for cause in sorted(cause_class_map)
    }
    return PlannerObservationRequirements(
        requirements=tuple(requirements),
        primary_candidate_id=None if primary is None else primary.candidate_id,
        cause_summary=summary,
        category_summary={key: category_counts[key] for key in sorted(category_counts)},
        reasons=tuple(reasons),
    )


def _select_primary(
    requirements: Sequence[CandidateObservationRequirement],
) -> Optional[CandidateObservationRequirement]:
    actionable = [item for item in requirements if item.actionable]
    pool = actionable or list(requirements)
    if not pool:
        return None
    return min(
        pool,
        key=lambda item: (
            len(item.unknown_cells),
            item.path_length_m if item.path_length_m is not None else math.inf,
            item.candidate_id,
        ),
    )


def focused_region_polygon(
    requirement: CandidateObservationRequirement,
    *,
    margin_m: float = 1.0,
) -> Optional[tuple[tuple[float, float], ...]]:
    """Axis-aligned capture polygon around the required footprint cells."""

    bounds = requirement.world_bounds_m
    if bounds is None:
        return None
    x_min, x_max, y_min, y_max = bounds
    margin = max(0.0, float(margin_m))
    return (
        (x_min - margin, y_min - margin),
        (x_max + margin, y_min - margin),
        (x_max + margin, y_max + margin),
        (x_min - margin, y_max + margin),
    )


@dataclass(frozen=True)
class ObservationMergeResult:
    """Outcome of merging a focused observation into the primary grid."""

    cells: CellGrid
    transitions: tuple[Mapping[str, Any], ...]
    counts_before: Mapping[str, int]
    counts_after: Mapping[str, int]
    observed_cell_count: int
    merged_cell_count: int
    conflict_count: int
    stale: bool
    reasons: tuple[str, ...] = field(default_factory=tuple)
    compatible: bool = True
    compatibility_checks: Mapping[str, Any] = field(default_factory=dict)

    @property
    def changed(self) -> bool:
        return self.merged_cell_count > 0

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.observation_merge.v1",
            "counts_before": dict(self.counts_before),
            "counts_after": dict(self.counts_after),
            "observed_cell_count": self.observed_cell_count,
            "merged_cell_count": self.merged_cell_count,
            "conflict_count": self.conflict_count,
            "changed": self.changed,
            "stale": self.stale,
            "compatible": self.compatible,
            "compatibility_checks": dict(self.compatibility_checks),
            "transitions": [dict(item) for item in self.transitions],
            "reasons": list(self.reasons),
        }


def _status_counts(grid: CellGrid) -> dict[str, int]:
    counts = {STATUS_CLEAR: 0, STATUS_KNOWN: 0, STATUS_UNKNOWN: 0}
    for status in grid.statuses:
        counts[status] = counts.get(status, 0) + 1
    return counts


_COMPAT_TOL = 1e-6


def _check_merge_compatibility(
    primary_snapshot: Any, observation_snapshot: Any
) -> tuple[bool, tuple[str, ...], dict[str, Any]]:
    """Validate identity/geometry before any cell is written.

    A mismatch must never be discovered after a partial merge, and a half-cell
    offset must never be resolved with a floating-point ``round`` tie-break.
    """

    primary = primary_snapshot.cells
    observation = observation_snapshot.cells
    checks: dict[str, Any] = {
        "primary_scene_id": getattr(primary_snapshot, "scene_id", None),
        "observation_scene_id": getattr(observation_snapshot, "scene_id", None),
        "primary_grid": primary.to_metadata(),
        "observation_grid": observation.to_metadata(),
    }
    reasons: list[str] = []
    primary_scene = str(getattr(primary_snapshot, "scene_id", "") or "")
    observation_scene = str(getattr(observation_snapshot, "scene_id", "") or "")
    if not primary_scene or not observation_scene:
        reasons.append("MERGE_SCENE_IDENTITY_UNAVAILABLE")
    elif primary_scene != observation_scene:
        reasons.append(
            "MERGE_SCENE_IDENTITY_MISMATCH:"
            f"{primary_scene}!={observation_scene}"
        )
    if abs(float(primary.step_m) - float(observation.step_m)) > _COMPAT_TOL:
        reasons.append(
            "MERGE_GRID_STEP_MISMATCH:"
            f"{primary.step_m}!={observation.step_m}"
        )
    else:
        for axis, primary_origin, observation_origin in (
            ("x", primary.origin_x, observation.origin_x),
            ("y", primary.origin_y, observation.origin_y),
        ):
            offset = (float(observation_origin) - float(primary_origin)) / float(
                primary.step_m
            )
            nearest = round(offset)
            residual = abs(offset - nearest)
            checks[f"{axis}_cell_offset"] = {
                "raw": round(offset, 9),
                "nearest_integer": int(nearest),
                "residual": round(residual, 9),
            }
            if residual <= _COMPAT_TOL:
                continue
            if abs(residual - 0.5) <= 1e-4:
                reasons.append(
                    f"MERGE_AMBIGUOUS_HALF_CELL_MAPPING:{axis}:{offset:.6f}"
                )
            else:
                reasons.append(
                    f"MERGE_GRID_ORIGIN_NOT_ALIGNED:{axis}:{offset:.6f}"
                )
    for name, grid in (("primary", primary), ("observation", observation)):
        if grid.nx <= 0 or grid.ny <= 0:
            reasons.append(f"MERGE_{name.upper()}_GRID_EMPTY")
        if not (grid.coverage_bounds[0] < grid.coverage_bounds[1]):
            reasons.append(f"MERGE_{name.upper()}_GRID_GEOMETRY_INVALID")
    return (not reasons), tuple(reasons), checks


def merge_observation_into_grid(
    primary_snapshot: Any,
    observation_snapshot: Any,
    *,
    max_transitions: int = 2000,
) -> ObservationMergeResult:
    """Conservatively merge a focused observation into the primary grid.

    Only production-accepted ``CLEAR`` / ``KNOWN`` observation cells are
    merged; ``UNKNOWN`` observation cells never invalidate existing evidence.
    The production merge rule (:func:`vln.carla.north_w6_f_merge.merge_cell_status`)
    governs every transition, so a known obstacle is never downgraded and a
    stale observation is rejected outright.
    """

    primary = primary_snapshot.cells
    observation = observation_snapshot.cells
    before = _status_counts(primary)
    compatible, compatibility_reasons, compatibility_checks = (
        _check_merge_compatibility(primary_snapshot, observation_snapshot)
    )
    if not compatible:
        return ObservationMergeResult(
            cells=primary,
            transitions=(),
            counts_before=before,
            counts_after=dict(before),
            observed_cell_count=0,
            merged_cell_count=0,
            conflict_count=0,
            stale=False,
            reasons=compatibility_reasons,
            compatible=False,
            compatibility_checks=compatibility_checks,
        )
    reasons: list[str] = []
    stale = False
    primary_time = str(getattr(primary_snapshot, "captured_at_utc", ""))
    observation_time = str(getattr(observation_snapshot, "captured_at_utc", ""))
    if (
        primary_time
        and observation_time
        and observation_time <= primary_time
    ):
        stale = True
        reasons.append("STALE_OBSERVATION_NOT_NEWER_THAN_PRIMARY")

    statuses = list(primary.statuses)
    transitions: list[Mapping[str, Any]] = []
    merged = 0
    conflicts = 0
    observed = 0
    if not stale:
        for iy in range(observation.ny):
            for ix in range(observation.nx):
                new_status = observation.status(ix, iy)
                if new_status not in (STATUS_CLEAR, STATUS_KNOWN):
                    continue
                world_x = observation.origin_x + ix * observation.step_m
                world_y = observation.origin_y + iy * observation.step_m
                pix = int(round((world_x - primary.origin_x) / primary.step_m))
                piy = int(round((world_y - primary.origin_y) / primary.step_m))
                if not (0 <= pix < primary.nx and 0 <= piy < primary.ny):
                    continue
                observed += 1
                index = primary.index(pix, piy)
                old_status = statuses[index]
                new_merged, conflict = merge_cell_status(old_status, new_status)
                if new_merged != old_status:
                    statuses[index] = new_merged
                    merged += 1
                    if len(transitions) < max_transitions:
                        cause = None
                        for evidence in observation_snapshot.evidence_for(ix, iy):
                            if evidence.status == new_status:
                                cause = evidence.cause
                                break
                        transitions.append(
                            {
                                "ix": pix,
                                "iy": piy,
                                "old_status": old_status,
                                "observation_status": new_status,
                                "new_status": new_merged,
                                "observation_cause": cause,
                                "conflict": conflict,
                            }
                        )
                if conflict:
                    conflicts += 1

    merged_grid = CellGrid(
        origin_x=primary.origin_x,
        origin_y=primary.origin_y,
        step_m=primary.step_m,
        nx=primary.nx,
        ny=primary.ny,
        statuses=tuple(statuses),
    )
    after = _status_counts(merged_grid)
    return ObservationMergeResult(
        cells=merged_grid,
        transitions=tuple(transitions),
        counts_before=before,
        counts_after=after,
        observed_cell_count=observed,
        merged_cell_count=merged,
        conflict_count=conflicts,
        stale=stale,
        reasons=tuple(reasons),
        compatible=True,
        compatibility_checks=compatibility_checks,
    )