"""Live runtime-observation checkpoint decisions.

One graph task keeps its pre-composed plan; this module turns a runtime
occupancy observation into an explicit, traceable decision:

``CONTINUE``    the target is still clear and no new UNKNOWN appeared;
``REOBSERVE``   UNKNOWN increased or the target cannot be judged safely;
``REPLAN``      the target is OCCUPIED / the safe path condition changed;
``SAFE_STOP``   identity conflict, capture failure or inconsistent geometry.

The checkpoint re-derives the ``SceneTargetBundle`` and re-composes a graph to
record the plan that *would* be used; it does not replace the running graph
(dynamic graph replacement is out of scope). Observations keep their view,
coverage, timestamp and source.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping, Optional

from vln.carla.scene_target_geometry import (
    SLOT_OCCUPANCY_CLEAR,
    SLOT_OCCUPANCY_OCCUPIED,
    SLOT_OCCUPANCY_OUTSIDE,
    SLOT_OCCUPANCY_UNKNOWN,
    DerivedSlot,
)
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)

from .composer import ParkingTaskSpec, TaskConstraints, VehicleSnapshot
from .registry import SkillRegistry
from .scene_pipeline import (
    SceneTargetBundle,
    compose_scene_graph,
    derive_scene_target_bundle,
)

__all__ = [
    "DECISION_CONTINUE",
    "decision_blocks_execution",
    "decision_node_outcome",
    "DECISION_REOBSERVE",
    "DECISION_REPLAN",
    "DECISION_SAFE_STOP",
    "RuntimeObservationCheckpoint",
    "RuntimeObservationDecision",
    "decide_runtime_observation",
    "occupancy_grid_of",
    "run_runtime_observation_checkpoint",
]

_CHECKPOINT_ROLES = ("baseline", "decision")

DECISION_CONTINUE = "CONTINUE"
DECISION_REOBSERVE = "REOBSERVE"
DECISION_REPLAN = "REPLAN"
DECISION_SAFE_STOP = "SAFE_STOP"
DECISIONS = (
    DECISION_CONTINUE,
    DECISION_REOBSERVE,
    DECISION_REPLAN,
    DECISION_SAFE_STOP,
)


def decision_blocks_execution(policy: str, action: str) -> bool:
    """Whether a runtime decision must stop the current graph node.

    ``off`` never reaches this checkpoint; ``advisory`` only records the
    decision and keeps the pre-composed graph; ``enforce`` holds/stops on every
    non-CONTINUE decision.
    """

    if policy not in ("off", "advisory", "enforce"):
        raise ValueError(f"unknown runtime observation policy {policy!r}")
    if action not in DECISIONS:
        raise ValueError(f"unknown runtime decision {action!r}")
    return policy == "enforce" and action != DECISION_CONTINUE


def decision_node_outcome(action: str) -> str:
    """Map a decision onto the graph failure vocabulary used by branches."""

    if action == DECISION_CONTINUE:
        return "OK"
    if action == DECISION_REOBSERVE:
        return "UNKNOWN"
    if action in (DECISION_REPLAN, DECISION_SAFE_STOP):
        return "SAFE_STOP"
    raise ValueError(f"unknown runtime decision {action!r}")


def _slot_summary(slot: Optional[DerivedSlot]) -> dict:
    if slot is None:
        return {"slot_id": None, "occupancy": None, "entry": None}
    return {
        "slot_id": slot.slot_id,
        "occupancy": slot.occupancy_status,
        "entry": slot.entry_status,
        "geometry": slot.geometry_status,
    }


def occupancy_grid_of(bundle: SceneTargetBundle) -> Optional[CellGrid]:
    """The measured cell grid a bundle carries, if any.

    Runtime bundles keep the real grid so a later observation can be compared
    cell by cell; an inventory-derived baseline keeps its measured grid in
    ``inventory.inputs``.
    """

    if not isinstance(bundle, SceneTargetBundle):
        raise TypeError("bundle must be a SceneTargetBundle")
    if bundle.occupancy_grid is not None:
        return bundle.occupancy_grid
    inputs = bundle.inventory.inputs
    return None if inputs is None else inputs.cells


def _grid_geometry(grid: CellGrid) -> tuple[float, float, float, int, int]:
    return (
        round(float(grid.origin_x), 6),
        round(float(grid.origin_y), 6),
        round(float(grid.step_m), 6),
        int(grid.nx),
        int(grid.ny),
    )


def _grid_delta(baseline_grid: CellGrid, runtime_grid: CellGrid) -> dict:
    """Cell-by-cell change counts between two identically shaped grids."""

    counts = {
        "newly_occupied": 0,
        "removed": 0,
        "changed": 0,
        "unknown_before": 0,
        "unknown_after": 0,
        "clear_before": 0,
        "clear_after": 0,
        "occupied_before": 0,
        "occupied_after": 0,
    }
    for before, after in zip(baseline_grid.statuses, runtime_grid.statuses):
        if before == STATUS_UNKNOWN:
            counts["unknown_before"] += 1
        elif before == STATUS_KNOWN:
            counts["occupied_before"] += 1
        else:
            counts["clear_before"] += 1
        if after == STATUS_UNKNOWN:
            counts["unknown_after"] += 1
        elif after == STATUS_KNOWN:
            counts["occupied_after"] += 1
        else:
            counts["clear_after"] += 1
        if before != after:
            counts["changed"] += 1
        if before != STATUS_KNOWN and after == STATUS_KNOWN:
            counts["newly_occupied"] += 1
        elif before == STATUS_KNOWN and after != STATUS_KNOWN:
            counts["removed"] += 1
    return counts


def _facts_summary(bundle: SceneTargetBundle) -> dict:
    facts = bundle.facts
    grid = occupancy_grid_of(bundle)
    return {
        "occupancy_grid_available": facts.occupancy_grid_available,
        "geometry_complete": facts.geometry_complete,
        "entry_direction_ambiguous": facts.entry_direction_ambiguous,
        "direct_entry_approach": facts.direct_entry_approach,
        "connector_required": facts.connector_required(),
        "obstacle_count": facts.obstacle_count,
        "unknown_cell_count": facts.unknown_cell_count,
        "grid": None if grid is None else grid.to_metadata(),
        "grid_geometry": None if grid is None else list(_grid_geometry(grid)),
        "clear_cells": (
            0
            if grid is None
            else sum(1 for status in grid.statuses if status == STATUS_CLEAR)
        ),
        "occupied_cells": (
            0
            if grid is None
            else sum(1 for status in grid.statuses if status == STATUS_KNOWN)
        ),
        "slot": _slot_summary(bundle.slot),
    }


@dataclass(frozen=True)
class RuntimeObservationDecision:
    action: str
    reasons: tuple[str, ...]
    before: Mapping[str, Any]
    after: Mapping[str, Any]
    observation: Mapping[str, Any]

    def __post_init__(self) -> None:
        if self.action not in DECISIONS:
            raise ValueError(f"unknown runtime decision {self.action!r}")

    def to_metadata(self) -> dict:
        return {
            "action": self.action,
            "reasons": list(self.reasons),
            "before": dict(self.before),
            "after": dict(self.after),
            "observation": dict(self.observation),
        }


@dataclass(frozen=True)
class RuntimeObservationCheckpoint:
    scene_id: str
    checkpoint_id: str
    captured_at_utc: str
    decision: Optional[RuntimeObservationDecision]
    runtime_bundle: SceneTargetBundle
    baseline_graph_fingerprint: Optional[str]
    replanned_graph_fingerprint: Optional[str]
    replanned_status: Optional[str]
    replanned_selected_skills: Mapping[str, str]
    capture_error: Optional[str] = None
    checkpoint_role: str = "decision"

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.skills.runtime_observation_checkpoint.v1",
            "checkpoint_role": self.checkpoint_role,
            "scene_id": self.scene_id,
            "checkpoint_id": self.checkpoint_id,
            "captured_at_utc": self.captured_at_utc,
            "capture_error": self.capture_error,
            "decision": (
                None if self.decision is None else self.decision.to_metadata()
            ),
            "runtime_facts": _facts_summary(self.runtime_bundle),
            "runtime_observation": (
                None
                if self.runtime_bundle.runtime_observation is None
                else dict(self.runtime_bundle.runtime_observation)
            ),
            "runtime_grid": (
                None
                if occupancy_grid_of(self.runtime_bundle) is None
                else occupancy_grid_of(self.runtime_bundle).to_metadata()
            ),
            "baseline_graph_fingerprint": self.baseline_graph_fingerprint,
            "replanned_graph_fingerprint": self.replanned_graph_fingerprint,
            "replanned_status": self.replanned_status,
            "replanned_selected_skills": dict(self.replanned_selected_skills),
        }


def decide_runtime_observation(
    *,
    baseline: SceneTargetBundle,
    runtime: SceneTargetBundle,
    capture_error: Optional[str] = None,
) -> RuntimeObservationDecision:
    """Map runtime evidence onto one of the four planning decisions."""

    before = _facts_summary(baseline)
    after = _facts_summary(runtime)
    observation = dict(runtime.runtime_observation or {})
    reasons: list[str] = []
    action: str

    if capture_error:
        action = DECISION_SAFE_STOP
        reasons.append(f"capture_failed:{capture_error}")
    elif observation.get("conflict"):
        action = DECISION_SAFE_STOP
        reasons.append(f"target_evidence_conflict:{observation['conflict']}")
    elif runtime.slot is None:
        action = DECISION_REOBSERVE
        reasons.append("no_safe_target_from_runtime_observation")
    else:
        occupancy = runtime.slot.occupancy_status
        base_grid = occupancy_grid_of(baseline)
        run_grid = occupancy_grid_of(runtime)
        if occupancy == SLOT_OCCUPANCY_OCCUPIED:
            action = DECISION_REPLAN
            reasons.append("target_slot_occupied")
        elif occupancy in (SLOT_OCCUPANCY_UNKNOWN, SLOT_OCCUPANCY_OUTSIDE):
            action = DECISION_REOBSERVE
            reasons.append(f"target_slot_{occupancy.lower()}")
        elif runtime.facts.geometry_complete is False:
            action = DECISION_REOBSERVE
            reasons.append("target_geometry_incomplete")
        elif base_grid is None or run_grid is None:
            # Without both measured grids there is no cell-by-cell change
            # evidence; an unknown change may never be treated as no change.
            action = DECISION_SAFE_STOP
            reasons.append(
                "observation_grid_unavailable:"
                f"baseline={'yes' if base_grid is not None else 'no'},"
                f"runtime={'yes' if run_grid is not None else 'no'}"
            )
        elif _grid_geometry(base_grid) != _grid_geometry(run_grid):
            action = DECISION_SAFE_STOP
            reasons.append(
                "observation_geometry_mismatch:"
                f"{_grid_geometry(base_grid)}!={_grid_geometry(run_grid)}"
            )
        else:
            delta = _grid_delta(base_grid, run_grid)
            observation["region_delta"] = dict(delta)
            if delta["unknown_after"] > delta["unknown_before"]:
                action = DECISION_REOBSERVE
                reasons.append(
                    "unknown_increased:"
                    f"{delta['unknown_before']}->{delta['unknown_after']}"
                )
            elif delta["newly_occupied"] > 0:
                # A cell that was free/unknown is now a real obstacle: the
                # path condition changed and the plan must be re-derived.
                action = DECISION_REPLAN
                reasons.append(f"free_to_occupied:{delta['newly_occupied']}")
            elif occupancy == SLOT_OCCUPANCY_CLEAR:
                action = DECISION_CONTINUE
                reasons.append("observed_region_unchanged")
            else:  # pragma: no cover - defensive
                action = DECISION_REOBSERVE
                reasons.append("unhandled_occupancy_state")

    if action == DECISION_CONTINUE and baseline.facts.connector_required() != (
        runtime.facts.connector_required()
    ):
        action = DECISION_REPLAN
        reasons.append("connector_requirement_changed")

    return RuntimeObservationDecision(
        action=action,
        reasons=tuple(reasons),
        before=before,
        after=after,
        observation=observation,
    )


def run_runtime_observation_checkpoint(
    *,
    scene_id: str,
    evidence: Any,
    baseline_bundle: SceneTargetBundle,
    registry: SkillRegistry,
    task: ParkingTaskSpec,
    constraints: Optional[TaskConstraints] = None,
    vehicle: Optional[VehicleSnapshot] = None,
    checkpoint_id: str = "after_binding",
    captured_at_utc: str = "",
    baseline_graph_fingerprint: Optional[str] = None,
    capture_error: Optional[str] = None,
    role: str = "decision",
) -> RuntimeObservationCheckpoint:
    """Re-derive the scene, decide, and record the would-be replanned graph.

    ``role="baseline"`` only records the first real observation: it derives the
    bundle (with its real grid) but produces no decision and no replanned graph,
    so a baseline never consumes the REPLAN budget.
    """

    if role not in _CHECKPOINT_ROLES:
        raise ValueError(f"unknown checkpoint role {role!r}")
    runtime_bundle = derive_scene_target_bundle(
        scene_id,
        evidence,
        target_identity_verified=True,
        extra_facts=dict(baseline_bundle.facts.facts),
    )
    if role == "baseline":
        return RuntimeObservationCheckpoint(
            scene_id=scene_id,
            checkpoint_id=checkpoint_id,
            captured_at_utc=captured_at_utc,
            decision=None,
            runtime_bundle=runtime_bundle,
            baseline_graph_fingerprint=baseline_graph_fingerprint,
            replanned_graph_fingerprint=None,
            replanned_status=None,
            replanned_selected_skills={},
            capture_error=capture_error,
            checkpoint_role=role,
        )
    replanned = compose_scene_graph(
        runtime_bundle,
        registry,
        task=task,
        constraints=constraints,
        vehicle=vehicle,
    )
    decision = decide_runtime_observation(
        baseline=baseline_bundle,
        runtime=runtime_bundle,
        capture_error=capture_error,
    )
    composition = replanned.composition
    return RuntimeObservationCheckpoint(
        scene_id=scene_id,
        checkpoint_id=checkpoint_id,
        captured_at_utc=captured_at_utc,
        decision=decision,
        runtime_bundle=runtime_bundle,
        baseline_graph_fingerprint=baseline_graph_fingerprint,
        replanned_graph_fingerprint=(
            None if composition.graph is None else composition.graph.fingerprint()
        ),
        replanned_status=composition.status,
        replanned_selected_skills=dict(composition.selected_skills),
        capture_error=capture_error,
        checkpoint_role=role,
    )