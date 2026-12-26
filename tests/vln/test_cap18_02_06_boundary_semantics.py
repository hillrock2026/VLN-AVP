"""CAP-18.02-06: four-state boundary semantics and planner projection."""

from __future__ import annotations

from datetime import datetime, timezone
from types import SimpleNamespace

import pytest

from vln.carla.boundary_semantics import (
    MARKED_BOUNDARY,
    OPEN_BOUNDARY,
    PHYSICAL_BOUNDARY,
    UNKNOWN_BOUNDARY,
    BoundarySemanticRecord,
    classify_boundary_semantics,
    semantics_to_boundary_specs,
)
from vln.carla.joint_parking import _boundaries_from_bay_polygon
from vln.carla.target_entry_geometry import (
    BOUNDARY_COLLISION,
    BOUNDARY_OPEN,
    BOUNDARY_PAINTED,
    BoundarySpec,
)
from vln.carla.alignment_scene import bay03_alignment_target

POLYGON = ((0.0, 0.0), (0.0, 4.0), (6.0, 4.0), (6.0, 0.0))
ENTRY = (0.0, 2.0)
TARGET = {"bay_id": "synthetic", "slot_node_id": "slot"}
SCENE = "scene:synthetic"


def _bay(kind: str = BOUNDARY_PAINTED):
    segments = tuple(
        BoundarySpec(
            edge_id=f"edge_{index}",
            start=POLYGON[index],
            end=POLYGON[(index + 1) % 4],
            kind=kind,
            source="test descriptor",
        )
        for index in range(4)
    )
    return SimpleNamespace(boundary_segments=segments)


def _verification(entry_open=True, verified=True):
    edges = tuple(
        SimpleNamespace(
            edge_id=f"edge_{index}",
            start_xy_m=POLYGON[index],
            end_xy_m=POLYGON[(index + 1) % 4],
            verified=(verified if index != 0 else False),
        )
        for index in range(4)
    )
    return SimpleNamespace(
        edges=edges,
        entry_status="ENTRY_OPEN" if entry_open else "ENTRY_BLOCKED",
    )


def test_painted_edge_is_marked_not_collision():
    records = classify_boundary_semantics(
        _bay(BOUNDARY_PAINTED),
        target_identity=TARGET,
        scene_id=SCENE,
        entry_xy=ENTRY,
        entry_evidence={"legal": True},
    )
    marked = [item for item in records if item.boundary_id != "edge_0"]
    assert marked and all(item.boundary_type == MARKED_BOUNDARY for item in marked)
    assert all(item.boundary_spec_kind == BOUNDARY_PAINTED for item in marked)
    assert not any(item.boundary_spec_kind == BOUNDARY_COLLISION for item in records)
    assert next(item for item in records if item.boundary_id == "edge_0").boundary_type == OPEN_BOUNDARY


def test_verified_physical_support_is_physical_boundary():
    records = classify_boundary_semantics(
        _bay(BOUNDARY_COLLISION),
        target_identity=TARGET,
        scene_id=SCENE,
        entry_xy=ENTRY,
        entry_evidence={"legal": True},
        boundary_verification=_verification(verified=True),
    )
    physical = [item for item in records if item.boundary_id != "edge_0"]
    assert physical and all(item.boundary_type == PHYSICAL_BOUNDARY for item in physical)
    assert all(item.boundary_spec_kind == BOUNDARY_COLLISION for item in physical)


def test_collision_descriptor_without_support_is_unknown_conflict():
    records = classify_boundary_semantics(
        _bay(BOUNDARY_COLLISION),
        target_identity=TARGET,
        scene_id=SCENE,
        entry_xy=ENTRY,
        entry_evidence={"legal": True},
        boundary_verification=_verification(verified=False),
    )
    required = [item for item in records if item.boundary_id != "edge_0"]
    assert required and all(item.boundary_type == UNKNOWN_BOUNDARY for item in required)
    assert all("COLLISION_WITHOUT_PHYSICAL_SUPPORT" in (item.unknown_reason or "") for item in required)


def test_stale_observation_forces_unknown_and_never_open():
    observation = {
        "captured_at_utc": "2026-01-01T00:00:00+00:00",
        "scene_id": SCENE,
        "observation_id": "old",
        "frame": 1,
    }
    records = classify_boundary_semantics(
        _bay(BOUNDARY_PAINTED),
        target_identity=TARGET,
        scene_id=SCENE,
        entry_xy=ENTRY,
        entry_evidence={"legal": True},
        observation=observation,
        now_utc=datetime(2026, 1, 1, 0, 10, tzinfo=timezone.utc),
        max_age_s=120.0,
    )
    assert records
    assert all(item.boundary_type == UNKNOWN_BOUNDARY for item in records)
    assert all(item.unknown_reason and "STALE" in item.unknown_reason for item in records)


def test_missing_entry_evidence_does_not_become_open():
    records = classify_boundary_semantics(
        _bay(BOUNDARY_PAINTED),
        target_identity=TARGET,
        scene_id=SCENE,
        entry_xy=ENTRY,
        entry_evidence={"legal": False},
    )
    entry = next(item for item in records if item.boundary_id == "edge_0")
    assert entry.boundary_type == UNKNOWN_BOUNDARY
    assert entry.boundary_spec_kind != BOUNDARY_OPEN


def test_semantics_projection_uses_existing_boundary_specs():
    records = classify_boundary_semantics(
        _bay(BOUNDARY_PAINTED),
        target_identity=TARGET,
        scene_id=SCENE,
        entry_xy=ENTRY,
        entry_evidence={"legal": True},
    )
    specs = semantics_to_boundary_specs(records)
    assert len(specs) == 4
    assert next(item for item in specs if item.edge_id == "edge_0").kind == BOUNDARY_OPEN
    assert all(
        item.kind == BOUNDARY_PAINTED
        for item in specs
        if item.edge_id != "edge_0"
    )


def _records_for_polygon(polygon, boundary_type):
    return tuple(
        BoundarySemanticRecord(
            boundary_id=f"edge_{index}",
            boundary_type=boundary_type,
            target_identity={"bay_id": "bay03", "slot_node_id": "park_slot"},
            scene_id="scene:bay03",
            start_m=polygon[index],
            end_m=polygon[(index + 1) % len(polygon)],
            source_kind="MAP_GEOMETRY",
            evidence_source="test",
            frame=None,
            timestamp_utc="static_measured",
            observation_id="static",
            freshness="STATIC_MEASURED",
            confidence=0.7,
            verification_status="TEST",
        )
        for index in range(len(polygon))
    )


def test_joint_planner_does_not_treat_marked_back_edge_as_collision():
    target = bay03_alignment_target(task_id="cap18-02-06")
    marked = _records_for_polygon(target.bay_polygon, MARKED_BOUNDARY)
    target = target.__class__(**{**target.__dict__, "boundary_semantics": marked})
    boundaries = _boundaries_from_bay_polygon(target)
    assert boundaries["west_wall"].is_collision_boundary is False
    assert boundaries["west_wall"].required_clearance_m == 0.0

    physical = _records_for_polygon(target.bay_polygon, PHYSICAL_BOUNDARY)
    target = target.__class__(**{**target.__dict__, "boundary_semantics": physical})
    boundaries = _boundaries_from_bay_polygon(target)
    assert boundaries["west_wall"].is_collision_boundary is True
    assert boundaries["west_wall"].required_clearance_m > 0.0


def test_east11_descriptor_is_marked_plus_open_not_physical():
    from vln.carla.boundary_semantics import classify_boundary_semantics
    from vln.carla.target_descriptor_config import (
        DEFAULT_TARGET_DESCRIPTOR_CONFIG,
        load_target_descriptor_config,
    )

    config = load_target_descriptor_config(DEFAULT_TARGET_DESCRIPTOR_CONFIG)
    target = config.descriptor
    records = classify_boundary_semantics(
        target.bay_geometry,
        target_identity={
            "bay_id": target.bay_id,
            "slot_node_id": target.slot_node_id,
        },
        scene_id="scene:east11",
        entry_xy=target.entry_reference.entry_xy,
        entry_evidence={"legal": True},
    )
    types = [item.boundary_type for item in records]
    assert types.count(MARKED_BOUNDARY) == 3
    assert types.count(OPEN_BOUNDARY) == 1
    assert PHYSICAL_BOUNDARY not in types


def test_north_strip_structural_collision_is_physical_while_visual_is_unknown():
    from pathlib import Path
    from vln.carla.scene_adaptive_planning import (
        load_measured_target_from_evidence,
    )

    root = Path(__file__).resolve().parents[2] / (
        "docs/evidence/cap-12-03-07-03-03-03c/03i-02-scene-entry-planning-01"
    )
    target = load_measured_target_from_evidence(
        root / "bay_geometry.json",
        root / "entry_plan.json",
        registration_id="north_strip:north_strip_slot",
        instruction_terms=("north_strip",),
    )
    records = classify_boundary_semantics(
        target.bay,
        target_identity={
            "bay_id": target.bay.bay_id,
            "slot_node_id": target.bay.slot_node_id,
        },
        scene_id="scene:north-strip",
        entry_xy=target.alignment_target.entry_xy,
        entry_evidence={"legal": True},
    )
    types = {item.boundary_type for item in records}
    assert PHYSICAL_BOUNDARY in types
    assert MARKED_BOUNDARY in types
    assert types <= {PHYSICAL_BOUNDARY, MARKED_BOUNDARY, OPEN_BOUNDARY, UNKNOWN_BOUNDARY}
