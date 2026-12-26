"""Tests for the static north-strip parking geometry candidate."""

from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path

import pytest

from vln.carla.parking_entities import (
    BAY_ENTITIES,
    bay_entity,
    entity_for_slot_node,
)
from vln.carla.parking_scenarios import REGISTERED_BAY_IDS, SUPPORTED_TARGETS
from vln.carla.target_approach import APPROACH_NODE_BY_SLOT
from vln.carla.target_slot_geometry import (
    BOUNDARY_PAINTED_LINE,
    BOUNDARY_STRUCTURAL_COLUMN_BEAM,
    BOUNDARY_STRUCTURAL_WALL,
    BOUNDARY_UNKNOWN_PHYSICAL,
    BOUNDARY_VISUAL_UNVERIFIED,
    NORTH_STRIP_CANDIDATE,
    NORTH_STRIP_SLOT_ID,
    VERIFICATION_PARTIAL,
    VERIFICATION_VERIFIED,
    BoundarySegment,
    MeasuredDimensions,
    ObservedEnvelope,
    SlotGeometryNotProductionReady,
    WheelStopGeometry,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
EVIDENCE_DIR = REPO_ROOT / "docs/evidence/cap-12-03-07-02/run-01"

PRODUCTION_MODULES = (
    REPO_ROOT / "src/vln/carla/parking_entities.py",
    REPO_ROOT / "src/vln/carla/parking_scenarios.py",
    REPO_ROOT / "src/vln/carla/target_approach.py",
    REPO_ROOT / "src/vln/carla/kernel_bridge.py",
    REPO_ROOT / "src/vln/parking/entry.py",
    REPO_ROOT / "src/vln/parking/alignment.py",
    REPO_ROOT / "src/vln/parking/completion.py",
)


def _candidate_record() -> dict:
    return json.loads(
        (EVIDENCE_DIR / "slot_geometry_candidates.json").read_text(encoding="utf-8")
    )["candidates"][0]


def _wheel_stop_record() -> dict:
    return json.loads(
        (EVIDENCE_DIR / "wheel_stop_row_evidence.json").read_text(encoding="utf-8")
    )["strips"][0]["nearest_wheel_stop"]


def test_north_strip_candidate_loads_with_partial_status() -> None:
    candidate = NORTH_STRIP_CANDIDATE
    assert candidate.slot_id == NORTH_STRIP_SLOT_ID
    assert candidate.verification_status == VERIFICATION_PARTIAL
    assert candidate.production_ready is False
    assert candidate.blockers
    assert candidate.geometry_provenance


def test_envelope_bounds_center_and_dimensions_match_evidence() -> None:
    candidate = NORTH_STRIP_CANDIDATE
    record = _candidate_record()
    envelope = candidate.observed_envelope

    assert envelope is not None
    assert envelope.polygon == tuple(
        tuple(point) for point in record["physical_polygon"]
    )
    assert envelope.min_x == pytest.approx(-14.94)
    assert envelope.max_x == pytest.approx(-3.0)
    assert envelope.min_y == pytest.approx(-15.05)
    assert envelope.max_y == pytest.approx(-11.0)
    assert envelope.x_extent_m == pytest.approx(11.94)
    assert envelope.y_extent_m == pytest.approx(4.05)
    assert envelope.center == pytest.approx(tuple(record["center"]))
    assert candidate.estimated_center == pytest.approx(envelope.center)

    dimensions = candidate.measured_dimensions
    assert dimensions is not None
    assert dimensions.x_extent_m == pytest.approx(record["depth_m"])
    assert dimensions.y_extent_m == pytest.approx(record["width_m"])

    boundaries = {segment.edge_id: segment for segment in candidate.boundary_segments}
    recorded = record["boundaries"]
    assert boundaries["south"].start[1] == pytest.approx(
        recorded["south_painted_line_y"]
    )
    assert boundaries["north"].start[1] == pytest.approx(
        recorded["north_column_beam_y"]
    )
    assert boundaries["west"].start[0] == pytest.approx(recorded["west_wall_x"])
    assert boundaries["east"].start[0] == pytest.approx(recorded["east_curb_x"])


def test_heading_and_floor_z_are_explicit_estimates() -> None:
    candidate = NORTH_STRIP_CANDIDATE
    record = _candidate_record()

    heading = candidate.estimated_heading_rad
    assert heading is not None
    assert heading.estimated is True
    assert heading.unit == "rad"
    assert heading.value == pytest.approx(math.radians(record["heading_deg"]))
    assert heading.source
    assert heading.accuracy is None

    floor_z = candidate.estimated_floor_z
    assert floor_z is not None
    assert floor_z.estimated is True
    assert floor_z.unit == "m"
    assert floor_z.value == pytest.approx(record["floor_z"])
    assert floor_z.source
    assert floor_z.accuracy == pytest.approx(0.005)

    with pytest.raises(ValueError):
        replace(candidate, estimated_heading_rad=replace(heading, estimated=False))
    with pytest.raises(ValueError):
        replace(candidate, estimated_floor_z=replace(floor_z, estimated=False))


def test_wheel_stop_geometry_is_stored_and_measured_independently() -> None:
    candidate = NORTH_STRIP_CANDIDATE
    record = _wheel_stop_record()

    assert len(candidate.wheel_stops) == 1
    stop = candidate.wheel_stops[0]
    assert stop.actor_id == record["actor"]
    assert stop.center == pytest.approx(tuple(record["center"]))
    assert stop.segment_start == pytest.approx(tuple(record["segment_m"][0]))
    assert stop.segment_end == pytest.approx(tuple(record["segment_m"][1]))
    assert stop.length_m == pytest.approx(
        math.dist(record["segment_m"][0][:2], record["segment_m"][1][:2])
    )
    assert stop.length_m == pytest.approx(1.808, abs=1e-3)
    assert stop.height_m == pytest.approx(record["height_m"])
    assert stop.width_m == pytest.approx(0.2156201171875)
    rectangle = stop.rectangle
    assert len(rectangle) == 4
    assert max(x for x, _ in rectangle) - min(x for x, _ in rectangle) == pytest.approx(
        stop.width_m
    )
    assert max(y for _, y in rectangle) - min(y for _, y in rectangle) == pytest.approx(
        stop.length_m
    )
    assert stop.length_m < candidate.observed_envelope.x_extent_m


def test_boundary_sources_distinguish_line_wall_column_and_unknown() -> None:
    candidate = NORTH_STRIP_CANDIDATE
    sources = dict(candidate.boundary_sources)

    assert sources == {
        "south": BOUNDARY_PAINTED_LINE,
        "north": BOUNDARY_STRUCTURAL_COLUMN_BEAM,
        "west": BOUNDARY_STRUCTURAL_WALL,
        "east": BOUNDARY_VISUAL_UNVERIFIED,
    }

    unknown = BoundarySegment(
        edge_id="south_unknown",
        source=BOUNDARY_UNKNOWN_PHYSICAL,
        start=(0.0, 0.0),
        end=(1.0, 0.0),
    )
    assert unknown.source not in set(sources.values())

    with pytest.raises(ValueError):
        BoundarySegment(
            edge_id="bad",
            source="SOLID_CURB",
            start=(0.0, 0.0),
            end=(1.0, 0.0),
        )


def test_observed_envelope_is_not_a_conservative_polygon() -> None:
    candidate = NORTH_STRIP_CANDIDATE
    assert candidate.conservative_polygon is None
    assert candidate.observed_envelope is not None

    with pytest.raises(SlotGeometryNotProductionReady):
        candidate.require_production_ready()


def test_partial_geometry_cannot_be_declared_production_ready() -> None:
    candidate = NORTH_STRIP_CANDIDATE

    with pytest.raises(ValueError):
        replace(candidate, production_ready=True)

    with pytest.raises(ValueError):
        replace(
            candidate,
            verification_status=VERIFICATION_VERIFIED,
            production_ready=True,
        )

    ready = replace(
        candidate,
        verification_status=VERIFICATION_VERIFIED,
        conservative_polygon=(
            (-14.4, -14.89),
            (-4.0, -14.89),
            (-4.0, -11.4),
            (-14.4, -11.4),
        ),
        production_ready=True,
    )
    ready.require_production_ready()


def test_candidate_does_not_enter_binding_or_production_sets() -> None:
    slot_id = NORTH_STRIP_CANDIDATE.slot_id

    assert slot_id not in REGISTERED_BAY_IDS
    assert all(slot_id != bay_id for bay_id, _ in SUPPORTED_TARGETS)
    assert all(
        slot_id not in (entity.bay_id, entity.slot_node_id)
        for entity in BAY_ENTITIES
    )
    assert slot_id not in APPROACH_NODE_BY_SLOT

    with pytest.raises(KeyError):
        bay_entity(slot_id)
    with pytest.raises(KeyError):
        entity_for_slot_node(slot_id)


def test_production_modules_do_not_import_the_candidate_module() -> None:
    for path in PRODUCTION_MODULES:
        assert "target_slot_geometry" not in path.read_text(encoding="utf-8")


def test_provenance_paths_exist_under_the_repository() -> None:
    for provenance in NORTH_STRIP_CANDIDATE.geometry_provenance:
        assert (REPO_ROOT / provenance.evidence_path).is_file()
        assert provenance.pointer.startswith("/")


def test_invalid_geometry_values_are_rejected() -> None:
    with pytest.raises(ValueError):
        ObservedEnvelope(min_x=1.0, max_x=1.0, min_y=0.0, max_y=2.0)
    with pytest.raises(ValueError):
        MeasuredDimensions(x_extent_m=0.0, y_extent_m=1.0)
    with pytest.raises(ValueError):
        WheelStopGeometry(
            actor_id="bad",
            center=(0.0, 0.0),
            floor_z=5.8,
            segment_start=(0.0, 0.0, 5.8),
            segment_end=(0.0, 1.0, 5.8),
            height_m=0.0,
            width_m=0.2,
        )
    with pytest.raises(ValueError):
        replace(
            NORTH_STRIP_CANDIDATE,
            measured_dimensions=MeasuredDimensions(x_extent_m=12.0, y_extent_m=4.05),
        )
