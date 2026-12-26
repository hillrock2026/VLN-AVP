"""CAP-15-02-04-02A: live candidate orientation and measured mouth grounding.

Offline replay against the CAP-15-02-04-01 run-01 live scene model. No CARLA.
The tests cover the four accepted corrections:

* 180-degree candidate orientation normalization (front open -> approach end);
* class-aware support orientation / projection validation;
* identity-scoped measured Entry mouth grounding;
* legacy axis-aligned diagnostic not invalidating a governing directional
  assessment.
"""

from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla.directional_usability import assess_directional_usable_region
from vln.carla.joint_parking import VehicleStartPose
from vln.carla.live_bay_geometry import (
    LiveBayGeometryResult,
    build_live_bay_geometry,
    derive_live_bay_geometry,
)
from vln.carla.measured_entry_geometry import derive_measured_entry_faces
from vln.carla.north_strip_entry_geometry import load_north_strip_bay_geometry
from vln.carla.north_strip_w6_reassessment import W6Inputs
from vln.carla.north_w6_connector_search import CellGrid, SearchInputs
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.scene_derived_planning import (
    _production_blockers,
    build_scene_derived_planning_input,
)
from vln.carla.scene_geometry import (
    CLASS_COLUMN,
    CLASS_SURFACE_MARKING,
    CLASS_WALL,
    DiscoveryConfig,
    FloorLevelCandidate,
    SceneGeometryModel,
    SideSupport,
    _GridIndex,
    _side_supports,
    normalize_candidate_orientation,
    validate_candidate_supports,
)
from vln.carla.scene_target_geometry import derive_slot_from_bay_geometry
from vln.carla.target_entry_geometry import (
    BOUNDARY_COLLISION,
    BOUNDARY_PAINTED,
    BayGeometry,
    BoundarySpec,
)
from vln.carla.target_slot_geometry import ObservedEnvelope
from vln.parking.alignment import AlignmentTolerances

ROOT = Path(__file__).resolve().parents[2]
LIVE_MODEL = (
    ROOT / "docs/evidence/cap-15-02-04-01/run-01/live_scene_geometry_model.json"
)
FOUR_SIDED = "cand:L5.785:102:-1650:h0:l601x268"
BAY11 = "cand:L5.785:-698:-1650:h0:l601x268"
SIDE_OPEN = "cand:L5.785:2:-2250:h0:l541x238"
CLEAR = "KNOWN_CLEAR_AT_TESTED_QUERY"


@pytest.fixture(scope="module")
def live_model() -> SceneGeometryModel:
    if not LIVE_MODEL.is_file():
        pytest.skip(f"missing live scene model {LIVE_MODEL}")
    return SceneGeometryModel.from_metadata(
        json.loads(LIVE_MODEL.read_text(encoding="utf-8"))
    )


def _candidate(model: SceneGeometryModel, candidate_id: str):
    return next(item for item in model.candidates if item.candidate_id == candidate_id)


def _level(model: SceneGeometryModel) -> FloorLevelCandidate:
    return next(
        item for item in model.floor_levels if item.level_id == model.dominant_level_id
    )


def _grid(
    *,
    x_min: float = -16.0,
    x_max: float = 8.0,
    y_min: float = -22.0,
    y_max: float = -4.0,
    step_m: float = 0.4,
    status: str = CLEAR,
) -> CellGrid:
    nx = int(round((x_max - x_min) / step_m)) + 1
    ny = int(round((y_max - y_min) / step_m)) + 1
    return CellGrid(x_min, y_min, step_m, nx, ny, (status,) * (nx * ny))


def _search_inputs(bay: BayGeometry, cells: CellGrid) -> SearchInputs:
    w6 = W6Inputs(
        evidence_dir=ROOT,
        start=None,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=ObservedEnvelope(*cells.coverage_bounds),
        target_center_xy=bay.center_xy,
        target_heading_rad=bay.heading_rad,
        edge_y_m=bay.slot_polygon[0][1],
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=None,
        south_line=None,
        east_visual_boundary=None,
        wheel_stop_polygon=(),
        footprint=bay.footprint,
        tolerances=bay.tolerances,
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note="CAP-15-02-04-02A test",
    )
    return SearchInputs(w6=w6, cells=cells, corridor_geometry={}, source_hashes={})


def _start() -> VehicleStartPose:
    return VehicleStartPose(
        x=-5.1,
        y=-9.9,
        z=0.0,
        yaw_rad=math.radians(-75.0),
        speed_mps=0.0,
        source="CAP-15-02-04-02A offline replay",
        captured_at_utc="2026-11-24T03:31:16+00:00",
    )


def _signed_area(polygon) -> float:
    area = 0.0
    for index, (x0, y0) in enumerate(polygon):
        x1, y1 = polygon[(index + 1) % len(polygon)]
        area += x0 * y1 - x1 * y0
    return 0.5 * area


def _normalized_and_validated(model: SceneGeometryModel, candidate_id: str):
    candidate = _candidate(model, candidate_id)
    orientation = normalize_candidate_orientation(candidate)
    validation = validate_candidate_supports(model, orientation.candidate)
    assert validation.validated
    effective = replace(
        orientation.candidate, supported_sides=validation.supports
    )
    return orientation, validation, effective


def _validated_bay(model: SceneGeometryModel, candidate_id: str):
    orientation, validation, effective = _normalized_and_validated(
        model, candidate_id
    )
    bay, converted, unresolved = build_live_bay_geometry(
        model,
        effective,
        bay_id=f"live:{candidate_id}",
        slot_node_id=f"live:{candidate_id}:slot",
    )
    assert bay is not None
    return bay, orientation, validation, effective, converted, unresolved


# ---------------------------------------------------------------------------
# M1: orientation normalization
# ---------------------------------------------------------------------------


def test_front_open_candidate_normalizes_to_back_approach(live_model) -> None:
    candidate = _candidate(live_model, FOUR_SIDED)
    orientation = normalize_candidate_orientation(candidate)

    assert orientation.applied is True
    assert orientation.supported is True
    assert orientation.source_candidate is candidate
    assert candidate.heading_deg == pytest.approx(0.0)
    assert candidate.open_side == "front"
    assert orientation.candidate.candidate_id == candidate.candidate_id
    assert orientation.candidate.heading_deg == pytest.approx(180.0)
    assert orientation.candidate.open_side == "back"
    assert orientation.heading_delta_deg == pytest.approx(180.0)
    assert dict(orientation.side_name_map) == {
        "front": "back",
        "right": "left",
        "back": "front",
        "left": "right",
    }
    assert orientation.polygon_point_order == "cyclic_shift_2"
    assert orientation.to_metadata()["source_candidate_id"] == FOUR_SIDED
    assert orientation.to_metadata()["normalized_candidate_id"] == FOUR_SIDED

    # Coordinates are unchanged; only the 4-point cyclic order is shifted.
    assert set(orientation.candidate.polygon_xy_m) == set(candidate.polygon_xy_m)
    assert _signed_area(orientation.candidate.polygon_xy_m) > 0.0
    assert _signed_area(candidate.polygon_xy_m) > 0.0

    # Side-name remap preserves the object association and kind.
    source_by_side = {item.side: item for item in candidate.supported_sides}
    normalized_by_side = {
        item.side: item for item in orientation.candidate.supported_sides
    }
    assert normalized_by_side["back"].object_ids == source_by_side["front"].object_ids
    assert normalized_by_side["front"].object_ids == source_by_side["back"].object_ids


def test_back_open_candidate_is_already_in_the_approach_frame(live_model) -> None:
    candidate = _candidate(live_model, BAY11)
    assert candidate.open_side == "back"
    orientation = normalize_candidate_orientation(candidate)
    assert orientation.applied is False
    assert orientation.supported is True
    assert orientation.candidate is candidate
    assert orientation.candidate.heading_deg == pytest.approx(candidate.heading_deg)


def test_repeated_normalization_is_idempotent(live_model) -> None:
    candidate = _candidate(live_model, FOUR_SIDED)
    first = normalize_candidate_orientation(candidate)
    second = normalize_candidate_orientation(first.candidate)
    assert second.applied is False
    assert second.supported is True
    assert second.candidate is first.candidate
    assert second.candidate.heading_deg == pytest.approx(180.0)


def test_left_right_open_side_is_explicitly_unsupported(live_model) -> None:
    candidate = _candidate(live_model, SIDE_OPEN)
    assert candidate.open_side == "right"
    orientation = normalize_candidate_orientation(candidate)
    assert orientation.applied is False
    assert orientation.supported is False
    assert "90_deg_rotation" in orientation.reason
    assert orientation.candidate is candidate


# ---------------------------------------------------------------------------
# M2: class-aware support validation
# ---------------------------------------------------------------------------


def _real_marking(model: SceneGeometryModel):
    return next(
        item
        for item in model.objects
        if item.classification_for_level(model.dominant_level_id) is not None
        and item.classification_for_level(model.dominant_level_id).geometry_class
        == CLASS_SURFACE_MARKING
        and item.classification_for_level(model.dominant_level_id).boundary_support
        and len(item.footprint_xy_m) >= 2
    )


def _real_physical(model: SceneGeometryModel, classes):
    return next(
        item
        for item in model.objects
        if item.classification_for_level(model.dominant_level_id) is not None
        and item.classification_for_level(model.dominant_level_id).geometry_class
        in classes
        and item.classification_for_level(model.dominant_level_id).boundary_support
        and len(item.footprint_xy_m) >= 2
    )


def _aabb(polygon):
    xs = [point[0] for point in polygon]
    ys = [point[1] for point in polygon]
    return (min(xs), max(xs), min(ys), max(ys))


def _supports_for(model, objects):
    index = _GridIndex(cell_size=2.0)
    for position, item in enumerate(objects):
        index.add(position, _aabb(item.footprint_xy_m))
    polygon = ((0.0, -1.0), (0.0, 1.0), (4.0, 1.0), (4.0, -1.0))
    supports = _side_supports(
        polygon, index, objects, _level(model), DiscoveryConfig()
    )
    return {item.side: item for item in supports}


def test_parallel_painted_support_with_sufficient_overlap_is_valid(live_model) -> None:
    marking = _real_marking(live_model)
    item = replace(marking, footprint_xy_m=((0.2, -1.0), (0.2, 1.0)))
    front = _supports_for(live_model, [item])["front"]
    assert front.validation == "VALID"
    assert front.support_kind == "SURFACE_MARKING"
    assert front.object_ids == (item.geometry_id,)
    assert front.projection_overlap_m == pytest.approx(2.0, abs=1e-6)
    assert "parallel_soft_support" in front.note


def test_diagonal_painted_marking_is_rejected(live_model) -> None:
    marking = _real_marking(live_model)
    item = replace(marking, footprint_xy_m=((0.2, -1.0), (0.6, 1.0)))
    front = _supports_for(live_model, [item])["front"]
    assert front.validation == "REJECTED"
    assert front.support_kind == "OPEN"
    assert front.object_ids == ()
    assert item.geometry_id in front.rejected_object_ids
    assert "support_not_parallel" in front.note


def test_short_parallel_painted_support_is_rejected(live_model) -> None:
    marking = _real_marking(live_model)
    item = replace(marking, footprint_xy_m=((0.2, -0.2), (0.2, 0.2)))
    front = _supports_for(live_model, [item])["front"]
    assert front.validation == "REJECTED"
    assert item.geometry_id in front.rejected_object_ids
    assert "projection_overlap_insufficient" in front.note


def test_multiple_segmented_painted_supports_are_unioned(live_model) -> None:
    marking = _real_marking(live_model)
    first = replace(
        marking,
        geometry_id=marking.geometry_id + ":a",
        footprint_xy_m=((0.2, -1.0), (0.2, 0.0)),
    )
    second = replace(
        marking,
        geometry_id=marking.geometry_id + ":b",
        footprint_xy_m=((0.2, 0.1), (0.2, 1.0)),
    )
    front = _supports_for(live_model, [first, second])["front"]
    assert front.validation == "VALID"
    assert front.support_kind == "SURFACE_MARKING"
    assert len(front.object_ids) == 2
    assert front.projection_overlap_m == pytest.approx(1.9, abs=1e-6)


def test_valid_physical_column_and_wall_support(live_model) -> None:
    physical = _real_physical(live_model, (CLASS_COLUMN, CLASS_WALL))
    column = replace(
        physical,
        footprint_xy_m=((-0.2, -0.2), (0.2, -0.2), (0.2, 0.2), (-0.2, 0.2)),
    )
    column_front = _supports_for(live_model, [column])["front"]
    assert column_front.validation == "VALID"
    assert column_front.support_kind == "PHYSICAL_STRUCTURE"

    wall = replace(
        physical,
        footprint_xy_m=((-0.2, -1.0), (0.2, -1.0), (0.2, 1.0), (-0.2, 1.0)),
    )
    wall_front = _supports_for(live_model, [wall])["front"]
    assert wall_front.validation == "VALID"
    assert wall_front.support_kind == "PHYSICAL_STRUCTURE"


def test_physical_structure_far_from_side_midpoint_is_rejected(live_model) -> None:
    physical = _real_physical(live_model, (CLASS_COLUMN, CLASS_WALL))
    corner_wall = replace(
        physical,
        footprint_xy_m=((-0.2, 0.9), (0.2, 0.9), (0.2, 1.1), (-0.2, 1.1)),
    )
    front = _supports_for(live_model, [corner_wall])["front"]
    assert front.validation == "REJECTED"
    assert corner_wall.geometry_id in front.rejected_object_ids
    assert "physical_support_not_near_side_midpoint" in front.note


def test_four_sided_live_supports_are_class_aware_and_verified_boundary_is_false(
    live_model,
) -> None:
    orientation, validation, effective = _normalized_and_validated(
        live_model, FOUR_SIDED
    )
    by_side = {item.side: item for item in validation.supports}
    # The diagonal marking at the far side is rejected; the approach marking,
    # the side marking and the physical support remain valid.
    assert by_side["front"].validation == "REJECTED"
    assert "support_not_parallel" in by_side["front"].note
    assert by_side["back"].validation == "VALID"
    assert by_side["left"].validation == "VALID"
    assert by_side["right"].validation == "VALID"
    assert by_side["right"].support_kind == "PHYSICAL_STRUCTURE"

    bay, _orientation, _validation, _effective, _converted, _unresolved = (
        _validated_bay(live_model, FOUR_SIDED)
    )
    assert bay.verified_boundary is False
    assert any("no_measured_boundary_support:front" in item for item in bay.unresolved)
    assert any("side_support_rejected:front" in item for item in bay.unresolved)


# ---------------------------------------------------------------------------
# M3: identity-scoped measured mouth
# ---------------------------------------------------------------------------


def test_identity_scoped_mouth_is_grounded_without_widening_the_offset_rule(
    live_model,
) -> None:
    bay, _orientation, _validation, effective, _converted, _unresolved = (
        _validated_bay(live_model, FOUR_SIDED)
    )
    plan = derive_measured_entry_faces(
        bay, supported_sides=effective.supported_sides
    )
    approach = next(item for item in plan.faces if item.end_label == "approach")

    assert approach.legal is True
    assert approach.unverified is False
    assert approach.boundary is not None
    assert approach.boundary.kind == BOUNDARY_PAINTED
    assert approach.mouth_xy[0] == pytest.approx(4.67781, abs=1e-3)
    assert approach.provenance["mouth_association"] == "supported_object_identity"
    assert approach.provenance["support_validation"] == "VALID"
    assert approach.provenance["offset_from_polygon_face_m"] == pytest.approx(
        0.654638, abs=1e-3
    )
    assert approach.provenance["offset_from_polygon_face_m"] > approach.provenance[
        "max_offset_m"
    ]
    far = next(item for item in plan.faces if item.end_label == "far")
    assert far.legal is False


def test_identity_mouth_requires_a_unique_validated_support(live_model) -> None:
    bay, _orientation, _validation, effective, _converted, _unresolved = (
        _validated_bay(live_model, FOUR_SIDED)
    )
    back = next(
        item for item in effective.supported_sides if item.side == "back"
    )
    ambiguous = replace(
        back,
        object_ids=(back.object_ids[0], back.object_ids[0] + ":other"),
    )
    plan = derive_measured_entry_faces(
        bay, supported_sides=tuple(
            ambiguous if item.side == "back" else item
            for item in effective.supported_sides
        )
    )
    approach = next(item for item in plan.faces if item.end_label == "approach")
    assert approach.legal is False
    assert any(
        reason.startswith("mouth_offset_exceeds_match")
        for reason in approach.reasons
    )
    assert approach.provenance["mouth_association"] != "supported_object_identity"


def test_identity_mouth_does_not_bypass_collision_semantics(live_model) -> None:
    bay, _orientation, _validation, effective, _converted, _unresolved = (
        _validated_bay(live_model, FOUR_SIDED)
    )
    approach_boundary_id = next(
        item.object_ids[0]
        for item in effective.supported_sides
        if item.side == "back"
    )
    collision_bay = replace(
        bay,
        boundary_segments=tuple(
            replace(segment, kind=BOUNDARY_COLLISION)
            if approach_boundary_id in segment.edge_id
            else segment
            for segment in bay.boundary_segments
        ),
    )
    plan = derive_measured_entry_faces(
        collision_bay, supported_sides=effective.supported_sides
    )
    approach = next(item for item in plan.faces if item.end_label == "approach")
    assert approach.legal is False
    assert "collision_boundary_closes_this_end" in approach.reasons


def test_identity_mouth_does_not_bypass_minimum_segment_length(live_model) -> None:
    bay, _orientation, _validation, effective, _converted, _unresolved = (
        _validated_bay(live_model, FOUR_SIDED)
    )
    approach_boundary_id = next(
        item.object_ids[0]
        for item in effective.supported_sides
        if item.side == "back"
    )
    short_bay = replace(
        bay,
        boundary_segments=tuple(
            replace(
                segment,
                start=(segment.start[0], -16.6),
                end=(segment.end[0], -16.4),
            )
            if approach_boundary_id in segment.edge_id
            else segment
            for segment in bay.boundary_segments
        ),
    )
    plan = derive_measured_entry_faces(
        short_bay, supported_sides=effective.supported_sides
    )
    approach = next(item for item in plan.faces if item.end_label == "approach")
    assert approach.legal is False
    assert any("mouth_segment_too_short" in reason for reason in approach.reasons)


def test_unsupported_open_side_stays_unresolved(live_model) -> None:
    cells = _grid()
    bay = load_north_strip_bay_geometry(
        _search_inputs(
            BayGeometry(
                bay_id="placeholder",
                slot_node_id="placeholder",
                center_xy=(-8.97, -13.025),
                heading_rad=math.pi,
                envelope=(-15.0, -3.0, -15.1, -11.0),
                boundary_segments=(),
                wheel_stops=(),
                usable_region=(-14.9, -3.1, -15.0, -11.1),
                slot_polygon=((-12.8, -15.0), (-3.2, -15.0), (-3.2, -11.2), (-12.8, -11.2)),
                footprint=PARKING_FOOTPRINT,
                tolerances=AlignmentTolerances(),
                sources=("test",),
                unresolved=(),
                verified_boundary=False,
                target_pose=(-8.97, -13.025, math.pi),
            ),
            cells,
        ),
        task_id="cap15-02-04-02a",
    )
    result = derive_live_bay_geometry(
        live_model,
        _candidate(live_model, BAY11),
        bay_id="live:bay11",
        slot_node_id="live:bay11:slot",
        inputs=_search_inputs(bay, cells),
    )
    assert result.slot is not None
    assert result.slot.entry_candidate is None
    assert result.slot.entry_status == "ENTRY_UNRESOLVED"
    assert all(not face.legal for face in result.entry_faces)


def test_left_right_open_side_fails_closed(live_model) -> None:
    cells = _grid()
    placeholder = BayGeometry(
        bay_id="placeholder",
        slot_node_id="placeholder",
        center_xy=(0.02, -22.5),
        heading_rad=0.0,
        envelope=(-3.0, 3.0, -24.0, -21.0),
        boundary_segments=(),
        wheel_stops=(),
        usable_region=(-2.8, 2.8, -23.8, -21.2),
        slot_polygon=((-2.68, -23.69), (2.72, -23.69), (2.72, -21.31), (-2.68, -21.31)),
        footprint=PARKING_FOOTPRINT,
        tolerances=AlignmentTolerances(),
        sources=("test",),
        unresolved=(),
        verified_boundary=False,
        target_pose=(0.02, -22.5, 0.0),
    )
    result = derive_live_bay_geometry(
        live_model,
        _candidate(live_model, SIDE_OPEN),
        bay_id="live:side-open",
        slot_node_id="live:side-open:slot",
        inputs=_search_inputs(placeholder, cells),
    )
    orientation = result.provenance["orientation"]
    assert orientation["supported"] is False
    assert "90_deg_rotation" in orientation["reason"]
    assert result.slot is not None
    assert result.slot.entry_candidate is None
    assert result.slot.entry_status == "ENTRY_UNRESOLVED"
    assert result.entry_faces
    assert all(not face.legal for face in result.entry_faces)
    assert any(
        "90_deg_rotation" in reason
        for face in result.entry_faces
        for reason in face.reasons
    )


# ---------------------------------------------------------------------------
# M5: legacy axis-aligned diagnostic
# ---------------------------------------------------------------------------


def _north_strip_inputs() -> SearchInputs:
    cells = _grid()
    placeholder = BayGeometry(
        bay_id="placeholder",
        slot_node_id="placeholder",
        center_xy=(-8.97, -13.025),
        heading_rad=math.pi,
        envelope=(-15.0, -3.0, -15.1, -11.0),
        boundary_segments=(),
        wheel_stops=(),
        usable_region=(-14.9, -3.1, -15.0, -11.1),
        slot_polygon=((-12.8, -15.0), (-3.2, -15.0), (-3.2, -11.2), (-12.8, -11.2)),
        footprint=PARKING_FOOTPRINT,
        tolerances=AlignmentTolerances(),
        sources=("test",),
        unresolved=(),
        verified_boundary=False,
        target_pose=(-8.97, -13.025, math.pi),
    )
    return _search_inputs(placeholder, cells)


def test_legacy_axis_diagnostic_does_not_invalidate_directional_region() -> None:
    inputs = _north_strip_inputs()
    cells = inputs.cells
    bay = load_north_strip_bay_geometry(inputs, task_id="cap15-02-04-02a")
    legacy = (
        "usable_region_assessment_failed:boundary 'diagonal' is not axis aligned"
    )
    bay = replace(bay, unresolved=tuple(bay.unresolved) + (legacy,))
    face_plan = derive_measured_entry_faces(bay)
    directions = face_plan.to_directions()
    regions = {
        direction.direction_id: assess_directional_usable_region(
            bay, direction, inputs=inputs
        )
        for direction in directions
    }
    slot = derive_slot_from_bay_geometry(
        bay,
        inputs,
        slot_id="north:slot",
        entry_directions=directions,
        directional_regions=regions,
    )
    assert slot.entry_candidate is not None
    geometry = LiveBayGeometryResult(
        bay=bay,
        slot=slot,
        inventory=None,
        boundaries=(),
        wheel_stops=(),
        entry_faces=directions,
        directional_regions=tuple(regions.values()),
        provenance={"source": "CAP-15-02-04-02A legacy test"},
        unresolved=tuple(bay.unresolved),
        production_eligible=False,
    )
    planning_input = build_scene_derived_planning_input(
        geometry,
        _start(),
        cells,
        scene_id="legacy-axis-test",
    )
    assert planning_input.status == "READY"
    assert not any(
        "usable_region_assessment_failed" in blocker
        for blocker in planning_input.production_blockers
    )
    assert any(
        "directional_region" in blocker
        for blocker in planning_input.production_blockers
    )
    assert (
        planning_input.constraints["usability_assessment_authority"]
        == "directional_region"
    )
    assert planning_input.constraints[
        "legacy_axis_aligned_usability_diagnostics"
    ]
    assert planning_input.production_ready is False


def test_genuine_directional_failure_remains_blocking() -> None:
    bay = SimpleNamespace(
        verified_boundary=False,
        unresolved=(
            "usable_region_assessment_failed:boundary 'diagonal' is not axis aligned",
        ),
    )
    geometry = SimpleNamespace(production_eligible=False)
    slot = SimpleNamespace(
        geometry_status="MEASURED_UNVERIFIED_BOUNDARY",
        occupancy_status="CLEAR",
    )
    candidate = SimpleNamespace(
        geometry_status="derived_from_measured_geometry_estimated_boundary",
        direction=SimpleNamespace(direction_id="d"),
    )
    face = SimpleNamespace(unverified=True)
    region = SimpleNamespace(
        production_ready=False,
        status="INFEASIBLE",
        unverified_constraint_ids=(),
    )
    blockers = _production_blockers(
        geometry, bay, slot, candidate, {"d": face}, {"d": region}
    )
    assert not any(
        "usable_region_assessment_failed" in blocker for blocker in blockers
    )
    assert "directional_region_status:INFEASIBLE" in blockers
    assert "directional_region_not_production_ready" in blockers