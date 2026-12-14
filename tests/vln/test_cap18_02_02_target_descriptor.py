"""CAP-18.02-02: descriptor-driven parking target generalization.

The tests use the real descriptor, entity/profile registries, production Entry
selector, live identity association and SkillGraph composer/validator. No
CARLA, Session, Permit or motion is created.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from vln.carla.entry_scene import (
    ENTRY_ROUTE_BUILDERS,
    ENTRY_ROUTE_SELECTORS,
    build_east11_entry_route,
    select_profile_entry_route,
)
from vln.carla.live_planning import (
    derive_live_bay_identities,
    qualified_identity_mappings,
)
from vln.carla.parking_entities import BAY_ENTITIES, bay_entity
from vln.carla.parking_scenarios import SUPPORTED_TARGETS, ParkingScenario
from vln.carla.parking_target_descriptor import (
    DESCRIPTOR_VALID,
    DESCRIPTOR_VALID_FOR_PLANNING,
    OCCUPANCY_UNKNOWN,
    PARKING_TARGET_DESCRIPTORS,
    require_target_descriptor,
)
from vln.carla.scene_constraints import (
    ENTRY_FEASIBILITY_NOT_EVALUATED,
    TARGET_BINDING_NOT_BOUND,
    CandidateConstraint,
    SceneConstraintSet,
)
from vln.carla.scene_geometry import FloorLevelCandidate
from vln.carla.scene_snapshot import COORDINATE_FRAME, UNITS
from vln.carla.target_descriptor_config import (
    DEFAULT_TARGET_DESCRIPTOR_CONFIG,
    load_target_descriptor_config,
)
from vln.carla.target_profiles import (
    PARKING_TARGET_PROFILES,
    require_target_profile,
)
from vln.skills.builtin import build_default_registry
from vln.skills.composer import ParkingTaskSpec, PlanningEvidence
from vln.skills.scene_pipeline import (
    MeasuredTargetEvidence,
    plan_scene_skill_graph,
)
from vln.skills.validator import SkillGraphValidator

REPO_ROOT = Path(__file__).resolve().parents[2]
TS = "2026-01-01T00:00:00+00:00"
MAP = "Carla/Maps/UndergroundCarPark"
SCENE_ID = f"{MAP}:snap-static-east11"
STATIC_SNAPSHOT = "snap-static-east11"
MODEL_ID = "scene-geometry-east11"


# ---------------------------------------------------------------------------
# Descriptor and registry
# ---------------------------------------------------------------------------


def test_descriptor_registry_contains_all_registered_targets():
    assert set(PARKING_TARGET_DESCRIPTORS) == {"bay03", "bay11", "east11"}
    assert PARKING_TARGET_DESCRIPTORS["bay03"].status == DESCRIPTOR_VALID
    assert PARKING_TARGET_DESCRIPTORS["bay11"].status == DESCRIPTOR_VALID
    east11 = PARKING_TARGET_DESCRIPTORS["east11"]
    assert east11.status == DESCRIPTOR_VALID_FOR_PLANNING
    assert east11.planning_ready is True
    assert east11.geometry_production_ready is False
    assert east11.motion_ready is False


def test_east11_descriptor_uses_measured_identity_and_geometry():
    descriptor = require_target_descriptor("east11")
    bay = descriptor.bay_geometry
    reference = descriptor.entry_reference

    assert descriptor.bay_id == "east11"
    assert descriptor.slot_node_id == "east11_slot"
    assert descriptor.map_name == MAP
    assert bay.center_xy == pytest.approx((0.020172, -30.5), abs=1e-6)
    assert math.degrees(bay.heading_rad) == pytest.approx(0.0, abs=1e-9)
    assert bay.slot_polygon[0] == pytest.approx((-2.982828, -29.16), abs=1e-6)
    assert bay.slot_polygon[2] == pytest.approx((3.023172, -31.84), abs=1e-6)

    assert reference.entry_kind == "straight"
    assert reference.entry_xy == pytest.approx((-2.982828, -30.5), abs=1e-6)
    assert reference.target_pose[:2] == pytest.approx((0.020172, -30.5), abs=1e-6)
    assert math.degrees(reference.target_pose[2]) == pytest.approx(0.0, abs=1e-9)
    assert reference.entry_heading_rad == pytest.approx(0.0, abs=1e-9)
    assert reference.reference_xy == pytest.approx((-5.882828, -30.5), abs=1e-6)
    assert reference.standoff_m == pytest.approx(2.9, abs=1e-9)
    assert descriptor.entry_candidate is not None
    assert descriptor.entry_candidate.direction.legal is True
    assert len(descriptor.entry_candidate.staging_endpoints) == 15


def test_east11_descriptor_preserves_unknown_occupancy_and_unverified_boundary():
    descriptor = require_target_descriptor("east11")
    assert descriptor.occupancy_status == OCCUPANCY_UNKNOWN
    assert descriptor.boundary_verified is False
    assert "BOUNDARY_UNVERIFIED" in descriptor.blockers
    assert "OCCUPANCY_UNKNOWN" in descriptor.blockers
    assert descriptor.evidence.geometry_provenance
    for relative in descriptor.evidence.geometry_provenance:
        assert (REPO_ROOT / relative).is_file(), relative
    metadata = descriptor.to_metadata()
    assert metadata["occupancy"]["status"] == OCCUPANCY_UNKNOWN
    assert metadata["occupancy"]["evidence"]["historical_capture_status"] == (
        "CLEAR_AT_TESTED_QUERY"
    )
    assert metadata["motion_ready"] is False


def test_target_descriptor_config_round_trips_the_same_descriptor():
    config = load_target_descriptor_config(DEFAULT_TARGET_DESCRIPTOR_CONFIG)
    assert config.target_id == "east11"
    assert config.registration_id == "east11:east11_slot"
    assert config.candidate_id == "east11_approach_entry"
    assert config.descriptor.bay_id == "east11"
    assert config.descriptor.entry_candidate.candidate_id == config.candidate_id
    assert "east11" in config.instruction_terms
    assert config.live_region_polygon is not None
    assert config.source_understanding_path is not None
    assert config.source_understanding_path.is_file()


# ---------------------------------------------------------------------------
# Entity, scenario and profile registration
# ---------------------------------------------------------------------------


def test_entity_scenario_and_profile_registries_share_east11():
    entity = bay_entity("east11")
    assert entity.slot_node_id == "east11_slot"
    assert ("east11", "east11_slot") in SUPPORTED_TARGETS
    assert ("east11", "east11_slot") in PARKING_TARGET_PROFILES
    assert any(item.bay_id == "east11" for item in BAY_ENTITIES)

    scenario = ParkingScenario(
        scenario_id="cap18-02-02-east11",
        start_node="w6",
        start_previous_node="w5",
        start_yaw_deg=0.0,
        spawn={"x": -9.5, "y": -30.5, "z": 6.7, "yaw_deg": 0.0},
        target_bay="east11",
        target_slot_node="east11_slot",
        parked_obstacle_bay=None,
        instruction="请将车辆停入东侧的空闲车位",
        expected_navigable_approach=("east11_slot",),
        success_conditions=("PARKING_COMPLETED",),
    )
    assert scenario.target_bay == "east11"


def test_east11_profile_resolves_to_descriptor_factories():
    profile = require_target_profile("east11", "east11_slot")
    assert profile.approach_node_id == "east11_slot_mouth"
    assert profile.slot_pose == pytest.approx((0.020172, -30.5, 0.0), abs=1e-9)
    assert profile.entry_xy == pytest.approx((-2.982828, -30.5), abs=1e-6)
    assert profile.arc_radius_m == 0.0
    assert profile.alignment_target.__name__ == "east11_alignment_target"
    assert profile.entry_route.__name__ == "east11_entry_route"


def test_legacy_bay03_bay11_profiles_keep_their_measured_factories():
    bay03 = require_target_profile("bay03", "park_slot")
    bay11 = require_target_profile("bay11", "bay11_slot")
    assert bay03.entry_route.__name__ == "build_bay03_entry_route"
    assert bay11.entry_route.__name__ == "build_bay11_entry_route"
    assert ("bay03", "park_slot") in ENTRY_ROUTE_BUILDERS
    assert ("bay11", "bay11_slot") in ENTRY_ROUTE_BUILDERS
    assert ("east11", "east11_slot") in ENTRY_ROUTE_BUILDERS
    assert ("east11", "east11_slot") in ENTRY_ROUTE_SELECTORS


# ---------------------------------------------------------------------------
# Production Entry planning
# ---------------------------------------------------------------------------


def test_east11_alignment_target_and_straight_route_use_measured_geometry():
    profile = require_target_profile("east11", "east11_slot")
    target = profile.alignment_target(task_id="cap18-02-02")
    assert target.bay_id == "east11"
    assert target.slot_node_id == "east11_slot"
    assert target.reference_xy == pytest.approx((-5.882828, -30.5), abs=1e-6)
    assert target.entry_xy == pytest.approx((-2.982828, -30.5), abs=1e-6)
    assert target.reference_heading_rad == pytest.approx(0.0, abs=1e-9)
    assert target.geometry_status == "valid"

    route, audit = build_east11_entry_route(
        task_id="cap18-02-02",
        actual_pose=(-5.8028, -30.5, 0.0),
        obstacle_points=(),
    )
    assert route.bay_id == "east11"
    assert route.slot_node_id == "east11_slot"
    assert route.length_m == pytest.approx(5.822972, abs=1e-4)
    assert all(abs(point[1] + 30.5) <= 1e-6 for point in route.points)
    assert audit.get("ok") is True


def test_east11_without_clearance_evidence_stays_unknown():
    profile = require_target_profile("east11", "east11_slot")
    route, audit = select_profile_entry_route(
        profile,
        task_id="cap18-02-02",
        actual_pose=(-5.8028, -30.5, 0.0),
        obstacle_points=(),
    )
    selection = audit.get("candidate_selection") or {}
    assert selection.get("status") == "UNKNOWN"
    assert audit.get("execution_ready") is False
    assert "entry_clearance_evidence_incomplete" in (audit.get("reasons") or ())


def test_east11_straight_route_is_not_misread_as_a_below_limit_arc():
    # Explicit far-away test obstacle so the production clearance validator has
    # an evidence set to run against. It is not a scene occupancy claim.
    profile = require_target_profile("east11", "east11_slot")
    route, audit = select_profile_entry_route(
        profile,
        task_id="cap18-02-02",
        actual_pose=(-5.8028, -30.5, 0.0),
        obstacle_points=((20.0, 20.0),),
    )
    selection = audit.get("candidate_selection") or {}
    assert selection.get("status") == "SELECTED"
    assert audit.get("ok") is True
    all_reasons = [
        str(reason)
        for item in selection.get("candidates") or ()
        for reason in item.get("reasons") or ()
    ]
    assert not any("min_radius_below_limit" in reason for reason in all_reasons)


# ---------------------------------------------------------------------------
# Live identity association
# ---------------------------------------------------------------------------


def _east11_constraints() -> SceneConstraintSet:
    descriptor = require_target_descriptor("east11")
    center = descriptor.bay_geometry.center_xy
    polygon = descriptor.bay_geometry.slot_polygon
    candidate = CandidateConstraint(
        constraint_candidate_key="cand:east11:measured",
        original_candidate_id="cand:east11:measured",
        level_id="L5.785",
        candidate_status="DISCOVERED",
        center_world_m=(center[0], center[1], 5.785),
        heading_deg=0.0,
        length_m=6.006,
        width_m=2.68,
        polygon_xy_m=tuple(polygon),
        supported_sides=(),
        supported_side_count=0,
        physical_support_count=0,
        open_side="left",
        boundary_object_ids=(),
        source_object_ids=(),
        source_snapshot_id=STATIC_SNAPSHOT,
        source_model_id=MODEL_ID,
        approach=None,
        geometry_evidence=(),
        uncertainty=(),
        not_occupancy_note="test fixture; not an occupancy claim",
        occupancy_status="UNKNOWN",
        target_binding_status=TARGET_BINDING_NOT_BOUND,
        entry_feasibility_status=ENTRY_FEASIBILITY_NOT_EVALUATED,
        is_effective_constraint_candidate=True,
        is_executable_maneuver=False,
    )
    return SceneConstraintSet(
        schema_version="1",
        scene_id=SCENE_ID,
        snapshot_id=STATIC_SNAPSHOT,
        model_id=MODEL_ID,
        model_status="PARTIAL",
        timestamp_utc=TS,
        coordinate_frame=COORDINATE_FRAME,
        units=dict(UNITS),
        world_identity={"map_name": MAP, "carla_endpoint": "127.0.0.1:2000"},
        floor_levels=(
            FloorLevelCandidate(
                level_id="L5.785",
                z_m=5.785,
                support_object_count=4,
                support_area_m2=100.0,
                bounds_m=(-20.0, 20.0, -40.0, -20.0),
                level_status="DOMINANT",
                evidence=("test fixture",),
                limitations=(),
            ),
        ),
        dominant_level_id="L5.785",
        ego_level_association="UNKNOWN",
        ego_level_id=None,
        candidates=(candidate,),
        candidate_status_counts={
            "DISCOVERED": 1,
            "PARTIAL": 0,
            "UNKNOWN": 0,
            "REJECTED": 0,
        },
        static_obstacles=(),
        dynamic_obstacles=(),
        obstacle_status_counts={"KNOWN_OBSTACLE": 0, "UNKNOWN_OBSTACLE": 0},
        geometry_complete_obstacle_count=0,
        open_regions=(),
        relation_summary={},
        scene_bounds_summary={},
        extraction_status="PARTIAL",
        extraction_reasons=("test fixture",),
        source_provenance={},
        limitations=(),
    )


def test_live_identity_association_qualifies_east11_from_measured_polygon():
    identities = derive_live_bay_identities(_east11_constraints())
    east11 = next(item for item in identities if item.bay_id == "east11")
    assert east11.qualified is True
    assert east11.overlap_ratio == pytest.approx(1.0, abs=1e-9)
    assert east11.center_delta_m == pytest.approx(0.0, abs=1e-9)
    mappings = qualified_identity_mappings(identities)
    assert any(
        mapping.bay_id == "east11" and mapping.slot_node_id == "east11_slot"
        for mapping in mappings
    )


# ---------------------------------------------------------------------------
# Full SkillGraph composition and validation
# ---------------------------------------------------------------------------


def test_east11_enters_the_production_skill_graph_with_unknowns_preserved():
    descriptor = require_target_descriptor("east11")
    profile = require_target_profile("east11", "east11_slot")
    target = profile.alignment_target(task_id="cap18-02-02")
    evidence = MeasuredTargetEvidence(
        target=target,
        obstacle_count=0,
        unknown_cell_count=432,
        occupancy_grid_available=False,
        boundary_kind="painted",
        boundary_unverified=not descriptor.boundary_verified,
        geometry_production_ready=descriptor.geometry_production_ready,
        source="descriptor:east11",
    )
    registry = build_default_registry()
    result = plan_scene_skill_graph(
        "cap18-02-02:east11",
        evidence,
        None,
        registry,
        task=ParkingTaskSpec(
            task_id="cap18-02-02",
            target_id="east11",
            slot_node_id="east11_slot",
        ),
        preferred_slot_id="east11_slot",
        target_identity_verified=True,
    )
    composition = result.composition
    assert composition.status == "PENDING_EVIDENCE"
    assert result.bundle.facts.boundary_unverified is True
    assert result.bundle.facts.occupancy_grid_available is False
    assert "occupancy_grid_unavailable" in composition.evidence_gaps
    node_ids = {node.node_id for node in composition.graph.nodes}
    assert {"enter_bay", "verify_entry", "align_vehicle"} <= node_ids

    validation = SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
        planning=PlanningEvidence(),
        require_executable=False,
    ).validate(composition.graph)
    assert validation.ok is True
    assert not any(
        "IDENTITY_MISMATCH" in str(issue.code)
        or "TARGET" in str(issue.code)
        for issue in validation.issues
    )


def test_evidence_runner_is_descriptor_driven_not_east11_hardcoded():
    for relative in (
        "scripts/cap17_02_03_02f_evidence_task.py",
        "scripts/cap17_02_03_02b_reobserve.py",
    ):
        text = (REPO_ROOT / relative).read_text(encoding="utf-8")
        assert "--target-descriptor" in text
        assert "load_target_descriptor_config" in text
        assert 'TARGET_BAY_ID = "east11"' not in text
        assert 'candidate_id="east11_approach_entry"' not in text