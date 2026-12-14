"""CAP-18.02-07 offline tests: connector-level evidence assessment.

Synthetic occupancy/obstacle fixtures exercise the classifier; the archived
real east11 evidence is replayed read-only for one integration check.  No
CARLA, Kernel, permit or vehicle motion is involved.
"""

from __future__ import annotations

import json
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla.connector_assessment import (
    ASSESSMENT_SCHEMA,
    CLASS_BOUNDARY_EVIDENCE_PENDING,
    CLASS_CONFIRMED_PHYSICAL_OBSTACLE,
    CLASS_GEOMETRY_INFEASIBLE,
    CLASS_INSUFFICIENT_COVERAGE,
    CLASS_OBSERVED_CLEAR,
    COVERAGE_FULL,
    COVERAGE_OUTSIDE,
    EVIDENCE_FRESH,
    EVIDENCE_SCENE_MISMATCH,
    EVIDENCE_STALE,
    ConnectorEvidenceContext,
    assess_connector,
    assess_joint_plan,
)
from vln.carla.joint_parking import (
    JointParkingCandidate,
    JointParkingPlan,
    VehicleStartPose,
)
from vln.carla.north_strip_w6_reassessment import Obstacle
from vln.carla.north_w6_connector_search import CellGrid
from vln.carla.parking_geometry import Footprint
from vln.carla.rejection_regeneration import (
    CLASS_KNOWN_OBSTACLE,
    CLASS_OUTSIDE_SCENE,
    CandidateRejection,
    select_regeneration_strategy,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
EAST11_EVIDENCE = (
    REPO_ROOT
    / "docs/evidence/cap-15-auto-skill-demo-01b/feasibility-east11-r2"
)
TS = "2026-12-07T00:00:00+00:00"
CLEAR = "KNOWN_CLEAR_AT_TESTED_QUERY"
KNOWN = "KNOWN_OBSTACLE"
UNKNOWN = "UNKNOWN"


def _grid(*, known=(), unknown=()) -> CellGrid:
    nx, ny = 30, 5
    statuses = [CLEAR] * (nx * ny)
    for ix, iy in known:
        statuses[iy * nx + ix] = KNOWN
    for ix, iy in unknown:
        statuses[iy * nx + ix] = UNKNOWN
    return CellGrid(
        origin_x=0.0,
        origin_y=0.0,
        step_m=0.5,
        nx=nx,
        ny=ny,
        statuses=tuple(statuses),
    )


def _footprint() -> Footprint:
    return Footprint(half_length=1.0, half_width=0.5, front_margin=0.0)


def _inputs(
    grid: CellGrid,
    *,
    obstacles=(),
) -> SimpleNamespace:
    return SimpleNamespace(
        cells=grid,
        w6=SimpleNamespace(
            footprint=_footprint(),
            known_obstacles=tuple(obstacles),
            tolerances=SimpleNamespace(obstacle_clearance_m=0.2),
        ),
    )


def _path(start_x: float = 2.0, end_x: float = 10.0, y: float = 1.25):
    points = []
    step = 0.25
    x = start_x
    while x <= end_x + 1e-9:
        points.append([round(x, 6), y, 0.0])
        x += step
    return points


def _obstacle(
    object_id: str = "real-object-1",
    *,
    x_span=(4.0, 6.0),
    y_span=(0.5, 2.0),
) -> Obstacle:
    return Obstacle(
        object_id=object_id,
        name="StaticMeshActor_test",
        x_span_m=x_span,
        y_span_m=y_span,
        z_span_m=(5.9, 7.4),
        status=KNOWN,
        source_path="static_geometry.json",
        source_pointer="/objects/0",
        ray_confirmed=True,
    )


def _candidate(
    *,
    candidate_id: str = "cand-1",
    path=None,
    classification: str = "FEASIBLE",
    rejection_reasons=(),
    feasible: bool = True,
    hard_failures=(),
    known_pose_count: int = 0,
    unknown_pose_count: int = 0,
    outside_pose_count: int = 0,
    known_cell_count: int = 0,
    unknown_cell_count: int = 0,
) -> JointParkingCandidate:
    return JointParkingCandidate(
        candidate_id=candidate_id,
        connector_planner="test",
        start_pose={"x": 0.0, "y": 1.25, "yaw_rad": 0.0},
        connector={
            "family_id": "TEST_FAMILY",
            "path": _path() if path is None else path,
            "hard_failures": list(hard_failures),
            "known_obstacle_pose_count": known_pose_count,
            "unknown_pose_count": unknown_pose_count,
            "outside_coverage_pose_count": outside_pose_count,
            "known_obstacle_cell_count": known_cell_count,
            "unknown_cell_count": unknown_cell_count,
            "max_required_steer_deg": 0.0,
            "steering_limit_deg": 45.0,
        },
        staging_pose={"endpoint_id": "staging", "x": 10.0, "y": 1.25},
        approach={},
        alignment={},
        entry={},
        feasible=feasible,
        classification=classification,
        rejection_reasons=tuple(rejection_reasons),
    )


def _context(
    *,
    scene_id: str = "scene:test",
    freshness: str = EVIDENCE_FRESH,
    frame: int = 42,
    boundary_records=(),
    target_verified_boundary: bool = True,
    captured_at_utc: str = TS,
) -> ConnectorEvidenceContext:
    return ConnectorEvidenceContext(
        scene_id=scene_id,
        observation_id=f"{scene_id}:obs:42",
        frame=frame,
        captured_at_utc=captured_at_utc,
        source="test capture",
        freshness=freshness,
        target_identity={"bay_id": "test", "slot_node_id": "slot"},
        boundary_records=tuple(boundary_records),
        target_verified_boundary=target_verified_boundary,
    )


# 1. Real obstacle vs OUTSIDE_GRID ------------------------------------------------


def test_confirmed_obstacle_and_outside_grid_are_distinct() -> None:
    grid = _grid(known=((10, 2),))
    obstacle = _obstacle()
    known = assess_connector(
        _candidate(classification="INFEASIBLE_KNOWN_OBSTACLE", feasible=False),
        scene_id="scene:test",
        inputs=_inputs(grid, obstacles=(obstacle,)),
        evidence=_context(),
    )
    assert known.classification == CLASS_CONFIRMED_PHYSICAL_OBSTACLE
    assert known.physical_obstacles
    assert known.physical_obstacles[0].object_id == "real-object-1"

    outside = assess_connector(
        _candidate(
            path=[[20.0, 1.25, 0.0], [21.0, 1.25, 0.0]],
            classification="OUTSIDE_GRID",
            feasible=False,
        ),
        scene_id="scene:test",
        inputs=_inputs(_grid()),
        evidence=_context(),
    )
    assert outside.classification == CLASS_INSUFFICIENT_COVERAGE
    assert outside.coverage_status == COVERAGE_OUTSIDE
    assert outside.physical_obstacles == ()
    assert "CONNECTOR_OUTSIDE_COVERAGE_POSES:2" in outside.reasons


def test_measured_object_geometry_is_attached_to_known_cell_evidence() -> None:
    grid = _grid(known=((15, 2),))
    cell_evidence = {
        "x15_y2": {
            "query_ids": [
                "run_target_424242_x_minus_to_plus",
                "run_target_424242_x_plus_to_minus",
            ]
        }
    }
    context = ConnectorEvidenceContext(
        scene_id="scene:test",
        observation_id="obs",
        frame=9,
        captured_at_utc=TS,
        source="test capture",
        freshness=EVIDENCE_FRESH,
        cell_evidence=cell_evidence,
        physical_objects={
            "424242": {
                "name": "StaticMeshActor_real",
                "source_api": "world.get_environment_objects",
                "world_bounding_box": {
                    "x_span_m": [7.0, 8.0],
                    "y_span_m": [0.0, 2.5],
                    "z_span_m": [5.9, 7.4],
                },
            }
        },
    )
    result = assess_connector(
        _candidate(classification="INFEASIBLE_KNOWN_OBSTACLE", feasible=False),
        scene_id="scene:test",
        inputs=_inputs(grid),
        evidence=context,
    )
    obstacle = result.physical_obstacles[0]
    assert obstacle.object_id == "424242"
    assert obstacle.name == "StaticMeshActor_real"
    assert obstacle.evidence_kind == "MEASURED_OBJECT_CELL"
    assert obstacle.x_span_m == (7.0, 8.0)
    assert obstacle.z_span_m == (5.9, 7.4)
    assert any("world.get_environment_objects" in ref for ref in obstacle.evidence_refs)


def test_known_obstacle_classification_without_evidence_is_not_accepted() -> None:
    result = assess_connector(
        _candidate(classification="INFEASIBLE_KNOWN_OBSTACLE", feasible=False),
        scene_id="scene:test",
        inputs=_inputs(_grid()),
        evidence=_context(),
    )
    assert result.classification == CLASS_INSUFFICIENT_COVERAGE
    assert CLASS_CONFIRMED_PHYSICAL_OBSTACLE not in result.classes
    assert "KNOWN_OBSTACLE_EVIDENCE_UNTRACEABLE" in result.reasons


# 2. OUTSIDE_GRID is never upgraded ------------------------------------------------


def test_outside_grid_stays_insufficient_coverage() -> None:
    result = assess_connector(
        _candidate(
            path=[[20.0, 1.25, 0.0], [21.0, 1.25, 0.0]],
            classification="OUTSIDE_GRID",
            feasible=False,
        ),
        scene_id="scene:test",
        inputs=_inputs(_grid()),
        evidence=_context(),
    )
    assert result.classification == CLASS_INSUFFICIENT_COVERAGE
    assert result.observed_clear is False
    assert result.coverage_status == COVERAGE_OUTSIDE


# 3. UNKNOWN is never promoted -----------------------------------------------------


def test_unknown_cells_are_not_promoted_to_clear() -> None:
    result = assess_connector(
        _candidate(classification="UNKNOWN", feasible=False),
        scene_id="scene:test",
        inputs=_inputs(_grid(unknown=((16, 2),))),
        evidence=_context(),
    )
    assert result.classification == CLASS_INSUFFICIENT_COVERAGE
    assert result.unknown_cell_count > 0
    assert result.observed_clear is False
    assert any(reason.startswith("CONNECTOR_UNKNOWN_POSES") for reason in result.reasons)


# 4. Connector <-> real obstacle association ---------------------------------------


def test_obstacle_identity_and_cells_are_traceable() -> None:
    grid = _grid(known=((10, 2), (11, 2)))
    result = assess_connector(
        _candidate(classification="INFEASIBLE_KNOWN_OBSTACLE", feasible=False),
        scene_id="scene:test",
        inputs=_inputs(grid, obstacles=(_obstacle(),)),
        evidence=_context(
            frame=77,
        ),
    )
    assert result.classification == CLASS_CONFIRMED_PHYSICAL_OBSTACLE
    obstacle = result.physical_obstacles[0]
    assert obstacle.object_id == "real-object-1"
    assert obstacle.evidence_kind == "PHYSICAL_OBSTACLE_BBOX"
    assert obstacle.ray_confirmed is True
    assert obstacle.frame == 77
    assert obstacle.first_contact
    assert any(segment.obstacle_ids for segment in result.segments)


# 5. Swept-path coverage ------------------------------------------------------------


def test_segments_cover_the_complete_swept_path() -> None:
    path = _path(2.0, 10.0)
    result = assess_connector(
        _candidate(path=path),
        scene_id="scene:test",
        inputs=_inputs(_grid()),
        evidence=_context(),
    )
    assert result.classification == CLASS_OBSERVED_CLEAR
    assert result.coverage_status == COVERAGE_FULL
    assert result.segments
    assert result.segments[0].start_index == 0
    assert result.segments[-1].end_index == len(path) - 1
    for previous, current in zip(result.segments, result.segments[1:]):
        assert current.start_index == previous.end_index
        assert current.station_start_m >= previous.station_end_m - 1e-9
    assert all(segment.pose_count > 0 for segment in result.segments)


# 6. Freshness ---------------------------------------------------------------------


def test_stale_evidence_never_yields_observed_clear() -> None:
    stale = assess_connector(
        _candidate(),
        scene_id="scene:test",
        inputs=_inputs(_grid()),
        evidence=_context(freshness=EVIDENCE_STALE),
    )
    assert stale.classification == CLASS_INSUFFICIENT_COVERAGE
    assert "CONNECTOR_EVIDENCE_STALE" in stale.reasons


def test_freshness_is_derived_from_the_capture_time() -> None:
    captured = datetime.now(timezone.utc) - timedelta(minutes=20)
    context = ConnectorEvidenceContext(
        scene_id="scene:test",
        observation_id="obs",
        frame=1,
        captured_at_utc=captured.isoformat(),
        source="test",
        max_age_s=60.0,
        now_utc=datetime.now(timezone.utc),
    )
    assert context.resolved_freshness() == EVIDENCE_STALE


# 7. Scene identity mismatch -------------------------------------------------------


def test_scene_identity_mismatch_blocks_clear_assessment() -> None:
    result = assess_connector(
        _candidate(),
        scene_id="scene:test",
        inputs=_inputs(_grid()),
        evidence=_context(scene_id="scene:other"),
    )
    assert result.evidence_state == EVIDENCE_SCENE_MISMATCH
    assert result.classification == CLASS_INSUFFICIENT_COVERAGE
    assert "CONNECTOR_EVIDENCE_SCENE_MISMATCH" in result.reasons


# 8. Provenance of targeted acquisition --------------------------------------------


def test_evidence_provenance_is_preserved_in_the_assessment() -> None:
    result = assess_connector(
        _candidate(),
        scene_id="scene:test",
        inputs=_inputs(_grid()),
        evidence=_context(frame=1234),
    )
    metadata = result.to_metadata()
    assert metadata["schema"] == ASSESSMENT_SCHEMA
    assert metadata["evidence"]["observation_id"] == "scene:test:obs:42"
    assert metadata["evidence"]["frame"] == 1234
    assert metadata["evidence"]["captured_at_utc"] == TS
    assert metadata["evidence"]["source"] == "test capture"
    assert metadata["scene_id"] == "scene:test"


# 9. Rejection-driven regeneration -------------------------------------------------


def _rejection(cls: str, candidate_id: str = "cand-1") -> CandidateRejection:
    return CandidateRejection(
        rejection_id=f"R1:{candidate_id}:{cls}",
        candidate_id=candidate_id,
        generation_round=1,
        production_classification="OUTSIDE_GRID",
        classes=(cls,),
        rejection_reasons=(cls,),
        evidence={},
        candidate_geometry={"staging_endpoint_id": "staging"},
    )


def _plan(candidates, selected=None) -> JointParkingPlan:
    return JointParkingPlan(
        status="FEASIBLE" if selected is not None else "INFEASIBLE",
        scene_id="scene:test",
        target_id="test",
        start_pose=VehicleStartPose(
            0.0, 1.25, 5.8, 0.0, 0.0, "test", TS
        ),
        selected=selected,
        candidates=tuple(candidates),
    )


def test_physical_obstacle_selects_obstacle_aware_regeneration() -> None:
    candidate = _candidate(
        classification="INFEASIBLE_KNOWN_OBSTACLE", feasible=False
    )
    plan = _plan((candidate,))
    assessment = assess_joint_plan(
        plan,
        inputs=_inputs(_grid(known=((10, 2),)), obstacles=(_obstacle(),)),
        evidence=_context(),
    )
    strategy, termination, required = select_regeneration_strategy(
        plan,
        (_rejection(CLASS_KNOWN_OBSTACLE),),
        all_endpoints=(SimpleNamespace(endpoint_id="staging", lateral_m=0.0),),
        assessment=assessment,
    )
    assert strategy is not None
    assert strategy.topology_search is True
    assert strategy.strategy_id == "OBSTACLE_AWARE_TOPOLOGY_AND_ALTERNATIVE_STAGING"
    assert "alternative_connector_geometry" in required


def test_coverage_gap_requests_evidence_instead_of_more_geometry() -> None:
    candidate = _candidate(
        path=[[20.0, 1.25, 0.0], [21.0, 1.25, 0.0]],
        classification="OUTSIDE_GRID",
        feasible=False,
    )
    plan = _plan((candidate,))
    assessment = assess_joint_plan(
        plan, inputs=_inputs(_grid()), evidence=_context()
    )
    strategy, termination, required = select_regeneration_strategy(
        plan,
        (_rejection(CLASS_OUTSIDE_SCENE),),
        all_endpoints=(SimpleNamespace(endpoint_id="staging", lateral_m=0.0),),
        assessment=assessment,
    )
    assert strategy is None
    assert termination == "PENDING_REQUIRED_EVIDENCE"
    assert "extended_scene_coverage" in required


# 10. Unbypassable real obstacle keeps the plan blocked -----------------------------


def test_real_obstacle_keeps_route_blocked() -> None:
    candidate = _candidate(
        classification="INFEASIBLE_KNOWN_OBSTACLE", feasible=False
    )
    plan = _plan((candidate,))
    assessment = assess_joint_plan(
        plan,
        inputs=_inputs(_grid(known=((10, 2),)), obstacles=(_obstacle(),)),
        evidence=_context(),
    )
    assert assessment.route_state == CLASS_CONFIRMED_PHYSICAL_OBSTACLE
    assert assessment.selected_candidate_id is None


# 11. Insufficient new evidence stays UNKNOWN/BLOCKED -------------------------------


def test_insufficient_evidence_keeps_joint_plan_unknown() -> None:
    candidate = _candidate(classification="UNKNOWN", feasible=False)
    plan = _plan((candidate,))
    assessment = assess_joint_plan(
        plan, inputs=_inputs(_grid(unknown=((16, 2),))), evidence=_context()
    )
    assert assessment.route_state == CLASS_INSUFFICIENT_COVERAGE
    assert assessment.selected_observed_clear is False
    assert "new_occupancy_observation" in assessment.required_evidence


# 12. Route assessment consumes the connector assessment ----------------------------


def test_complete_route_assessment_consumes_connector_assessment() -> None:
    from vln.skills.requirement_extraction import (
        assess_complete_route_feasibility,
    )

    candidate = _candidate(classification="UNKNOWN", feasible=False)
    plan = _plan((candidate,))
    assessment = assess_joint_plan(
        plan, inputs=_inputs(_grid(unknown=((16, 2),))), evidence=_context()
    )
    route = assess_complete_route_feasibility(
        plan,
        connector_assessment=assessment,
        scene_evidence=_context(),
    )
    assert route["ok"] is False
    assert route["connector_assessment"] is not None
    assert route["connector_route_state"] == CLASS_INSUFFICIENT_COVERAGE
    assert any(
        reason.startswith("CONNECTOR_ROUTE_STATE:")
        for reason in route["reasons"]
    )


def test_far_pending_boundary_is_not_attached_to_an_observed_clear_connector() -> None:
    boundary = {
        "boundary_id": "edge-far",
        "boundary_type": "UNKNOWN_BOUNDARY",
        "verification_status": "UNVERIFIED",
        "segment": {"start_m": [0.0, 20.0], "end_m": [12.0, 20.0]},
        "evidence_source": "painted only",
        "frame": 42,
        "timestamp_utc": TS,
        "observation_id": "obs",
    }
    result = assess_connector(
        _candidate(),
        scene_id="scene:test",
        inputs=_inputs(_grid()),
        evidence=_context(boundary_records=(boundary,), target_verified_boundary=False),
    )
    assert result.classification == CLASS_OBSERVED_CLEAR
    assert result.pending_boundary_ids == ()


def test_boundary_pending_is_reported_separately() -> None:
    boundary = {
        "boundary_id": "edge-north",
        "boundary_type": "UNKNOWN_BOUNDARY",
        "verification_status": "UNVERIFIED",
        "segment": {"start_m": [0.0, 2.0], "end_m": [12.0, 2.0]},
        "evidence_source": "painted only",
        "frame": 42,
        "timestamp_utc": TS,
        "observation_id": "obs",
    }
    result = assess_connector(
        _candidate(classification="PENDING_BOUNDARY_VERIFICATION", feasible=False),
        scene_id="scene:test",
        inputs=_inputs(_grid()),
        evidence=_context(boundary_records=(boundary,), target_verified_boundary=False),
    )
    assert result.classification == CLASS_BOUNDARY_EVIDENCE_PENDING
    assert result.pending_boundary_ids == ("edge-north",)


def test_geometry_infeasible_is_not_reported_as_obstacle() -> None:
    result = assess_connector(
        _candidate(
            classification="INFEASIBLE_KINEMATICS",
            feasible=False,
            hard_failures=("steering_limit_exceeded:50deg>45deg",),
        ),
        scene_id="scene:test",
        inputs=_inputs(_grid()),
        evidence=_context(),
    )
    assert result.classification == CLASS_GEOMETRY_INFEASIBLE
    assert result.physical_obstacles == ()


def test_mixed_obstacle_and_coverage_keeps_both_evidence_requests() -> None:
    # The path is partly outside the grid and its in-grid part hits a known
    # cell.  The primary verdict is the physical obstacle, but the missing
    # coverage is still reported and requested.
    grid = _grid(known=((10, 2),))
    candidate = _candidate(
        path=[[2.0, 1.25, 0.0], [6.0, 1.25, 0.0], [20.0, 1.25, 0.0]],
        classification="INFEASIBLE_KNOWN_OBSTACLE",
        feasible=False,
    )
    plan = _plan((candidate,))
    assessment = assess_joint_plan(
        plan,
        inputs=_inputs(grid, obstacles=(_obstacle(),)),
        evidence=_context(),
    )
    item = assessment.candidates[0]
    assert item.classification == CLASS_CONFIRMED_PHYSICAL_OBSTACLE
    assert CLASS_INSUFFICIENT_COVERAGE in item.classes
    assert CLASS_CONFIRMED_PHYSICAL_OBSTACLE in assessment.route_classes
    assert CLASS_INSUFFICIENT_COVERAGE in assessment.route_classes
    assert assessment.all_class_counts[CLASS_INSUFFICIENT_COVERAGE] == 1
    assert "alternative_connector_geometry" in assessment.required_evidence
    assert "extended_scene_coverage" in assessment.required_evidence


def test_stale_physical_evidence_still_blocks_but_is_flagged() -> None:
    result = assess_connector(
        _candidate(classification="INFEASIBLE_KNOWN_OBSTACLE", feasible=False),
        scene_id="scene:test",
        inputs=_inputs(_grid(known=((10, 2),)), obstacles=(_obstacle(),)),
        evidence=_context(freshness=EVIDENCE_STALE),
    )
    assert result.classification == CLASS_CONFIRMED_PHYSICAL_OBSTACLE
    assert CLASS_INSUFFICIENT_COVERAGE in result.classes
    assert "CONNECTOR_PHYSICAL_EVIDENCE_STALE" in result.reasons


def test_scene_mismatch_does_not_accept_foreign_obstacle_evidence() -> None:
    result = assess_connector(
        _candidate(classification="INFEASIBLE_KNOWN_OBSTACLE", feasible=False),
        scene_id="scene:test",
        inputs=_inputs(_grid(known=((10, 2),)), obstacles=(_obstacle(),)),
        evidence=_context(scene_id="scene:other"),
    )
    assert result.classification == CLASS_INSUFFICIENT_COVERAGE
    assert result.evidence_state == EVIDENCE_SCENE_MISMATCH
    assert CLASS_CONFIRMED_PHYSICAL_OBSTACLE not in result.classes


# Real archived evidence replay (read-only) ----------------------------------------


def test_real_east11_occupancy_assessment_does_not_promote_unknowns() -> None:
    occupancy_path = EAST11_EVIDENCE / "live_occupancy.json"
    if not occupancy_path.is_file():
        pytest.skip("archived east11 live occupancy is absent")
    payload = json.loads(occupancy_path.read_text(encoding="utf-8"))
    cells = payload["cells"]
    nx, ny, step = cells["nx"], cells["ny"], cells["step_m"]
    ox, oy = cells["origin_xy_m"]
    statuses = list(payload["statuses"])
    assert len(statuses) == nx * ny
    grid = CellGrid(ox, oy, step, nx, ny, tuple(statuses))
    path = [[-8.5, -30.5, 0.0], [-6.0, -30.5, 0.0], [-2.98, -30.5, 0.0]]
    result = assess_connector(
        _candidate(path=path),
        scene_id="east11:archived",
        inputs=_inputs(grid),
        evidence=_context(scene_id="east11:archived"),
    )
    assert result.unknown_cell_count >= 0
    # Whatever the archived grid contains, the assessment never claims the
    # route is clear while unknown or known cells remain on the swept path.
    if result.unknown_pose_count or result.known_pose_count:
        assert result.classification != CLASS_OBSERVED_CLEAR