"""CAP-18.03-01 tests: geometry reconciliation, viewpoint planning, canonical
evidence, and production connector re-evaluation.

All fixtures are synthetic; the real CARLA validation lives in
``scripts/cap18_03_01_reconciliation_viewpoints.py``.
"""

from __future__ import annotations

from datetime import datetime, timedelta, timezone

import pytest

from vln.carla.canonical_evidence import update_canonical_evidence
from vln.carla.connector_assessment import (
    CLASS_CONFIRMED_PHYSICAL_OBSTACLE,
    CLASS_INSUFFICIENT_COVERAGE,
    ConnectorEvidenceContext,
    assess_connector,
)
from vln.carla.geometry_reconciliation import (
    STATE_BBOX_ONLY_AMBIGUOUS,
    STATE_EVIDENCE_CONFLICT,
    STATE_MEASURED_CLEAR,
    STATE_RAY_CONFIRMED_OBSTACLE,
    STATE_UNKNOWN_PRESERVED,
    reconcile_geometry_evidence,
)
from vln.carla.joint_parking import JointParkingCandidate
from vln.carla.north_w6_connector_search import CellGrid
from vln.carla.parking_geometry import Footprint
from vln.carla.viewpoint_planning import (
    CameraModel,
    CameraMount,
    TargetPoint,
    compose_camera_transform,
    decode_depth_normalized,
    evaluate_actual_view,
    greedy_select_viewpoints,
    predict_view_coverage,
    project_world_point,
)

TS = "2026-12-07T12:00:00+00:00"
CLEAR = "KNOWN_CLEAR_AT_TESTED_QUERY"
KNOWN = "KNOWN_OBSTACLE"
UNKNOWN = "UNKNOWN"


# --------------------------------------------------------------------------- #
# Geometry reconciliation
# --------------------------------------------------------------------------- #


def _occupancy_capture(cells):
    return {
        "coverage_xy_m": [0.0, 4.0, 0.0, 3.0],
        "step_m": 1.0,
        "spec": {"resolution_m": 1.0, "scene_id": "scene:test"},
        "frame_before": 10,
        "frame_after": 11,
        "captured_at_utc": TS,
        "cell_evidence": cells,
    }


def _static_geometry(objects, actors=()):
    return {
        "frame": 11,
        "captured_at_utc": TS,
        "environment_objects": list(objects),
        "live_actors": list(actors),
    }


def _env_object(object_id, x0, x1, y0, y1, *, z0=5.9, z1=7.4):
    return {
        "object_id": object_id,
        "name": f"StaticMeshActor_{object_id}",
        "source_api": "world.get_environment_objects(CityObjectLabel.Any)",
        "world_bounding_box": {
            "center_m": [(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2],
            "x_span_m": [x0, x1],
            "y_span_m": [y0, y1],
            "z_span_m": [z0, z1],
            "rotation_deg": [0.0, 0.0, 0.0],
        },
    }


def _cell(ix, iy, status, cause, query_ids=()):
    return {
        "ix": ix,
        "iy": iy,
        "status": status,
        "cause": cause,
        "query_ids": list(query_ids),
        "observation_id": "obs-1",
    }


def test_geometry_sources_and_coordinate_consistency() -> None:
    capture = _occupancy_capture(
        [
            _cell(0, 0, KNOWN, "BODY_HEIGHT_RAY_HIT"),
            _cell(1, 0, UNKNOWN, "HORIZONTAL_EVIDENCE_UNKNOWN:CONFIRMED_OBJECT_BBOX_OVERLAPS_CELL_SQUARE"),
            _cell(2, 0, CLEAR, None),
            _cell(3, 0, UNKNOWN, "HORIZONTAL_EVIDENCE_UNKNOWN:TARGETED_OBJECT_MESH_UNRESOLVED"),
        ]
    )
    static = _static_geometry(
        [_env_object("env-1", 0.0, 1.0, 0.0, 1.0)],
        actors=[
            {
                "actor_id": 9,
                "type_id": "vehicle.test",
                "source_api": "world.get_actors()",
                "transform": {
                    "location_m": [1.5, 0.5, 5.8],
                    "rotation_deg": [0.0, 0.0, 0.0],
                },
                "bounding_box_local": {
                    "location_m": [0.0, 0.0, 0.0],
                    "extent_m": [0.5, 0.5, 0.8],
                },
            }
        ],
    )
    report = reconcile_geometry_evidence(
        capture,
        static,
        scene_id="scene:test",
        level_bbs=[
            {
                "object_id": "level-1",
                "source_api": "world.get_level_bbs",
                "world_bounding_box": {
                    "center_m": [2.5, 0.5, 6.5],
                    "x_span_m": [2.0, 3.0],
                    "y_span_m": [0.0, 1.0],
                    "z_span_m": [5.9, 7.4],
                },
            }
        ],
    )
    cells = report.cell_map()
    assert cells["x0_y0"].state == STATE_RAY_CONFIRMED_OBSTACLE
    assert "env-1" in cells["x0_y0"].object_ids
    assert cells["x1_y0"].state == STATE_BBOX_ONLY_AMBIGUOUS
    assert "9" in cells["x1_y0"].object_ids
    assert cells["x2_y0"].state == STATE_MEASURED_CLEAR
    assert cells["x3_y0"].state == STATE_UNKNOWN_PRESERVED
    assert cells["x1_y0"].x_m == 1.5 and cells["x1_y0"].y_m == 0.5
    assert report.source_counts["ENVIRONMENT_OBJECT_BBOX"] >= 1
    assert report.source_counts["ACTOR_BOUNDING_BOX"] >= 1
    assert report.source_counts["LEVEL_BOUNDING_BOX"] >= 1
    assert all(
        obj.collision_geometry == "NOT_EXPOSED_BY_CARLA_0.10"
        for obj in report.objects
    )


def test_raycast_hit_is_associated_but_miss_is_not_clear() -> None:
    capture = _occupancy_capture(
        [
            _cell(0, 0, KNOWN, "BODY_HEIGHT_RAY_HIT"),
            _cell(1, 0, UNKNOWN, "BODY_HIT_UNATTRIBUTED_OR_NON_VOLUMETRIC"),
        ]
    )
    report = reconcile_geometry_evidence(
        capture,
        _static_geometry([]),
        scene_id="scene:test",
        raycast_probes=[{"cell_id": "x0_y0", "hit": True, "distance_m": 1.0}],
    )
    cells = report.cell_map()
    assert cells["x0_y0"].ray_confirmed is True
    assert cells["x1_y0"].state == STATE_UNKNOWN_PRESERVED
    assert report.source_counts["RAYCAST_HIT"] == 1
    # A miss cannot create a CLEAR state; x1 remains UNKNOWN.
    assert cells["x1_y0"].occupancy_status == UNKNOWN


def test_identity_conflict_fails_closed() -> None:
    cell = _cell(
        0,
        0,
        KNOWN,
        "BODY_HEIGHT_RAY_HIT",
        [
            "run_target_111_x_minus_to_plus",
            "run_target_222_x_minus_to_plus",
        ],
    )
    cell["conflict"] = True
    capture = _occupancy_capture([cell])
    static = _static_geometry(
        [
            _env_object("111", 0.0, 1.0, 0.0, 1.0),
            _env_object("222", 0.0, 1.0, 0.0, 1.0),
        ]
    )
    report = reconcile_geometry_evidence(
        capture, static, scene_id="scene:test"
    )
    cell = report.cell_map()["x0_y0"]
    assert cell.state == STATE_EVIDENCE_CONFLICT
    assert "OCCUPANCY_EVIDENCE_CONFLICT" in cell.conflicts
    assert "MULTIPLE_OBJECT_IDENTITIES_OVERLAP_CELL" in cell.identity_ambiguities
    assert report.conflict_count == 1


# --------------------------------------------------------------------------- #
# Viewpoint planning
# --------------------------------------------------------------------------- #


def _camera() -> CameraModel:
    return CameraModel(
        width=100,
        height=50,
        hfov_deg=90.0,
        blueprint_attributes={"image_size_x": "100", "image_size_y": "50", "fov": "90"},
    )


def _transform(x=0.0, y=0.0, z=1.0, yaw=0.0, pitch=0.0):
    return {
        "x": x,
        "y": y,
        "z": z,
        "yaw_deg": yaw,
        "pitch_deg": pitch,
        "roll_deg": 0.0,
    }


def test_camera_intrinsics_and_projection() -> None:
    camera = _camera()
    assert camera.fx == pytest.approx(50.0)
    assert camera.vfov_deg == pytest.approx(53.130102, rel=1e-5)
    center = project_world_point(camera, _transform(), (10.0, 0.0, 1.0))
    assert center["u_px"] == pytest.approx(50.0)
    assert center["v_px"] == pytest.approx(25.0)
    right = project_world_point(camera, _transform(), (10.0, 1.0, 1.0))
    assert right["u_px"] > 50.0
    up = project_world_point(camera, _transform(), (10.0, 0.0, 2.0))
    assert up["v_px"] < 25.0
    behind = project_world_point(camera, _transform(), (-10.0, 0.0, 1.0))
    assert behind is None
    outside = project_world_point(camera, _transform(), (1.0, 10.0, 1.0))
    assert outside["inside_image"] is False


def test_compose_camera_transform_rotates_mount_with_ego() -> None:
    ego = {"x": 0.0, "y": 0.0, "z": 5.8, "yaw_deg": 180.0}
    mount = CameraMount("front", 1.0, 0.0, 1.5, -5.0, 0.0)
    transform = compose_camera_transform(ego, mount)
    assert transform["x"] == pytest.approx(-1.0)
    assert transform["y"] == pytest.approx(0.0)
    assert abs(abs(transform["yaw_deg"]) - 180.0) < 1e-6


def test_occlusion_filtering_and_greedy_selection() -> None:
    camera = _camera()
    targets = (
        TargetPoint("front", 8.0, 0.0, 5.8),
        TargetPoint("right", 0.0, 8.0, 5.8),
        TargetPoint("back", -8.0, 0.0, 5.8),
    )
    ego = {"x": 0.0, "y": 0.0, "z": 5.8, "yaw_deg": 0.0}
    mount = CameraMount("front", 1.0, 0.0, 1.5, -5.0, 0.0)

    def los(transform, target):
        return {"occluded": target.cell_id == "front"}

    covered, occluded, _ = predict_view_coverage(
        camera,
        compose_camera_transform(ego, mount),
        targets,
        los_callback=los,
    )
    assert "front" not in covered
    assert "front" in occluded

    selected = greedy_select_viewpoints(
        scene_id="scene:test",
        ego_id=1,
        ego_pose=ego,
        camera_model=camera,
        targets=targets,
        mounts=(mount,),
        yaw_offsets_deg=(0.0, 90.0, 180.0),
        pitch_offsets_deg=(0.0,),
        max_views=3,
    )
    assert selected
    covered_ids = {
        cell
        for view in selected
        for cell in view.predicted_covered_cell_ids
    }
    assert covered_ids == {"front", "right", "back"}


def _depth_raw(width, height, normalized):
    code = int(round(normalized * (256 * 256 * 256 - 1)))
    # BGRA: B=most significant, G=middle, R=least significant.
    return bytes(
        [(code >> 16) & 0xFF, (code >> 8) & 0xFF, code & 0xFF, 255]
    ) * (width * height)


def test_actual_view_requires_real_depth_and_los() -> None:
    camera = _camera()
    transform = _transform()
    target = TargetPoint("center", 10.0, 0.0, 1.0)
    observed = evaluate_actual_view(
        viewpoint_id="v0",
        scene_id="scene:test",
        camera_model=camera,
        camera_transform=transform,
        frame=11,
        timestamp_utc=TS,
        sensor_type="sensor.camera.depth",
        depth_raw_bgra=_depth_raw(100, 50, 0.5),
        targets=(target,),
        los_callback=lambda transform, target: {"occluded": False},
    )
    assert observed.observed_cell_ids == ("center",)
    assert observed.records[0]["depth_normalized"] == pytest.approx(0.5, abs=1e-6)

    invalid = evaluate_actual_view(
        viewpoint_id="v1",
        scene_id="scene:test",
        camera_model=camera,
        camera_transform=transform,
        frame=12,
        timestamp_utc=TS,
        sensor_type="sensor.camera.depth",
        depth_raw_bgra=_depth_raw(100, 50, 0.0),
        targets=(target,),
    )
    assert invalid.observed_cell_ids == ()
    assert invalid.depth_invalid_cell_ids == ("center",)

    occluded = evaluate_actual_view(
        viewpoint_id="v2",
        scene_id="scene:test",
        camera_model=camera,
        camera_transform=transform,
        frame=13,
        timestamp_utc=TS,
        sensor_type="sensor.camera.depth",
        depth_raw_bgra=_depth_raw(100, 50, 0.5),
        targets=(target,),
        los_callback=lambda transform, target: {"occluded": True},
    )
    assert occluded.occluded_cell_ids == ("center",)
    assert occluded.observed_cell_ids == ()


def test_depth_decode_matches_carla_encoding() -> None:
    code = int(0.25 * (256 * 256 * 256 - 1))
    raw = bytes(
        [
            (code >> 16) & 0xFF,
            (code >> 8) & 0xFF,
            code & 0xFF,
            0,
        ]
    )
    assert decode_depth_normalized(raw, 1, 1, 0, 0) == pytest.approx(
        0.25, abs=1e-6
    )


# --------------------------------------------------------------------------- #
# Canonical evidence + production assessment
# --------------------------------------------------------------------------- #


def test_canonical_update_preserves_statuses_and_stale_fails_closed() -> None:
    capture = _occupancy_capture(
        [
            _cell(0, 0, KNOWN, "BODY_HEIGHT_RAY_HIT"),
            _cell(1, 0, UNKNOWN, "HORIZONTAL_EVIDENCE_UNKNOWN:TARGETED_OBJECT_MESH_UNRESOLVED"),
        ]
    )
    report = reconcile_geometry_evidence(
        capture,
        _static_geometry([_env_object("env-1", 0.0, 1.0, 0.0, 1.0)]),
        scene_id="scene:test",
    )
    views = (
        {
            "viewpoint_id": "v0",
            "observed_cell_ids": ["x0_y0"],
            "occluded_cell_ids": ["x1_y0"],
        },
    )
    bundle = update_canonical_evidence(
        capture,
        report,
        views,
        scene_id="scene:test",
        source_run_id="run-1",
    )
    cells = bundle.cell_map()
    assert cells["x0_y0"].occupancy_status == KNOWN
    assert cells["x1_y0"].occupancy_status == UNKNOWN
    assert cells["x0_y0"].sensor_observed_by == ("v0",)
    assert bundle.sensor_observed_cell_count == 1
    assert bundle.status_counts[UNKNOWN] == 1

    stale = update_canonical_evidence(
        capture,
        report,
        views,
        scene_id="scene:test",
        source_run_id="run-1",
        max_age_s=0.0,
        now_utc=datetime(2026, 12, 8, tzinfo=timezone.utc),
    )
    assert stale.freshness == "STALE"
    assert stale.sensor_observed_cell_count == 0
    assert "STALE_OCCUPANCY_EVIDENCE" in stale.conflicts


def _grid_with_known():
    nx, ny = 30, 5
    statuses = [CLEAR] * (nx * ny)
    statuses[2 * nx + 10] = KNOWN  # x10_y2
    return CellGrid(0.0, 0.0, 0.5, nx, ny, tuple(statuses))


def _candidate():
    path = [[2.0 + 0.25 * i, 1.25, 0.0] for i in range(33)]
    return JointParkingCandidate(
        candidate_id="cand-1",
        connector_planner="test",
        start_pose={"x": 2.0, "y": 1.25, "yaw_rad": 0.0},
        connector={
            "family_id": "TEST",
            "path": path,
            "hard_failures": [],
            "known_obstacle_pose_count": 1,
            "unknown_pose_count": 0,
            "outside_coverage_pose_count": 0,
            "known_obstacle_cell_count": 1,
            "unknown_cell_count": 0,
        },
        staging_pose={"endpoint_id": "staging"},
        approach={},
        alignment={},
        entry={},
        feasible=False,
        classification="INFEASIBLE_KNOWN_OBSTACLE",
        rejection_reasons=("INFEASIBLE_KNOWN_OBSTACLE",),
    )


def _inputs():
    from types import SimpleNamespace

    return SimpleNamespace(
        cells=_grid_with_known(),
        w6=SimpleNamespace(
            footprint=Footprint(1.0, 0.5, 0.0),
            known_obstacles=(),
            tolerances=SimpleNamespace(obstacle_clearance_m=0.2),
        ),
    )


def test_reconciliation_downgrades_bbox_only_known_cell() -> None:
    context = ConnectorEvidenceContext(
        scene_id="scene:test",
        observation_id="obs",
        frame=11,
        captured_at_utc=TS,
        source="test",
        freshness="FRESH",
        reconciled_cells={
            "x10_y2": {"state": "BBOX_ONLY_AMBIGUOUS"}
        },
    )
    result = assess_connector(
        _candidate(),
        scene_id="scene:test",
        inputs=_inputs(),
        evidence=context,
    )
    assert result.classification == CLASS_INSUFFICIENT_COVERAGE
    assert CLASS_CONFIRMED_PHYSICAL_OBSTACLE not in result.classes
    assert any(reason.startswith("BBOX_ONLY_AMBIGUOUS_KNOWN_CELLS") for reason in result.reasons)


def test_sensor_coverage_is_recorded_on_production_connector() -> None:
    context = ConnectorEvidenceContext(
        scene_id="scene:test",
        observation_id="obs",
        frame=11,
        captured_at_utc=TS,
        source="test",
        freshness="FRESH",
        sensor_observed_cells={"x10_y2": ("view0",)},
        sensor_occluded_cells={"x11_y2": ("view0",)},
    )
    result = assess_connector(
        _candidate(),
        scene_id="scene:test",
        inputs=_inputs(),
        evidence=context,
    )
    assert result.sensor_coverage["observed_cell_count"] >= 1
    assert any(
        segment.sensor_observed_cells for segment in result.segments
    )
    assert result.classification == CLASS_CONFIRMED_PHYSICAL_OBSTACLE


def test_sensor_observation_gap_request_is_closed_by_real_view_coverage() -> None:
    from vln.carla.connector_assessment import assess_joint_plan
    from vln.carla.joint_parking import JointParkingPlan, VehicleStartPose

    nx, ny = 30, 5
    statuses = [CLEAR] * (nx * ny)
    statuses[2 * nx + 16] = UNKNOWN  # x16_y2 on the swept path
    grid = CellGrid(0.0, 0.0, 0.5, nx, ny, tuple(statuses))
    from types import SimpleNamespace

    inputs = SimpleNamespace(
        cells=grid,
        w6=SimpleNamespace(
            footprint=Footprint(1.0, 0.5, 0.0),
            known_obstacles=(),
            tolerances=SimpleNamespace(obstacle_clearance_m=0.2),
        ),
    )
    plan = JointParkingPlan(
        status="INFEASIBLE",
        scene_id="scene:test",
        target_id="test",
        start_pose=VehicleStartPose(0.0, 1.25, 5.8, 0.0, 0.0, "test", TS),
        selected=None,
        candidates=(_candidate(),),
    )
    before = assess_joint_plan(
        plan,
        inputs=inputs,
        evidence=ConnectorEvidenceContext(
            scene_id="scene:test",
            observation_id="obs",
            frame=11,
            captured_at_utc=TS,
            source="test",
            freshness="FRESH",
        ),
    )
    after = assess_joint_plan(
        plan,
        inputs=inputs,
        evidence=ConnectorEvidenceContext(
            scene_id="scene:test",
            observation_id="obs",
            frame=11,
            captured_at_utc=TS,
            source="test",
            freshness="FRESH",
            sensor_observed_cells={"x16_y2": ("view0",)},
        ),
    )
    assert "new_sensor_observation" in before.required_evidence
    assert "new_sensor_observation" not in after.required_evidence
    assert after.candidates[0].sensor_coverage["unobserved_unknown_cell_count"] == 0