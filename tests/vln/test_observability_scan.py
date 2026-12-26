"""Tests for the POST-04-01-GEO-01 bounded observability scan.

No CARLA server and no model are required. The fixtures are the recorded
POST-04-01-REAL-01 camera transforms and the measured bay11 cuboid, so the
geometry is checked against the same evidence the scan consumes.
"""

from __future__ import annotations

import json
import math

import pytest

from vln.carla.occlusion_geometry import OccluderBox, assess_local_occlusion
from vln.carla.observability_scan import (
    CLASS_CAMERA_COLLISION,
    CLASS_GEOMETRICALLY_FEASIBLE,
    CLASS_GEOMETRICALLY_OCCLUDED,
    CLASS_INSUFFICIENT_PROJECTION,
    CLASS_INVALID_CAMERA_POSE,
    CLASS_OUT_OF_FOV,
    CLASS_UNKNOWN,
    STATIC_FULL,
    STATIC_NONE,
    ScanConfig,
    PoseMetrics,
    aim_pose,
    choose_scan_pose,
    classify_pose,
    compose_camera_pose,
    critical_region_samples,
    group_related_poses,
    measure_pose,
    poses_are_related,
    project_points,
    results_to_csv,
    ring_positions,
    stratified_indices,
)
from vln.carla.parking_entities import CameraPose, project_point
from vln.carla.parking_verdict import BAY03_CENTER, BAY03_POLYGON
from vln.nav.binding_recovery import (
    INTERNAL_VACANT,
    VISIBILITY_VISIBLE,
    TargetOccupancyEvidence,
    _views_are_related,
)

FLOOR_Z = 5.78
EGO_POSE = CameraPose(-5.0997, -9.9013, 5.7848, -75.0001, 0.2054, 0.0036)
CAR_BOX = OccluderBox.from_pose(
    actor_id=18,
    role_name="vln_cap07a_parked_bay11",
    type_id="vehicle.dodge.charger",
    center=(-9.4923, -16.14, 6.5476),
    yaw_deg=180.0,
    half_extents=(2.503, 0.9405, 0.7702),
    distance_m=5.0,
)

# name, local offset, local pitch, local yaw, fov, recorded world pose,
# recorded critical occlusion ratio.
HISTORICAL_VIEWS = (
    (
        "v_high",
        (2.4, 0.0, 2.8),
        -25.0,
        -55.0,
        100.0,
        (-4.481, -12.2097, 8.5934, -129.9229, -24.8791, -0.1833),
        0.260417,
    ),
    (
        "v_high_oblique",
        (2.4, 2.0, 2.8),
        -25.0,
        -55.0,
        100.0,
        (-2.5491, -11.6921, 8.5933, -129.9229, -24.8791, -0.1833),
        0.23125,
    ),
    (
        "v1",
        (2.4, 0.0, 1.6),
        -20.0,
        -55.0,
        110.0,
        (-4.4799, -12.2139, 7.3934, -129.9398, -19.8792, -0.1768),
        0.5125,
    ),
    (
        "v_left",
        (1.0, 2.0, 2.0),
        -20.0,
        -60.0,
        110.0,
        (-2.9107, -10.3426, 7.7883, -134.9362, -19.8941, -0.1873),
        0.475,
    ),
    (
        "v_left2",
        (0.0, 3.0, 2.0),
        -15.0,
        -55.0,
        100.0,
        (-2.2036, -9.1179, 7.7846, -129.9558, -14.8792, -0.172),
        0.478125,
    ),
    (
        "v_high_recovery",
        (2.4, 1.0, 2.8),
        -22.0,
        -50.0,
        110.0,
        (-3.515, -11.9509, 8.5934, -124.9377, -21.8651, -0.1671),
        0.246875,
    ),
)


@pytest.fixture(scope="module")
def scan_config():
    return ScanConfig()


@pytest.fixture(scope="module")
def critical_samples(scan_config):
    return critical_region_samples(BAY03_POLYGON, floor_z=FLOOR_Z, config=scan_config)


def _recorded_pose(values):
    return CameraPose(
        values[0], values[1], values[2], values[3], values[4], values[5]
    )


@pytest.mark.parametrize("view", HISTORICAL_VIEWS, ids=[item[0] for item in HISTORICAL_VIEWS])
def test_compose_camera_pose_reproduces_recorded_world_transform(view):
    _name, offset, pitch, yaw, _fov, recorded, _ratio = view
    pose = compose_camera_pose(
        EGO_POSE, offset, local_pitch_deg=pitch, local_yaw_deg=yaw
    )
    expected = _recorded_pose(recorded)
    assert pose.x == pytest.approx(expected.x, abs=0.02)
    assert pose.y == pytest.approx(expected.y, abs=0.02)
    assert pose.z == pytest.approx(expected.z, abs=0.02)
    assert pose.yaw_deg == pytest.approx(expected.yaw_deg, abs=0.03)
    assert pose.pitch_deg == pytest.approx(expected.pitch_deg, abs=0.03)
    # CARLA records the opposite roll sign to CameraPose.basis(); the magnitude
    # of the mounted roll is the quantity that must match.
    assert abs(pose.roll_deg) == pytest.approx(abs(expected.roll_deg), abs=0.02)


def test_project_points_matches_production_project_point(scan_config, critical_samples):
    pose = _recorded_pose(HISTORICAL_VIEWS[0][5])
    points = critical_samples[:64]
    fast = project_points(
        pose,
        points,
        fov_deg=100.0,
        width=scan_config.width,
        height=scan_config.height,
    )
    slow = [
        project_point(
            pose, point, fov_deg=100.0, width=scan_config.width, height=scan_config.height
        )
        for point in points
    ]
    for first, second in zip(fast, slow):
        if second is None:
            assert first is None
            continue
        assert first[0] == pytest.approx(second[0], abs=1e-9)
        assert first[1] == pytest.approx(second[1], abs=1e-9)
        assert first[2] == pytest.approx(second[2], abs=1e-9)


@pytest.mark.parametrize(
    "view", HISTORICAL_VIEWS, ids=[item[0] for item in HISTORICAL_VIEWS]
)
def test_measure_pose_matches_production_dynamic_ratio(view, critical_samples):
    _name, _offset, _pitch, _yaw, fov, recorded, recorded_ratio = view
    pose = _recorded_pose(recorded)
    metrics = measure_pose(
        pose=pose,
        polygon=BAY03_POLYGON,
        floor_z=FLOOR_Z,
        critical_samples=critical_samples,
        occluders=(CAR_BOX,),
        config=ScanConfig(fov_deg=fov),
    )
    production = assess_local_occlusion(
        camera_pose=pose,
        polygon=BAY03_POLYGON,
        floor_z=FLOOR_Z,
        fov_deg=fov,
        width=1280,
        height=720,
        occluders=(CAR_BOX,),
    )
    assert metrics.dynamic_occluded_ratio == pytest.approx(
        production.critical_occluded_ratio, abs=1e-9
    )
    # The recorded values use the live settled cuboid; the approximation here
    # differs only by its tiny settle rotation.
    assert metrics.dynamic_occluded_ratio == pytest.approx(recorded_ratio, abs=0.005)


def test_critical_samples_use_the_production_critical_region(scan_config, critical_samples):
    local = assess_local_occlusion(
        camera_pose=_recorded_pose(HISTORICAL_VIEWS[0][5]),
        polygon=BAY03_POLYGON,
        floor_z=FLOOR_Z,
        fov_deg=100.0,
        width=1280,
        height=720,
        occluders=(CAR_BOX,),
    )
    assert len(critical_samples) == 960
    assert local.regions["critical"].sample_count == len(critical_samples)
    z_offsets = sorted({round(sample[2] - FLOOR_Z, 4) for sample in critical_samples})
    assert z_offsets == [0.05, 0.45, 0.85]


def test_feasible_pose_at_bay_opening_has_no_car_occlusion(critical_samples):
    position = (-2.5, -21.0, FLOOR_Z + 1.5)
    pose = aim_pose(position, (BAY03_CENTER[0], BAY03_CENTER[1], FLOOR_Z + 0.45))
    metrics = measure_pose(
        pose=pose,
        polygon=BAY03_POLYGON,
        floor_z=FLOOR_Z,
        critical_samples=critical_samples,
        occluders=(CAR_BOX,),
        config=ScanConfig(),
        static_hits={index: False for index in range(len(critical_samples))},
        static_measurement=STATIC_FULL,
    )
    assert metrics.all_corners_in_frame
    assert metrics.dynamic_occluded_ratio == 0.0
    assert metrics.combined_occluded_ratio == 0.0
    classification, reasons = classify_pose(metrics)
    assert classification == CLASS_GEOMETRICALLY_FEASIBLE
    assert reasons == ()


def test_historical_pose_remains_occluded_with_static_zero(critical_samples):
    pose = _recorded_pose(HISTORICAL_VIEWS[0][5])
    metrics = measure_pose(
        pose=pose,
        polygon=BAY03_POLYGON,
        floor_z=FLOOR_Z,
        critical_samples=critical_samples,
        occluders=(CAR_BOX,),
        config=ScanConfig(fov_deg=100.0),
        static_hits={index: False for index in range(len(critical_samples))},
        static_measurement=STATIC_FULL,
    )
    classification, reasons = classify_pose(metrics)
    assert classification == CLASS_GEOMETRICALLY_OCCLUDED
    assert "critical_region_occluded" in reasons


def _metrics(**overrides) -> PoseMetrics:
    defaults = dict(
        all_corners_in_frame=True,
        corners_in_frame=4,
        corner_count=4,
        critical_sample_count=960,
        critical_in_frame=960,
        critical_out_of_frame=0,
        dynamic_hit_count=0,
        static_hit_count=0,
        combined_hit_count=0,
        visible_count=960,
        dynamic_occluded_ratio=0.0,
        static_occluded_ratio=0.0,
        combined_occluded_ratio=0.0,
        critical_in_frame_ratio=1.0,
        projected_bbox=(10.0, 10.0, 200.0, 200.0),
        projected_width_px=190.0,
        projected_height_px=90.0,
        projected_critical_area_px2=10000.0,
        visible_critical_area_px2=10000.0,
        image_truncated=False,
        static_measurement=STATIC_FULL,
        static_samples_measured=960,
        static_samples_available=960,
    )
    defaults.update(overrides)
    return PoseMetrics(**defaults)


def test_classification_order_and_reasons():
    assert (
        classify_pose(_metrics(), invalid_reason="inside_bay")[0]
        == CLASS_INVALID_CAMERA_POSE
    )
    assert (
        classify_pose(_metrics(), collision_reason="clearance")[0]
        == CLASS_CAMERA_COLLISION
    )
    assert (
        classify_pose(_metrics(all_corners_in_frame=False))[0] == CLASS_OUT_OF_FOV
    )
    assert (
        classify_pose(_metrics(projected_width_px=7.9))[0]
        == CLASS_INSUFFICIENT_PROJECTION
    )
    assert (
        classify_pose(_metrics(static_measurement=STATIC_NONE))[0] == CLASS_UNKNOWN
    )
    assert (
        classify_pose(_metrics(combined_occluded_ratio=0.10))[0]
        == CLASS_GEOMETRICALLY_OCCLUDED
    )
    assert (
        classify_pose(_metrics(combined_occluded_ratio=0.0999))[0]
        == CLASS_GEOMETRICALLY_FEASIBLE
    )
    assert (
        classify_pose(_metrics(), intrusion_3d_ratio=0.10)[0]
        == CLASS_GEOMETRICALLY_OCCLUDED
    )


def _evidence(pose: CameraPose) -> TargetOccupancyEvidence:
    return TargetOccupancyEvidence(
        observation_id="view",
        frame_id=1,
        timestamp="2026-11-03T00:00:00Z",
        parking_bay_id="bay03",
        slot_node_id="park_slot",
        label="A",
        viewpoint="v",
        camera_pose={
            "x": pose.x,
            "y": pose.y,
            "z": pose.z,
            "yaw": pose.yaw_deg,
            "pitch": pose.pitch_deg,
        },
        image_ref="x.png",
        image_sha256="0" * 64,
        visibility=VISIBILITY_VISIBLE,
        occupancy=INTERNAL_VACANT,
        supporting_text="vacant",
        model_text="A: 空闲",
    )


@pytest.mark.parametrize(
    "first,second",
    (
        (
            CameraPose(-4.0, -12.0, 7.0, -130.0, -25.0),
            CameraPose(-4.0, -12.0, 7.0, -130.0, -25.0),
        ),
        (
            CameraPose(-4.0, -12.0, 7.0, -130.0, -25.0),
            CameraPose(-3.6, -12.0, 7.0, -123.0, -18.0),
        ),
        (
            CameraPose(-4.0, -12.0, 7.0, -130.0, -25.0),
            CameraPose(-3.6, -12.0, 7.0, -121.5, -25.0),
        ),
        (
            CameraPose(-4.0, -12.0, 7.0, -130.0, -25.0),
            CameraPose(-3.4, -12.0, 7.0, -130.0, -25.0),
        ),
    ),
)
def test_poses_are_related_matches_production_rule(first, second):
    assert poses_are_related(first, second) == _views_are_related(
        _evidence(first), _evidence(second)
    )


def test_group_related_poses_keeps_correlated_views_together():
    poses = (
        CameraPose(-4.0, -12.0, 7.0, -130.0, -25.0),
        CameraPose(-4.1, -12.0, 7.0, -127.0, -23.0),
        CameraPose(-2.0, -12.0, 7.0, -130.0, -25.0),
    )
    groups = group_related_poses(poses)
    assert groups == ((0, 1), (2,))


def test_ring_positions_are_finite_and_deterministic():
    config = ScanConfig(
        radii_m=(1.5, 3.0, 4.5, 6.0, 7.5, 9.0, 10.5, 12.0),
        azimuth_step_deg=15.0,
        heights_m=(1.0, 1.5, 2.0, 2.5, 3.0, 3.5),
    )
    first = ring_positions(center=BAY03_CENTER, floor_z=FLOOR_Z, config=config)
    second = ring_positions(center=BAY03_CENTER, floor_z=FLOOR_Z, config=config)
    assert first == second
    assert len(first) == 8 * 24 * 6 == 1152
    for record in first:
        radius = record["radius_m"]
        assert 1.5 - 1e-9 <= radius <= 12.0 + 1e-9
        assert 1.0 - 1e-9 <= record["height_above_floor_m"] <= 3.5 + 1e-9
        x, y, z = record["position"]
        assert math.isclose(
            math.hypot(x - BAY03_CENTER[0], y - BAY03_CENTER[1]), radius, abs_tol=1e-9
        )
        assert math.isclose(z, FLOOR_Z + record["height_above_floor_m"], abs_tol=1e-9)


def test_stratified_indices_cover_the_sample_and_stay_deterministic():
    values = list(range(960))
    sample = stratified_indices(values, 96)
    assert len(sample) == 96
    assert sample[0] == 0
    assert sample == stratified_indices(values, 96)
    assert stratified_indices([1, 2, 3], 96) == (1, 2, 3)
    with pytest.raises(ValueError):
        stratified_indices(values, 0)


def test_choose_scan_pose_returns_an_in_frame_orientation(critical_samples):
    position = (-2.5, -21.0, FLOOR_Z + 1.5)
    pose, selection = choose_scan_pose(
        position=position,
        aim_point=(BAY03_CENTER[0], BAY03_CENTER[1], FLOOR_Z + 0.45),
        polygon=BAY03_POLYGON,
        floor_z=FLOOR_Z,
        critical_samples=critical_samples,
        occluders=(CAR_BOX,),
        config=ScanConfig(),
    )
    assert pose is not None
    assert selection["chosen"]["corners_in_frame"] == 4
    assert selection["chosen"]["coarse_ratio"] == 0.0


def test_results_to_csv_is_stable_and_serializable():
    record = {
        "index": 7,
        "stratum": "ring",
        "classification": CLASS_GEOMETRICALLY_FEASIBLE,
        "reasons": [],
        "pose": {
            "x": -3.5,
            "y": -21.0,
            "z": 7.28,
            "yaw_deg": 180.0,
            "pitch_deg": -20.0,
        },
        "radius_m": 4.5,
        "azimuth_deg": 0.0,
        "height_above_floor_m": 1.5,
        "distance_to_bay_center_m": 4.5,
        "horizontal_distance_to_ego_m": 11.2,
        "within_historical_mount_envelope": False,
        "metrics": _metrics().to_metadata(),
        "static_geometry": {"camera_collision": False, "floor_z": 5.78, "ceiling_z": 8.58},
    }
    csv_text = results_to_csv([record])
    lines = csv_text.strip().splitlines()
    assert lines[0].startswith("index,stratum,classification")
    assert "ring" in lines[1]
    assert "GEOMETRICALLY_FEASIBLE" in lines[1]
    json.dumps(record)


def test_scan_config_metadata_records_production_thresholds():
    metadata = ScanConfig().to_metadata()
    assert metadata["acceptance_thresholds"]["critical_occlusion_exclude_ratio"] == 0.10
    assert metadata["min_projection_side_px"] == 8
    assert metadata["fov_deg"] == 110.0
