"""Offline tests for scene-geometry candidate generation.

The projected coordinates in ``test_projection_matches_real_camera`` were
measured from a real ``sensor.camera.rgb`` in the UndergroundCarPark map
(ego at w6, front camera offset 2.4 m, pitch -12, yaw -40, FOV 110). They are
the regression link between this stdlib-only module and CARLA's own
``get_forward_vector`` / ``get_right_vector`` projection.

Module under test: :mod:`vln.carla.parking_entities`.
"""

from __future__ import annotations

import math

import pytest

from vln.carla.parking_entities import (
    BAY_ENTITIES,
    CANDIDATE_ORDER_BAY_ID,
    CANDIDATE_ORDER_FAR_TO_NEAR,
    LABELS,
    SIDE_AHEAD,
    SIDE_BEHIND,
    SIDE_LEFT,
    SIDE_RIGHT,
    BayEntity,
    CameraPose,
    EgoPose2D,
    assign_labels,
    bay_entity,
    classify_side,
    entity_for_slot_node,
    project_bay,
    project_point,
    visible_candidates,
)
from vln.carla.parking_verdict import (
    BAY03_ID,
    BAY11_ID,
    BAY11_SLOT_NODE_ID,
    PARKING_SLOT_NODE_ID,
)

_FOV = 110.0
_W, _H = 1280, 720
_FLOOR_Z = 5.78
# Real settled camera pose from the w6 probe (suspension settled at z=6.646937).
_POSE = CameraPose(-4.478834, -12.218222, 8.246937, -115.0, -12.0, 0.0)
_EGO = EgoPose2D(-5.1, -9.9, -75.0)


def test_registry_maps_bays_to_slot_nodes() -> None:
    assert bay_entity(BAY03_ID).slot_node_id == PARKING_SLOT_NODE_ID
    assert bay_entity(BAY11_ID).slot_node_id == BAY11_SLOT_NODE_ID
    assert entity_for_slot_node(PARKING_SLOT_NODE_ID).bay_id == BAY03_ID
    with pytest.raises(KeyError):
        bay_entity("bay99")


def test_projection_matches_real_camera() -> None:
    expected = {
        BAY03_ID: [(872, 424), (414, 364), (486, 348), (867, 386)],
        BAY11_ID: [(901, 686), (135, 427), (308, 388), (880, 495)],
    }
    by_id = {entity.bay_id: entity for entity in BAY_ENTITIES}
    for bay_id, expected_corners in expected.items():
        projected = project_bay(
            by_id[bay_id],
            _POSE,
            fov_deg=_FOV,
            width=_W,
            height=_H,
            floor_z=_FLOOR_Z,
            ego=_EGO,
        )
        assert projected.all_in_frame
        for (u, v), (eu, ev) in zip(projected.corners, expected_corners):
            assert abs(u - eu) <= 2.0
            assert abs(v - ev) <= 2.0


def test_point_behind_camera_is_not_projected() -> None:
    behind = (0.0, 10.0, 5.78)  # camera looks south-west
    assert project_point(
        _POSE, behind, fov_deg=_FOV, width=_W, height=_H
    ) is None


def test_invalid_arguments_are_refused() -> None:
    with pytest.raises(ValueError):
        project_point(_POSE, (0, 0, 0), fov_deg=0, width=_W, height=_H)
    with pytest.raises(ValueError):
        CameraPose(float("nan"), 0.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        EgoPose2D(float("inf"), 0.0, 0.0)


def test_labels_are_near_to_far_and_unique() -> None:
    candidates = visible_candidates(
        _POSE, _EGO, fov_deg=_FOV, width=_W, height=_H, floor_z=_FLOOR_Z
    )
    assert [(item.label, item.entity.bay_id) for item in candidates] == [
        ("A", BAY11_ID),
        ("B", BAY03_ID),
        ("C", "east11"),
    ]
    assert candidates[0].distance_m < candidates[1].distance_m
    assert candidates[1].distance_m < candidates[2].distance_m


def test_label_permutation_keeps_the_entity() -> None:
    projected = list(
        visible_candidates(
            _POSE, _EGO, fov_deg=_FOV, width=_W, height=_H, floor_z=_FLOOR_Z
        )
    )
    far_to_near = assign_labels(projected, order=CANDIDATE_ORDER_FAR_TO_NEAR)
    assert [(item.label, item.entity.bay_id) for item in far_to_near] == [
        ("A", "east11"),
        ("B", BAY03_ID),
        ("C", BAY11_ID),
    ]
    by_id = assign_labels(projected, order=CANDIDATE_ORDER_BAY_ID)
    assert [(item.label, item.entity.bay_id) for item in by_id] == [
        ("A", BAY03_ID),
        ("B", BAY11_ID),
        ("C", "east11"),
    ]
    with pytest.raises(ValueError):
        assign_labels(projected, order="sideways")
    assert len(LABELS) >= len(BAY_ENTITIES)


def test_partial_polygon_is_not_a_candidate_but_stays_measurable() -> None:
    bay03 = project_bay(
        bay_entity(BAY03_ID),
        _POSE,
        fov_deg=60.0,
        width=_W,
        height=_H,
        floor_z=_FLOOR_Z,
        ego=_EGO,
    )
    bay11 = project_bay(
        bay_entity(BAY11_ID),
        _POSE,
        fov_deg=60.0,
        width=_W,
        height=_H,
        floor_z=_FLOOR_Z,
        ego=_EGO,
    )
    assert bay03.all_in_frame
    assert 0 < bay11.visible_corners < len(bay11.entity.polygon)
    candidates = visible_candidates(
        _POSE, _EGO, fov_deg=60.0, width=_W, height=_H, floor_z=_FLOOR_Z
    )
    assert [item.entity.bay_id for item in candidates] == [BAY03_ID]


def test_side_uses_the_real_ego_heading() -> None:
    entity = bay_entity(BAY11_ID)
    left, bearing, distance = classify_side(entity, _EGO)
    assert left == SIDE_LEFT
    assert bearing < 0
    assert distance > 0

    right = classify_side(entity, EgoPose2D(-5.0, -20.0, 90.0))[0]
    assert right == SIDE_RIGHT

    ahead = classify_side(entity, EgoPose2D(-9.5, -10.0, -90.0))[0]
    assert ahead == SIDE_AHEAD

    behind = classify_side(entity, EgoPose2D(-9.5, -20.0, -90.0))[0]
    assert behind == SIDE_BEHIND


def test_horizontal_fov_intrinsics_are_used() -> None:
    # A point exactly on the optical axis projects to the image centre.
    pose = CameraPose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    projected = project_point(pose, (10.0, 0.0, 0.0), fov_deg=90.0, width=800, height=600)
    assert projected is not None
    assert math.isclose(projected[0], 400.0)
    assert math.isclose(projected[1], 300.0)
    assert math.isclose(projected[2], 10.0)


# ---------------------------------------------------------------------------
# CAP-12-01-04B bounded edge visibility (real r3 view poses)
# ---------------------------------------------------------------------------

_R3_EGO = EgoPose2D(-3.9847, -17.1479, -91.2341)
_R3_FLOOR_Z = 5.801
_R3_VIEW_B = CameraPose(
    -4.077, -12.136, 7.7688, -146.158, -19.8614, -0.2234
)
_R3_VIEW_C = CameraPose(
    -5.6874, -12.6019, 7.6708, -161.1703, -14.9205, -0.2471
)


def test_edge_margin_accepts_subpixel_clip_without_changing_geometry() -> None:
    bay03 = bay_entity(BAY03_ID)
    strict = project_bay(
        bay03,
        _R3_VIEW_B,
        fov_deg=110.0,
        width=_W,
        height=_H,
        floor_z=_R3_FLOOR_Z,
        ego=_R3_EGO,
    )
    bounded = project_bay(
        bay03,
        _R3_VIEW_B,
        fov_deg=110.0,
        width=_W,
        height=_H,
        floor_z=_R3_FLOOR_Z,
        ego=_R3_EGO,
        edge_margin_px=2.0,
    )
    assert strict.all_in_frame is False
    assert strict.visible_corners == 3
    assert max(value for value in strict.edge_clip_px if math.isfinite(value)) > 1.0
    assert bounded.all_in_frame is True
    assert bounded.visible_corners == 4
    assert bounded.edge_margin_px == 2.0
    assert bounded.in_frame_ratio > 0.999
    for strict_corner, bounded_corner in zip(strict.corners, bounded.corners):
        assert strict_corner == bounded_corner


def test_severe_out_of_frame_is_still_invalid_with_margin() -> None:
    projected = project_bay(
        bay_entity(BAY03_ID),
        _R3_VIEW_C,
        fov_deg=110.0,
        width=_W,
        height=_H,
        floor_z=_R3_FLOOR_Z,
        ego=_R3_EGO,
        edge_margin_px=2.0,
    )
    assert projected.all_in_frame is False
    assert projected.visible_corners == 2
    assert projected.in_frame_ratio < 0.10
    assert max(value for value in projected.edge_clip_px if math.isfinite(value)) > 1000.0


def test_negative_edge_margin_is_refused() -> None:
    with pytest.raises(ValueError):
        project_bay(
            bay_entity(BAY03_ID),
            _R3_VIEW_B,
            fov_deg=110.0,
            width=_W,
            height=_H,
            floor_z=_R3_FLOOR_Z,
            ego=_R3_EGO,
            edge_margin_px=-1.0,
        )


def test_degenerate_bay_polygon_is_refused() -> None:
    degenerate = BayEntity("bad", "bad_slot", ((0.0, 0.0), (1.0, 0.0)), (0.5, 0.0))
    with pytest.raises(ValueError):
        project_bay(
            degenerate,
            _R3_VIEW_B,
            fov_deg=110.0,
            width=_W,
            height=_H,
            floor_z=_R3_FLOOR_Z,
            ego=_R3_EGO,
        )


def test_all_corners_behind_camera_are_not_visible() -> None:
    projected = project_bay(
        bay_entity(BAY03_ID),
        CameraPose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        fov_deg=110.0,
        width=_W,
        height=_H,
        floor_z=_R3_FLOOR_Z,
        ego=EgoPose2D(0.0, 0.0, 0.0),
    )
    assert projected.visible_corners == 0
    assert projected.all_in_frame is False
    assert projected.in_frame_ratio == 0.0
