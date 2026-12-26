"""CAP-12-01-04B geometry-only recovery-view selection tests."""

from __future__ import annotations

import math

from vln.carla.occlusion_geometry import OccluderBox, assess_local_occlusion
from vln.carla.parking_entities import CameraPose, EgoPose2D, bay_entity
from vln.carla.target_view_selection import (
    CameraCandidate,
    _poses_are_independent,
    camera_pose_from_ego,
    candidates_from_ego,
    evaluate_candidate,
    select_recovery_views,
    select_recovery_views_from_ego,
    select_verification_views_from_ego,
)

EAST_EGO = EgoPose2D(-3.9847, -17.1479, -91.2341)
EAST_EGO_Z = 5.7908
EAST_EGO_PITCH = 0.2515
EAST_EGO_ROLL = -0.0071
FLOOR_Z = 5.801
WIDTH = 1280
HEIGHT = 720
BAY = bay_entity("bay03")

VIEW_B = CameraPose(-4.077, -12.136, 7.7688, -146.158, -19.8614, -0.2234)
VIEW_C = CameraPose(-5.6874, -12.6019, 7.6708, -161.1703, -14.9205, -0.2471)
VIEW_D = CameraPose(-3.4556, -11.1483, 7.9645, -101.2138, -21.7536, -0.0546)
VIEW_A = CameraPose(-4.8768, -12.1275, 7.3908, -116.2341, -11.7485, -0.0071)

# CAP-12-03-04-02-01: measured MH-W7-090 post-Approach verification state.
MH_W7_EGO = EgoPose2D(-4.0002, -17.1467, -88.9459)
MH_W7_EGO_Z = 5.7908
MH_W7_EGO_PITCH = 0.2487
MH_W7_EGO_ROLL = 0.033
MH_W7_FLOOR_Z = 5.78
MH_W7_VIEW_A = CameraPose(-5.0913, -12.1591, 7.3697, -113.9301, -11.7606)
MH_W7_VIEW_B = CameraPose(-4.2912, -12.1426, 7.7692, -143.879, -19.8302)
LEFT_SIDE_OFFSET = (-0.5, -3.0, 1.8)
ORIGINAL_RECOVERY_OFFSETS = (
    (-5.0, -1.0, 1.6),
    (-5.0, -0.2, 2.0),
    (-6.0, 0.4, 2.2),
    (-4.5, -1.8, 1.9),
    (-3.0, -3.0, 2.4),
    (0.0, -2.5, 1.8),
    (0.0, -3.0, 1.8),
    (-1.0, -3.0, 1.8),
)


def _ego_box() -> OccluderBox:
    return OccluderBox.from_pose(
        actor_id=1,
        role_name="ego",
        type_id="vehicle.ego",
        center=(-3.9847, -17.1479, FLOOR_Z + 0.7),
        yaw_deg=-91.2341,
        half_extents=(2.503, 0.94, 0.7),
        distance_m=5.5,
    )


def _bay11_box() -> OccluderBox:
    return OccluderBox.from_pose(
        actor_id=2,
        role_name="parked_bay11",
        type_id="vehicle.parked",
        center=(-9.5013, -16.14, FLOOR_Z + 0.7),
        yaw_deg=179.9999,
        half_extents=(2.503, 0.94, 0.7),
        distance_m=5.5,
    )


def _fixed_view(name: str, offset, pitch: float, yaw: float, fov: float):
    return CameraCandidate(name, offset, pitch, yaw, fov)


def test_camera_pose_from_ego_matches_real_r3_world_transforms() -> None:
    cases = (
        (_fixed_view("b", (-5.0, -0.2, 2.0), -20.0, -55.0, 110.0), VIEW_B),
        (_fixed_view("c", (-4.5, -1.8, 1.9), -15.0, -70.0, 110.0), VIEW_C),
        (_fixed_view("d", (-6.0, 0.4, 2.2), -22.0, -10.0, 100.0), VIEW_D),
    )
    for candidate, expected in cases:
        pose = camera_pose_from_ego(
            EAST_EGO,
            candidate,
            ego_z=EAST_EGO_Z,
            ego_pitch=EAST_EGO_PITCH,
            ego_roll=EAST_EGO_ROLL,
        )
        assert abs(pose.x - expected.x) <= 0.02
        assert abs(pose.y - expected.y) <= 0.02
        assert abs(pose.z - expected.z) <= 0.03
        assert abs(pose.yaw_deg - expected.yaw_deg) <= 0.2
        assert abs(pose.pitch_deg - expected.pitch_deg) <= 0.2


def test_view_d_ego_and_neighbor_occlusion_is_measured() -> None:
    local = assess_local_occlusion(
        camera_pose=VIEW_D,
        polygon=BAY.polygon,
        floor_z=FLOOR_Z,
        fov_deg=100.0,
        width=WIDTH,
        height=HEIGHT,
        occluders=(_ego_box(), _bay11_box()),
    )
    assert local.verified is True
    assert local.critical_occluded_ratio >= 0.10
    assert local.surface_occluded_ratio >= 0.10
    assert local.upper_occluded_ratio >= 0.0


def test_recovery_selection_finds_two_independent_clear_views() -> None:
    selected, evaluations = select_recovery_views_from_ego(
        ego=EAST_EGO,
        entity=BAY,
        ego_z=EAST_EGO_Z,
        floor_z=FLOOR_Z,
        width=WIDTH,
        height=HEIGHT,
        occluders=(_ego_box(), _bay11_box()),
        ego_pitch=EAST_EGO_PITCH,
        ego_roll=EAST_EGO_ROLL,
        prior_camera_poses=(VIEW_A,),
        max_views=2,
    )
    assert len(selected) == 2
    assert len(evaluations) > 100
    for item in selected:
        assert item.eligible is True
        assert item.reasons == ()
        assert item.projected.all_in_frame is True
        assert item.critical_occluded_ratio < 0.10
    first, second = selected
    distance = math.sqrt(
        (first.camera_pose.x - second.camera_pose.x) ** 2
        + (first.camera_pose.y - second.camera_pose.y) ** 2
        + (first.camera_pose.z - second.camera_pose.z) ** 2
    )
    assert distance > 0.5


def test_fixed_view_c_is_ineligible_from_the_r3_pose() -> None:
    candidate = _fixed_view(
        "view_c", (-4.5, -1.8, 1.9), -15.0, -70.0, 110.0
    )
    evaluation = evaluate_candidate(
        candidate,
        ego=EAST_EGO,
        entity=BAY,
        ego_z=EAST_EGO_Z,
        floor_z=FLOOR_Z,
        width=WIDTH,
        height=HEIGHT,
        occluders=(_ego_box(), _bay11_box()),
        ego_pitch=EAST_EGO_PITCH,
        ego_roll=EAST_EGO_ROLL,
    )
    assert evaluation.eligible is False
    assert "target_not_fully_visible" in evaluation.reasons


def test_no_valid_candidate_returns_empty_selection() -> None:
    candidate = _fixed_view(
        "view_c", (-4.5, -1.8, 1.9), -15.0, -70.0, 110.0
    )
    selected, evaluations = select_recovery_views(
        (candidate,),
        ego=EAST_EGO,
        entity=BAY,
        ego_z=EAST_EGO_Z,
        floor_z=FLOOR_Z,
        width=WIDTH,
        height=HEIGHT,
        occluders=(_ego_box(), _bay11_box()),
        ego_pitch=EAST_EGO_PITCH,
        ego_roll=EAST_EGO_ROLL,
    )
    assert selected == ()
    assert len(evaluations) == 1
    assert evaluations[0].eligible is False


def test_candidate_generation_is_deterministic() -> None:
    first = candidates_from_ego(EAST_EGO, BAY)
    second = candidates_from_ego(EAST_EGO, BAY)
    assert [item.name for item in first] == [item.name for item in second]
    assert [item.yaw for item in first] == [item.yaw for item in second]


def test_prior_camera_pose_is_excluded() -> None:
    selected, evaluations = select_recovery_views_from_ego(
        ego=EAST_EGO,
        entity=BAY,
        ego_z=EAST_EGO_Z,
        floor_z=FLOOR_Z,
        width=WIDTH,
        height=HEIGHT,
        occluders=(_ego_box(), _bay11_box()),
        ego_pitch=EAST_EGO_PITCH,
        ego_roll=EAST_EGO_ROLL,
        prior_camera_poses=(VIEW_B,),
        max_views=2,
    )
    assert len(selected) == 2
    for item in selected:
        distance = math.sqrt(
            (item.camera_pose.x - VIEW_B.x) ** 2
            + (item.camera_pose.y - VIEW_B.y) ** 2
            + (item.camera_pose.z - VIEW_B.z) ** 2
        )
        assert distance > 0.5
    assert len(evaluations) > 0


def _mh_w7_occluders() -> tuple[OccluderBox, OccluderBox]:
    return (
        OccluderBox.from_pose(
            actor_id=1139,
            role_name="vln_cap07a_parked_bay11",
            type_id="vehicle.dodge.charger",
            center=(-9.4923, -16.14, 6.5476),
            yaw_deg=180.0,
            half_extents=(2.503, 0.9405, 0.7702),
            distance_m=5.0,
        ),
        OccluderBox.from_pose(
            actor_id=1138,
            role_name="vln_ego_01e",
            type_id="vehicle.dodge.charger",
            center=(-4.0, -17.1372, 6.5536),
            yaw_deg=-88.9459,
            half_extents=(2.503, 0.9405, 0.7702),
            distance_m=6.802,
        ),
    )


def _mh_w7_select(candidates):
    return select_recovery_views(
        candidates,
        ego=MH_W7_EGO,
        entity=BAY,
        ego_z=MH_W7_EGO_Z,
        floor_z=MH_W7_FLOOR_Z,
        width=WIDTH,
        height=HEIGHT,
        occluders=_mh_w7_occluders(),
        ego_pitch=MH_W7_EGO_PITCH,
        ego_roll=MH_W7_EGO_ROLL,
        prior_camera_poses=(MH_W7_VIEW_A, MH_W7_VIEW_B),
        max_views=2,
        edge_margin_px=2.0,
        critical_limit=0.10,
    )


def test_left_side_offset_is_added_once_without_reordering() -> None:
    candidates = candidates_from_ego(MH_W7_EGO, BAY)
    assert len(candidates) == 486
    assert candidates[0].name == "recovery_001"
    assert candidates[431].name == "recovery_432"
    assert candidates[432].name == "recovery_433"
    counts = {offset: 0 for offset in ORIGINAL_RECOVERY_OFFSETS}
    counts[LEFT_SIDE_OFFSET] = 0
    for candidate in candidates:
        assert candidate.offset in counts
        counts[candidate.offset] += 1
    assert counts[LEFT_SIDE_OFFSET] == 54
    for offset in ORIGINAL_RECOVERY_OFFSETS:
        assert counts[offset] == 54
    # (-1.0, -3.0, 2.0) is not part of the production offset table.
    assert (-1.0, -3.0, 2.0) not in counts
    signatures = {
        (candidate.offset, candidate.pitch, candidate.yaw, candidate.fov)
        for candidate in candidates
    }
    assert len(signatures) == len(candidates)


def test_original_offsets_keep_the_432_candidate_baseline() -> None:
    candidates = candidates_from_ego(MH_W7_EGO, BAY)[:432]
    selected, evaluations = _mh_w7_select(candidates)
    assert len(evaluations) == 432
    assert sum(item.eligible for item in evaluations) == 0
    assert selected == ()
    best = max(evaluations, key=lambda item: item.score)
    assert best.candidate.name == "recovery_377"
    assert best.candidate.offset == (0.0, -3.0, 1.8)
    assert best.projected.all_in_frame is False
    assert best.projected.visible_corners == 3
    assert best.critical_occluded_ratio < 0.10
    assert best.eligible is False
    assert "target_not_fully_visible" in best.reasons


def test_left_side_offset_is_eligible_and_selected_after_fixed_views() -> None:
    candidates = candidates_from_ego(MH_W7_EGO, BAY)
    selected, evaluations = _mh_w7_select(candidates)
    new_offset_evaluations = [
        item for item in evaluations if item.candidate.offset == LEFT_SIDE_OFFSET
    ]
    assert len(new_offset_evaluations) == 54
    eligible = [item for item in new_offset_evaluations if item.eligible]
    assert [item.candidate.name for item in eligible] == [
        "recovery_481",
        "recovery_483",
        "recovery_485",
    ]
    assert [item.candidate.name for item in selected] == [
        "recovery_485",
        "recovery_481",
    ]
    for item in selected:
        assert item.candidate.offset == LEFT_SIDE_OFFSET
        assert item.eligible is True
        assert item.reasons == ()
        assert item.projected.all_in_frame is True
        assert item.projected.visible_corners == 4
        assert item.projected.in_frame_ratio >= 0.999
        assert max(item.projected.edge_clip_px) == 0.0
        assert item.critical_occluded_ratio < 0.10
        assert _poses_are_independent(item.camera_pose, MH_W7_VIEW_A) is True
        assert _poses_are_independent(item.camera_pose, MH_W7_VIEW_B) is True


def test_left_side_and_existing_left_offsets_are_independent_at_same_heading() -> None:
    candidates = candidates_from_ego(MH_W7_EGO, BAY)
    left = next(
        candidate
        for candidate in candidates
        if candidate.offset == LEFT_SIDE_OFFSET
        and candidate.name == "recovery_485"
    )
    existing = next(
        candidate
        for candidate in candidates
        if candidate.offset == (-1.0, -3.0, 1.8)
        and candidate.yaw == left.yaw
        and candidate.pitch == left.pitch
        and candidate.fov == left.fov
    )
    left_pose = camera_pose_from_ego(
        MH_W7_EGO,
        left,
        ego_z=MH_W7_EGO_Z,
        ego_pitch=MH_W7_EGO_PITCH,
        ego_roll=MH_W7_EGO_ROLL,
    )
    existing_pose = camera_pose_from_ego(
        MH_W7_EGO,
        existing,
        ego_z=MH_W7_EGO_Z,
        ego_pitch=MH_W7_EGO_PITCH,
        ego_roll=MH_W7_EGO_ROLL,
    )
    distance = math.sqrt(
        (left_pose.x - existing_pose.x) ** 2
        + (left_pose.y - existing_pose.y) ** 2
        + (left_pose.z - existing_pose.z) ** 2
    )
    assert abs(distance - 0.5) <= 1e-9
    # The 0.5 m threshold is inclusive; the measured distance is marginally
    # above it, so production treats the pair as independent.
    assert distance > 0.5
    assert _poses_are_independent(left_pose, existing_pose) is True



REAL03_EGO = EgoPose2D(-5.1375, -12.1246, -91.0306)
REAL03_EGO_Z = 5.7854
REAL03_FLOOR_Z = 5.78
REAL03_EGO_PITCH = 0.2269
REAL03_EGO_ROLL = -0.0358


def _real03_occluders() -> tuple[OccluderBox, OccluderBox]:
    # CAP-12-03-05-03A real-03: the ego at the bay11 approach stop and the
    # parked bay03 vehicle five metres away in the neighbouring row.
    return (
        OccluderBox.from_pose(
            actor_id=1257,
            role_name="vln_cap07a_parked_bay03",
            type_id="vehicle.dodge.charger",
            center=(-9.4923, -21.14, 6.5475),
            yaw_deg=180.0,
            half_extents=(2.503, 0.9405, 0.7702),
            distance_m=5.0,
        ),
        OccluderBox.from_pose(
            actor_id=1256,
            role_name="vln_ego_01e",
            type_id="vehicle.dodge.charger",
            center=(-5.1372, -12.1164, 6.5489),
            yaw_deg=-91.03,
            half_extents=(2.503, 0.9405, 0.7702),
            distance_m=5.935,
        ),
    )


def _real03_select(*, allow_mouth_views: bool):
    return select_verification_views_from_ego(
        ego=REAL03_EGO,
        entity=bay_entity("bay11"),
        ego_z=REAL03_EGO_Z,
        floor_z=REAL03_FLOOR_Z,
        width=WIDTH,
        height=HEIGHT,
        occluders=_real03_occluders(),
        ego_pitch=REAL03_EGO_PITCH,
        ego_roll=REAL03_EGO_ROLL,
        max_views=3,
        edge_margin_px=2.0,
        critical_limit=0.10,
        allow_mouth_views=allow_mouth_views,
    )


def test_mouth_escalation_is_opt_in_and_keeps_the_attached_view_rule() -> None:
    default_selected, _, _ = _real03_select(allow_mouth_views=False)
    assert default_selected
    for item in default_selected:
        assert item.candidate.offset[0] <= 0.0
        assert abs(item.candidate.offset[1]) <= 6.0

    mouth_selected, _, coverage = _real03_select(allow_mouth_views=True)
    assert coverage["used"] is True
    axial = [item for item in mouth_selected if item.candidate.offset[0] > 0.0]
    assert axial, "the bay-mouth escalation must supply an axial row view"
    for item in axial:
        assert item.eligible is True
        assert item.reasons == ()
        assert item.projected.all_in_frame is True
        assert item.critical_occluded_ratio < 0.10
