"""CAP-SIM-LOOP-12-WP2-R2: measured-support alignment regression tests.

Offline only: no CARLA, Agent-Kernel, Taichu or production parking.move.
"""

from __future__ import annotations

import math
from dataclasses import replace
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import bidirectional_staging_discovery as bsd
from vln.carla import reverse_staging_evaluation as rse
from vln.carla import reverse_staging_profile as rsp
from vln.carla.entry_maneuvers import ProductionEntryQualification
from vln.carla.loop12_offline_replay import (
    LOOP12_WP2_R2_OFFLINE_REPLAY_SCHEMA,
    run_loop09_wp2_r2_offline_replay,
)
from vln.carla.north_w6_connector_search import (
    Pose2D,
    arc_primitive,
    sample_primitives,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.reposition_maneuvers import (
    DIRECTION_FORWARD,
    DIRECTION_REVERSE,
    TOPOLOGY_FORWARD_DUBINS,
    TOPOLOGY_REVERSE_DUBINS,
    RepositionManeuver,
    TurnRadiusSupport,
    _DEFAULT_RADIUS_FACTORS,
    _word_radius_allowed,
    derive_forward_only_reposition_maneuvers,
    derive_reposition_maneuvers,
)
from vln.carla.route_control import STEER_COMMAND_LIMIT, wrap_angle
from vln.parking.entry import EntryBudget, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
LOOP11_DIR = REPO_ROOT / "docs" / "evidence" / "cap-sim-loop-11-wp1-05"
LOOP09_DIR = (
    REPO_ROOT
    / "docs"
    / "evidence"
    / "cap-sim-closed-loop-09-20261218-013417"
)
WP2_R1_REPLAY = (
    REPO_ROOT
    / "docs"
    / "evidence"
    / "cap-sim-loop-12-wp2-r1-offline-replay"
    / "offline_replay.json"
)
FRESH_NOW = datetime(2026, 12, 18, 15, 10, 0, tzinfo=timezone.utc)
STALE_NOW = datetime(2026, 12, 18, 16, 0, 0, tzinfo=timezone.utc)
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
FAR_BAY = ((90.0, 90.0), (95.0, 90.0), (95.0, 95.0), (90.0, 95.0))
START = (-4.0, -10.0, math.radians(-90.0))
FORWARD_ENVELOPE_DEG = 31.991566255740914


def _validity():
    return SimpleNamespace(
        live_eligible=True,
        valid=True,
        reasons=(),
        mode="live",
        to_metadata=lambda: {
            "mode": "live",
            "valid": True,
            "live_eligible": True,
            "reasons": [],
        },
    )


def _evidence():
    return SimpleNamespace(
        source_id="wp2-r2-fixture",
        captured_at="2026-12-18T15:00:00+00:00",
        support_envelope_deg=FORWARD_ENVELOPE_DEG,
        response_ratio_low=0.7899152161911336,
        response_ratio_median=0.8457317951767424,
        response_ratio_high=0.918661106961842,
        max_observed_command=0.757488,
        high_command_sample_count=66,
        sample_count=341,
        quality="REAL_CARLA_INFERRED_FROM_YAW",
    )


def _profile():
    return rsp.load_reverse_staging_profile(LOOP11_DIR)


def _support(profile):
    motion_left, motion_right, _ = bsd._reverse_measured_radii(profile)
    forward, _ = bsd._forward_supported_radii(
        forward_support_envelope_deg=FORWARD_ENVELOPE_DEG,
        forward_support_status="MEASURED_AND_SUPPORTED",
        forward_evidence_valid=True,
    )
    return TurnRadiusSupport(
        forward_motion_left_m=forward,
        forward_motion_right_m=forward,
        reverse_motion_left_m=motion_left,
        reverse_motion_right_m=motion_right,
    )


def _fake_entry_qualification(
    *,
    ok=True,
    execution_ready=True,
    overall="FEASIBLE_CLOSED_LOOP",
    reasons=(),
    route_offset=(0.0, 0.0),
    route_heading_delta_rad=0.0,
    route_length_m=2.0,
    include_route=True,
):
    class _Fn:
        def __init__(self):
            self.calls = []

        def __call__(self, **kwargs):
            self.calls.append(dict(kwargs))
            x, y, yaw = (float(v) for v in kwargs["start_pose"])
            heading = yaw + float(route_heading_delta_rad)
            dx, dy = math.cos(heading), math.sin(heading)
            first = (x + route_offset[0], y + route_offset[1])
            points = (
                first,
                (first[0] + dx * 1.0, first[1] + dy * 1.0),
                (first[0] + dx * 2.0, first[1] + dy * 2.0),
            )
            route = SimpleNamespace(points=points) if include_route else None
            return ProductionEntryQualification(
                ok=bool(ok),
                reasons=tuple(reasons),
                pose=(x, y, yaw),
                route=route,
                audit={},
                selected={"candidate_id": "ENTRY_CANDIDATE"} if ok else None,
                candidate_id="ENTRY_CANDIDATE" if ok else None,
                family="FORWARD_ENTRY" if ok else None,
                required_steer_deg=12.0,
                required_command=0.3,
                support_envelope_deg=FORWARD_ENVELOPE_DEG,
                overall_reachability=overall,
                execution_ready=bool(ok and execution_ready),
                min_obstacle_clearance_m=1.0,
                route_length_m=float(route_length_m),
                start_offset_m=math.hypot(*route_offset),
                start_heading_error_deg=abs(math.degrees(route_heading_delta_rad)),
                tracking_preview={
                    "ok": True,
                    "min_obstacle_clearance_m": 0.8,
                    "max_cross_track_m": 0.05,
                    "reached_route_end": True,
                },
            )

    return _Fn()


def _entry_selector():
    return lambda **kwargs: (SimpleNamespace(points=()), {})


def _pose_record(pose, family="manual"):
    return {
        "pose": tuple(float(v) for v in pose),
        "pose_meta": bsd._pose_meta(pose),
        "staging_family": family,
    }


def _discover(monkeypatch, poses, **overrides):
    monkeypatch.setattr(
        bsd,
        "_generate_pose_records",
        lambda **kwargs: [_pose_record(pose) for pose in poses],
    )
    profile = overrides.pop("reverse_profile", None)
    if profile is None:
        profile = _profile()
    now = overrides.pop("now", FRESH_NOW)
    mode = overrides.pop("mode", "live")
    base = dict(
        task_id="cap-sim-loop-12-wp2-r2",
        current_pose=overrides.pop("current_pose", START),
        production_route=None,
        entry_xy=(0.0, -21.0),
        target_pose=(-9.5, -21.3),
        target_heading_rad=math.pi,
        bay_polygon=FAR_BAY,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        boundary_clearance_m=0.10,
        closed_loop_evidence=_evidence(),
        evidence_expectation=None,
        evidence_validity=_validity(),
        entry_route_selector=_entry_selector(),
        entry_route_selector_source="ENTRY_ROUTE_SELECTORS",
        alignment_reference_xy=(START[0], START[1]),
        alignment_reference_heading_rad=START[2],
        lateral_offsets=(0.0,),
        longitudinal_offsets=(0.0,),
        heading_offsets_deg=(0.0,),
        region_y_min=-100.0,
        region_y_max=100.0,
        max_candidates=None,
        max_selector_invocations=20,
        require_tracking_preview=True,
        evidence_deadline=None,
        evidence_clock=None,
        performance_recorder=None,
        reverse_profile=profile,
        reverse_profile_mode=mode,
        reverse_profile_now_utc=now,
        allow_offline_evidence=False,
        obstacle_geometry_source="test-fixture-far-obstacles",
        entry_qualification_fn=_fake_entry_qualification(),
        max_generated_per_pose=12,
        max_evaluated_per_pose=4,
        include_reeds_shepp=False,
        preview_uncertainty_sigma=1.0,
    )
    base.update(overrides)
    return bsd.discover_bidirectional_staging_pose(**base)


def _single_arc_maneuver(
    direction: str,
    *,
    radius_m: float,
    delta_psi_rad: float,
    start_pose=(0.0, 0.0, 0.0),
):
    x, y, vehicle_yaw = (float(v) for v in start_pose)
    if direction == DIRECTION_REVERSE:
        motion_start = Pose2D(x, y, wrap_angle(vehicle_yaw + math.pi))
    else:
        motion_start = Pose2D(x, y, vehicle_yaw)
    primitive = arc_primitive(motion_start, float(radius_m), float(delta_psi_rad))
    rows = sample_primitives((primitive,), 0.1)
    points = tuple((row.x, row.y) for row in rows)
    if direction == DIRECTION_REVERSE:
        goal_yaw = wrap_angle(primitive.end.yaw_rad + math.pi)
        topology = TOPOLOGY_REVERSE_DUBINS
    else:
        goal_yaw = primitive.end.yaw_rad
        topology = TOPOLOGY_FORWARD_DUBINS
    return RepositionManeuver(
        maneuver_id=f"manual_{direction}_arc",
        topology=topology,
        start_pose=(x, y, vehicle_yaw),
        goal_pose=(primitive.end.x, primitive.end.y, goal_yaw),
        primitives=(primitive,),
        points=points,
        directions=(direction,),
        gear_sequence=(direction,),
        radius_m=float(radius_m),
    )


def _evaluate(maneuver, *, profile=None, require_preview=True, **overrides):
    profile = profile or _profile()
    use = rsp.validate_reverse_staging_profile(
        profile, mode="offline_replay", now_utc=STALE_NOW
    )
    base = dict(
        profile=profile,
        profile_use=use,
        forward_support_envelope_deg=FORWARD_ENVELOPE_DEG,
        forward_support_status="MEASURED_AND_SUPPORTED",
        forward_evidence_valid=True,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=FAR_BAY,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        boundary_clearance_m=0.10,
        obstacle_geometry_source="test-fixture-far-obstacles",
        require_preview=require_preview,
    )
    base.update(overrides)
    return rse.evaluate_reposition_candidate(maneuver, **base)


# --------------------------------------------------------------------------- #
# A/B/C: measured-support semantics and asymmetry
# --------------------------------------------------------------------------- #
def test_a_left_right_measured_curvature_is_not_symmetrized():
    profile = _profile()
    by_command = {
        round(point.steering_command, 6): point for point in profile.points
    }
    left_small = by_command[0.6]
    right_small = by_command[-0.6]
    left_large = by_command[0.9]
    right_large = by_command[-0.9]
    assert left_small.curvature_1_per_m > 0.0
    assert right_small.curvature_1_per_m < 0.0
    assert left_small.curvature_1_per_m != pytest.approx(
        abs(right_small.curvature_1_per_m)
    )
    assert left_large.curvature_1_per_m != pytest.approx(
        abs(right_large.curvature_1_per_m)
    )
    inventory = profile.to_metadata()["measured_support_semantics"]
    assert inventory["coordinate_frame"] == "vehicle_x_forward_y_left_yaw_ccw"
    assert "negative" in inventory["curvature_definition"]
    assert inventory["vehicle_configuration"]["configuration_hash"] == (
        profile.vehicle_configuration_hash
    )
    assert left_small.to_metadata()["reverse_motion_space_curvature_1_per_m"] == (
        pytest.approx(-left_small.curvature_1_per_m)
    )

    motion_left, motion_right, notes = bsd._reverse_measured_radii(profile)
    assert set(round(value, 6) for value in motion_left) == {
        round(1.0 / abs(right_large.curvature_1_per_m), 6),
        round(1.0 / abs(right_small.curvature_1_per_m), 6),
    }
    assert set(round(value, 6) for value in motion_right) == {
        round(1.0 / abs(left_large.curvature_1_per_m), 6),
        round(1.0 / abs(left_small.curvature_1_per_m), 6),
    }
    assert not set(round(v, 6) for v in motion_left) & set(
        round(v, 6) for v in motion_right
    )
    assert all(note["status"] == "USED_EXACT_MEASURED_RADIUS" for note in notes if abs(note["steering_command"]) > 1e-9)

    # The wrong-side radius must not match the opposite measured point.
    wrong_side_curvature = 1.0 / (1.0 / abs(left_large.curvature_1_per_m))
    assert profile.support_for_curvature(wrong_side_curvature)[0] is True
    assert profile.support_for_curvature(-wrong_side_curvature)[0] is False
    wrong_radius_maneuver = _single_arc_maneuver(
        DIRECTION_REVERSE,
        radius_m=1.0 / abs(left_large.curvature_1_per_m),
        delta_psi_rad=math.radians(15.0),
    )
    result = _evaluate(wrong_radius_maneuver)
    assert result["status"] == rse.EVALUATION_INFEASIBLE
    assert any(
        reason.startswith("reverse_curvature_unmeasured")
        for reason in result["reasons"]
    )


def test_b_steering_command_sign_maps_to_vehicle_curvature_and_motion_turn():
    profile = _profile()
    by_command = {round(p.steering_command, 6): p for p in profile.points}
    left_point = by_command[0.9]
    right_point = by_command[-0.9]
    radius_left = 1.0 / left_point.curvature_1_per_m
    radius_right = 1.0 / abs(right_point.curvature_1_per_m)

    # LEFT steering (+0.9, positive curvature) in reverse is a motion-space
    # RIGHT turn (negative delta_psi_rad).
    left_maneuver = _single_arc_maneuver(
        DIRECTION_REVERSE,
        radius_m=radius_left,
        delta_psi_rad=-math.radians(15.0),
    )
    left_result = _evaluate(left_maneuver)
    assert left_result["measured_response_compatibility"]["ok"] is True
    row = left_result["measured_response_compatibility"]["reverse"][
        "primitives"
    ][0]
    assert row["vehicle_curvature_1_per_m"] > 0.0
    assert row["steering_command"] == pytest.approx(0.9)
    assert row["matched_point"]["side"] == "LEFT"

    # RIGHT steering (-0.9, negative curvature) is a motion-space LEFT turn.
    right_maneuver = _single_arc_maneuver(
        DIRECTION_REVERSE,
        radius_m=radius_right,
        delta_psi_rad=math.radians(15.0),
    )
    right_result = _evaluate(right_maneuver)
    assert right_result["measured_response_compatibility"]["ok"] is True
    row = right_result["measured_response_compatibility"]["reverse"][
        "primitives"
    ][0]
    assert row["vehicle_curvature_1_per_m"] < 0.0
    assert row["steering_command"] == pytest.approx(-0.9)
    assert row["matched_point"]["side"] == "RIGHT"


def test_c_forward_reverse_coordinate_frame_and_curvature_sign():
    radius = 1.0 / (0.125714313)
    forward = _single_arc_maneuver(
        DIRECTION_FORWARD,
        radius_m=radius,
        delta_psi_rad=math.radians(20.0),
    )
    reverse = _single_arc_maneuver(
        DIRECTION_REVERSE,
        radius_m=radius,
        delta_psi_rad=math.radians(20.0),
        start_pose=forward.start_pose,
    )
    forward_curvature = rse._vehicle_curvature_for_primitive(
        forward.primitives[0], DIRECTION_FORWARD
    )
    reverse_curvature = rse._vehicle_curvature_for_primitive(
        reverse.primitives[0], DIRECTION_REVERSE
    )
    assert forward_curvature > 0.0
    assert reverse_curvature < 0.0
    assert abs(forward_curvature) == pytest.approx(abs(reverse_curvature))
    # Reverse vehicle heading is the motion tangent minus pi; forward equals it.
    reverse_rows = rse.sample_maneuver(reverse)
    forward_rows = rse.sample_maneuver(forward)
    assert reverse_rows[0][3] == pytest.approx(0.0)
    assert forward_rows[0][3] == pytest.approx(0.0)
    assert rse.validate_topology_continuity(reverse) == ()
    assert rse.validate_topology_continuity(forward) == ()


# --------------------------------------------------------------------------- #
# D/E: unsupported command/side and no interpolation
# --------------------------------------------------------------------------- #
def test_d_unsupported_measured_side_or_command_is_not_generated():
    profile = _profile()
    left_support, right_support, _ = bsd._reverse_measured_radii(profile)
    all_support = _support(profile)
    # Remove all LEFT steering (positive curvature) points.
    left_only_removed = replace(
        profile,
        points=tuple(
            point
            for point in profile.points
            if point.curvature_1_per_m <= 0.0
        ),
    )
    motion_left, motion_right, _ = bsd._reverse_measured_radii(left_only_removed)
    assert motion_left
    assert motion_right == ()
    restricted = TurnRadiusSupport(
        forward_motion_left_m=all_support.forward_motion_left_m,
        forward_motion_right_m=all_support.forward_motion_right_m,
        reverse_motion_left_m=motion_left,
        reverse_motion_right_m=motion_right,
    )
    radius = motion_left[0]
    target_primitive = arc_primitive(
        Pose2D(0.0, 0.0, math.pi),
        radius,
        math.radians(20.0),
        gear="REVERSE",
    )
    goal = (
        target_primitive.end.x,
        target_primitive.end.y,
        wrap_angle(target_primitive.end.yaw_rad + math.pi),
    )
    generated = derive_reposition_maneuvers(
        start_pose=(0.0, 0.0, 0.0),
        goal_pose=goal,
        max_path_length_m=15.0,
        max_candidates=64,
        include_reeds_shepp=False,
        turn_support=restricted,
    )
    assert generated
    reverse_arc_found = False
    for maneuver in generated:
        for primitive, direction in zip(maneuver.primitives, maneuver.directions):
            if direction != DIRECTION_REVERSE or primitive.kind != "ARC":
                continue
            reverse_arc_found = True
            curvature = rse._vehicle_curvature_for_primitive(
                primitive, direction
            )
            # Only RIGHT steering (negative curvature) support remains.
            assert curvature < 0.0
            assert left_only_removed.support_for_curvature(curvature)[0] is True
    assert reverse_arc_found

    # Exact discrete command support only; intermediate commands are rejected.
    for command in (0.3, 0.45, 0.7, -0.3, -0.45, -0.7):
        result = profile.support_for_command(command)
        assert result.supported is False
        assert "unmeasured" in result.reason or "bin" in result.reason
    assert profile.support_for_command(0.6).supported is True
    assert profile.support_for_command(-0.9).supported is True
    assert profile.support_for_command(1.0).supported is False
    assert STEER_COMMAND_LIMIT == 0.9


def test_e_no_curvature_interpolation_or_extrapolation_in_generated_maneuvers():
    profile = _profile()
    support = _support(profile)
    poses = [
        (-4.0, -9.0, math.radians(-90.0)),
        (-5.0, -10.0, math.radians(-90.0)),
        (-4.6, -17.19, math.radians(-90.0)),
    ]
    generated = []
    for pose in poses:
        generated.extend(
            derive_reposition_maneuvers(
                start_pose=START,
                goal_pose=pose,
                max_path_length_m=15.0,
                max_candidates=64,
                include_reeds_shepp=False,
                turn_support=support,
            )
        )
    assert generated
    measured_curvatures = tuple(
        point.curvature_1_per_m for point in profile.points
    )
    for maneuver in generated:
        for primitive, direction in zip(maneuver.primitives, maneuver.directions):
            if primitive.kind != "ARC":
                continue
            curvature = rse._vehicle_curvature_for_primitive(
                primitive, direction
            )
            if direction == DIRECTION_REVERSE:
                assert any(
                    abs(curvature - point) <= 1e-6 * max(1.0, abs(curvature))
                    for point in measured_curvatures
                )
                row = rse.evaluate_direction_support(
                    maneuver,
                    profile=profile,
                    profile_use=rsp.validate_reverse_staging_profile(
                        profile,
                        mode="offline_replay",
                        now_utc=STALE_NOW,
                    ),
                    forward_support_envelope_deg=FORWARD_ENVELOPE_DEG,
                    forward_support_status="MEASURED_AND_SUPPORTED",
                    forward_evidence_valid=True,
                )
                assert row["ok"] is True
            else:
                required = math.degrees(
                    math.atan(rse.WHEELBASE * abs(curvature))
                )
                assert required <= FORWARD_ENVELOPE_DEG + 1e-6
                assert required <= (
                    math.degrees(rse.MAX_STEER_EFF) * STEER_COMMAND_LIMIT
                    + 1e-6
                )
    mid = (0.125714313 + 0.128419933) / 2.0
    assert profile.support_for_curvature(mid)[0] is False
    assert profile.support_for_curvature(-mid)[0] is False
    assert all(value in profile.commands() for value in (0.0, 0.6, 0.9, -0.6, -0.9))


# --------------------------------------------------------------------------- #
# F/G/H: mixed topology and cusp continuity
# --------------------------------------------------------------------------- #
def _mixed_maneuver():
    support = _support(_profile())
    generated = derive_reposition_maneuvers(
        start_pose=START,
        goal_pose=(-5.0, -10.0, math.radians(-90.0)),
        max_path_length_m=15.0,
        max_candidates=64,
        include_reeds_shepp=False,
        turn_support=support,
    )
    return next(
        maneuver
        for maneuver in generated
        if len(set(maneuver.directions)) >= 2
    )


def test_f_mixed_gear_transition_preserves_segments_curvature_and_provenance():
    mixed = _mixed_maneuver()
    assert len(set(mixed.directions)) == 2
    assert mixed.gear_sequence == (
        mixed.directions[0],
        mixed.directions[-1],
    )
    assert len(mixed.cusp_poses) == mixed.gear_transitions
    assert rse.validate_topology_continuity(mixed) == ()
    result = _evaluate(mixed)
    assert result["status"] in (
        rse.EVALUATION_FEASIBLE,
        rse.EVALUATION_INFEASIBLE,
        rse.EVALUATION_UNKNOWN,
    )
    assert result["measured_response_compatibility"]["ok"] is True
    assert result["topology_continuity"]["ok"] is True
    assert result["direction_class"] == rse.DIRECTION_CLASS_MIXED
    assert result["planning_only"] is True
    assert result["execution_ready"] is False
    for row in result["primitive_sequence"]:
        assert row["direction"] in (DIRECTION_FORWARD, DIRECTION_REVERSE)
        assert row["length_m"] > 0.0
    assert result["profile"]["profile_id"].endswith("reverse_staging_profile:v1")


def test_g_cusp_position_continuity_rejected():
    mixed = _mixed_maneuver()
    cusp = mixed.cusp_poses[0]
    bad = replace(
        mixed,
        cusp_poses=((cusp[0] + 0.05, cusp[1], cusp[2]),) + mixed.cusp_poses[1:],
    )
    reasons = rse.validate_topology_continuity(bad)
    assert any(
        reason.startswith("cusp_position_continuity_before")
        for reason in reasons
    )
    assert any(
        reason.startswith("cusp_position_continuity_after")
        for reason in reasons
    )
    result = _evaluate(bad)
    assert result["status"] == rse.EVALUATION_INFEASIBLE
    assert result["topology_continuity"]["ok"] is False


def test_h_cusp_heading_continuity_and_gear_label_only_change_rejected():
    mixed = _mixed_maneuver()
    cusp = mixed.cusp_poses[0]
    bad = replace(
        mixed,
        cusp_poses=((cusp[0], cusp[1], wrap_angle(cusp[2] + 0.1)),),
    )
    reasons = rse.validate_topology_continuity(bad)
    assert any(
        reason.startswith("cusp_heading_continuity_before")
        for reason in reasons
    )
    assert any(
        reason.startswith("cusp_heading_continuity_after")
        for reason in reasons
    )
    # Changing only a gear label contradicts primitive heading geometry.
    directions = list(mixed.directions)
    directions[-1] = (
        DIRECTION_FORWARD
        if directions[-1] == DIRECTION_REVERSE
        else DIRECTION_REVERSE
    )
    with pytest.raises(ValueError):
        replace(mixed, directions=tuple(directions))


# --------------------------------------------------------------------------- #
# I/J/K: candidate identity
# --------------------------------------------------------------------------- #
def test_i_candidate_id_distinguishes_rounded_radius_left_right_and_topology():
    profile = _profile()
    by_command = {round(p.steering_command, 6): p for p in profile.points}
    radius_left = 1.0 / by_command[0.9].curvature_1_per_m
    radius_right = 1.0 / abs(by_command[-0.9].curvature_1_per_m)
    assert f"{radius_left:.2f}" == f"{radius_right:.2f}" == "3.08"
    maneuver_left = _single_arc_maneuver(
        DIRECTION_REVERSE,
        radius_m=radius_left,
        delta_psi_rad=-math.radians(15.0),
    )
    maneuver_right = _single_arc_maneuver(
        DIRECTION_REVERSE,
        radius_m=radius_right,
        delta_psi_rad=math.radians(15.0),
    )
    id_left = bsd._candidate_id("pose:0,0,0", "reverse", maneuver_left)
    id_right = bsd._candidate_id("pose:0,0,0", "reverse", maneuver_right)
    assert id_left != id_right
    forward = _single_arc_maneuver(
        DIRECTION_FORWARD,
        radius_m=radius_left,
        delta_psi_rad=-math.radians(15.0),
    )
    assert bsd._candidate_id("pose:0,0,0", "forward", forward) != id_left
    assert bsd._candidate_id("pose:0,0,0", "mixed", maneuver_left) != id_left

    mixed = _mixed_maneuver()
    other_mixed = next(
        maneuver
        for maneuver in derive_reposition_maneuvers(
            start_pose=START,
            goal_pose=(-5.0, -10.0, math.radians(-90.0)),
            max_path_length_m=15.0,
            max_candidates=64,
            include_reeds_shepp=False,
            turn_support=_support(profile),
        )
        if len(set(maneuver.directions)) >= 2
        and maneuver.primitives != mixed.primitives
    )
    assert bsd._candidate_id("pose:0,0,0", "mixed", mixed) != bsd._candidate_id(
        "pose:0,0,0", "mixed", other_mixed
    )


def test_j_candidate_id_is_deterministic_and_not_python_hash():
    maneuver = _mixed_maneuver()
    first = bsd._candidate_id("pose:1,2,3", "mixed", maneuver)
    second = bsd._candidate_id("pose:1,2,3", "mixed", maneuver)
    assert first == second
    assert len(first.rsplit(":", 1)[-1]) == 16
    assert first.startswith("mixed:")


def test_k_candidate_ids_unique_in_discovery(monkeypatch):
    result = _discover(
        monkeypatch,
        [
            (-4.0, -10.5, math.radians(-90.0)),
            (-4.0, -9.0, math.radians(-90.0)),
            (-5.0, -10.0, math.radians(-90.0)),
            (-4.6, -17.19, math.radians(-90.0)),
        ],
    )
    uniqueness = result["candidate_id_uniqueness"]
    assert uniqueness["total"] == uniqueness["unique"]
    assert uniqueness["all_unique"] is True
    assert uniqueness["duplicate_ids"] == []
    assert result["direction_counts"][rse.DIRECTION_CLASS_FORWARD_ONLY] >= 1
    assert result["direction_counts"][rse.DIRECTION_CLASS_REVERSE_ONLY] >= 1
    assert result["direction_counts"][rse.DIRECTION_CLASS_MIXED] >= 1
    for candidate in result["candidates"]:
        assert (candidate.get("topology_continuity") or {}).get("ok") is True
    assert result["reverse_measured_radius_factors"]


# --------------------------------------------------------------------------- #
# L/M/N: Entry qualification, unknown propagation, stale calibration
# --------------------------------------------------------------------------- #
def test_l_entry_qualification_start_compatibility_and_missing_route_fail_closed(
    monkeypatch,
):
    offset_entry = _fake_entry_qualification(route_offset=(0.20, 0.0))
    result = _discover(
        monkeypatch,
        [(-4.0, -9.0, math.radians(-90.0))],
        entry_qualification_fn=offset_entry,
    )
    candidate = next(
        c
        for c in result["candidates"]
        if c["direction_class"] == rse.DIRECTION_CLASS_REVERSE_ONLY
    )
    assert candidate["entry_status"] != bsd.ENTRY_STATUS_EXECUTION_READY
    assert any(
        "entry_route_start_offset" in reason
        for reason in candidate["entry_evaluation"]["reasons"]
    )
    assert candidate["execution_ready"] is False
    assert candidate["disposition"] != bsd.CANDIDATE_DISPOSITION_READY

    missing_route_entry = _fake_entry_qualification(include_route=False)
    missing_result = _discover(
        monkeypatch,
        [(-4.0, -9.0, math.radians(-90.0))],
        entry_qualification_fn=missing_route_entry,
    )
    missing_candidate = next(
        c
        for c in missing_result["candidates"]
        if c["direction_class"] == rse.DIRECTION_CLASS_REVERSE_ONLY
    )
    assert any(
        "entry_start_compatibility_unchecked_route_missing" in reason
        for reason in missing_candidate["entry_evaluation"]["reasons"]
    )
    assert missing_candidate["entry_status"] != bsd.ENTRY_STATUS_EXECUTION_READY
    assert missing_candidate["execution_ready"] is False


def test_m_unknown_is_never_upgraded_to_ready(monkeypatch):
    unknown_entry = _fake_entry_qualification(
        ok=False,
        execution_ready=False,
        overall="UNKNOWN",
        reasons=("entry_candidate_feasibility_unknown",),
    )
    result = _discover(
        monkeypatch,
        [(-4.0, -9.0, math.radians(-90.0))],
        entry_qualification_fn=unknown_entry,
    )
    candidate = next(
        c
        for c in result["candidates"]
        if c["direction_class"] == rse.DIRECTION_CLASS_REVERSE_ONLY
    )
    assert candidate["entry_status"] == bsd.ENTRY_STATUS_UNKNOWN
    assert candidate["disposition"] == bsd.CANDIDATE_DISPOSITION_ENTRY_UNKNOWN
    assert candidate["execution_ready"] is False
    assert candidate["planning_ready"] is False
    assert result["selected"] is None

    # Missing profile yields UNKNOWN for reverse motion, never READY.
    no_profile_result = _discover(
        monkeypatch,
        [(-4.0, -9.0, math.radians(-90.0))],
        reverse_profile=None,
    )
    assert all(
        c["disposition"] != bsd.CANDIDATE_DISPOSITION_READY
        for c in no_profile_result["candidates"]
    )
    assert no_profile_result["selected"] is None


def test_n_stale_calibration_is_not_live_evidence_and_replay_is_labelled():
    profile = _profile()
    live_stale = profile.use(mode="live", now_utc=STALE_NOW)
    assert live_stale.usable is False
    assert live_stale.live_eligible is False
    assert live_stale.production_fresh is False
    assert live_stale.freshness_status == "STALE"
    replay = profile.use(mode="offline_replay", now_utc=STALE_NOW)
    assert replay.usable is True
    assert replay.replay_eligible is True
    assert replay.live_eligible is False
    assert replay.production_fresh is False
    assert "COUNTERFACTUAL_OFFLINE_REPLAY" in replay.label
    assert replay.to_metadata()["execution_ready"] is False
    assert replay.to_metadata()["reverse_execution_ready"] is False


# --------------------------------------------------------------------------- #
# O/P/Q/R: preview semantics, limits, regressions, missing geometry
# --------------------------------------------------------------------------- #
def test_o_preview_parameter_is_honoured_and_fail_closed(monkeypatch):
    # Discovery with preview disabled must not promote reverse candidates.
    no_preview = _discover(
        monkeypatch,
        [(-4.0, -9.0, math.radians(-90.0))],
        require_tracking_preview=False,
    )
    assert no_preview["candidates"]
    for candidate in no_preview["candidates"]:
        if candidate["direction_class"] == rse.DIRECTION_CLASS_FORWARD_ONLY:
            continue
        assert candidate["preview"]["applicable"] is True
        assert candidate["preview"]["executed"] is False
        assert candidate["preview"]["ok"] is False
        assert candidate["preview"]["status"] == "UNKNOWN"
        assert "reverse_preview_not_evaluated" in candidate["preview"]["reasons"]
        assert candidate["status"] == rse.EVALUATION_UNKNOWN
        assert candidate["disposition"] != bsd.CANDIDATE_DISPOSITION_READY

    with_preview = _discover(
        monkeypatch,
        [(-4.0, -9.0, math.radians(-90.0))],
        require_tracking_preview=True,
    )
    with_preview_candidate = next(
        c
        for c in with_preview["candidates"]
        if c["direction_class"] == rse.DIRECTION_CLASS_REVERSE_ONLY
    )
    assert with_preview_candidate["preview"]["applicable"] is True
    assert with_preview_candidate["preview"]["status"] in ("PASS", "INFEASIBLE", "UNKNOWN")

    profile = _profile()
    radius = 1.0 / by_command_positive(profile, 0.6).curvature_1_per_m
    maneuver = _single_arc_maneuver(
        DIRECTION_REVERSE,
        radius_m=radius,
        delta_psi_rad=-math.radians(10.0),
    )
    direct = _evaluate(maneuver, require_preview=False)
    assert direct["status"] == rse.EVALUATION_UNKNOWN
    assert direct["preview"]["status"] == "UNKNOWN"
    assert "reverse_preview_not_evaluated" in direct["preview"]["reasons"]


def by_command_positive(profile, command):
    return next(
        point
        for point in profile.points
        if abs(point.steering_command - command) <= 1e-9
    )


def test_p_forward_radius_limit_and_budget_limits_still_hold():
    profile = _profile()
    support = _support(profile)
    forward_radii, notes = bsd._forward_supported_radii(
        forward_support_envelope_deg=FORWARD_ENVELOPE_DEG,
        forward_support_status="MEASURED_AND_SUPPORTED",
        forward_evidence_valid=True,
    )
    rejected = [
        note
        for note in notes
        if note["status"] == "REJECTED"
        and note["reason"] == "forward_radius_exceeds_support_envelope"
    ]
    assert rejected
    for note in rejected:
        assert note["required_steer_deg"] > FORWARD_ENVELOPE_DEG
    for radius in forward_radii:
        required = math.degrees(math.atan(rse.WHEELBASE / radius))
        assert required <= FORWARD_ENVELOPE_DEG + 1e-6

    generated = derive_forward_only_reposition_maneuvers(
        start_pose=START,
        goal_pose=(-4.0, -10.8, math.radians(-90.0)),
        max_path_length_m=15.0,
        turn_support=support,
    )
    assert generated
    for maneuver in generated:
        for primitive in maneuver.primitives:
            if primitive.kind != "ARC":
                continue
            required = math.degrees(
                math.atan(
                    rse.WHEELBASE * abs(primitive.signed_curvature_1pm)
                )
            )
            assert required <= FORWARD_ENVELOPE_DEG + 1e-6
    assert all(
        _word_radius_allowed(support, DIRECTION_FORWARD, "LSL", radius)
        for radius in forward_radii
    )

    # Motion budget remains enforced.
    radius = 1.0 / by_command_positive(profile, 0.6).curvature_1_per_m
    maneuver = _single_arc_maneuver(
        DIRECTION_REVERSE,
        radius_m=radius,
        delta_psi_rad=-math.radians(90.0),
    )
    tight_budget = EntryBudget(max_total_distance_m=0.5)
    result = _evaluate(maneuver, budget=tight_budget, total_budget_m=0.5)
    assert result["status"] != rse.EVALUATION_FEASIBLE
    assert any(
        reason.startswith("reposition_budget:")
        for reason in result["reasons"]
    )


def test_q_forward_reverse_mixed_regression_with_support_alignment(monkeypatch):
    result = _discover(
        monkeypatch,
        [
            (-4.0, -10.5, math.radians(-90.0)),
            (-4.0, -9.0, math.radians(-90.0)),
            (-5.0, -10.0, math.radians(-90.0)),
        ],
    )
    assert result["direction_counts"][rse.DIRECTION_CLASS_FORWARD_ONLY] >= 1
    assert result["direction_counts"][rse.DIRECTION_CLASS_REVERSE_ONLY] >= 1
    assert result["direction_counts"][rse.DIRECTION_CLASS_MIXED] >= 1
    for candidate in result["candidates"]:
        assert candidate["measured_response_compatibility"]["ok"] is True
        assert candidate["topology_continuity"]["ok"] is True
        assert candidate["execution_ready"] is False or (
            candidate["direction_class"] == rse.DIRECTION_CLASS_FORWARD_ONLY
            and candidate.get("entry_status") == bsd.ENTRY_STATUS_EXECUTION_READY
        )
        assert candidate["reverse_execution_ready"] is False
        assert candidate["staging_execution_ready"] is False
    inventory = result["measured_support_inventory"]
    assert inventory["reverse"]["usable"] is True
    assert inventory["reverse"]["vehicle_configuration_hash"] == (
        _profile().vehicle_configuration_hash
    )
    assert inventory["forward"]["supported_radii_m"]


def _collinear_reverse_pose():
    current = (-4.0343, -17.2351, -1.552627)
    dx = -math.cos(current[2]) * 0.30
    dy = -math.sin(current[2]) * 0.30
    return (current[0] + dx, current[1] + dy, current[2])


def test_r_r2_replay_missing_obstacle_geometry_is_safe_stop(monkeypatch):
    monkeypatch.setattr(
        bsd,
        "_generate_pose_records",
        lambda **kwargs: [_pose_record(_collinear_reverse_pose())],
    )
    result = run_loop09_wp2_r2_offline_replay(
        LOOP09_DIR,
        LOOP11_DIR,
        baseline_replay_path=WP2_R1_REPLAY,
        now_utc=STALE_NOW,
        max_generated_per_pose=8,
        max_evaluated_per_pose=3,
        entry_qualification_fn=_fake_entry_qualification(),
    )
    assert result["schema"] == LOOP12_WP2_R2_OFFLINE_REPLAY_SCHEMA
    assert result["replay_label"].startswith("COUNTERFACTUAL_OFFLINE_REPLAY")
    assert result["real_carla_motion_executed"] is False
    assert result["agent_kernel_called"] is False
    assert result["calibration_freshness"]["production_fresh"] is False
    assert result["calibration_freshness"]["live_eligible"] is False
    assert result["calibration_freshness"]["historical_qualification_not_live_evidence"] is True
    assert result["calibration_freshness"]["freshness_status"] == "STALE"
    inventory = result["measured_support_inventory"]
    assert inventory["reverse"]["measured_points"]
    assert inventory["forward"]["supported_radii_m"]
    assert result["candidate_counts"]["candidate_count"] >= 1
    assert result["candidate_id_uniqueness"]["all_unique"] is True
    assert result["stage_candidate_counts"]["support_compatible"] == (
        result["stage_candidate_counts"]["evaluated_candidates"]
    )
    assert result["stage_candidate_counts"]["topology_valid"] == (
        result["stage_candidate_counts"]["evaluated_candidates"]
    )
    assert result["stage_candidate_counts"]["clearance_valid"] == 0
    assert result["stage_candidate_counts"]["clearance_unknown"] == (
        result["stage_candidate_counts"]["evaluated_candidates"]
    )
    assert result["stage_candidate_counts"]["entry_qualified"] == 0
    assert result["stage_candidate_counts"]["ready"] == 0
    assert result["final_decision"]["discovery_status"] == "UNKNOWN"
    assert result["final_decision"]["discovery_decision"] == "SAFE_STOP"
    assert result["final_decision"]["safe_stop"] is True
    assert result["final_decision"]["execution_ready"] is False
    assert result["inputs"]["obstacle_geometry"]["status"] == "MISSING"
    assert result["wp2_r1_baseline"]["candidate_count"] == 315
    assert result["comparison"]["wp2_r1_candidate_count"] == 315
    assert all(
        candidate["clearance"]["status"] == "UNKNOWN"
        for candidate in result["candidates"]
    )
    assert all(
        candidate["execution_ready"] is False
        for candidate in result["candidates"]
    )
