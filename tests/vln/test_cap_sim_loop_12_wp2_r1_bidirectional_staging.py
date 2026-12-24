"""CAP-SIM-LOOP-12-WP2-R1: bidirectional restaging planning integration tests.

All tests are offline: no CARLA server, Agent-Kernel session/permit/HMAC,
Taichu call or vehicle motion is created.
"""

from __future__ import annotations

import copy
import json
import math
from dataclasses import replace
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import bidirectional_staging_discovery as bsd
from vln.carla import forward_staging_discovery as fsd
from vln.carla import reverse_staging_evaluation as rse
from vln.carla import reverse_staging_profile as rsp
from vln.carla.entry_maneuvers import ProductionEntryQualification
from vln.carla.north_w6_connector_search import Pose2D, arc_primitive, sample_primitives
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.reposition_maneuvers import (
    DIRECTION_FORWARD,
    DIRECTION_REVERSE,
    TOPOLOGY_REVERSE_DUBINS,
    TOPOLOGY_REVERSE_STRAIGHT,
    RepositionManeuver,
    derive_reposition_maneuvers,
    sample_maneuver,
)
from vln.carla.loop12_offline_replay import run_loop09_offline_replay
from vln.parking.entry import EntryBudget, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
LOOP11_DIR = REPO_ROOT / "docs" / "evidence" / "cap-sim-loop-11-wp1-05"
LOOP09_DIR = (
    REPO_ROOT
    / "docs"
    / "evidence"
    / "cap-sim-closed-loop-09-20261218-013417"
)
FRESH_NOW = datetime(2026, 12, 18, 15, 10, 0, tzinfo=timezone.utc)
STALE_NOW = datetime(2026, 12, 18, 16, 0, 0, tzinfo=timezone.utc)
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
FAR_BAY = ((90.0, 90.0), (95.0, 90.0), (95.0, 95.0), (90.0, 95.0))
START = (-4.0, -10.0, math.radians(-90.0))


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
        source_id="loop12-fixture",
        captured_at="2026-12-18T15:00:00+00:00",
        support_envelope_deg=31.991566255740914,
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


def _profile_use(profile, *, mode="live", now=FRESH_NOW):
    return rsp.validate_reverse_staging_profile(profile, mode=mode, now_utc=now)


def _fake_entry_qualification(
    *,
    ok=True,
    execution_ready=True,
    overall="FEASIBLE_CLOSED_LOOP",
    reasons=(),
    route_offset=(0.0, 0.0),
    route_heading_delta_rad=0.0,
    route_length_m=2.0,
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
            return ProductionEntryQualification(
                ok=bool(ok),
                reasons=tuple(reasons),
                pose=(x, y, yaw),
                route=SimpleNamespace(points=points),
                audit={},
                selected={"candidate_id": "ENTRY_CANDIDATE"} if ok else None,
                candidate_id="ENTRY_CANDIDATE" if ok else None,
                family="FORWARD_ENTRY" if ok else None,
                required_steer_deg=12.0,
                required_command=0.3,
                support_envelope_deg=31.991566255740914,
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
        task_id="cap-sim-loop-12-wp2-r1",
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


def _reverse_arc_maneuver(*, radius_m, angle_deg=-20.0):
    vehicle_yaw = 0.0
    motion_yaw = vehicle_yaw + math.pi
    primitive = arc_primitive(
        Pose2D(-4.0, -17.2, motion_yaw),
        float(radius_m),
        math.radians(float(angle_deg)),
        gear="REVERSE",
    )
    rows = sample_primitives((primitive,), 0.1)
    points = tuple((row.x, row.y) for row in rows)
    goal_yaw = primitive.end.yaw_rad + math.pi
    return RepositionManeuver(
        maneuver_id="manual_reverse_arc",
        topology=TOPOLOGY_REVERSE_DUBINS,
        start_pose=(-4.0, -17.2, vehicle_yaw),
        goal_pose=(primitive.end.x, primitive.end.y, goal_yaw),
        primitives=(primitive,),
        points=points,
        directions=(DIRECTION_REVERSE,),
        gear_sequence=(DIRECTION_REVERSE,),
        radius_m=float(radius_m),
    )


def _evaluate_direct(monkeypatch, maneuver, **overrides):
    profile = _profile()
    use = _profile_use(profile, mode="offline_replay", now=STALE_NOW)
    base = dict(
        profile=profile,
        profile_use=use,
        forward_support_envelope_deg=31.991566255740914,
        forward_support_status="MEASURED_AND_SUPPORTED",
        forward_evidence_valid=True,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=FAR_BAY,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        boundary_clearance_m=0.10,
        obstacle_geometry_source="test-fixture-far-obstacles",
        require_preview=True,
    )
    base.update(overrides)
    return rse.evaluate_reposition_candidate(maneuver, **base)


# --------------------------------------------------------------------------- #
# Phase A: typed profile contract
# --------------------------------------------------------------------------- #
def test_phase_a_profile_loads_real_loop11_evidence_and_preserves_provenance():
    profile = _profile()
    assert profile.structural_reasons == ()
    assert profile.qualification_status == "REVERSE_QUALIFIED"
    assert profile.qualified is True
    assert profile.envelope_status == rsp.MEASURED_SUBSET_ONLY
    assert profile.extrapolation_allowed is False
    assert profile.full_steering_envelope_claimed is False
    assert profile.unmeasured_steer_bins == (
        "0.05<=|s|<0.15",
        "0.15<=|s|<0.30",
        "0.30<=|s|<0.50",
    )
    assert profile.vehicle_configuration_hash == (
        "50d2c48029fafc82f768d7f1ce58c5ed7693aa284703b5334ac738c24f4c2020"
    )
    assert profile.vehicle_type_id == "vehicle.dodge.charger"
    assert profile.vehicle_actor_id == 416
    assert profile.source_run_id == "cap-sim-loop-11-05"
    assert profile.sample_count == 75
    assert profile.independent_motion_count == 5
    assert sum(point.sample_count for point in profile.points) == 75
    assert len(profile.calibration_ids) == 75
    assert profile.speed_max_mps == pytest.approx(0.140792, abs=1e-5)
    assert profile.points
    by_command = {round(point.steering_command, 6): point for point in profile.points}
    assert set(by_command) == {-0.9, -0.6, 0.0, 0.6, 0.9}
    assert by_command[0.6].curvature_1_per_m == pytest.approx(0.125714, abs=1e-4)
    assert by_command[0.9].curvature_1_per_m == pytest.approx(0.324914, abs=1e-4)
    assert by_command[-0.6].curvature_1_per_m == pytest.approx(-0.12842, abs=1e-4)
    assert by_command[-0.9].curvature_1_per_m == pytest.approx(-0.325077, abs=1e-4)
    assert profile.to_metadata()["execution_ready"] is False
    assert profile.to_metadata()["reverse_execution_ready"] is False
    assert profile.to_metadata()["staging_execution_ready"] is False


def test_phase_a_freshness_provenance_and_replay_labelling():
    profile = _profile()
    live_fresh = profile.use(mode="live", now_utc=FRESH_NOW)
    assert live_fresh.usable is True
    assert live_fresh.live_eligible is True
    assert live_fresh.production_fresh is True

    live_stale = profile.use(mode="live", now_utc=STALE_NOW)
    assert live_stale.usable is False
    assert live_stale.live_eligible is False
    assert live_stale.freshness_status == "STALE"
    assert any(
        reason.startswith("reverse_evidence_stale")
        for reason in live_stale.reasons
    )

    replay = profile.use(mode="offline_replay", now_utc=STALE_NOW)
    assert replay.usable is True
    assert replay.replay_eligible is True
    assert replay.live_eligible is False
    assert replay.production_fresh is False
    assert replay.offline_replay is True
    assert "COUNTERFACTUAL_OFFLINE_REPLAY" in replay.label
    assert replay.to_metadata()["execution_ready"] is False

    mismatch = profile.use(
        mode="live",
        now_utc=FRESH_NOW,
        expected_vehicle_configuration_hash="different-hash",
    )
    assert mismatch.usable is False
    assert "reverse_vehicle_configuration_mismatch" in mismatch.reasons
    type_mismatch = profile.use(
        mode="offline_replay",
        now_utc=STALE_NOW,
        expected_vehicle_type_id="vehicle.other",
    )
    assert type_mismatch.usable is False
    assert "reverse_vehicle_type_mismatch" in type_mismatch.reasons


def test_phase_a_rejects_missing_unqualified_extrapolation_and_unmeasured_bins():
    profile = _profile()
    raw = json.loads((LOOP11_DIR / "reverse_qualification.json").read_text())
    vehicle = json.loads((LOOP11_DIR / "vehicle_configuration.json").read_text())

    missing_vehicle = rsp.build_reverse_staging_profile(
        raw, vehicle_configuration=None
    )
    assert "reverse_vehicle_configuration_missing" in missing_vehicle.structural_reasons
    assert missing_vehicle.use(
        mode="offline_replay", now_utc=STALE_NOW
    ).usable is False

    unqualified = copy.deepcopy(raw)
    unqualified["status"] = "REVERSE_UNMEASURED"
    unqualified["qualified"] = False
    profile_unqualified = rsp.build_reverse_staging_profile(
        unqualified, vehicle_configuration=vehicle
    )
    assert any(
        reason.startswith("reverse_qualification_not_qualified")
        for reason in profile_unqualified.structural_reasons
    )
    assert profile_unqualified.use(
        mode="offline_replay", now_utc=STALE_NOW
    ).usable is False

    extrapolated = copy.deepcopy(raw)
    extrapolated["envelope"]["extrapolation_allowed"] = True
    extrapolated["envelope"]["full_steering_envelope_claimed"] = True
    profile_extrapolated = rsp.build_reverse_staging_profile(
        extrapolated, vehicle_configuration=vehicle
    )
    assert "reverse_extrapolation_flag_not_false" in profile_extrapolated.structural_reasons
    assert "reverse_full_envelope_claim_present" in profile_extrapolated.structural_reasons

    unmeasured_bin = copy.deepcopy(raw)
    for row in unmeasured_bin["analysis"]["sample_records"]:
        if abs(float(row["steering_command"]) - 0.6) <= 1e-9:
            row["steering_command"] = 0.3
            row["steer_bin"] = "0.30<=|s|<0.50"
    profile_bin = rsp.build_reverse_staging_profile(
        unmeasured_bin, vehicle_configuration=vehicle
    )
    assert any(
        "unmeasured" in reason for reason in profile_bin.structural_reasons
    )
    assert profile_bin.use(
        mode="offline_replay", now_utc=STALE_NOW
    ).usable is False

    no_timestamp = copy.deepcopy(raw)
    no_timestamp["metadata"]["evaluated_at_utc"] = None
    profile_ts = rsp.build_reverse_staging_profile(
        no_timestamp, vehicle_configuration=vehicle
    )
    assert "reverse_freshness_timestamp_missing_or_invalid" in profile_ts.structural_reasons

    # Exact discrete support only; no interpolation of 0.05-0.50.
    assert profile.support_for_command(0.6).supported is True
    assert profile.support_for_command(0.9).supported is True
    assert profile.support_for_command(0.0).supported is True
    for unsupported in (0.3, 0.45, -0.3, 0.7, 1.0):
        result = profile.support_for_command(unsupported)
        assert result.supported is False
        assert result.reason
    assert profile.support_for_curvature(0.1257143125)[0] is True
    assert profile.support_for_curvature(0.2)[0] is False


# --------------------------------------------------------------------------- #
# Phase C: reverse trajectory evaluation
# --------------------------------------------------------------------------- #
def test_phase_c_measured_command_curvature_exact_support_and_unmeasured_rejection():
    profile = _profile()
    measured = profile.points[3]
    assert measured.steering_command == pytest.approx(0.6)
    radius = 1.0 / abs(measured.curvature_1_per_m)
    maneuver = _reverse_arc_maneuver(radius_m=radius)
    result = _evaluate_direct(None, maneuver)
    assert result["direction_class"] == rse.DIRECTION_CLASS_REVERSE_ONLY
    assert result["status"] == rse.EVALUATION_FEASIBLE
    assert result["execution_ready"] is False
    reverse_row = result["measured_response_compatibility"]["reverse"][
        "primitives"
    ][0]
    assert reverse_row["supported"] is True
    assert reverse_row["steering_command"] == pytest.approx(0.6)
    assert reverse_row["reason"] == "measured_exact_curvature_and_command_point"
    assert result["preview"]["model"] == (
        "MEASURED_DISCRETE_CURVATURE_KINEMATIC_PLANNING_MODEL"
    )
    assert result["preview"]["execution_validation"] is False

    unmeasured = _evaluate_direct(
        None, _reverse_arc_maneuver(radius_m=5.0)
    )
    assert unmeasured["status"] == rse.EVALUATION_INFEASIBLE
    assert any(
        reason.startswith("reverse_curvature_unmeasured")
        for reason in unmeasured["reasons"]
    )
    assert unmeasured["execution_ready"] is False


def test_phase_c_reverse_arc_respects_physical_minimum_turning_radius():
    profile = _profile()
    # Mutate the measured 0.9 point to an impossible radius (curvature 0.4 >
    # 1 / 3.0 m physical minimum) to prove the physical gate still fails closed.
    points = []
    for point in profile.points:
        if abs(point.steering_command - 0.9) <= 1e-9:
            points.append(
                replace(
                    point,
                    curvature_1_per_m=0.4,
                    curvature_median_1_per_m=0.4,
                    curvature_stdev_1_per_m=0.0,
                )
            )
        else:
            points.append(point)
    mutated = replace(profile, points=tuple(points))
    use = _profile_use(mutated, mode="offline_replay", now=STALE_NOW)
    maneuver = _reverse_arc_maneuver(radius_m=2.5)
    result = rse.evaluate_reposition_candidate(
        maneuver,
        profile=mutated,
        profile_use=use,
        forward_support_envelope_deg=31.991566255740914,
        forward_support_status="MEASURED_AND_SUPPORTED",
        forward_evidence_valid=True,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=FAR_BAY,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        boundary_clearance_m=0.10,
        obstacle_geometry_source="test-fixture-far-obstacles",
    )
    assert result["status"] == rse.EVALUATION_INFEASIBLE
    assert any(
        reason.startswith("reverse_curvature_below_physical_min_radius")
        for reason in result["reasons"]
    )


def test_phase_c_reverse_preview_is_labeled_planning_model_and_uncertainty_fails_closed():
    profile = _profile()
    use = _profile_use(profile, mode="offline_replay", now=STALE_NOW)
    radius = 1.0 / abs(profile.points[3].curvature_1_per_m)
    maneuver = _reverse_arc_maneuver(radius_m=radius)
    preview = rse.preview_reverse_trajectory(
        maneuver,
        profile=profile,
        profile_use=use,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=FAR_BAY,
        boundary_clearance_m=0.10,
    )
    assert preview["ok"] is True
    assert preview["model"] == (
        "MEASURED_DISCRETE_CURVATURE_KINEMATIC_PLANNING_MODEL"
    )
    assert preview["execution_validation"] is False
    assert preview["long_distance_tracking_validated"] is False
    assert preview["interpolation_used"] is False
    assert preview["speed_cap_mps"]["reverse"] <= profile.speed_max_mps + 1e-9
    assert any(
        warning.startswith("reverse_distance_exceeds_measured_single_motion")
        for warning in preview["warnings"]
    )

    tight = rse.preview_reverse_trajectory(
        maneuver,
        profile=profile,
        profile_use=use,
        tolerances=replace(EntryTolerances(), route_deviation_m=0.001),
        budget=EntryBudget(),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=FAR_BAY,
        boundary_clearance_m=0.10,
        uncertainty_sigma=20.0,
    )
    assert tight["ok"] is False
    assert tight["status"] == "INFEASIBLE"
    assert tight["reasons"]
    assert tight["execution_validation"] is False


def test_phase_c_clearance_traceable_and_missing_geometry_is_unknown():
    profile = _profile()
    use = _profile_use(profile, mode="offline_replay", now=STALE_NOW)
    maneuvers = derive_reposition_maneuvers(
        start_pose=(-4.0, -10.0, math.radians(-90.0)),
        goal_pose=(-4.0, -4.0, math.radians(-90.0)),
        max_path_length_m=15.0,
        max_candidates=3,
    )
    maneuver = next(
        m for m in maneuvers if m.topology == TOPOLOGY_REVERSE_STRAIGHT
    )
    blocked = rse.evaluate_reposition_candidate(
        maneuver,
        profile=profile,
        profile_use=use,
        forward_support_envelope_deg=31.991566255740914,
        forward_support_status="MEASURED_AND_SUPPORTED",
        forward_evidence_valid=True,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=((-4.0, -7.0),),
        bay_polygon=FAR_BAY,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        boundary_clearance_m=0.10,
        obstacle_geometry_source="traceable-test-probe",
    )
    assert blocked["status"] == rse.EVALUATION_INFEASIBLE
    assert blocked["clearance"]["status"] == "BLOCKED"
    assert blocked["clearance"]["obstacle_geometry"]["status"] == "PROVIDED"
    assert len(blocked["clearance"]["obstacle_geometry"]["sha256"]) == 64
    assert blocked["clearance"]["obstacle_geometry"]["source"] == (
        "traceable-test-probe"
    )
    assert blocked["clearance"]["full_swept_volume_validated"] is False
    assert blocked["clearance"]["swept_hull_clearance"][
        "full_swept_volume_validated"
    ] is False
    assert any(
        reason.startswith(
            ("obstacle_clearance", "swept_hull_obstacle_clearance")
        )
        for reason in blocked["reasons"]
    )

    missing = rse.evaluate_reposition_candidate(
        maneuver,
        profile=profile,
        profile_use=use,
        forward_support_envelope_deg=31.991566255740914,
        forward_support_status="MEASURED_AND_SUPPORTED",
        forward_evidence_valid=True,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        bay_polygon=FAR_BAY,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        boundary_clearance_m=0.10,
        obstacle_geometry_source=None,
    )
    assert missing["status"] == rse.EVALUATION_UNKNOWN
    assert missing["clearance"]["status"] == "UNKNOWN"
    assert "obstacle_geometry_missing" in missing["reasons"]
    assert missing["clearance"]["obstacle_geometry"]["status"] == "MISSING"
    assert missing["feasible"] is False
    assert missing["execution_ready"] is False


# --------------------------------------------------------------------------- #
# Phase B/D: generation, mixed transitions, Entry endpoint, no escalation
# --------------------------------------------------------------------------- #
def test_phase_b_reverse_and_mixed_candidates_generated_with_measured_radii(monkeypatch):
    profile = _profile()
    result = _discover(
        monkeypatch,
        [(-4.0, -9.0, math.radians(-90.0)), (-5.0, -10.0, math.radians(-90.0))],
        reverse_profile=profile,
    )
    assert result["bidirectional"] is True
    assert result["direction_counts"][rse.DIRECTION_CLASS_REVERSE_ONLY] >= 1
    assert result["direction_counts"][rse.DIRECTION_CLASS_MIXED] >= 1
    assert result["reverse_measured_radius_factors"]
    reverse_candidates = [
        c
        for c in result["candidates"]
        if c["direction_class"] == rse.DIRECTION_CLASS_REVERSE_ONLY
    ]
    mixed_candidates = [
        c
        for c in result["candidates"]
        if c["direction_class"] == rse.DIRECTION_CLASS_MIXED
    ]
    assert reverse_candidates
    assert mixed_candidates
    for candidate in reverse_candidates + mixed_candidates:
        assert candidate["primitive_sequence"]
        assert candidate["gear_sequence"]
        assert candidate["gear_transitions"] >= 0
        assert candidate["execution_ready"] is False
        assert candidate["reverse_execution_ready"] is False
        assert candidate["staging_execution_ready"] is False
        assert candidate["planning_only"] is True
    assert any(
        "REVERSE" in candidate["directions"]
        and "FORWARD" in candidate["directions"]
        for candidate in mixed_candidates
    )
    mixed = next(
        candidate
        for candidate in mixed_candidates
        if "FORWARD" in candidate["directions"]
        and "REVERSE" in candidate["directions"]
    )
    assert len(mixed["gear_sequence"]) >= 2
    assert mixed["cusp_poses"]
    assert not rse.validate_gear_transitions(
        bsd.derive_reposition_maneuvers(
            start_pose=(-4.0, -10.0, math.radians(-90.0)),
            goal_pose=(-5.0, -10.0, math.radians(-90.0)),
            radius_factors=result["reverse_measured_radius_factors"],
            max_path_length_m=15.0,
            max_candidates=12,
        )[0]
    )


def test_phase_b_reverse_arc_candidate_generated_from_measured_curvature(monkeypatch):
    profile = _profile()
    point = next(p for p in profile.points if abs(p.steering_command - 0.9) <= 1e-9)
    radius = 1.0 / abs(point.curvature_1_per_m)
    primitive = arc_primitive(
        Pose2D(0.0, 0.0, math.pi),
        radius,
        math.radians(-45.0),
        gear="REVERSE",
    )
    goal = (
        primitive.end.x,
        primitive.end.y,
        primitive.end.yaw_rad + math.pi,
    )
    result = _discover(
        monkeypatch,
        [goal],
        current_pose=(0.0, 0.0, 0.0),
        alignment_reference_xy=(0.0, 0.0),
        alignment_reference_heading_rad=0.0,
        max_generated_per_pose=12,
        max_evaluated_per_pose=4,
    )
    assert result["direction_counts"][rse.DIRECTION_CLASS_REVERSE_ONLY] >= 1
    reverse_candidates = [
        c
        for c in result["candidates"]
        if c["direction_class"] == rse.DIRECTION_CLASS_REVERSE_ONLY
    ]
    assert any(
        candidate["topology"] == "REVERSE_DUBINS"
        and any(
            primitive_row["kind"] == "ARC"
            and primitive_row["direction"] == DIRECTION_REVERSE
            for primitive_row in candidate["primitive_sequence"]
        )
        for candidate in reverse_candidates
    )
    assert all(
        candidate["execution_ready"] is False
        for candidate in reverse_candidates
    )


def test_phase_c_gear_transition_validation_explicit_failures():
    maneuver = derive_reposition_maneuvers(
        start_pose=(-4.0, -10.0, math.radians(-90.0)),
        goal_pose=(-5.0, -10.0, math.radians(-90.0)),
        radius_factors=(2.651514587, 1.025911569),
        max_path_length_m=15.0,
        max_candidates=30,
    )
    mixed = next(
        m for m in maneuver if len(set(m.directions)) >= 2
    )
    assert rse.validate_gear_transitions(mixed) == ()
    invalid = SimpleNamespace(
        primitives=mixed.primitives,
        directions=mixed.directions,
        gear_sequence=(DIRECTION_FORWARD,),
        cusp_poses=(),
    )
    reasons = rse.validate_gear_transitions(invalid)
    assert "gear_sequence_mismatch" in reasons
    assert any(reason.startswith("cusp_count_mismatch") for reason in reasons)


def test_phase_d_entry_endpoint_compatibility_and_no_execution_escalation(monkeypatch):
    # Reverse restaging + execution-ready forward Entry is still planning-only.
    fake_entry = _fake_entry_qualification()
    result = _discover(
        monkeypatch,
        [(-4.0, -9.0, math.radians(-90.0))],
        entry_qualification_fn=fake_entry,
    )
    assert fake_entry.calls
    reverse = [
        c
        for c in result["candidates"]
        if c["direction_class"] == rse.DIRECTION_CLASS_REVERSE_ONLY
    ]
    assert reverse
    candidate = reverse[0]
    assert candidate["entry_status"] == bsd.ENTRY_STATUS_EXECUTION_READY
    assert candidate["disposition"] == bsd.CANDIDATE_DISPOSITION_PLANNING_ONLY
    assert candidate["execution_ready"] is False
    assert candidate["planning_ready"] is True
    assert result["selected"] is None
    assert result["selected_planning"] is not None
    assert result["status"] == "PLANNING_CANDIDATES_FOUND_NOT_EXECUTABLE"
    assert result["reverse_execution_ready"] is False
    assert result["staging_execution_ready"] is False

    # Forward-only candidate keeps the existing forward ready behavior.
    forward_result = _discover(
        monkeypatch,
        [(-4.0, -10.5, math.radians(-90.0))],
    )
    forward_ready = [
        c for c in forward_result["candidates"] if c["disposition"] == "READY"
    ]
    assert forward_ready
    assert forward_ready[0]["direction_class"] == rse.DIRECTION_CLASS_FORWARD_ONLY
    assert forward_ready[0]["execution_ready"] is True
    assert forward_result["selected"] is not None
    assert forward_result["status"] == "EXECUTABLE_STAGING_FOUND"


def test_phase_d_entry_start_compatibility_and_unknown_preserved(monkeypatch):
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

    unknown_entry = _fake_entry_qualification(
        ok=False,
        execution_ready=False,
        overall="UNKNOWN",
        reasons=("entry_candidate_feasibility_unknown",),
    )
    unknown_result = _discover(
        monkeypatch,
        [(-4.0, -9.0, math.radians(-90.0))],
        entry_qualification_fn=unknown_entry,
    )
    unknown_candidate = next(
        c
        for c in unknown_result["candidates"]
        if c["direction_class"] == rse.DIRECTION_CLASS_REVERSE_ONLY
    )
    assert unknown_candidate["entry_status"] == bsd.ENTRY_STATUS_UNKNOWN
    assert unknown_candidate["disposition"] == bsd.CANDIDATE_DISPOSITION_ENTRY_UNKNOWN
    assert unknown_candidate["execution_ready"] is False


def test_phase_b_stale_live_profile_fails_closed_reverse_while_forward_path_unchanged(
    monkeypatch,
):
    stale = _discover(
        monkeypatch,
        [(-4.0, -9.0, math.radians(-90.0))],
        now=STALE_NOW,
    )
    assert stale["reverse_profile_use"]["usable"] is False
    assert stale["reverse_profile_use"]["freshness_status"] == "STALE"
    assert stale["direction_counts"][rse.DIRECTION_CLASS_REVERSE_ONLY] == 0
    assert stale["direction_counts"][rse.DIRECTION_CLASS_MIXED] == 0
    assert stale["candidates"] == []
    assert stale["status"] == "NO_FEASIBLE_STAGING"
    assert stale["decision"] == "SAFE_STOP"

    # Historical evidence is accepted only with an explicit offline label.
    replay = _discover(
        monkeypatch,
        [(-4.0, -9.0, math.radians(-90.0))],
        now=STALE_NOW,
        mode="offline_replay",
        allow_offline_evidence=True,
    )
    assert replay["reverse_profile_use"]["usable"] is True
    assert replay["reverse_profile_use"]["production_fresh"] is False
    assert replay["reverse_profile_use"]["label"].startswith(
        "COUNTERFACTUAL_OFFLINE_REPLAY"
    )
    assert replay["direction_counts"][rse.DIRECTION_CLASS_REVERSE_ONLY] >= 1
    assert all(
        candidate["execution_ready"] is False
        for candidate in replay["candidates"]
    )


def test_phase_b_forward_api_compatibility_without_reverse_profile(monkeypatch):
    monkeypatch.setattr(fsd, "_generate_pose_records", lambda **kwargs: [])
    result = fsd.discover_forward_staging_pose(
        task_id="loop12-compat",
        current_pose=START,
        production_route=SimpleNamespace(route_hash="fixture"),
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
        evidence_validity=_validity(),
        entry_route_selector=_entry_selector(),
        alignment_reference_xy=(START[0], START[1]),
        alignment_reference_heading_rad=START[2],
    )
    assert result["schema"] == fsd.FORWARD_STAGING_DISCOVERY_SCHEMA
    assert result["forward_only"] is True
    assert result["status"] == "NO_FORWARD_FEASIBLE_STAGING"
    assert result["candidates"] == []
    assert result["obstacle_geometry"]["status"] == "PROVIDED"
    assert result["obstacle_geometry"]["point_count"] == 3


# --------------------------------------------------------------------------- #
# Phase E: counterfactual offline replay
# --------------------------------------------------------------------------- #
def _collinear_reverse_pose():
    # Exact 0.30 m behind the LOOP-09 Alignment terminal pose (same heading).
    current = (-4.0343, -17.2351, -1.552627)
    dx = -math.cos(current[2]) * 0.30
    dy = -math.sin(current[2]) * 0.30
    return (current[0] + dx, current[1] + dy, current[2])


def test_phase_e_offline_replay_missing_obstacle_geometry_fails_closed(monkeypatch):
    monkeypatch.setattr(
        bsd,
        "_generate_pose_records",
        lambda **kwargs: [_pose_record(_collinear_reverse_pose())],
    )
    result = run_loop09_offline_replay(
        LOOP09_DIR,
        LOOP11_DIR,
        now_utc=STALE_NOW,
        max_generated_per_pose=8,
        max_evaluated_per_pose=3,
        entry_qualification_fn=_fake_entry_qualification(),
    )
    assert result["replay_label"].startswith("COUNTERFACTUAL_OFFLINE_REPLAY")
    assert result["counterfactual"] is True
    assert result["loop09_original_run_consumed_loop11"] is False
    assert result["real_carla_motion_executed"] is False
    assert result["agent_kernel_called"] is False
    assert result["inputs"]["obstacle_geometry"]["status"] == "MISSING"
    assert result["inputs"]["reverse_profile"]["qualification_status"] == (
        "REVERSE_QUALIFIED"
    )
    assert result["inputs"]["reverse_profile_use"]["production_fresh"] is False
    assert result["inputs"]["reverse_profile_use"]["label"].startswith(
        "COUNTERFACTUAL_OFFLINE_REPLAY"
    )
    assert result["discovery_status"] == "UNKNOWN"
    assert result["discovery_decision"] == "SAFE_STOP"
    assert result["candidate_count"] >= 1
    assert result["direction_counts"][rse.DIRECTION_CLASS_REVERSE_ONLY] >= 1
    assert all(
        candidate["execution_ready"] is False
        for candidate in result["candidates"]
    )
    assert all(
        candidate["clearance"]["status"] == "UNKNOWN"
        for candidate in result["candidates"]
    )
    assert result["earliest_remaining_blocker"]["stage"] in (
        "clearance",
        "measured_response_compatibility",
    )
    if result["earliest_remaining_blocker"]["stage"] == "clearance":
        assert any(
            "obstacle_geometry" in key
            for key in result["earliest_remaining_blocker"]["reason_counts"]
        )
    assert result["candidates"][0]["clearance"]["obstacle_geometry"][
        "status"
    ] == "MISSING"


def test_phase_e_replay_traceable_provided_geometry_invokes_entry_without_ready_escalation(
    monkeypatch, tmp_path
):
    monkeypatch.setattr(
        bsd,
        "_generate_pose_records",
        lambda **kwargs: [_pose_record(_collinear_reverse_pose())],
    )
    probe_path = tmp_path / "explicit_test_probe.json"
    probe_path.write_text(
        json.dumps(
            {
                "generated_utc": "2026-12-18T16:00:00+00:00",
                "obstacle_points": [[100.0, 100.0], [101.0, 100.0]],
                "carla": {"map": "Carla/Maps/UndergroundCarPark"},
                "note": "offline test fixture; not the LOOP-09 29-point probe",
            }
        ),
        encoding="utf-8",
    )
    entry_fn = _fake_entry_qualification()
    result = run_loop09_offline_replay(
        LOOP09_DIR,
        LOOP11_DIR,
        now_utc=STALE_NOW,
        obstacle_probe_path=probe_path,
        obstacle_geometry_source="explicit-test-probe",
        max_generated_per_pose=8,
        max_evaluated_per_pose=3,
        entry_qualification_fn=entry_fn,
    )
    assert result["inputs"]["obstacle_geometry"]["status"] == "PROVIDED"
    assert result["inputs"]["obstacle_geometry"]["point_count"] == 2
    assert result["replay_label"].startswith("COUNTERFACTUAL_OFFLINE_REPLAY")
    assert entry_fn.calls
    reverse_candidates = [
        c
        for c in result["candidates"]
        if c["direction_class"] == rse.DIRECTION_CLASS_REVERSE_ONLY
    ]
    assert reverse_candidates
    candidate = reverse_candidates[0]
    assert candidate["status"] == rse.EVALUATION_FEASIBLE
    assert candidate["clearance"]["status"] == "CLEAR"
    assert candidate["entry_status"] == bsd.ENTRY_STATUS_EXECUTION_READY
    assert candidate["disposition"] == bsd.CANDIDATE_DISPOSITION_PLANNING_ONLY
    assert candidate["execution_ready"] is False
    assert result["selected"] is None
    assert result["discovery_status"] == (
        "PLANNING_CANDIDATES_FOUND_NOT_EXECUTABLE"
    )
    assert result["discovery_decision"] == "PLANNING_ONLY_SAFE_STOP"
