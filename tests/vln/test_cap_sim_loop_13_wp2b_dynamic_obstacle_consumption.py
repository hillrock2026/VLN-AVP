"""CAP-SIM-LOOP-13-WP2-B: dynamic obstacle evidence consumption tests.

Offline only: no CARLA connection, no Kernel session, no vehicle motion.
"""

from __future__ import annotations

import copy
import hashlib
import math
from types import SimpleNamespace

import pytest

from vln.carla import wp2_live_integration as wli
from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.dynamic_hit_attribution import canonical_json_bytes
from vln.carla.dynamic_obstacle_constraint import (
    DYNAMIC_EVIDENCE_CONSUMED,
    EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED,
    STATUS_CLEAR,
    STATUS_CONFLICT,
    STATUS_UNKNOWN,
    build_dynamic_obstacle_constraint,
    polygon_polygon_clearance,
)
from vln.carla.entry_reachability import PRODUCTION_CLOSED_LOOP_EVIDENCE
from vln.carla.forward_staging_discovery import discover_forward_staging_pose
from vln.carla.north_w6_connector_search import Pose2D, line_primitive
from vln.carla.parking_geometry import Footprint
from vln.carla.reposition_maneuvers import (
    DIRECTION_FORWARD,
    RepositionManeuver,
)
from vln.carla.reverse_staging_evaluation import (
    evaluate_maneuver_clearance,
    evaluate_reposition_candidate,
)
from vln.parking.entry import EntryBudget, EntryTolerances

TS = "2026-12-19T10:39:59.362068+00:00"
DIGEST_A = "a" * 64
FOOTPRINT = Footprint(half_length=0.5, half_width=0.3, front_margin=0.0)


def _rect(cx: float, cy: float, hx: float, hy: float):
    return [
        [round(cx - hx, 6), round(cy - hy, 6)],
        [round(cx + hx, 6), round(cy - hy, 6)],
        [round(cx + hx, 6), round(cy + hy, 6)],
        [round(cx - hx, 6), round(cy + hy, 6)],
    ]


def _actor(
    actor_id: str,
    *,
    cx: float,
    cy: float,
    hx: float = 1.0,
    hy: float = 0.9,
    is_ego: bool = False,
    geometry_complete: bool = True,
    semantic_hits: int = 0,
):
    footprint = _rect(cx, cy, hx, hy)
    return {
        "actor_id": int(actor_id),
        "type_id": "vehicle.dodge.charger",
        "role_name": "vln_ego" if is_ego else "vln_parked",
        "kind": "VEHICLE",
        "is_ego": is_ego,
        "frame": 1786461,
        "captured_at_utc": TS,
        "world_location_m": [cx, cy, 5.78],
        "world_rotation_deg": [0.0, 0.0, 0.0],
        "world_bounding_box": {
            "center_m": [cx, cy, 6.5],
            "half_extent_m": [hx, hy, 0.77],
            "rotation_deg": [0.0, 0.0, 0.0],
            "x_span_m": [cx - hx, cx + hx],
            "y_span_m": [cy - hy, cy + hy],
            "z_span_m": [5.77, 7.33],
        },
        "ground_footprint_xy_m": footprint,
        "linear_velocity_mps": [0.0, 0.0, 0.0],
        "angular_velocity_deg_s": [0.0, 0.0, 0.0],
        "geometry_ref": f"actor:{actor_id}",
        "geometry_complete": geometry_complete,
        "identity_complete": True,
        "semantic_hits": semantic_hits,
    }


def _scene(
    actors,
    *,
    digest_ok: bool = True,
    probe_valid: bool = True,
    provenance_status: str = "VALID",
    states=None,
    classifications=None,
    unknown_cells: int = 84,
):
    identity = {
        "schema": "vln.carla.live_scene_dynamic_identity.v1",
        "status": "PROVIDED",
        "evidence_present": True,
        "probe_valid": probe_valid,
        "probe_frame_before": 1786395,
        "probe_frame_after": 1786461,
        "probe_captured_at_utc": TS,
        "capture_frame_before": 1786461,
        "capture_frame_after": 1786461,
        "frame_provenance": {"status": provenance_status},
        "evidence_reference": {"evidence_digest": DIGEST_A},
        "actor_geometry": actors,
        "hit_evidence_summary": {
            "hit_actor_counts": {
                str(actor["actor_id"]): actor.get("semantic_hits", 0)
                for actor in actors
                if not actor.get("is_ego")
            }
        },
    }
    attribution = {
        "schema": "vln.carla.live_scene_dynamic_attribution.v1",
        "status": "PROVIDED",
        "evidence_present": True,
        "evidence_frame_before": 1786395,
        "evidence_frame_after": 1786461,
        "evidence_captured_at_utc": TS,
        "capture_frame_before": 1786461,
        "capture_frame_after": 1786461,
        "frame_provenance": {"status": provenance_status},
        "evidence_reference": {"evidence_digest": DIGEST_A},
        "aabb_overlap_confirmed_cell_count": 84,
        "semantic_hit_attributed_cell_count": 78,
        "identity_evidence_state_counts": states
        or {
            "SEMANTIC_HIT_ATTRIBUTED_TO_NON_EGO": 78,
            "UNATTRIBUTED_HIT": 6,
        },
        "dynamic_hit_attribution_classification_counts": classifications
        or {"NON_EGO_HIT_CONFIRMED": 78, "UNATTRIBUTED_HIT": 6},
        "remaining_unknown_cell_count": unknown_cells,
        "unknown_preserved": True,
        "cells": [],
    }
    attribution["evidence_digest"] = DIGEST_A
    digest = hashlib.sha256(canonical_json_bytes(attribution)).hexdigest()
    attribution["digest"] = digest if digest_ok else "0" * 64
    return {
        "dynamic_actor_identity": identity,
        "dynamic_actor_to_cell_attribution": attribution,
        "dynamic_attribution_evidence_digest": attribution["digest"],
    }


def _constraint(**kwargs):
    scene = _scene(
        [
            _actor("498", cx=0.0, cy=-10.0, is_ego=True),
            _actor("499", cx=2.0, cy=0.0, semantic_hits=41567),
        ],
        **kwargs,
    )
    constraint = build_dynamic_obstacle_constraint(scene)
    assert constraint is not None
    return constraint


def _maneuver(length: float = 4.0):
    primitive = line_primitive(Pose2D(0.0, 0.0, 0.0), length, gear="FORWARD")
    return RepositionManeuver(
        maneuver_id="m1",
        topology="LINE",
        start_pose=(0.0, 0.0, 0.0),
        goal_pose=(length, 0.0, 0.0),
        primitives=(primitive,),
        points=((0.0, 0.0), (length, 0.0)),
        directions=(DIRECTION_FORWARD,),
        gear_sequence=("FORWARD",),
    )


# --------------------------------------------------------------------------- #
# Constraint construction / provenance
# --------------------------------------------------------------------------- #


def test_constraint_parses_non_ego_geometry_and_preserves_unknown_states():
    constraint = _constraint()
    assert constraint.trusted is True
    assert constraint.actor_count == 1
    assert [actor.actor_id for actor in constraint.actors] == ["499"]
    assert constraint.actors[0].footprint_xy_m
    assert constraint.actors[0].semantic_hit_count == 41567
    metadata = constraint.base_metadata()
    assert metadata["attribution_state_counts"]["UNATTRIBUTED_HIT"] == 6
    assert metadata["unresolved_cell_count"] == 84
    assert constraint.evidence_digest
    assert metadata["evidence_digest"] == constraint.evidence_digest
    assert metadata["frame_provenance_status"] == "VALID"
    # Ego actor never becomes a dynamic obstacle.
    assert "498" not in [actor.actor_id for actor in constraint.actors]


def test_digest_mismatch_makes_constraint_unknown_fail_closed():
    constraint = _constraint(digest_ok=False)
    assert constraint.trusted is False
    report = constraint.check_poses(
        [(0.0, -5.0, 0.0)],
        FOOTPRINT,
        required_clearance_m=0.2,
        scope="staging_pose",
    )
    assert report["status"] == STATUS_UNKNOWN
    assert report["planner_consumed"] is True
    assert any(
        "evidence_not_verified" in reason for reason in report["reasons"]
    )


def test_probe_invalid_or_provenance_invalid_is_not_clear():
    for kwargs in (
        {"probe_valid": False},
        {"provenance_status": "INVALID"},
    ):
        constraint = _constraint(**kwargs)
        assert constraint.trusted is False
        report = constraint.check_poses(
            [(0.0, -5.0, 0.0)],
            FOOTPRINT,
            required_clearance_m=0.2,
        )
        assert report["status"] == STATUS_UNKNOWN


def test_incomplete_actor_geometry_is_unresolved_unknown():
    scene = _scene(
        [
            _actor("498", cx=0.0, cy=-10.0, is_ego=True),
            _actor(
                "499", cx=2.0, cy=0.0, geometry_complete=False
            ),
        ]
    )
    constraint = build_dynamic_obstacle_constraint(scene)
    assert constraint.trusted is True
    assert constraint.unresolved_actor_ids == ("499",)
    report = constraint.check_poses(
        [(0.0, -5.0, 0.0)], FOOTPRINT, required_clearance_m=0.2
    )
    assert report["status"] == STATUS_UNKNOWN
    assert "dynamic_obstacle_geometry_incomplete:499" in report["reasons"]


def test_no_dynamic_blocks_returns_none_for_backward_compatibility():
    assert (
        build_dynamic_obstacle_constraint(
            {"schema": "vln.carla.live_scene_geometry_input.v1"}
        )
        is None
    )


# --------------------------------------------------------------------------- #
# Geometry collision checks (pose, swept, entry route)
# --------------------------------------------------------------------------- #


def test_pose_inside_dynamic_actor_is_rejected_with_identifiers():
    constraint = _constraint()
    report = constraint.check_poses(
        [(2.0, 0.0, 0.0)],
        FOOTPRINT,
        required_clearance_m=0.2,
        scope="staging_pose",
        candidate_id="pose:1",
    )
    assert report["status"] == STATUS_CONFLICT
    assert report["consumed"] is True
    assert report["planner_consumed"] is True
    assert report["conflicting_actor_ids"] == ["499"]
    assert "actor:499" in report["evidence_ids"]
    assert (
        "probe_evidence:" + constraint.evidence_digest
        in report["evidence_ids"]
    )
    assert any(
        reason.startswith("dynamic_obstacle_clearance:actor:499:")
        for reason in report["reasons"]
    )
    assert report["min_clearance_m"] == 0.0
    usage = constraint.consumption_summary()
    assert usage["planner_consumed"] is True
    assert usage["consumption_status"] == DYNAMIC_EVIDENCE_CONSUMED
    assert usage["usage"]["candidate_ids"] == ["pose:1"]
    assert usage["usage"]["conflicting_actor_ids"] == ["499"]


def test_far_pose_is_clear_and_still_marks_consumption():
    constraint = _constraint()
    report = constraint.check_poses(
        [(0.0, -8.0, 0.0)],
        FOOTPRINT,
        required_clearance_m=0.2,
    )
    assert report["status"] == STATUS_CLEAR
    assert report["conflicting_actor_ids"] == []
    assert report["min_clearance_m"] >= 0.2
    summary = constraint.consumption_summary()
    assert summary["planner_consumed"] is True
    assert summary["consumption_status"] == DYNAMIC_EVIDENCE_CONSUMED


def test_swept_hull_between_clear_endpoints_rejects_dynamic_actor():
    # Endpoints are clear of the narrow actor footprint; the convex swept hull
    # between them crosses it.
    scene = _scene(
        [
            _actor(
                "499",
                cx=5.0,
                cy=0.42,
                hx=0.2,
                hy=0.05,
                semantic_hits=10,
            )
        ]
    )
    constraint = build_dynamic_obstacle_constraint(scene)
    report = constraint.check_poses(
        [(4.0, 0.0, 0.0), (6.0, 0.0, 0.0)],
        FOOTPRINT,
        required_clearance_m=0.2,
        scope="restaging_maneuver",
    )
    assert report["status"] == STATUS_CONFLICT
    assert report["swept_pair_count"] == 1
    assert report["worst"]["kind"] == "swept_hull"
    assert report["conflicting_actor_ids"] == ["499"]


def test_entry_route_check_detects_crossing_and_records_evidence():
    constraint = _constraint()
    route = SimpleNamespace(points=((0.0, 0.0), (4.0, 0.0)))
    report = constraint.check_route(
        route,
        FOOTPRINT,
        required_clearance_m=0.2,
        candidate_id="ENTRY_1",
    )
    assert report["scope"] == "entry_route"
    assert report["status"] == STATUS_CONFLICT
    assert report["conflicting_actor_ids"] == ["499"]
    summary = constraint.consumption_summary()
    assert summary["usage"]["scope_counts"]["entry_route"] == 1
    assert summary["usage"]["candidate_ids"] == ["ENTRY_1"]


def test_polygon_clearance_handles_containment_and_overlap():
    outer = ((0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0))
    inner = ((1.0, 1.0), (2.0, 1.0), (2.0, 2.0), (1.0, 2.0))
    assert polygon_polygon_clearance(outer, inner) == 0.0
    near = ((6.0, 0.0), (8.0, 0.0), (8.0, 2.0), (6.0, 2.0))
    assert polygon_polygon_clearance(outer, near) == pytest.approx(2.0)


# --------------------------------------------------------------------------- #
# Integration into existing candidate evaluators
# --------------------------------------------------------------------------- #


def test_evaluate_maneuver_clearance_rejects_dynamic_collision_candidate():
    constraint = _constraint()
    maneuver = _maneuver()
    bay = ((-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0))
    baseline = evaluate_maneuver_clearance(
        maneuver,
        footprint=FOOTPRINT,
        obstacle_points=((0.0, -8.0),),
        bay_polygon=bay,
        required_obstacle_clearance_m=0.2,
        required_boundary_clearance_m=0.1,
    )
    assert baseline["status"] == "CLEAR"
    result = evaluate_maneuver_clearance(
        maneuver,
        footprint=FOOTPRINT,
        obstacle_points=((0.0, -8.0),),
        bay_polygon=bay,
        required_obstacle_clearance_m=0.2,
        required_boundary_clearance_m=0.1,
        dynamic_obstacle_constraint=constraint,
    )
    assert result["status"] == "BLOCKED"
    assert result["dynamic_obstacle_check"]["status"] == STATUS_CONFLICT
    assert result["dynamic_obstacle_check"]["conflicting_actor_ids"] == ["499"]
    assert any(
        reason.startswith("dynamic_obstacle_clearance:actor:499:")
        for reason in result["reasons"]
    )


def test_evaluate_reposition_candidate_rejects_dynamic_collision():
    constraint = _constraint()
    maneuver = _maneuver()
    bay = ((-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0))
    kwargs = dict(
        profile=None,
        profile_use=None,
        forward_support_envelope_deg=45.0,
        forward_support_status="MEASURED_AND_SUPPORTED",
        forward_evidence_valid=True,
        forward_evidence_provenance={},
        footprint=FOOTPRINT,
        obstacle_points=((0.0, -8.0),),
        bay_polygon=bay,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        boundary_clearance_m=0.1,
        total_budget_m=15.0,
        alignment_budget_m=6.0,
        require_preview=False,
        obstacle_geometry_source="test",
    )
    baseline = evaluate_reposition_candidate(maneuver, **kwargs)
    assert baseline["feasible"] is True
    blocked = evaluate_reposition_candidate(
        maneuver, dynamic_obstacle_constraint=constraint, **kwargs
    )
    assert blocked["feasible"] is False
    assert blocked["status"] != "FEASIBLE"
    assert blocked["dynamic_obstacle_check"]["status"] == STATUS_CONFLICT
    assert any(
        reason.startswith("dynamic_obstacle_clearance:actor:499:")
        for reason in blocked["reasons"]
    )


def test_forward_staging_pose_screen_rejects_dynamic_overlap_and_consumes():
    # A huge non-ego footprint covers the whole staging pose domain, so the
    # cheap pose screen rejects before any selector call.
    wide = _scene(
        [_actor("499", cx=-4.0, cy=-17.0, hx=40.0, hy=40.0, semantic_hits=100)]
    )
    constraint = build_dynamic_obstacle_constraint(wide)
    validity = SimpleNamespace(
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
    evidence = SimpleNamespace(
        source_id="wp2b-fixture",
        captured_at="2026-12-19T10:00:00+00:00",
        support_envelope_deg=45.0,
    )
    route = SimpleNamespace(
        route_hash="test-route",
        points=((-4.0, -17.0), (-5.0, -17.0)),
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="w8",
        target_pose=(-10.0, -20.0),
        target_heading_rad=-math.pi / 2.0,
        length_m=1.0,
        obstacle_points=(),
    )
    result = discover_forward_staging_pose(
        task_id="wp2b-test",
        current_pose=(-4.0, -12.0, -math.pi / 2.0),
        production_route=route,
        entry_xy=(-10.0, -17.0),
        target_pose=(-10.0, -20.0),
        target_heading_rad=-math.pi / 2.0,
        bay_polygon=((-20.0, -25.0), (0.0, -25.0), (0.0, -5.0), (-20.0, -5.0)),
        footprint=Footprint(2.503, 0.94, 0.3),
        obstacle_points=((100.0, 100.0),),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        closed_loop_evidence=evidence,
        evidence_validity=validity,
        entry_route_selector=lambda **kwargs: (route, {}),
        max_poses=2,
        max_candidates=2,
        max_selector_invocations=1,
        dynamic_obstacle_constraint=constraint,
    )
    summary = result["dynamic_obstacle_constraint"]
    assert summary["planner_consumed"] is True
    assert summary["consumption_status"] == DYNAMIC_EVIDENCE_CONSUMED
    assert summary["usage"]["scope_counts"]["staging_pose"] >= 1
    assert result["selector_invocations"] == 0
    dispositions = {row["disposition"] for row in result["pose_dispositions"]}
    assert "GEOMETRICALLY_INFEASIBLE" in dispositions
    assert any(
        any(
            reason.startswith("dynamic_obstacle_clearance:actor:499:")
            for reason in row.get("reasons") or ()
        )
        for row in result["pose_dispositions"]
    )


def test_wp2_result_reports_dynamic_evidence_consumed_when_planner_evaluates():
    from dataclasses import replace
    from datetime import datetime, timezone
    from vln.carla.entry_reachability import SteeringEvidenceExpectation

    now = datetime.now(timezone.utc)
    fresh_evidence = replace(
        PRODUCTION_CLOSED_LOOP_EVIDENCE,
        captured_at=now.isoformat(),
    )
    wide = _scene(
        [_actor("499", cx=-4.0, cy=-17.0, hx=40.0, hy=40.0, semantic_hits=100)]
    )
    target = bay03_alignment_target(task_id="wp2b-test")
    scene_input = {
        "schema": "vln.carla.live_scene_geometry_input.v1",
        "adapter_status": "READY_FOR_WP2_R2_LIVE_PLANNING",
        "source_kind": "LIVE_CARLA_SCENE",
        "live_scene_input": True,
        "carla": {
            "map": "Carla/Maps/UndergroundCarPark",
            "endpoint": "127.0.0.1:2000",
        },
        "obstacle_points": [[100.0, 100.0], [101.0, 100.0]],
        "obstacle_point_count": 2,
        "obstacle_point_provenance": {
            "status": "PROVIDED",
            "source": "test",
            "grid_sha256": "b" * 64,
            "unknown_cells_preserved": True,
        },
        "live_ego_pose": {
            "status": "AVAILABLE_LIVE_EGO_SNAPSHOT",
            "pose_source": "LIVE_RUNTIME_SCENE_STATE_EGO",
            "x": -4.2,
            "y": -11.7,
            "z": 5.78,
            "yaw_rad": -math.pi / 2.0,
            "yaw_deg": -90.0,
            "actor_id": 498,
            "frame_id": 10,
            "captured_at_utc": now.isoformat(),
            "source": "test",
            "unknown_fields": [],
        },
        "target_bay": target.to_metadata(),
        "occupancy": {
            "status": "UNKNOWN",
            "unknown_cell_count": 84,
            "grid_sha256": "b" * 64,
            "unknown_preserved": True,
            "unknown_not_promoted_to_clear": True,
        },
        "boundary": {
            "status": "BOUNDARY_UNVERIFIED",
            "verified": False,
            "unknown_preserved": True,
        },
        "observation": {
            "scene_id": "test-scene",
            "captured_at_utc": now.isoformat(),
            "frame_before": 10,
            "frame_after": 10,
            "scene_revision": "rev-1",
        },
        "unknown_fields": [],
        **wide,
    }
    result = wli.run_live_wp2_r2_staging_planning(
        task_id="wp2b-test",
        scene_input=scene_input,
        target=target,
        now_utc=now,
        forward_evidence=fresh_evidence,
        evidence_expectation=SteeringEvidenceExpectation(
            vehicle_id="vehicle.dodge.charger",
            map_name="Carla/Maps/UndergroundCarPark",
        ),
        max_poses=2,
        max_candidates=2,
        max_selector_invocations=1,
        allow_offline_evidence=False,
    )
    receipt = result["dynamic_attribution_evidence"]
    assert receipt["received"] is True
    assert receipt["digest_verified"] is True
    assert receipt["planner_consumed"] is True
    assert receipt["consumption_status"] == DYNAMIC_EVIDENCE_CONSUMED
    assert receipt["consumption_evidence"]["usage"]["check_count"] >= 1
    assert receipt["consumption_evidence"]["usage"]["checked_actor_ids"] == [
        "499"
    ]
    assert result["input_lineage"]["dynamic_actor_attribution"][
        "planner_consumed"
    ] is True
    assert result["live_scene_input"]["dynamic_attribution_consumption_status"] == (
        DYNAMIC_EVIDENCE_CONSUMED
    )


def test_wp2_result_without_dynamic_blocks_keeps_planner_not_consumed():
    scene_input = {
        "schema": "vln.carla.live_scene_geometry_input.v1",
        "obstacle_points": [],
        "live_ego_pose": {"status": "UNKNOWN_MISSING_LIVE_EGO"},
    }
    receipt = wli._scene_dynamic_attribution_evidence(scene_input)
    assert receipt["planner_consumed"] is False
    assert receipt["consumption_status"] == (
        EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED
    )
