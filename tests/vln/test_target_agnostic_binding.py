"""CAP-12-03-05-03A: target-agnostic Binding / Verification (Gate A).

These tests cover the production target registry, the target identity that is
threaded through Binding / Recovery, the fail-closed final-binding assertion,
and the declared bay11 staging endpoint validation.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

from vln.carla.parking_geometry import point_in_polygon  # noqa: E402
from vln.carla.parking_scenarios import ParkingScenario  # noqa: E402
from vln.carla.parking_verdict import (  # noqa: E402
    BAY03_POLYGON,
    BAY11_POLYGON,
    PARKING_FOOTPRINT,
)
from vln.carla.target_staging import (  # noqa: E402
    StagingEndpointError,
    plan_staging_endpoint,
)
from vln.carla.underground_carpark_parking import (  # noqa: E402
    underground_carpark_parking_graph,
)
from vln.nav.binding_recovery import (  # noqa: E402
    EVIDENCE_SOURCE_RECOVERY,
    TargetIdentityObservation,
    TargetOccupancyEvidence,
    assess_target_occupancy,
    build_recovery_binding,
)
from vln.nav.parking_request import ParkingInstruction  # noqa: E402
from vln.nav.target_binding import (  # noqa: E402
    CandidateObservation,
    assert_binding_matches_target,
)


def _scenario(**overrides):
    payload = {
        "scenario_id": "test_target",
        "start_node": "w6",
        "start_previous_node": "w5",
        "start_yaw_deg": -90.0,
        "spawn": {"x": -5.1, "y": -9.9, "z": 6.7, "yaw_deg": -90.0},
        "target_bay": "bay11",
        "target_slot_node": "bay11_slot",
        "parked_obstacle_bay": "bay03",
        "instruction": "请将车辆停入左侧靠近出口的空闲车位",
        "expected_navigable_approach": ["w6", "w7", "bay11_turn", "bay11_slot"],
        "success_conditions": ["SAFE_STOP", "leftover_vln_actors=0"],
    }
    payload.update(overrides)
    return ParkingScenario.from_dict(payload)


def _evidence(index, bay_id, slot_node_id, frame_id, x, yaw):
    return TargetOccupancyEvidence(
        observation_id=f"obs{index}",
        frame_id=frame_id,
        timestamp="2026-11-12T00:00:00+00:00",
        parking_bay_id=bay_id,
        slot_node_id=slot_node_id,
        label="A",
        viewpoint=f"v{index}",
        camera_pose={"x": x, "y": -12.0, "z": 8.0, "yaw": yaw, "pitch": -22.0},
        image_ref=f"{index}.png",
        image_sha256=f"{index:064d}",
        visibility="VISIBLE",
        occupancy="vacant",
        supporting_text="A: 空闲",
        model_text="A: 空闲",
        quality_score=0.99,
        evidence_source=EVIDENCE_SOURCE_RECOVERY,
        evidence_id=f"e{index}",
        observed_at="2026-11-12T00:00:00+00:00",
        identity_status="CONFIRMED",
        image_quality_status="PASS",
        target_visibility="VISIBLE",
        occupancy_observability="OBSERVABLE",
        acceptance_status="ACCEPTED",
        occlusion_metrics={
            "verified": True,
            "critical_occluded_ratio": 0.02,
            "boundary_occluded_ratio": 0.05,
        },
    )


def _identity(index, bay_id, slot_node_id, frame_id):
    return TargetIdentityObservation(
        parking_bay_id=bay_id,
        slot_node_id=slot_node_id,
        label="A",
        frame_id=frame_id,
        image_sha256=f"{index:064d}",
        viewpoint=f"v{index}",
        identity_status="CONFIRMED",
        all_corners_in_frame=True,
        side="LEFT",
        bearing_deg=-50.0,
        distance_m=5.7,
    )


def _normal_record(bay_id, slot_node_id):
    return {
        "projected": [
            {
                "bay_id": bay_id,
                "slot_node_id": slot_node_id,
                "label": "A",
                "all_in_frame": True,
                "side": "LEFT",
                "bearing_deg": -50.0,
                "distance_m": 5.7,
            }
        ],
        "binding": {
            "candidates": [
                {
                    "bay_id": bay_id,
                    "label": "A",
                    "occupancy": "vacant",
                    "visible": True,
                    "side": "LEFT",
                    "bearing_deg": -50.0,
                    "distance_m": 5.7,
                    "image_bbox": [1.0, 2.0, 3.0, 4.0],
                }
            ]
        },
        "camera": {
            "image_frame": 95140000,
            "world_transform": {
                "x": -4.2,
                "y": -11.7,
                "z": 8.6,
                "yaw": -140.0,
                "pitch": -22.0,
                "roll": 0.0,
            },
            "raw_png": "raw.png",
            "raw_png_sha256": "a" * 64,
        },
        "candidate_quality": {
            bay_id: {
                "quality_status": "PASS",
                "quality_reasons": [],
                "quality_score": 0.99,
                "score": 0.99,
                "target_quality": {"metrics": {}},
                "full_quality": {"metrics": {}},
                "occlusion": {
                    "verified": True,
                    "critical_occluded_ratio": 0.02,
                    "boundary_occluded_ratio": 0.05,
                    "surface_occluded_ratio": 0.02,
                    "upper_occluded_ratio": 0.0,
                    "method": "geometric_line_of_sight_v1",
                },
                "occlusion_verified": True,
                "critical_occluded_ratio": 0.02,
                "boundary_occluded_ratio": 0.05,
                "surface_occluded_ratio": 0.02,
                "upper_occluded_ratio": 0.0,
                "intrusion_3d_ratio": 0.0,
                "visual_overlap_2d_ratio": 0.0,
                "occluder_unknown": False,
                "occlusion_method": "geometric_line_of_sight_v1",
            }
        },
        "overlay_png": "overlay.png",
        "overlay_png_sha256": "b" * 64,
        "timestamp": "2026-11-12T00:00:00+00:00",
        "model_text": "A: 空闲",
        "parse": {
            "ok": True,
            "occupancies": {"A": "vacant"},
            "selected": "A",
        },
    }


# 1
def test_bay03_scenario_still_loads():
    scenario = _scenario(
        target_bay="bay03",
        target_slot_node="park_slot",
        parked_obstacle_bay="bay11",
        expected_navigable_approach=["w6", "w7", "park_entry", "park_slot"],
    )
    assert (scenario.target_bay, scenario.target_slot_node) == (
        "bay03",
        "park_slot",
    )


# 2
def test_bay11_scenario_loads():
    scenario = _scenario()
    assert (scenario.target_bay, scenario.target_slot_node) == (
        "bay11",
        "bay11_slot",
    )


# 3
def test_bay11_target_with_bay03_obstacle_loads():
    scenario = _scenario(target_bay="bay11", parked_obstacle_bay="bay03")
    assert scenario.parked_obstacle_bay == "bay03"


# 4
def test_unregistered_target_or_slot_is_rejected():
    with pytest.raises(ValueError):
        _scenario(target_bay="bay07", target_slot_node="bay07_slot")
    with pytest.raises(ValueError):
        _scenario(target_bay="bay03", target_slot_node="bay11_slot")


# 5
def test_obstacle_equal_to_target_is_rejected():
    with pytest.raises(ValueError):
        _scenario(target_bay="bay11", parked_obstacle_bay="bay11")
    with pytest.raises(ValueError):
        _scenario(target_bay="bay11", parked_obstacle_bay="bay07")


# 6
def test_normal_binding_evidence_follows_the_declared_target():
    binder = pytest.importorskip("carla_vln_bind_target")
    record = _normal_record("bay11", "bay11_slot")
    built = binder.build_normal_binding_evidence(
        record,
        attempt_index=1,
        view="v",
        target_bay_id="bay11",
        target_slot_node_id="bay11_slot",
    )
    assert built is not None
    evidence, identity = built
    assert evidence.parking_bay_id == "bay11"
    assert evidence.slot_node_id == "bay11_slot"
    assert identity.parking_bay_id == "bay11"
    # The same frame cannot be relabelled as the other bay.
    assert (
        binder.build_normal_binding_evidence(
            record,
            attempt_index=1,
            view="v",
            target_bay_id="bay03",
            target_slot_node_id="park_slot",
        )
        is None
    )


# 7
def test_recovery_uses_the_scenario_target_and_never_bay03_constants():
    source = (
        REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py"
    ).read_text(encoding="utf-8")
    assert "RECOVERY_TARGET_BAY" not in source
    assert "RECOVERY_TARGET_SLOT" not in source
    assert "bay03_candidate" not in source
    assert "target_bay_id=scenario.target_bay" in source
    assert "target_slot_node_id=scenario.target_slot_node" in source


# 8
def test_bay03_evidence_cannot_make_bay11_vacant():
    foreign = _evidence(1, "bay03", "park_slot", 100, -3.0, -50.0)
    assessment = assess_target_occupancy(
        [foreign],
        target_bay_id="bay11",
        target_slot_node_id="bay11_slot",
        identity_observations=[_identity(1, "bay03", "park_slot", 100)],
        current_frame=100,
        min_views=2,
    )
    assert assessment.sufficient is False
    assert assessment.occupancy != "VACANT"
    assert assessment.decision_code == "NO_TARGET_EVIDENCE"
    assert any(item["reason"] == "WRONG_BAY" for item in assessment.ignored)


def test_bay11_two_independent_views_are_still_required_and_sufficient():
    first = _evidence(1, "bay11", "bay11_slot", 100, -3.0, -50.0)
    second = _evidence(2, "bay11", "bay11_slot", 101, -4.0, -50.0)
    foreign = _evidence(3, "bay03", "park_slot", 102, -3.0, -50.0)
    assessment = assess_target_occupancy(
        [first, second, foreign],
        target_bay_id="bay11",
        target_slot_node_id="bay11_slot",
        identity_observations=[
            _identity(1, "bay11", "bay11_slot", 100),
            _identity(2, "bay11", "bay11_slot", 101),
            _identity(3, "bay03", "park_slot", 102),
        ],
        current_frame=102,
        min_views=2,
    )
    assert assessment.occupancy == "VACANT"
    assert assessment.sufficient is True
    assert assessment.accepted_count == 2


def test_recovery_binding_refuses_a_foreign_candidate():
    first = _evidence(1, "bay11", "bay11_slot", 100, -3.0, -50.0)
    second = _evidence(2, "bay11", "bay11_slot", 101, -4.0, -50.0)
    assessment = assess_target_occupancy(
        [first, second],
        target_bay_id="bay11",
        target_slot_node_id="bay11_slot",
        identity_observations=[
            _identity(1, "bay11", "bay11_slot", 100),
            _identity(2, "bay11", "bay11_slot", 101),
        ],
        current_frame=101,
        min_views=2,
    )
    foreign_candidate = CandidateObservation(
        label="A",
        bay_id="bay03",
        slot_node_id="park_slot",
        occupancy="vacant",
        visible=True,
        side="LEFT",
        bearing_deg=-50.0,
        distance_m=5.7,
    )
    request = ParkingInstruction(
        raw="请将车辆停入左侧靠近出口的空闲车位",
        target_kind="车位",
        occupancy="vacant",
        side="LEFT",
        landmark="near_exit",
    )
    with pytest.raises(ValueError):
        build_recovery_binding(
            request,
            target_bay_id="bay11",
            target_slot_node_id="bay11_slot",
            assessment=assessment,
            candidate=foreign_candidate,
        )


# 9
def test_final_binding_mismatch_fails_closed():
    class _Binding:
        bay_id = "bay03"
        slot_node_id = "park_slot"

    with pytest.raises(RuntimeError):
        assert_binding_matches_target(
            _Binding(),
            target_bay_id="bay11",
            target_slot_node_id="bay11_slot",
        )

    _Binding.bay_id = "bay11"
    _Binding.slot_node_id = "bay11_slot"
    assert_binding_matches_target(
        _Binding(),
        target_bay_id="bay11",
        target_slot_node_id="bay11_slot",
    )


def _bay11_route():
    graph = underground_carpark_parking_graph()
    path, status = graph.astar("w6", "bay11_turn")
    assert status is None and path is not None
    return graph.points(path)


# 10
def test_bay11_staging_selects_a_lateral_offset_candidate():
    endpoint = plan_staging_endpoint(
        slot_node_id="bay11_slot",
        route_points=_bay11_route(),
        start_pose=(-5.1, -9.9, math.radians(-90.0)),
    )
    assert endpoint is not None
    selection = endpoint.to_metadata()["selection"]
    assert selection["selected"] is not None
    assert selection["feasible_count"] >= 1
    feasible = [item for item in selection["evaluations"] if item["feasible"]]
    assert len(feasible) == selection["feasible_count"]
    selected = selection["selected"]
    assert selected["feasible"] is True
    assert selected["candidate_id"] == endpoint.candidate_id
    assert selected["x"] == pytest.approx(endpoint.x)
    assert selected["y"] == pytest.approx(endpoint.y)

    # The selected pose must come from the lateral-offset search, not from
    # the single aisle-centreline pose that CAP-12-03-05-03A rejected.
    assert -1.25 <= selected["lateral_offset_m"] <= -0.75
    assert selected["lateral_offset_m"] == pytest.approx(endpoint.lateral_m)

    geometry = selected["geometry"]
    terminal = selected["terminal_plan"]
    assert geometry["bay11_overlap"] is False
    assert geometry["bay03_overlap"] is False
    assert geometry["bay11_polygon_clearance_m"] > 0.0
    assert geometry["bay03_polygon_clearance_m"] > 0.0
    corners = PARKING_FOOTPRINT.corners(
        endpoint.x, endpoint.y, endpoint.yaw_rad
    )
    assert not any(
        point_in_polygon(px, py, BAY11_POLYGON) for px, py in corners
    )
    assert not any(
        point_in_polygon(px, py, BAY03_POLYGON) for px, py in corners
    )

    # The production terminal planner accepted the candidate; all hard
    # constraints keep their production values.
    assert terminal["evaluated"] is True
    assert terminal["ok"] is True
    assert terminal["error"] is None
    assert terminal["max_required_steer_deg"] <= 45.0
    assert terminal["min_curvature_radius_m"] >= 3.3
    assert terminal["join_lateral_m"] <= 0.5
    assert geometry["approach_node_distance_m"] <= 5.0
    assert terminal["route_deviation_m"] <= 1.0
    # This unit fixture has no measured obstacle cloud, so clearance is not
    # measured rather than assumed clear.
    if geometry["footprint_obstacle_clearance_m"] is not None:
        assert geometry["footprint_obstacle_clearance_m"] >= 0.2
    if terminal["terminal_path_clearance_m"] is not None:
        assert terminal["terminal_path_clearance_m"] >= 0.2


# 11
def test_bay11_staging_refuses_when_no_candidate_is_feasible():
    with pytest.raises(StagingEndpointError) as excinfo:
        plan_staging_endpoint(
            slot_node_id="bay11_slot",
            route_points=_bay11_route(),
            start_pose=(0.0, -4.0, math.radians(-90.0)),
        )
    evidence = excinfo.value.evidence
    assert evidence["selected"] is None
    assert evidence["feasible_count"] == 0
    assert evidence["candidate_count"] == len(evidence["evaluations"])
    assert evidence["area_radius_limit_m"] == pytest.approx(5.0)
    constraints = evidence["constraints"]
    assert constraints["max_steer_deg"] == pytest.approx(45.0)
    assert constraints["min_curvature_radius_m"] == pytest.approx(3.3)
    assert constraints["max_join_lateral_m"] == pytest.approx(0.5)
    assert constraints["max_route_deviation_m"] == pytest.approx(1.0)
    assert constraints["min_obstacle_clearance_m"] == pytest.approx(0.2)
    assert all(item["rejection_reasons"] for item in evidence["evaluations"])

    planned = [
        item
        for item in evidence["evaluations"]
        if item["terminal_plan"]["evaluated"]
    ]
    assert planned
    assert all(item["terminal_plan"]["ok"] is False for item in planned)
    assert all(
        any(
            reason.startswith("terminal_plan:")
            for reason in item["rejection_reasons"]
        )
        for item in planned
    )
    # The candidate that was feasible from the real spawn is now rejected by
    # the production planner; the refusal does not relax the area radius.
    previously_feasible = next(
        item
        for item in evidence["evaluations"]
        if item["candidate_id"] == "bay11_staging_s0.02_dx-1.00"
    )
    assert previously_feasible["terminal_plan"]["evaluated"] is True
    assert previously_feasible["terminal_plan"]["ok"] is False
    assert any(
        "TERMINAL_START_INFEASIBLE" in reason
        for reason in previously_feasible["rejection_reasons"]
    )
    assert all(
        item["geometry"]["approach_node_distance_m"] <= 5.0
        for item in planned
    )


def test_bay11_staging_obstacle_clearance_is_a_hard_gate():
    # A measured obstacle band across the aisle sits inside every candidate
    # footprint; the full-pose check must reject all candidates.
    obstacle_wall = tuple(
        (-7.0 + 0.25 * index, -11.5) for index in range(17)
    )
    with pytest.raises(StagingEndpointError) as excinfo:
        plan_staging_endpoint(
            slot_node_id="bay11_slot",
            route_points=_bay11_route(),
            start_pose=(-5.1, -9.9, math.radians(-90.0)),
            obstacle_points=obstacle_wall,
        )
    evidence = excinfo.value.evidence
    assert evidence["feasible_count"] == 0
    assert all(
        item["geometry"]["footprint_obstacle_clearance_m"] is not None
        and item["geometry"]["footprint_obstacle_clearance_m"] < 0.2
        for item in evidence["evaluations"]
    )
    assert all(
        any(
            reason.startswith("footprint_obstacle_clearance_below_limit:")
            for reason in item["rejection_reasons"]
        )
        for item in evidence["evaluations"]
    )


# 12
def test_bay03_staging_stays_on_the_existing_envelope_planner():
    assert plan_staging_endpoint(slot_node_id="park_slot") is None
