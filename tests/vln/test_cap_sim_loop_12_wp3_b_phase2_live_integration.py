"""CAP-SIM-LOOP-12-WP3-B Phase 2 live integration tests.

Offline only: no CARLA connection, no Kernel session and no vehicle motion.
The live scene objects are explicit synthetic fixtures; the Taichu service is
not contacted here.
"""

from __future__ import annotations

import base64
import json
import math
from dataclasses import replace
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

import pytest

from vln.carla import forward_staging_discovery as fsd
from vln.carla import live_planning as lp
from vln.carla import wp2_live_integration as wli
from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.auto_task_understanding import (
    build_task_understanding_prompt,
    taichu_vision_callable,
    taichu_vision_generator,
    understand_parking_task,
)
from vln.carla.entry_maneuvers import ProductionEntryQualification
from vln.carla.entry_reachability import (
    PRODUCTION_CLOSED_LOOP_EVIDENCE,
    SteeringEvidenceExpectation,
)
from vln.carla.loop12_offline_replay import _load_obstacle_probe
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.runtime_occupancy import ObservationView, RuntimeOccupancySnapshot
from vln.carla.runtime_scene_state import (
    ASSOCIATION_ASSOCIATED,
    ASSOCIATION_EGO_UNAVAILABLE,
    ConstraintSetReference,
    EgoAssociation,
    IdentityAssociation,
    OccupancyReference,
    RuntimeFloorEvidence,
    RuntimeSceneState,
    RuntimeSnapshotReference,
    TemporalAssociation,
)
from vln.carla.scene_constraints import SceneConstraintSet
from vln.carla.scene_geometry import FloorLevelCandidate
from vln.carla.scene_snapshot import COORDINATE_FRAME, UNITS
from vln.carla.wp3a_geometry_adapter import WP3A_GEOMETRY_ADAPTER_SCHEMA
from vln.skills.production_stages import build_production_registry
from vln.vlm import server_client
from vln.vlm.image_path_client import ServerImageModelClient  # noqa: F401
from vln.vlm.server_client import ZDTaichuServerBackend

REPO_ROOT = Path(__file__).resolve().parents[2]
LOOP11_DIR = REPO_ROOT / "docs" / "evidence" / "cap-sim-loop-11-wp1-05"
TS = "2026-12-19T05:00:00+00:00"
NOW = datetime(2026, 12, 19, 5, 0, 0, tzinfo=timezone.utc)
MAP = "Carla/Maps/UndergroundCarPark"
ENDPOINT = "127.0.0.1:2000"
STATIC_SNAPSHOT = "snap-static-00"
RUNTIME_SNAPSHOT = "snap-runtime-01"
RUNTIME_SCENE_ID = f"{MAP}:{RUNTIME_SNAPSHOT}"
MODEL_ID = "scene-geometry-snap-static-00"
_PNG_BYTES = base64.b64decode(
    "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mP8z8DwHwAFAAH/q842iQAAAABJRU5ErkJggg=="
)


def _runtime_state(*, ego_available: bool = True) -> RuntimeSceneState:
    ego = EgoAssociation(
        available=ego_available,
        actor_id=7 if ego_available else None,
        frame=10,
        location_xyz_m=(-4.2, -11.7, 5.78) if ego_available else None,
        yaw_deg=-90.0 if ego_available else None,
        captured_at_utc=TS,
        source="test:live-ego",
    )
    identity = IdentityAssociation(
        status=ASSOCIATION_ASSOCIATED,
        coordinate_frame_match=True,
        map_name_match=True,
        endpoint_match=True,
        runtime_scene_id_match=True,
        static_snapshot_id=STATIC_SNAPSHOT,
        runtime_snapshot_id=RUNTIME_SNAPSHOT,
        snapshot_relationship="DISTINCT_RUNTIME_SNAPSHOT",
        static_coordinate_frame=COORDINATE_FRAME,
        runtime_coordinate_frame=COORDINATE_FRAME,
        static_map_name=MAP,
        runtime_map_name=MAP,
        reasons=(),
    )
    temporal = TemporalAssociation(
        status=(
            ASSOCIATION_ASSOCIATED
            if ego_available
            else ASSOCIATION_EGO_UNAVAILABLE
        ),
        ego_frame=10,
        occupancy_frame_before=10,
        occupancy_frame_after=10,
        frames_advanced=0,
        occupancy_captured_at_utc=TS,
        observation_timestamps=(TS,),
        reasons=(),
    )
    return RuntimeSceneState(
        schema_version="1",
        runtime_scene_id=RUNTIME_SCENE_ID,
        constraints=ConstraintSetReference(
            scene_id=f"{MAP}:{STATIC_SNAPSHOT}",
            snapshot_id=STATIC_SNAPSHOT,
            model_id=MODEL_ID,
            timestamp_utc=TS,
            coordinate_frame=COORDINATE_FRAME,
        ),
        runtime_snapshot=RuntimeSnapshotReference(
            snapshot_id=RUNTIME_SNAPSHOT,
            timestamp_utc=TS,
            coordinate_frame=COORDINATE_FRAME,
            map_name=MAP,
            frame_start=10,
            frame_end=10,
            collection_overall="PARTIAL",
            ego_available=ego_available,
        ),
        occupancy=OccupancyReference(
            scene_id=RUNTIME_SCENE_ID,
            run_id="run-01",
            captured_at_utc=TS,
            coverage_bounds_m=(-1.0, 4.0, -1.0, 4.0),
            status_counts={},
            observation_ids=("obs-01",),
            declared_view_coverage_bounds_m=((-1.0, 4.0, -1.0, 4.0),),
            merge_notes=(),
        ),
        ego=ego,
        identity_association=identity,
        temporal_association=temporal,
        runtime_floor_evidence=RuntimeFloorEvidence(
            status="UNKNOWN",
            level_id=None,
            z_m=None,
            source="test:no-floor-evidence",
            independent_of_candidate_geometry=False,
        ),
        candidate_associations=(),
        association_status=(
            ASSOCIATION_ASSOCIATED
            if ego_available
            else ASSOCIATION_EGO_UNAVAILABLE
        ),
        is_valid_runtime_state=ego_available,
        provenance={"read_only": True},
        limitations=(),
    )


def _capture() -> lp.LiveOccupancyCapture:
    statuses = [STATUS_CLEAR] * 16
    statuses[3 * 4 + 3] = STATUS_KNOWN
    statuses[0] = STATUS_UNKNOWN
    grid = CellGrid(
        origin_x=0.0,
        origin_y=0.0,
        step_m=1.0,
        nx=4,
        ny=4,
        statuses=tuple(statuses),
    )
    view = ObservationView(
        observation_id="obs-01",
        source="test:live-occupancy",
        timestamp_utc=TS,
        coverage_bounds_m=grid.coverage_bounds,
        cell_count=16,
    )
    occupancy = RuntimeOccupancySnapshot(
        scene_id=RUNTIME_SCENE_ID,
        cells=grid,
        views=(view,),
        captured_at_utc=TS,
        source_run_id="run-01",
    )
    return lp.LiveOccupancyCapture(
        occupancy=occupancy,
        grid=grid,
        frame_before=10,
        frame_after=10,
        captured_at_utc=TS,
        ego_excluded_cell_count=0,
        original_status_counts={},
        spec_metadata={"source": "test"},
    )


def _scene_input(*, occupancy_status: str = "UNKNOWN") -> dict:
    target = bay03_alignment_target(task_id="wp2-live-test")
    return {
        "schema": lp.LIVE_SCENE_GEOMETRY_SCHEMA,
        "adapter_status": "READY_FOR_WP2_R2_LIVE_PLANNING",
        "source_kind": "LIVE_CARLA_SCENE",
        "live_scene_input": True,
        "carla": {"map": MAP, "endpoint": ENDPOINT},
        "obstacle_points": [[100.0, 100.0], [101.0, 100.0]],
        "obstacle_point_count": 2,
        "obstacle_point_provenance": {
            "status": "PROVIDED",
            "source": "live_runtime_occupancy_grid:KNOWN_OBSTACLE_cells",
            "known_obstacle_cell_count": 1,
            "unknown_cell_count": 2,
            "grid_sha256": "a" * 64,
            "unknown_cells_preserved": True,
        },
        "live_ego_pose": {
            "status": "AVAILABLE_LIVE_EGO_SNAPSHOT",
            "pose_source": "LIVE_RUNTIME_SCENE_STATE_EGO",
            "x": -4.0,
            "y": -17.19,
            "z": 5.78,
            "yaw_rad": -math.pi / 2.0,
            "yaw_deg": -90.0,
            "actor_id": 7,
            "frame_id": 10,
            "captured_at_utc": TS,
            "source": "test:live-ego",
            "unknown_fields": [],
        },
        "target_bay": target.to_metadata(),
        "occupancy": {
            "status": occupancy_status,
            "unknown_cell_count": 2,
            "grid_sha256": "a" * 64,
            "unknown_preserved": True,
            "unknown_not_promoted_to_clear": True,
        },
        "boundary": {
            "status": "BOUNDARY_UNVERIFIED",
            "verified": False,
            "unknown_preserved": True,
        },
        "observation": {
            "scene_id": RUNTIME_SCENE_ID,
            "captured_at_utc": TS,
            "frame_before": 10,
            "frame_after": 10,
            "scene_revision": "rev-1",
        },
        "unknown_fields": ["occupancy_grid_unknown_cells"],
    }


def _fresh_evidence():
    return replace(
        PRODUCTION_CLOSED_LOOP_EVIDENCE,
        captured_at=(NOW - timedelta(seconds=10)).isoformat(),
    )


def _expectation():
    return SteeringEvidenceExpectation(
        vehicle_id="vehicle.dodge.charger", map_name=MAP
    )


def _fake_selector():
    calls = []

    def selector(**kwargs):
        calls.append(dict(kwargs))
        pose = tuple(float(value) for value in kwargs["actual_pose"])
        forward = (math.cos(pose[2]), math.sin(pose[2]))
        end = (pose[0] + forward[0], pose[1] + forward[1])
        route = SimpleNamespace(
            points=((pose[0], pose[1]), end),
            cumulative=(0.0, 1.0),
            length_m=1.0,
            target_pose=end,
            target_heading_rad=pose[2],
            source="TEST_FAKE_SELECTOR",
            route_hash="fake",
        )
        audit = {
            "ok": True,
            "execution_ready": True,
            "reasons": [],
            "min_obstacle_clearance_m": 1.0,
            "terminal_footprint_inside_bay": True,
            "corridor_violations": 0,
            "local_curvature_required_steer_deg": 1.0,
            "turn": {"min_radius_m": 100.0, "max_required_steer_deg": 1.0},
            "tracking_preview": {
                "ok": True,
                "min_obstacle_clearance_m": 1.0,
                "max_cross_track_m": 0.01,
                "reached_route_end": True,
            },
            "reachability": {
                "overall_reachability": "FEASIBLE_CLOSED_LOOP",
                "execution_ready": True,
                "reasons": [],
            },
            "candidate_selection": {
                "status": "SELECTED",
                "selected": {
                    "candidate_id": "ENTRY_1",
                    "family": "TEST",
                },
                "selected_candidate_id": "ENTRY_1",
                "counts": {
                    "generated": 3,
                    "validated": 1,
                    "rejected": 2,
                    "unknown": 0,
                    "not_executable": 0,
                },
                "reasons": [],
                "reachability_counts": {"FEASIBLE_CLOSED_LOOP": 1},
            },
        }
        return route, audit

    return selector, calls


def _fake_qualification(*, call_selector: bool):
    calls = []

    def qualify(**kwargs):
        calls.append(dict(kwargs))
        route = None
        audit = {}
        if call_selector:
            route, audit = kwargs["entry_route_selector"](
                task_id=kwargs["task_id"],
                actual_pose=kwargs["start_pose"],
                obstacle_points=kwargs["obstacle_points"],
                tolerances=kwargs["tolerances"],
                budget=kwargs["budget"],
                recover_from_rejection=False,
                include_alignment_replan=False,
            )
        pose = tuple(float(value) for value in kwargs["start_pose"])
        forward = (math.cos(pose[2]), math.sin(pose[2]))
        route = route or SimpleNamespace(
            points=(
                (pose[0], pose[1]),
                (pose[0] + forward[0], pose[1] + forward[1]),
            ),
            cumulative=(0.0, 1.0),
            length_m=1.0,
        )
        return ProductionEntryQualification(
            ok=False,
            reasons=("test_fake_not_selected",),
            pose=pose,
            route=route,
            audit=audit,
            execution_ready=False,
            overall_reachability="UNKNOWN",
            min_obstacle_clearance_m=1.0,
            route_length_m=2.0,
        )

    return qualify, calls


# ---------------------------------------------------------------------------
# Phase 2A: live scene input
# ---------------------------------------------------------------------------


def test_obstacle_points_from_live_grid_only_uses_known_obstacle_cells():
    capture = _capture()
    derived = lp.obstacle_points_from_live_grid(
        capture.grid,
        ego_pose=(-4.2, -11.7, -math.pi / 2.0),
        ego_footprint=Footprint(2.5, 0.94, 0.3),
    )
    assert derived["status"] == "PROVIDED"
    assert derived["point_count"] == 4
    assert derived["known_obstacle_cell_count"] == 1
    assert derived["unknown_cell_count"] == 1
    assert derived["clear_cell_count"] == 14
    assert derived["unknown_cells_preserved"] is True
    assert derived["points"] == [
        [2.5, 2.5],
        [3.5, 2.5],
        [3.5, 3.5],
        [2.5, 3.5],
    ]

    # Unknown-only capture remains UNKNOWN (never upgraded to CLEAR/no-obstacle).
    unknown_grid = CellGrid(
        origin_x=0.0,
        origin_y=0.0,
        step_m=1.0,
        nx=2,
        ny=2,
        statuses=(STATUS_UNKNOWN,) * 4,
    )
    unknown = lp.obstacle_points_from_live_grid(unknown_grid)
    assert unknown["status"] == "UNKNOWN_NO_KNOWN_OBSTACLE_CELLS"
    assert unknown["point_count"] == 0
    assert unknown["unknown_cells_preserved"] is True

    # A known cell under the ego footprint is excluded (not a self obstacle).
    ego_grid = CellGrid(
        origin_x=0.0,
        origin_y=0.0,
        step_m=1.0,
        nx=2,
        ny=2,
        statuses=(STATUS_KNOWN,) + (STATUS_CLEAR,) * 3,
    )
    excluded = lp.obstacle_points_from_live_grid(
        ego_grid,
        ego_pose=(0.0, 0.0, 0.0),
        ego_footprint=Footprint(2.5, 0.94, 0.3),
        ego_margin_m=0.2,
    )
    assert excluded["excluded_ego_cells"] == 1
    assert excluded["point_count"] == 0
    assert excluded["status"] == "UNKNOWN_NO_KNOWN_OBSTACLE_CELLS"


def test_build_live_scene_geometry_input_is_probe_compatible_and_preserves_unknown(
    tmp_path,
):
    capture = _capture()
    runtime_state = _runtime_state()
    target = bay03_alignment_target(task_id="live-test")
    payload = lp.build_live_scene_geometry_input(
        scene_id=RUNTIME_SCENE_ID,
        captured_at_utc=TS,
        map_name=MAP,
        carla_endpoint=ENDPOINT,
        runtime_state=runtime_state,
        capture=capture,
        target=target,
        scene_revision="rev-1",
        boundary_status="BOUNDARY_UNVERIFIED",
        boundary_evidence={"status": "BOUNDARY_UNVERIFIED", "source": "test"},
        source_paths={"occupancy": "live_occupancy.json"},
        provenance={"scene_capture": "test"},
    )
    assert payload["schema"] == lp.LIVE_SCENE_GEOMETRY_SCHEMA
    assert payload["adapter_status"] == "READY_FOR_WP2_R2_LIVE_PLANNING"
    assert payload["obstacle_point_count"] == 4
    ego = payload["live_ego_pose"]
    assert ego["status"] == "AVAILABLE_LIVE_EGO_SNAPSHOT"
    assert ego["x"] == pytest.approx(-4.2)
    assert ego["y"] == pytest.approx(-11.7)
    assert ego["yaw_rad"] == pytest.approx(-math.pi / 2.0)
    assert ego["source"] == "test:live-ego"
    occupancy = payload["occupancy"]
    assert occupancy["status"] == "UNKNOWN"
    assert occupancy["unknown_cell_count"] == 1
    assert occupancy["unknown_not_promoted_to_clear"] is True
    assert payload["boundary"]["status"] == "BOUNDARY_UNVERIFIED"
    assert payload["boundary"]["verified"] is False
    assert payload["boundary"]["unknown_preserved"] is True
    assert "occupancy_grid_unknown_cells" in payload["unknown_fields"]
    assert "runtime_occupancy_association" in payload["unknown_fields"]
    assert payload["observation"]["frame_before"] == 10
    assert payload["observation"]["frame_after"] == 10
    assert payload["observation"]["scene_revision"] == "rev-1"

    path = tmp_path / "live_scene_input.json"
    path.write_text(json.dumps(payload), encoding="utf-8")
    points, source, metadata = _load_obstacle_probe(path)
    assert len(points) == 4
    assert metadata["status"] == "PROVIDED"
    assert source == str(path)


# ---------------------------------------------------------------------------
# Phase 2C: live WP2-R2 staging discovery integration
# ---------------------------------------------------------------------------


def test_reverse_profile_stale_is_disqualified_and_not_passed(monkeypatch):
    profile, metadata = wli.resolve_live_reverse_profile(
        profile_path=LOOP11_DIR, now_utc=NOW
    )
    assert profile is None
    assert metadata["reverse_qualified_live"] is False
    assert metadata["profile_passed_to_discovery"] is False
    assert metadata["freshness_status"] == "STALE"
    assert metadata["live_eligible"] is False
    assert metadata["production_fresh"] is False
    assert any("stale" in reason for reason in metadata["reasons"])

    selector, selector_calls = _fake_selector()
    monkeypatch.setitem(
        wli.ENTRY_ROUTE_SELECTORS, ("bay03", "park_slot"), selector
    )
    pose = (-4.0, -16.0, -math.pi / 2.0)
    monkeypatch.setattr(
        fsd,
        "_generate_pose_records",
        lambda **kwargs: [
            {
                "pose": pose,
                "pose_meta": fsd._pose_meta(pose),
                "staging_family": "manual",
            }
        ],
    )
    scene_input = _scene_input()
    scene_input["live_ego_pose"]["x"] = -4.0
    scene_input["live_ego_pose"]["y"] = -15.0
    result = wli.run_live_wp2_r2_staging_planning(
        task_id="wp2-live-test",
        scene_input=scene_input,
        target=bay03_alignment_target(task_id="wp2-live-test"),
        now_utc=NOW,
        forward_evidence=_fresh_evidence(),
        evidence_expectation=_expectation(),
        reverse_profile_path=LOOP11_DIR,
        max_poses=1,
    )
    assert result["schema"] == wli.WP2_LIVE_INTEGRATION_SCHEMA
    assert result["planner_invoked"] is True
    assert result["planner_call_count"] == 1
    assert result["discovery_entrypoint"] == (
        "vln.carla.forward_staging_discovery.discover_forward_staging_pose"
    )
    assert result["current_pose_source"] == "LIVE_RUNTIME_SCENE_STATE_EGO"
    assert result["live_scene_input"]["obstacle_point_count"] == 2
    assert result["live_scene_input"]["occupancy_status"] == "UNKNOWN"
    assert result["live_scene_input"]["boundary_status"] == (
        "BOUNDARY_UNVERIFIED"
    )
    assert result["reverse_profile"]["reverse_qualified_live"] is False
    assert result["reverse_profile"]["profile_passed_to_discovery"] is False
    assert result["forward_evidence"]["live_eligible"] is True
    assert result["candidate_generation_counts"]["forward_generated_total"] > 0
    assert result["direction_counts"]["FORWARD_ONLY"] > 0
    assert result["direction_counts"]["REVERSE_ONLY"] == 0
    assert result["direction_counts"]["MIXED"] == 0
    assert result["entry_route_selector"]["invocation_count"] == len(
        selector_calls
    ) >= 1
    assert result["entry_qualification"]["invocation_count"] == len(
        selector_calls
    ) >= 1
    assert result["entry_qualification"]["ok_count"] >= 1
    assert result["execution_ready"] is True
    assert result["kernel_authorization"] == "ABSENT_BY_DESIGN"
    assert result["preview_only"] is True
    assert result["parking_completed"] is False


def test_stale_forward_evidence_fails_closed_before_candidates(monkeypatch):
    selector, selector_calls = _fake_selector()
    monkeypatch.setitem(
        wli.ENTRY_ROUTE_SELECTORS, ("bay03", "park_slot"), selector
    )
    qualification, qualification_calls = _fake_qualification(
        call_selector=True
    )
    result = wli.run_live_wp2_r2_staging_planning(
        task_id="wp2-live-stale",
        scene_input=_scene_input(),
        target=bay03_alignment_target(task_id="wp2-live-stale"),
        now_utc=NOW,
        forward_evidence=PRODUCTION_CLOSED_LOOP_EVIDENCE,
        evidence_expectation=_expectation(),
        reverse_profile_path=LOOP11_DIR,
        max_poses=1,
        entry_qualification_fn=qualification,
    )
    assert result["planner_invoked"] is True
    assert result["decision"] == "SAFE_STOP"
    assert result["termination_reason"] == "evidence_not_live_eligible"
    assert result["forward_evidence"]["live_eligible"] is False
    assert result["forward_evidence"]["validity"]["freshness_ok"] is False
    assert result["candidate_count"] == 0
    assert result["evaluated_candidate_count"] == 0
    assert result["entry_route_selector"]["invocation_count"] == 0
    assert result["entry_qualification"]["invocation_count"] == 0
    assert selector_calls == []
    assert qualification_calls == []
    assert result["execution_ready"] is False


def test_missing_live_ego_fails_closed_without_planner_call():
    scene_input = _scene_input()
    scene_input["live_ego_pose"] = {
        "status": "UNKNOWN_MISSING_LIVE_EGO",
        "x": None,
        "y": None,
        "yaw_rad": None,
        "unknown_fields": ["live_ego_pose"],
    }
    result = wli.run_live_wp2_r2_staging_planning(
        task_id="wp2-live-no-ego",
        scene_input=scene_input,
        target=bay03_alignment_target(task_id="wp2-live-no-ego"),
        now_utc=NOW,
        forward_evidence=_fresh_evidence(),
        evidence_expectation=_expectation(),
        max_poses=1,
    )
    assert result["planner_invoked"] is False
    assert result["decision"] == "SAFE_STOP"
    assert result["termination_reason"] == "LIVE_EGO_UNAVAILABLE"
    assert result["live_ego_pose"]["status"] == "UNKNOWN_MISSING_LIVE_EGO"


# ---------------------------------------------------------------------------
# Phase 2D: SkillGraph evidence linkage
# ---------------------------------------------------------------------------


def test_wp2_skill_graph_evidence_preserves_constraints_and_authority_boundary():
    wp2_result = {
        "schema": wli.WP2_LIVE_INTEGRATION_SCHEMA,
        "status": "NO_FEASIBLE_STAGING",
        "decision": "SAFE_STOP",
        "termination_reason": "no_bidirectional_feasible_staging_candidate",
        "planner_entrypoint": (
            "vln.carla.forward_staging_discovery.discover_forward_staging_pose"
        ),
        "direction_counts": {"FORWARD_ONLY": 3, "REVERSE_ONLY": 0, "MIXED": 0},
        "candidate_generation_counts": {
            "forward_generated_total": 5,
            "reverse_mixed_generated_total": 0,
            "evaluated_candidate_total": 3,
        },
        "candidate_count": 3,
        "evaluated_candidate_count": 3,
        "entry_route_selector": {"invocation_count": 1},
        "entry_qualification": {"invocation_count": 1},
        "execution_ready": False,
        "top_rejection_reasons": {"entry_preview_clearance": 3},
        "input_lineage": {"evaluation_mode": "LIVE_PLANNER_EVALUATION_NO_MOTION"},
    }
    task = SimpleNamespace(
        instruction="请把车停到 B03 车位",
        filters=SimpleNamespace(
            to_metadata=lambda: {
                "target_selection": "explicit_bay",
                "target_bay_id": "bay03",
                "side_requirement": "UNSPECIFIED",
            }
        ),
        constraint_provenance={"user_explicit": ["TargetBayId:bay03"]},
        understanding_status="COMPLETE",
        grounding_status="CANDIDATE_SET_READY",
    )
    grounding = {
        "source": "vln.carla.automatic_target_grounding:ground_targets",
        "grounding_status": "GROUNDED",
        "planning_readiness": "READY",
        "selected_bay_id": "bay03",
        "selected_slot_node_id": "park_slot",
        "occupancy_counts": {"CLEAR_AT_TESTED_QUERY": 1},
    }
    registry = build_production_registry()
    extraction = {
        "status": "REQUIREMENTS_READY",
        "requirements": [
            {
                "requirement_id": "req-approach",
                "capability": "APPROACH",
                "status": "REQUIRED_EXECUTABLE",
                "skill_id": "vln.approach.endpoint_plan",
            }
        ],
    }
    evidence = wli.build_wp2_skill_graph_evidence(
        wp2_result,
        task=task,
        grounding=grounding,
        requirement_extraction=extraction,
        registry=registry,
        graph_validation=SimpleNamespace(ok=True),
    )
    assert evidence["schema"] == wli.WP2_SKILL_GRAPH_EVIDENCE_SCHEMA
    assert evidence["task_constraints_preserved"] is True
    assert evidence["task_constraints"]["filters"]["target_bay_id"] == "bay03"
    assert evidence["task_constraints"]["constraint_provenance"] == {
        "user_explicit": ["TargetBayId:bay03"]
    }
    assert evidence["grounding_provenance"]["selected_bay_id"] == "bay03"
    assert evidence["skill_requirements"]["status"] == "REQUIREMENTS_READY"
    assert evidence["skill_contracts"][0]["skill_id"] == (
        "vln.approach.endpoint_plan"
    )
    assert evidence["skill_contracts"][0]["contract_status"] is not None
    assert evidence["wp2_r2_planning"]["direction_counts"][
        "FORWARD_ONLY"
    ] == 3
    assert evidence["graph_readiness"] is False
    assert evidence["graph_readiness_status"] == "EVIDENCE_PENDING"
    assert evidence["graph_validation_ok"] is True
    assert evidence["gate_checks"]["wp2_r2_execution_ready"] is False
    assert any(
        reason.startswith("WP2_R2_SAFE_STOP")
        for reason in evidence["graph_blocking_reasons"]
    )
    assert evidence["wp2_r2_consumed_by_skill_graph"] is True
    assert evidence["wp2_r2_feeds_graph_readiness"] is True
    assert evidence["kernel_authorization"] == "ABSENT_BY_DESIGN"
    assert evidence["graph_ready_is_not_kernel_authorization"] is True
    assert evidence["preview_is_not_execution"] is True
    assert evidence["parking_completion_gate_required"] is True
    assert evidence["parking_completed"] is False


# ---------------------------------------------------------------------------
# Phase 2B: Taichu image path
# ---------------------------------------------------------------------------


def test_server_client_multi_image_request_carries_all_real_images(
    monkeypatch, tmp_path
):
    first = tmp_path / "view_front.png"
    second = tmp_path / "view_oblique.png"
    first.write_bytes(_PNG_BYTES)
    second.write_bytes(_PNG_BYTES + b"\x00")

    captured = {}

    def fake_post_once(endpoint, api_key, body, timeout, *, response_meta=None):
        captured["body"] = json.loads(body.decode("utf-8"))
        if response_meta is not None:
            response_meta["http_status"] = 200
            response_meta["response_bytes"] = 100
        return {
            "id": "resp-1",
            "model": "ZDTaichu5.0-9B",
            "choices": [
                {
                    "index": 0,
                    "message": {"role": "assistant", "content": "ok"},
                    "finish_reason": "stop",
                }
            ],
            "usage": {"prompt_tokens": 10, "completion_tokens": 1},
        }

    monkeypatch.setattr(server_client, "_post_once", fake_post_once)
    backend = ZDTaichuServerBackend(
        max_new_tokens=16, temperature=0.0, enable_thinking=False
    )
    text, metadata = backend.generate_images_with_metadata(
        [str(first), str(second)], "把车停到 bay03"
    )
    assert text == "ok"
    content = captured["body"]["messages"][0]["content"]
    assert [item["type"] for item in content] == [
        "image_url",
        "image_url",
        "text",
    ]
    assert content[2] == {"type": "text", "text": "把车停到 bay03"}
    for index, path in enumerate((first, second)):
        uri = content[index]["image_url"]["url"]
        assert uri.startswith("data:image/png;base64,")
        raw = base64.b64decode(uri[len("data:image/png;base64,"):])
        assert raw == path.read_bytes()
    assert metadata["image_count"] == 2
    assert metadata["payload_image_count"] == 2
    assert [item["path"] for item in metadata["images"]] == [
        str(first),
        str(second),
    ]
    assert metadata["images"][0]["sha256"] != metadata["images"][1]["sha256"]


def _minimal_constraints() -> SceneConstraintSet:
    levels = (
        FloorLevelCandidate(
            level_id="L1",
            z_m=0.0,
            support_object_count=4,
            support_area_m2=100.0,
            bounds_m=(-20.0, 20.0, -20.0, 20.0),
            level_status="DOMINANT",
            evidence=("test fixture",),
            limitations=(),
        ),
    )
    return SceneConstraintSet(
        schema_version="1",
        scene_id=f"{MAP}:{STATIC_SNAPSHOT}",
        snapshot_id=STATIC_SNAPSHOT,
        model_id=MODEL_ID,
        model_status="PARTIAL",
        timestamp_utc=TS,
        coordinate_frame=COORDINATE_FRAME,
        units=dict(UNITS),
        world_identity={"map_name": MAP, "carla_endpoint": ENDPOINT},
        floor_levels=levels,
        dominant_level_id="L1",
        ego_level_association="UNKNOWN",
        ego_level_id=None,
        candidates=(),
        candidate_status_counts={
            "DISCOVERED": 0,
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


def test_understand_parking_task_sends_real_images_and_records_provenance(
    tmp_path,
):
    image = tmp_path / "real_view.png"
    image.write_bytes(_PNG_BYTES)
    calls = []

    def generate_images(prompt, image_paths):
        calls.append((prompt, tuple(image_paths)))
        return (
            "not a valid task understanding block",
            {
                "server_response_id": "resp-real-image",
                "image_count": len(image_paths),
                "payload_image_count": len(image_paths),
            },
        )

    task = understand_parking_task(
        "请把车停到 B03 车位",
        _minimal_constraints(),
        None,
        generate=lambda prompt: (_ for _ in ()).throw(
            AssertionError("text-only generator must not be used")
        ),
        image_paths=[image],
        generate_images=generate_images,
        task_id="vision-test",
    )
    assert len(calls) == 1
    assert calls[0][1] == (str(image),)
    assert "observation_images" in calls[0][0]
    metadata = task.prompt_metadata
    assert metadata["vision_input_requested"] is True
    assert metadata["vision_input_mode"] == "IMAGE_PARTS_DATA_URI"
    assert metadata["observation_image_count"] == 1
    assert metadata["observation_images"][0]["path"] == str(image)
    assert metadata["observation_images"][0]["sha256"]
    assert metadata["vision_model_metadata"]["server_response_id"] == (
        "resp-real-image"
    )
    assert task.taichu_called is True

    with pytest.raises(TypeError, match="text-only fallback"):
        understand_parking_task(
            "请把车停到 B03 车位",
            _minimal_constraints(),
            None,
            generate=lambda prompt: "text",
            image_paths=[image],
            task_id="vision-test-missing-callable",
        )


def test_taichu_vision_generator_delegates_to_multimodal_backend(tmp_path):
    image = tmp_path / "view.png"
    image.write_bytes(_PNG_BYTES)

    class FakeBackend:
        def __init__(self):
            self.calls = []

        def generate_images_with_metadata(self, image_paths, instruction):
            self.calls.append((list(image_paths), instruction))
            return "vision-answer", {"image_count": len(image_paths)}

    backend = FakeBackend()
    metadata = {}
    generate = taichu_vision_generator(
        backend, [image], metadata_out=metadata
    )
    assert generate("park here") == "vision-answer"
    assert backend.calls == [([str(image)], "park here")]
    assert metadata["image_count"] == 1
    assert metadata["image_paths"] == [str(image)]
    assert callable(taichu_vision_callable(backend))


# ---------------------------------------------------------------------------
# CAP-SIM-LOOP-12-WP3-B-PHASE2-R2: production entry wiring
# ---------------------------------------------------------------------------


def _load_cap130102_module():
    import importlib.util
    import sys
    import types

    fake_carla = types.ModuleType("carla")
    for name in ("Location", "Rotation", "Transform", "VehicleControl"):
        setattr(
            fake_carla,
            name,
            type(name, (), {"__init__": lambda self, *args, **kwargs: None}),
        )
    original = sys.modules.get("carla")
    sys.modules["carla"] = fake_carla
    try:
        spec = importlib.util.spec_from_file_location(
            "cap130102_phase2_r2_under_test",
            REPO_ROOT / "scripts" / "cap130102_graph_parking.py",
        )
        module = importlib.util.module_from_spec(spec)
        sys.modules["cap130102_phase2_r2_under_test"] = module
        spec.loader.exec_module(module)
        return module
    finally:
        if original is None:
            sys.modules.pop("carla", None)
        else:
            sys.modules["carla"] = original


_VISION_ANSWER = """Task: AUTONOMOUS_VALET_PARKING
TargetSelection: explicit_bay
TargetBayId: bay03
FloorRequirement: UNKNOWN
PreferredEntrySide: UNKNOWN
AreaIntent: 用户要求停到 bay03
Constraints: 用户明确指定车位
RequiredEvidence: 真实占用证据；Ego 位置
Confirmed: 用户明确指定 bay03
Unconfirmed: 车位占用状态
Decision: START_TASK
Evidence: 依据用户指令
"""


class _VisionBackend:
    def __init__(self, text=_VISION_ANSWER, *, metadata=None, error=None):
        self.text = text
        self.metadata = metadata
        self.error = error
        self.calls = []

    def generate_images_with_metadata(self, image_paths, instruction):
        self.calls.append((list(image_paths), instruction))
        if self.error is not None:
            raise self.error
        metadata = {
            "http_status": 200,
            "server_response_id": "resp-live-image",
            "image_count": len(image_paths),
            "payload_image_count": len(image_paths),
            "request_body_sha256": "b" * 64,
            "assistant_content_sha256": "c" * 64,
            "images": [
                {
                    "path": str(path),
                    "sha256": "d" * 64,
                    "content_part_type": "image_url",
                    "encoded_chars": 100,
                }
                for path in image_paths
            ],
            "image_provenance": {
                "schema": "vln.vlm.image_provenance.v1",
                "status": "OK",
                "count": len(image_paths),
                "images": [
                    {"image_index": index, "status": "OK", "sha256": "d" * 64}
                    for index in range(len(image_paths))
                ],
            },
        }
        if self.metadata is not None:
            metadata.update(self.metadata)
        return self.text, metadata


def test_cap130102_live_vision_task_understanding_uses_real_images(tmp_path):
    module = _load_cap130102_module()
    image = tmp_path / "live_front.png"
    image.write_bytes(_PNG_BYTES)
    backend = _VisionBackend()
    task = module._run_live_vision_task_understanding(
        "请把车停到 B03 车位。",
        _minimal_constraints(),
        None,
        backend=backend,
        image_paths=[image],
        image_provenance=[
            {"view": "front", "frame_id": 42, "timestamp_s": 1.5}
        ],
        max_prompt_candidates=4,
        task_id="live-vision-test",
    )
    assert len(backend.calls) == 1
    called_paths, prompt = backend.calls[0]
    assert called_paths == [str(image)]
    assert "observation_images" in prompt
    assert "live_front.png" in prompt
    metadata = task.prompt_metadata
    assert metadata["vision_input_requested"] is True
    assert metadata["vision_input_mode"] == "IMAGE_PARTS_DATA_URI"
    assert metadata["observation_image_count"] == 1
    image_entry = metadata["observation_images"][0]
    assert image_entry["path"] == str(image)
    assert image_entry["sha256"]
    assert image_entry["view"] == "front"
    assert image_entry["frame_id"] == 42
    assert metadata["vision_model_metadata"]["server_response_id"] == (
        "resp-live-image"
    )
    assert metadata["vision_model_metadata"]["payload_image_count"] == 1
    provenance = module._live_vision_provenance_payload(
        task=task,
        instruction="请把车停到 B03 车位。",
        session_id="s1",
        run_id="r1",
        runtime_scene_id="scene-1",
        captured_at_utc=TS,
        records=[
            {
                "view": "front",
                "path": str(image),
                "sha256": image_entry["sha256"],
                "frame_id": 42,
            }
        ],
    )
    assert provenance["http_summary"]["server_response_id"] == (
        "resp-live-image"
    )
    proof = provenance["http_summary"]["request_contains_image_data_uri"]
    assert proof["evidence_level"] == "CLIENT_HTTP_REQUEST"
    assert proof["image_data_uri_verified"] is True
    assert proof["request_image_parts"] == 1
    assert proof["payload_image_count"] == 1
    assert provenance["model_output"]["raw_output_bytes"] > 0
    assert provenance["constraint_handling"]["conflicts"] == []


def test_cap130102_live_vision_refuses_missing_images_and_call_failure(
    tmp_path,
):
    module = _load_cap130102_module()
    backend = _VisionBackend()
    with pytest.raises(ValueError, match="text-only fallback"):
        module._run_live_vision_task_understanding(
            "请把车停到 bay03 车位",
            _minimal_constraints(),
            None,
            backend=backend,
            image_paths=[],
        )
    assert backend.calls == []

    image = tmp_path / "view.png"
    image.write_bytes(_PNG_BYTES)
    failing = _VisionBackend(
        error=RuntimeError("multimodal service unavailable")
    )
    with pytest.raises(RuntimeError, match="live vision task understanding failed"):
        module._run_live_vision_task_understanding(
            "请把车停到 bay03 车位",
            _minimal_constraints(),
            None,
            backend=failing,
            image_paths=[image],
        )
    assert len(failing.calls) == 1


def test_cap130102_live_vision_user_constraints_override_model(tmp_path):
    module = _load_cap130102_module()
    image = tmp_path / "view.png"
    image.write_bytes(_PNG_BYTES)
    model_answer = _VISION_ANSWER.replace(
        "TargetSelection: explicit_bay",
        "TargetSelection: nearest_available",
    ).replace("TargetBayId: bay03", "TargetBayId: bay11").replace(
        "FloorRequirement: UNKNOWN", "FloorRequirement: L999"
    ).replace("PreferredEntrySide: UNKNOWN", "PreferredEntrySide: LEFT")
    backend = _VisionBackend(model_answer)
    task = module._run_live_vision_task_understanding(
        "请把车停到 B03 车位。",
        _minimal_constraints(),
        None,
        backend=backend,
        image_paths=[image],
        task_id="constraint-priority-test",
    )
    assert task.filters.target_bay_id == "bay03"
    assert task.filters.target_selection == "explicit_bay"
    assert task.filters.floor_requirement in (None, "UNKNOWN")
    assert any(
        "MODEL_UNPROMPTED" in item or "conflict" in item.lower()
        for item in task.conflicts
    )


def test_wp2_r2_gate_blocks_skill_graph_and_consumes_result():
    from vln.skills.requirement_extraction import (
        RequirementExtraction,
        RequirementExtractionStatus,
        RequirementStatus,
        SkillRequirement,
    )

    requirement = SkillRequirement(
        requirement_id="req-approach",
        capability="APPROACH",
        stage="approach",
        status=RequirementStatus.REQUIRED_EXECUTABLE,
        source_planner_candidate_id=None,
        target_identity={"bay_id": "bay03", "slot_node_id": "park_slot"},
        skill_id="vln.approach.endpoint_plan",
    )
    extraction = RequirementExtraction(
        status=RequirementExtractionStatus.READY,
        task_id="skill-graph-test",
        scene_id=RUNTIME_SCENE_ID,
        target_identity={"bay_id": "bay03", "slot_node_id": "park_slot"},
        requirements=(requirement,),
        dependencies=(),
        source_plan_status="STAGING_READY",
        source_plan_digest="0" * 64,
    )
    wp2_safe_stop = {
        "schema": wli.WP2_LIVE_INTEGRATION_SCHEMA,
        "status": "UNKNOWN",
        "decision": "SAFE_STOP",
        "termination_reason": "evidence_not_live_eligible",
        "execution_ready": False,
        "planner_invoked": True,
        "reasons": ["evidence_not_live_eligible"],
    }
    gated = wli.apply_wp2_r2_gate_to_requirements(
        extraction, wp2_safe_stop
    )
    assert gated.status == RequirementExtractionStatus.BLOCKED
    assert gated.requirements[0].status == RequirementStatus.REQUIRED_BLOCKED
    assert gated.requirements[0].blocking_state == "SAFE_STOP"
    assert any(
        reason.startswith("WP2_R2_SAFE_STOP")
        for reason in gated.requirements[0].unresolved_reasons
    )
    assert gated.evidence["wp2_r2_planning"][
        "consumed_by_skill_graph"
    ] is True
    assert gated.evidence["wp2_r2_planning"]["termination_reason"] == (
        "evidence_not_live_eligible"
    )

    wp2_ready = {
        "schema": wli.WP2_LIVE_INTEGRATION_SCHEMA,
        "status": "STAGING_READY",
        "decision": "STAGING_READY",
        "termination_reason": None,
        "execution_ready": True,
        "planner_invoked": True,
        "reasons": [],
    }
    ready_gated = wli.apply_wp2_r2_gate_to_requirements(
        extraction, wp2_ready
    )
    assert ready_gated.status == RequirementExtractionStatus.READY
    assert ready_gated.requirements[0].status == (
        RequirementStatus.REQUIRED_EXECUTABLE
    )
    evidence = wli.build_wp2_skill_graph_evidence(
        wp2_ready,
        task=SimpleNamespace(
            instruction="请把车停到 B03 车位",
            filters=SimpleNamespace(
                to_metadata=lambda: {"target_bay_id": "bay03"}
            ),
            constraint_provenance={"user_explicit": ["TargetBayId:bay03"]},
            understanding_status="COMPLETE",
        ),
        grounding={
            "grounding_status": "GROUNDED",
            "planning_readiness": "READY_FOR_PLANNER_ADAPTER",
            "selected_bay_id": "bay03",
        },
        requirement_extraction=ready_gated,
        registry=build_production_registry(),
        graph_validation=SimpleNamespace(ok=True),
    )
    assert evidence["graph_readiness"] is True
    assert evidence["graph_readiness_status"] == "READY"
    assert evidence["gate_checks"] == {
        "task_constraints_preserved": True,
        "task_understanding_complete": True,
        "grounding_ready": True,
        "requirements_ready": True,
        "wp2_r2_execution_ready": True,
        "graph_validation_ok": True,
    }
    assert evidence["parking_completed"] is False
    assert evidence["kernel_authorization"] == "ABSENT_BY_DESIGN"


# ---------------------------------------------------------------------------
# CAP-SIM-LOOP-13-WP1-A: independent live boundary verification
# ---------------------------------------------------------------------------


class _BoundaryLocation:
    def __init__(self, x, y, z):
        self.x = x
        self.y = y
        self.z = z


class _BoundaryCarla:
    Location = _BoundaryLocation


class _BoundaryHit:
    def __init__(self, location):
        self.location = location
        self.label = "NONE"


class _BoundaryWorld:
    def __init__(self, *, support_non_entry: bool):
        self.support_non_entry = support_non_entry
        self.calls = []

    def cast_ray(self, start, end):
        self.calls.append((start, end))
        # bay03 entry edge is the east edge x=-4; its outward probes go from
        # x~-4.2 to x~-2.5. Leave that opening clear.
        if end.x > start.x and abs(start.x + 4.2) < 0.35:
            return []
        if not self.support_non_entry:
            return []
        return [
            _BoundaryHit(
                _BoundaryLocation(float(end.x), float(end.y), float(end.z))
            )
        ]


def test_live_boundary_verification_is_independent_of_descriptor_flag():
    from vln.carla.parking_target_descriptor import resolve_target_descriptor

    descriptor = resolve_target_descriptor("bay03")
    assert descriptor.boundary_verified is True
    descriptor_semantics = tuple(descriptor.boundary_semantics)
    assert descriptor_semantics == ()
    target = bay03_alignment_target(task_id="boundary-live-test")
    world = _BoundaryWorld(support_non_entry=False)
    evidence = lp.verify_live_boundary_evidence(
        world,
        _BoundaryCarla,
        target=target,
        descriptor=descriptor,
        floor_z_m=5.8,
        timestamp_utc=TS,
        frame=42,
        scene_id=RUNTIME_SCENE_ID,
    )
    assert evidence["status"] == "BOUNDARY_UNVERIFIED"
    assert evidence["verified"] is False
    assert evidence["live_verification_status"] == "BOUNDARY_UNVERIFIED"
    assert evidence["live_verification_passed"] is False
    assert evidence["descriptor_boundary_verified"] is True
    assert evidence["entry_edge_index"] == 3
    assert evidence["entry_edge_id"] == "edge_3"
    assert evidence["entry_status"] == "ENTRY_OPEN"
    semantics = evidence["boundary_semantics"]
    assert len(semantics) == 4
    by_id = {item["boundary_id"]: item for item in semantics}
    assert by_id["legacy_edge_3"]["boundary_type"] == "OPEN_BOUNDARY"
    assert all(
        by_id[f"legacy_edge_{index}"]["boundary_type"] == "MARKED_BOUNDARY"
        for index in (0, 1, 2)
    )
    assert evidence["semantics_status_counts"] == {
        "MARKED_BOUNDARY": 3,
        "OPEN_BOUNDARY": 1,
    }
    assert any(
        reason.startswith("LIVE_BOUNDARY_NOT_VERIFIED")
        for reason in evidence["reasons"]
    )
    assert world.calls


def test_live_boundary_verification_passes_only_with_physical_support():
    from vln.carla.parking_target_descriptor import resolve_target_descriptor

    descriptor = resolve_target_descriptor("bay03")
    target = bay03_alignment_target(task_id="boundary-live-pass")
    world = _BoundaryWorld(support_non_entry=True)
    evidence = lp.verify_live_boundary_evidence(
        world,
        _BoundaryCarla,
        target=target,
        descriptor=descriptor,
        floor_z_m=5.8,
        timestamp_utc=TS,
        frame=43,
        scene_id=RUNTIME_SCENE_ID,
    )
    assert evidence["status"] == "BOUNDARY_VERIFIED"
    assert evidence["verified"] is True
    assert evidence["live_verification_passed"] is True
    assert evidence["entry_edge_index"] == 3
    assert evidence["entry_status"] == "ENTRY_OPEN"
    counts = evidence["semantics_status_counts"]
    assert counts["PHYSICAL_BOUNDARY"] == 3
    assert counts["OPEN_BOUNDARY"] == 1


def test_live_boundary_verification_fails_closed_without_floor():
    from vln.carla.parking_target_descriptor import resolve_target_descriptor

    descriptor = resolve_target_descriptor("bay03")
    target = bay03_alignment_target(task_id="boundary-live-no-floor")
    world = _BoundaryWorld(support_non_entry=True)
    evidence = lp.verify_live_boundary_evidence(
        world,
        _BoundaryCarla,
        target=target,
        descriptor=descriptor,
        floor_z_m=None,
        timestamp_utc=TS,
        frame=44,
        scene_id=RUNTIME_SCENE_ID,
    )
    assert evidence["status"] == "BOUNDARY_UNVERIFIED"
    assert evidence["verified"] is False
    assert evidence["live_verification_status"] == "NOT_RUN"
    assert "BOUNDARY_FLOOR_Z_UNAVAILABLE" in evidence["reasons"]
    assert world.calls == []


def test_target_region_grid_keeps_boundary_centers_despite_float_span():
    from vln.carla.target_region_capture import build_target_region_spec

    target = bay03_alignment_target(task_id="grid-span-test")
    spec = build_target_region_spec(
        lp.DEFAULT_LIVE_REGION_POLYGON,
        scene_id="grid-span-test",
        ground_top_m=lp.DEFAULT_GROUND_TOP_M,
        body_bottom_m=lp.DEFAULT_BODY_BOTTOM_M,
        body_top_m=lp.DEFAULT_BODY_TOP_M,
        footprint=target.footprint,
        resolution_m=0.4,
        margin_m=0.2,
    )
    (origin_x, origin_y), nx, ny = spec.grid_shape()
    x_min, x_max, y_min, y_max = spec.bounds_m()
    assert origin_x == pytest.approx(x_min)
    assert origin_y == pytest.approx(y_min)
    # Every bound that lies on the 0.4 m lattice must have a cell centre.
    assert origin_x + (nx - 1) * 0.4 == pytest.approx(x_max)
    assert origin_y + (ny - 1) * 0.4 <= y_max + 1e-9
    assert (nx, ny) == (37, 50)


def test_live_scene_input_propagates_independent_boundary_status_and_semantics():
    from vln.carla.parking_target_descriptor import resolve_target_descriptor

    descriptor = resolve_target_descriptor("bay03")
    target = bay03_alignment_target(task_id="boundary-scene-input")
    evidence = lp.verify_live_boundary_evidence(
        _BoundaryWorld(support_non_entry=False),
        _BoundaryCarla,
        target=target,
        descriptor=descriptor,
        floor_z_m=5.8,
        timestamp_utc=TS,
        frame=45,
        scene_id=RUNTIME_SCENE_ID,
    )
    payload = lp.build_live_scene_geometry_input(
        scene_id=RUNTIME_SCENE_ID,
        captured_at_utc=TS,
        map_name=MAP,
        carla_endpoint=ENDPOINT,
        runtime_state=_runtime_state(),
        capture=_capture(),
        target=target,
        scene_revision="rev-1",
        boundary_status=evidence["status"],
        boundary_evidence=evidence,
        source_paths={"occupancy": "live_occupancy.json"},
        provenance={"scene_capture": "test"},
    )
    boundary = payload["boundary"]
    assert boundary["status"] == "BOUNDARY_UNVERIFIED"
    assert boundary["verified"] is False
    assert boundary["unknown_preserved"] is True
    assert boundary["source"].startswith(
        "vln.carla.boundary_verification:"
    )
    assert boundary["boundary_evidence"]["live_verification_status"] == (
        "BOUNDARY_UNVERIFIED"
    )
    assert len(boundary["boundary_evidence"]["boundary_semantics"]) == 4
