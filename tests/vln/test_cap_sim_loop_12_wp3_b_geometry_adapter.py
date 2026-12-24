"""CAP-SIM-LOOP-12-WP3-B Phase 1: WP3-A geometry adapter tests.

Offline only: no CARLA, Agent-Kernel, Taichu or parking.move.
"""

from __future__ import annotations

import hashlib
import json
import math
import shutil
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import bidirectional_staging_discovery as bsd
from vln.carla import loop12_offline_replay as lor
from vln.carla.entry_maneuvers import ProductionEntryQualification
from vln.carla.loop12_offline_replay import (
    _load_obstacle_probe,
    run_loop09_wp2_r2_offline_replay,
)
from vln.carla.reverse_staging_evaluation import obstacle_geometry_metadata
from vln.carla.wp3a_geometry_adapter import (
    WP3A_GEOMETRY_ADAPTER_SCHEMA,
    build_wp3a_geometry_adapter,
    load_wp3a_live_ego_pose,
    write_wp3a_geometry_adapter,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
WP3A_RUN_DIR = (
    REPO_ROOT
    / "artifacts"
    / "cap-sim-loop-12-wp3-a"
    / "run-20261219T044556Z-live-ego"
)
LOOP09_DIR = (
    REPO_ROOT
    / "docs"
    / "evidence"
    / "cap-sim-closed-loop-09-20261218-013417"
)
LOOP11_DIR = REPO_ROOT / "docs" / "evidence" / "cap-sim-loop-11-wp1-05"
WP2_R1_REPLAY = (
    REPO_ROOT
    / "docs"
    / "evidence"
    / "cap-sim-loop-12-wp2-r1-offline-replay"
    / "offline_replay.json"
)
STALE_NOW = datetime(2026, 12, 19, 5, 0, 0, tzinfo=timezone.utc)
REFERENCE_POSE = (-4.0, -17.19, -math.pi / 2.0)
_RAW_EVIDENCE_SHA256 = (
    "4fb24aec6b46092ac939b7eb486f3d4c996cbabe9f9c1b57b41fb501e1fe5965"
)

pytestmark = pytest.mark.skipif(
    not WP3A_RUN_DIR.is_dir(),
    reason="real WP3-A live-ego evidence run directory is not present",
)


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _pose_record(pose, family="manual"):
    return {
        "pose": tuple(float(value) for value in pose),
        "pose_meta": bsd._pose_meta(pose),
        "staging_family": family,
    }


def _simple_qualification(
    *,
    selector_output_audit=None,
    record_calls=None,
    call_selector=False,
):
    def _qualify(**kwargs):
        pose = tuple(float(value) for value in kwargs["start_pose"])
        if record_calls is not None:
            record_calls.append(dict(kwargs))
        route = None
        audit = {}
        if call_selector:
            route, audit = kwargs["entry_route_selector"](
                task_id=kwargs["task_id"],
                actual_pose=pose,
                obstacle_points=kwargs["obstacle_points"],
                tolerances=kwargs["tolerances"],
                budget=kwargs["budget"],
                recover_from_rejection=False,
                include_alignment_replan=False,
            )
        elif selector_output_audit is not None:
            audit = dict(selector_output_audit)
        forward = (math.cos(pose[2]), math.sin(pose[2]))
        route = route or SimpleNamespace(
            points=(
                (pose[0], pose[1]),
                (pose[0] + forward[0] * 1.0, pose[1] + forward[1] * 1.0),
            )
        )
        return ProductionEntryQualification(
            ok=True,
            reasons=(),
            pose=pose,
            route=route,
            audit=audit,
            execution_ready=True,
            overall_reachability="FEASIBLE_CLOSED_LOOP",
            min_obstacle_clearance_m=1.0,
            route_length_m=2.0,
        )

    return _qualify


def test_adapter_builds_compatible_probe_from_filtered_evidence_points(tmp_path):
    evidence = json.loads((WP3A_RUN_DIR / "evidence.json").read_text("utf-8"))
    probe_points = evidence["obstacles"]["probe_points"]
    filtered = [
        [float(point[0]), float(point[1])]
        for point in probe_points["obstacle_points"]
    ]
    self_hits = [
        [float(point[0]), float(point[1])]
        for point in probe_points["live_ego_self_hit_points"]
    ]
    assert len(filtered) == 29
    assert len(self_hits) == 6
    assert len(probe_points["raw_obstacle_points"]) == 35

    before_sha = _sha256_file(WP3A_RUN_DIR / "evidence.json")
    assert before_sha == _RAW_EVIDENCE_SHA256

    output_path = tmp_path / "geometry_adapter.json"
    write_result = write_wp3a_geometry_adapter(WP3A_RUN_DIR, output_path)
    payload = json.loads(output_path.read_text("utf-8"))
    assert payload["schema"] == WP3A_GEOMETRY_ADAPTER_SCHEMA
    assert write_result["obstacle_point_count"] == 29
    assert payload["obstacle_point_count"] == 29
    assert payload["obstacle_points"] == filtered
    for point in self_hits:
        assert point not in payload["obstacle_points"]
    provenance = payload["obstacle_point_provenance"]
    assert provenance["raw_point_count"] == 35
    assert provenance["excluded_live_ego_self_hit_count"] == 6
    assert provenance["filter_recomputed_and_matched"] is True
    assert provenance["geometry_probe_file_raw_point_count"] == 35
    assert (
        provenance["geometry_probe_file_used_as_final_obstacle_set"] is False
    )

    # _load_obstacle_probe must consume the adapter directly.
    points, source, metadata = _load_obstacle_probe(output_path)
    assert len(points) == 29
    assert metadata["status"] == "PROVIDED"
    assert metadata["point_count"] == 29
    expected_meta = obstacle_geometry_metadata(
        tuple(tuple(point) for point in filtered),
        source=str(output_path),
    )
    assert metadata["sha256"] == expected_meta["sha256"]
    assert metadata["probe_generated_utc"] == (
        "2026-12-19T04:46:02.535432+00:00"
    )
    assert metadata["probe_carla_map"] == "Carla/Maps/UndergroundCarPark"
    assert source == str(output_path)

    ego = payload["live_ego_pose"]
    assert ego["status"] == "AVAILABLE_LIVE_EGO_SNAPSHOT"
    assert ego["pose_source"] == "WP3A_LIVE_EGO_SNAPSHOT"
    assert ego["x"] == pytest.approx(-4.200021)
    assert ego["y"] == pytest.approx(-11.70131)
    assert ego["yaw_rad"] == pytest.approx(math.radians(-90.000114))
    assert ego["actor_id"] == 436
    assert ego["type_id"] == "vehicle.dodge.charger"
    assert ego["cross_check"]["planner_and_evidence_ego_match"] is True
    assert ego["cross_check"]["sensor_pose_matches"] is True
    assert ego["unknown_fields"] == []
    live_pose = load_wp3a_live_ego_pose(output_path)
    assert live_pose["pose"] == pytest.approx(
        (-4.200021, -11.70131, math.radians(-90.000114))
    )
    assert live_pose["role"] == "WP3A_LIVE_SNAPSHOT_INPUT"

    target = payload["target_bay"]
    assert target["association_status"] == (
        "CONFIRMED_REGISTERED_BAY_TARGET_MATCHES_WP2_R2_LOOP09_TARGET"
    )
    assert target["bay_id"] == "bay03"
    assert target["slot_node_id"] == "park_slot"
    assert target["loop09_target_compatibility"][
        "all_required_fields_match"
    ] is True
    assert target["unknown_fields"] == []

    frame = payload["coordinate_frame"]
    assert "CARLA world" in frame["obstacle_points"]
    assert frame["consistent_world_xy_frame"] is True
    observation = payload["observation"]
    assert observation["frame_id"] == 1784507
    assert observation["carla_map"] == "Carla/Maps/UndergroundCarPark"
    assert observation["scene_recovery"]["vehicle_motion_executed"] is False
    assert observation["scene_recovery"]["parking_move_called"] is False
    assert observation["sensor_evidence"]["measurement_count"] == 4

    # Every required source file hash is recorded and matches disk.
    for name in (
        "evidence.json",
        "geometry_probe.json",
        "planner_geometry_input.json",
        "scene_recovery.json",
        "sensor_evidence.json",
    ):
        assert payload["source_file_hashes"][name] == _sha256_file(
            WP3A_RUN_DIR / name
        )
    assert payload["hash_verification"]["all_verified"] is True

    # Deterministic output and no overwrite of existing artifacts.
    second_path = tmp_path / "geometry_adapter_second.json"
    write_wp3a_geometry_adapter(WP3A_RUN_DIR, second_path)
    assert output_path.read_bytes() == second_path.read_bytes()
    with pytest.raises(FileExistsError):
        write_wp3a_geometry_adapter(WP3A_RUN_DIR, output_path)
    with pytest.raises(ValueError):
        write_wp3a_geometry_adapter(
            WP3A_RUN_DIR, WP3A_RUN_DIR / "adapter_should_not_exist.json"
        )
    assert _sha256_file(WP3A_RUN_DIR / "evidence.json") == before_sha
    assert not (WP3A_RUN_DIR / "adapter_should_not_exist.json").exists()


def test_adapter_fails_closed_on_tampered_source_hash_and_bad_pose_schema(
    tmp_path,
):
    copied = tmp_path / "tampered-run"
    shutil.copytree(WP3A_RUN_DIR, copied)
    probe_path = copied / "geometry_probe.json"
    original = json.loads(probe_path.read_text("utf-8"))
    original["obstacle_points"][0] = [0.0, 0.0]
    probe_path.write_text(json.dumps(original), encoding="utf-8")
    with pytest.raises(ValueError, match="hash verification failed"):
        build_wp3a_geometry_adapter(copied)

    bad_schema = tmp_path / "bad_schema.json"
    bad_schema.write_text(
        json.dumps({"schema": "wrong.schema.v1", "live_ego_pose": {}}),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="schema mismatch"):
        load_wp3a_live_ego_pose(bad_schema)

    unknown_pose = tmp_path / "unknown_pose.json"
    unknown_pose.write_text(
        json.dumps(
            {
                "schema": WP3A_GEOMETRY_ADAPTER_SCHEMA,
                "live_ego_pose": {
                    "status": "UNKNOWN_MISSING_LIVE_EGO_STATE",
                    "unknown_fields": ["live_ego_state"],
                },
            }
        ),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="not available"):
        load_wp3a_live_ego_pose(unknown_pose)


def _monkeypatch_single_pose(monkeypatch, pose=REFERENCE_POSE):
    monkeypatch.setattr(
        bsd,
        "_generate_pose_records",
        lambda **kwargs: [_pose_record(pose)],
    )


def test_replay_default_pose_is_historical_and_wp3a_pose_override_is_explicit(
    monkeypatch, tmp_path
):
    _monkeypatch_single_pose(monkeypatch)
    adapter_path = tmp_path / "geometry_adapter.json"
    write_wp3a_geometry_adapter(WP3A_RUN_DIR, adapter_path)

    alignment_result = json.loads(
        (LOOP09_DIR / "alignment" / "result.json").read_text("utf-8")
    )
    historical = alignment_result["final_state"]

    # Default path: historical LOOP-09 pose, no WP3-A input.
    default_calls = []
    default_result = run_loop09_wp2_r2_offline_replay(
        LOOP09_DIR,
        LOOP11_DIR,
        baseline_replay_path=WP2_R1_REPLAY,
        now_utc=STALE_NOW,
        max_generated_per_pose=8,
        max_evaluated_per_pose=3,
        entry_qualification_fn=_simple_qualification(
            record_calls=default_calls
        ),
    )
    default_pose = default_result["inputs"]["current_pose"]
    assert default_pose["source"] == "HISTORICAL_LOOP09_ALIGNMENT_FINAL_STATE"
    assert default_pose["x"] == pytest.approx(float(historical["x"]))
    assert default_pose["y"] == pytest.approx(float(historical["y"]))
    assert default_pose["yaw_rad"] == pytest.approx(
        float(historical["yaw_rad"])
    )
    assert default_result["inputs"]["input_lineage"][
        "historical_replay_input"
    ]["used_as_current_pose"] is True
    assert default_result["input_lineage"]["wp3a_live_snapshot_input"][
        "available"
    ] is False
    assert default_result["inputs"]["obstacle_geometry"]["status"] == "MISSING"
    assert default_result["final_decision"][
        "entry_qualification_invocation_count"
    ] == 0
    assert default_calls == []

    # WP3-A live snapshot input path (offline counterfactual evaluation).
    wp3a_calls = []
    wp3a_result = run_loop09_wp2_r2_offline_replay(
        LOOP09_DIR,
        LOOP11_DIR,
        baseline_replay_path=WP2_R1_REPLAY,
        now_utc=STALE_NOW,
        obstacle_probe_path=adapter_path,
        pose_input_path=adapter_path,
        max_generated_per_pose=8,
        max_evaluated_per_pose=3,
        entry_qualification_fn=_simple_qualification(
            record_calls=wp3a_calls
        ),
    )
    current = wp3a_result["inputs"]["current_pose"]
    assert current["source"] == "WP3A_LIVE_EGO_SNAPSHOT"
    assert current["x"] == pytest.approx(-4.200021)
    assert current["y"] == pytest.approx(-11.70131)
    assert current["yaw_rad"] == pytest.approx(math.radians(-90.000114))
    # Historical pose remains clearly labelled and is not silently replaced.
    assert wp3a_result["inputs"]["loop09_alignment_final_state"]["x"] == (
        pytest.approx(float(historical["x"]))
    )
    lineage = wp3a_result["input_lineage"]
    assert lineage["evaluation_mode"] == "OFFLINE_COUNTERFACTUAL_EVALUATION"
    assert lineage["offline_counterfactual"] is True
    assert lineage["live_execution_ready"] is False
    assert lineage["historical_replay_input"]["used_as_current_pose"] is False
    assert lineage["wp3a_live_snapshot_input"][
        "used_as_current_pose"
    ] is True
    assert lineage["wp3a_live_snapshot_input"]["role"] == (
        "WP3A_LIVE_SNAPSHOT_INPUT"
    )
    assert wp3a_result["inputs"]["pose_domain"][
        "current_pose_source"
    ] == "WP3A_LIVE_EGO_SNAPSHOT"
    assert wp3a_result["inputs"]["pose_domain"]["matches_loop09_count"] is False

    geometry = wp3a_result["inputs"]["obstacle_geometry"]
    assert geometry["status"] == "PROVIDED"
    assert geometry["point_count"] == 29
    assert geometry["source"] == str(adapter_path)
    assert all(
        candidate["clearance"]["status"] != "UNKNOWN"
        for candidate in wp3a_result["candidates"]
    ) or not wp3a_result["candidates"]
    assert wp3a_calls
    assert len(wp3a_calls[0]["obstacle_points"]) == 29
    assert wp3a_result["entry_qualification_summary"][
        "invocation_count"
    ] == len(wp3a_calls)
    assert wp3a_result["final_decision"][
        "entry_qualification_invocation_count"
    ] == len(wp3a_calls)
    assert not any(
        "entry_obstacle_geometry_missing" in (candidate.get("entry_evaluation") or {}).get("reasons", ())
        for candidate in wp3a_result["candidates"]
    )
    assert wp3a_result["real_carla_motion_executed"] is False
    assert wp3a_result["agent_kernel_called"] is False
    assert wp3a_result["calibration_freshness"]["production_fresh"] is False
    assert wp3a_result["calibration_freshness"]["live_eligible"] is False
    assert wp3a_result["calibration_freshness"]["freshness_status"] == "STALE"
    assert wp3a_result["final_decision"]["execution_ready"] is False


def test_selector_is_invoked_only_when_obstacle_geometry_is_provided(
    monkeypatch, tmp_path
):
    _monkeypatch_single_pose(monkeypatch)
    adapter_path = tmp_path / "geometry_adapter.json"
    write_wp3a_geometry_adapter(WP3A_RUN_DIR, adapter_path)

    selector_calls = []

    def fake_selector(**kwargs):
        selector_calls.append(dict(kwargs))
        pose = tuple(float(value) for value in kwargs["actual_pose"])
        forward = (math.cos(pose[2]), math.sin(pose[2]))
        route = SimpleNamespace(
            points=(
                (pose[0], pose[1]),
                (pose[0] + forward[0] * 1.0, pose[1] + forward[1] * 1.0),
            ),
            source="TEST_FAKE_SELECTOR",
            route_hash="fake-route-hash",
        )
        audit = {
            "ok": True,
            "execution_ready": True,
            "reasons": [],
            "reachability": {
                "overall_reachability": "FEASIBLE_CLOSED_LOOP",
            },
            "candidate_selection": {
                "status": "SELECTED",
                "selected_candidate_id": "ENTRY_CANDIDATE_1",
                "counts": {
                    "generated": 3,
                    "validated": 2,
                    "rejected": 1,
                    "unknown": 0,
                    "not_executable": 0,
                },
                "reasons": [],
            },
        }
        return route, audit

    monkeypatch.setitem(
        lor.ENTRY_ROUTE_SELECTORS,
        ("bay03", "park_slot"),
        fake_selector,
    )

    # Missing obstacle geometry: selector must not be invoked (old fail-closed).
    missing_calls = []
    missing_result = run_loop09_wp2_r2_offline_replay(
        LOOP09_DIR,
        LOOP11_DIR,
        baseline_replay_path=WP2_R1_REPLAY,
        now_utc=STALE_NOW,
        pose_input_path=adapter_path,
        max_generated_per_pose=8,
        max_evaluated_per_pose=3,
        entry_qualification_fn=_simple_qualification(
            record_calls=missing_calls, call_selector=True
        ),
    )
    assert missing_result["inputs"]["obstacle_geometry"]["status"] == "MISSING"
    assert missing_result["entry_route_selector"]["invocation_count"] == 0
    assert missing_result["entry_qualification_summary"][
        "invocation_count"
    ] == 0
    assert selector_calls == []

    # Adapter geometry: selector is invoked and its decision is recorded.
    provided_calls = []
    provided_result = run_loop09_wp2_r2_offline_replay(
        LOOP09_DIR,
        LOOP11_DIR,
        baseline_replay_path=WP2_R1_REPLAY,
        now_utc=STALE_NOW,
        obstacle_probe_path=adapter_path,
        pose_input_path=adapter_path,
        max_generated_per_pose=8,
        max_evaluated_per_pose=3,
        entry_qualification_fn=_simple_qualification(
            record_calls=provided_calls, call_selector=True
        ),
    )
    selector_summary = provided_result["entry_route_selector"]
    assert selector_summary["invocation_count"] == len(selector_calls) >= 1
    assert selector_summary["selector_key"] == ["bay03", "park_slot"]
    assert selector_summary["output_decision_counts"] == {"SELECTED": len(selector_calls)}
    assert selector_summary["output_execution_ready_count"] == len(
        selector_calls
    )
    assert selector_summary["input_candidate_count_totals"] == {
        "generated": 3 * len(selector_calls),
        "validated": 2 * len(selector_calls),
        "rejected": 1 * len(selector_calls),
        "unknown": 0,
        "not_executable": 0,
    }
    first_invocation = selector_summary["invocations"][0]
    assert first_invocation["start_pose"] == [
        -4.0,
        -17.19,
        round(-math.pi / 2.0, 6),
    ]
    assert first_invocation["obstacle_point_count"] == 29
    assert first_invocation["input_generated_candidate_count"] == 3
    assert first_invocation["output_decision"] == "SELECTED"
    assert first_invocation["output_selected_candidate_id"] == (
        "ENTRY_CANDIDATE_1"
    )
    assert provided_result["final_decision"][
        "entry_route_selector_invocation_count"
    ] == len(selector_calls)
    assert provided_result["final_decision"][
        "entry_qualification_invocation_count"
    ] == len(provided_calls)
    assert len(selector_calls[0]["obstacle_points"]) == 29
    assert provided_result["stage_candidate_counts"][
        "entry_qualification"
    ]["evaluation_invoked"] >= 1
    assert provided_result["candidates"]
    for candidate in provided_result["candidates"]:
        assert candidate["entry_evaluation"]["invoked"] is True
        assert candidate["clearance"]["status"] != "UNKNOWN"
    assert provided_result["final_decision"]["execution_ready"] is False
    assert provided_result["real_carla_motion_executed"] is False
