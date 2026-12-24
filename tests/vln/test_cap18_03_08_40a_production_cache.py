"""CAP-18.03-08-40A: production deterministic cache activation tests."""

from __future__ import annotations

import copy
import importlib.util
import json
import math
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import entry_maneuvers as em
from vln.carla.deterministic_cache import (
    cache_disabled,
    current_cache,
    deterministic_cache_scope,
)
from vln.carla.entry_route import route_geometry_audit
from vln.carla.entry_scene import bay03_entry_route
from vln.carla.evidence_deadline import (
    EvidenceDeadlineExpired,
    build_evidence_deadline,
    evidence_deadline_scope,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.parking.alignment import alignment_authorization_from_metadata
from vln.parking.entry import EntryBudget, EntryRoute, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
FAR_BAY = ((90.0, 90.0), (95.0, 90.0), (95.0, 95.0), (90.0, 95.0))
FIXED_POSE = (-4.0, -17.2, math.radians(-90.0))


def _load_test_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


CAP08 = _load_test_module(
    "cap40a_alignment_recovery_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_08_alignment_recovery.py",
)


def _target() -> SimpleNamespace:
    return SimpleNamespace(
        task_id="cap07b-03",
        target_id="bay03",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=FAR_BAY,
        tolerances=SimpleNamespace(
            stop_speed_mps=0.05,
            obstacle_clearance_m=0.20,
            boundary_clearance_m=0.10,
        ),
        entry_xy=(0.0, -21.0),
        reference_xy=(0.0, 0.0),
        reference_heading_rad=0.0,
        approach_terminal_xy=(0.0, 0.0),
        source="cap40a offline fixture",
    )


def _real_route():
    route, audit = bay03_entry_route(
        task_id="cap40a-production",
        actual_pose=FIXED_POSE,
        obstacle_points=FAR_OBSTACLES,
    )
    return route, audit


def _staging_result():
    return {
        "status": "EXECUTABLE_STAGING_FOUND",
        "poses_checked": 1,
        "executable_pose_count": 1,
        "candidates": [
            {
                "pose": {"x": 0.5, "y": 0.0, "yaw_deg": 0.0},
                "candidate_id": "CAP40A_CAND",
                "family": "TEST",
                "required_steer_deg": 5.0,
                "route_length_m": 9.0,
                "distance_from_current_m": 1.0,
                "margins": {},
                "heading_delta_deg": 0.0,
            }
        ],
        "candidates_returned": 1,
        "candidate_capacity": None,
        "candidates_truncated": False,
        "selector_invocations": 1,
        "rejections": [],
        "rejected_pose_count": 0,
        "search_bounds": {},
    }


def _selection_result():
    metrics = {
        "schema": "vln.carla.joint_staging_feasibility.v1",
        "status": "NOMINAL_ONLY",
        "robust": False,
        "selected": None,
        "robust_candidates": [],
    }
    return SimpleNamespace(
        status="NOMINAL_ONLY",
        robust=False,
        termination_reason="no_robust_candidate",
        robust_candidates=(),
        selected=None,
        evaluations=(),
        compensated_evaluations=(),
        stats={},
        evidence_gate={},
        to_metadata=lambda: dict(metrics),
    )


_UNSET = object()


def _valid_authorization(
    target,
    *,
    task_id: str = "cap07b-03",
    expires_at: str = "2099-01-01T00:00:00+00:00",
    revoked: bool = False,
):
    identity = {
        "task_id": task_id,
        "target_id": target.target_id,
        "bay_id": target.bay_id,
        "slot_node_id": target.slot_node_id,
        "approach_node_id": target.approach_node_id,
    }
    metadata = {
        "schema": "vln.parking.alignment_authorization.v1",
        "authorization_id": "a" * 64,
        "entry_authorization_id": "b" * 64,
        "entry_observation_image_hashes": ["hash-a", "hash-b"],
        "decision": "ALIGNMENT_AUTHORIZED",
        "reason": "cap40a fixture",
        "created_at": "2026-01-01T00:00:00+00:00",
        "expires_at": expires_at,
        "consumed_at": "2026-01-01T00:00:01+00:00",
        "revoked": revoked,
        "stage_scope": "ALIGNMENT",
        "permits_alignment": True,
        "permits_entry": False,
        "permits_parking_arc": False,
        "executes_motion": False,
        "single_use": True,
        "budget": {
            "max_rounds": 4,
            "max_phase_distance_m": 1.3,
            "max_total_distance_m": 6.0,
            "max_phase_sim_seconds": 25.0,
            "reverse_speed_cap_mps": 0.15,
            "forward_speed_cap_mps": 0.12,
        },
        "target_definition": dict(identity),
        **identity,
    }
    return alignment_authorization_from_metadata(metadata)


def _run_recovery(
    align03,
    monkeypatch,
    out_dir: Path,
    *,
    authorization=_UNSET,
    probe=None,
    disable_cache=False,
):
    probe = probe if probe is not None else {}
    session, ego = CAP08._session(align03, dx=0.0)
    target = _target()
    if authorization is _UNSET:
        authorization = _valid_authorization(target)
    evidence = SimpleNamespace(
        support_envelope_deg=31.0,
        source_id="cap40a_fixture",
        captured_at=datetime.now(timezone.utc).isoformat(),
    )

    def fake_evaluate(*args, **kwargs):
        captured = datetime.now(timezone.utc).isoformat()
        return SimpleNamespace(
            valid=True,
            live_eligible=True,
            reasons=(),
            captured_at=captured,
            max_age_s=1800.0,
            policy_id="cap40a-fixture-policy",
            to_metadata=lambda: {
                "valid": True,
                "live_eligible": True,
                "reasons": [],
            },
        )

    monkeypatch.setattr(
        align03,
        "_fresh_steering_evidence",
        lambda **kwargs: (evidence, {"source": "cap40a_fixture"}),
    )
    monkeypatch.setattr(
        align03, "evaluate_steering_evidence_validity", fake_evaluate
    )

    def builder_stub(**kwargs):
        probe["builder_cache"] = current_cache()
        probe["builder_episode_id"] = (
            None
            if current_cache() is None
            else current_cache().episode_id
        )
        probe["builder_calls"] = probe.get("builder_calls", 0) + 1
        probe["initial_hits"] = (
            None
            if current_cache() is None
            else current_cache().stats["hits"]
        )
        probe["initial_entries"] = (
            None
            if current_cache() is None
            else current_cache().stats["entries"]
        )
        route, audit = _real_route()
        probe["route"] = route
        second_audit = route_geometry_audit(route)
        probe["audit_equal"] = audit == second_audit
        if probe.get("probe_obstacles"):
            cache = current_cache()
            before = copy.deepcopy(
                cache.stats["by_namespace"].get(
                    "route_geometry_audit", {"hits": 0, "misses": 0}
                )
            )
            changed = EntryRoute(
                **{
                    **route.__dict__,
                    "obstacle_points": ((12.0, 12.0), (13.0, 12.0)),
                }
            )
            route_geometry_audit(changed)
            after = copy.deepcopy(
                cache.stats["by_namespace"]["route_geometry_audit"]
            )
            probe["obstacle_delta"] = {
                "hits": after["hits"] - before["hits"],
                "misses": after["misses"] - before["misses"],
                "hash_unchanged": changed.route_hash == route.route_hash,
            }
        if probe.get("probe_tolerances"):
            cache = current_cache()
            before = copy.deepcopy(
                cache.stats["by_namespace"].get(
                    "route_geometry_audit", {"hits": 0, "misses": 0}
                )
            )
            changed = EntryRoute(
                **{
                    **route.__dict__,
                    "tolerances": EntryTolerances(obstacle_clearance_m=0.21),
                }
            )
            route_geometry_audit(changed)
            after = copy.deepcopy(
                cache.stats["by_namespace"]["route_geometry_audit"]
            )
            probe["tolerance_delta"] = {
                "hits": after["hits"] - before["hits"],
                "misses": after["misses"] - before["misses"],
            }
        if probe.get("probe_tracking_preview"):
            first = em._tracking_preview(
                route,
                route.start_pose,
                tolerances=EntryTolerances(),
                budget=EntryBudget(),
            )
            second = em._tracking_preview(
                route,
                route.start_pose,
                tolerances=EntryTolerances(),
                budget=EntryBudget(),
            )
            probe["tracking_preview_equal"] = first == second
        return route, audit

    def staging_stub(**kwargs):
        probe["staging_cache"] = current_cache()
        probe["staging_episode_id"] = (
            None
            if current_cache() is None
            else current_cache().episode_id
        )
        probe["staging_calls"] = probe.get("staging_calls", 0) + 1
        if probe.get("raise_in_staging"):
            raise RuntimeError("cap40a staging failure")
        return _staging_result()

    def selection_stub(**kwargs):
        probe["selection_cache"] = current_cache()
        probe["selection_episode_id"] = (
            None
            if current_cache() is None
            else current_cache().episode_id
        )
        probe["selection_calls"] = probe.get("selection_calls", 0) + 1
        return _selection_result()

    monkeypatch.setitem(
        align03.ENTRY_ROUTE_SELECTORS,
        (target.bay_id, target.slot_node_id),
        builder_stub,
    )
    monkeypatch.setattr(
        align03, "find_executable_entry_staging_pose", staging_stub
    )
    monkeypatch.setattr(align03, "select_robust_staging", selection_stub)
    if disable_cache:
        real_scope = deterministic_cache_scope

        def disabled_scope(episode_id, **kwargs):
            kwargs.pop("enabled", None)
            return real_scope(episode_id, enabled=False, **kwargs)

        monkeypatch.setattr(
            align03, "deterministic_cache_scope", disabled_scope
        )

    result = align03._execute_wide_reposition_recovery(
        session=session,
        ego=ego,
        target=target,
        binding=None,
        authorization=authorization,
        out_dir=out_dir,
        measurement=SimpleNamespace(x=0.0, y=0.0, yaw_rad=0.0),
        state={"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
        samples=[],
        collision_events=[],
        round_records=[],
        all_trace_poses=[],
        host_client=None,
        bridge=CAP08._FakeBridge(),
        alignment_handler=lambda permit: {},
        max_attempts=1,
        region_margin_m=0.0,
        max_lateral_worsening_m=None,
    )
    return result, probe


def _expired_authorization(align03):
    metadata = {
        "schema": "vln.parking.alignment_authorization.v1",
        "authorization_id": "a" * 64,
        "task_id": align03.TASK_ID,
        "target_id": "bay03",
        "bay_id": "bay03",
        "slot_node_id": "park_slot",
        "approach_node_id": "park_entry",
        "entry_authorization_id": "b" * 64,
        "entry_observation_image_hashes": ["hash-a", "hash-b"],
        "decision": "ALIGNMENT_AUTHORIZED",
        "reason": "cap40a expired authorization fixture",
        "created_at": "2026-01-01T00:00:00+00:00",
        "expires_at": "2026-01-01T00:01:00+00:00",
        "consumed_at": "2026-01-01T00:00:01+00:00",
        "revoked": False,
        "budget": {
            "max_rounds": 4,
            "max_phase_distance_m": 1.3,
            "max_total_distance_m": 6.0,
            "max_phase_sim_seconds": 25.0,
            "reverse_speed_cap_mps": 0.15,
            "forward_speed_cap_mps": 0.12,
        },
        "target_definition": {
            "task_id": align03.TASK_ID,
            "target_id": "bay03",
            "bay_id": "bay03",
            "slot_node_id": "park_slot",
            "approach_node_id": "park_entry",
        },
    }
    authorization = alignment_authorization_from_metadata(metadata)
    assert authorization.is_expired()
    assert not authorization.is_active(
        task_id=align03.TASK_ID,
        target_id="bay03",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
    )
    return authorization


def test_production_recovery_entrypoint_creates_active_episode_cache_context(
    monkeypatch, tmp_path
):
    with CAP08._load_align("cap40a_cache_context") as align03:
        probe = {}
        result, probe = _run_recovery(
            align03, monkeypatch, tmp_path, probe=probe
        )

    assert current_cache() is None
    assert probe["builder_cache"] is not None
    assert probe["builder_cache"] is probe["staging_cache"]
    assert probe["builder_cache"] is probe["selection_cache"]
    assert probe["builder_episode_id"] == probe["staging_episode_id"]
    assert probe["builder_episode_id"] == probe["selection_episode_id"]
    assert "entry-recovery" in probe["builder_episode_id"]
    assert result["reason"] == "no_robust_staging:NOMINAL_ONLY"
    record = result["record"]
    assert record["deterministic_cache_enabled"] is True
    assert record["deterministic_cache_episode_id"] == probe["builder_episode_id"]
    assert record["deterministic_cache"]["episode_id"] == probe["builder_episode_id"]
    assert record["deterministic_cache"]["hits"] >= 1
    assert record["deterministic_cache"]["misses"] >= 1
    stats_path = tmp_path / "reposition_cache_stats.json"
    assert stats_path.is_file()
    assert json.loads(stats_path.read_text())["episode_id"] == (
        probe["builder_episode_id"]
    )


def test_production_repeated_deterministic_computation_produces_cache_hit(
    monkeypatch, tmp_path
):
    with CAP08._load_align("cap40a_cache_hit") as align03:
        probe = {
            "probe_tracking_preview": True,
        }
        result, probe = _run_recovery(
            align03, monkeypatch, tmp_path, probe=probe
        )
    assert probe["audit_equal"] is True
    assert probe["tracking_preview_equal"] is True
    cache_stats = result["record"]["deterministic_cache"]
    route_stats = cache_stats["by_namespace"]["route_geometry_audit"]
    preview_stats = cache_stats["by_namespace"]["tracking_preview"]
    assert route_stats["hits"] >= 1
    assert route_stats["misses"] >= 1
    assert preview_stats["hits"] >= 1
    assert preview_stats["misses"] >= 1
    assert cache_stats["hits"] >= 2


def test_production_changed_obstacle_geometry_produces_cache_miss(
    monkeypatch, tmp_path
):
    with CAP08._load_align("cap40a_cache_obstacles") as align03:
        probe = {"probe_obstacles": True}
        result, probe = _run_recovery(
            align03, monkeypatch, tmp_path, probe=probe
        )
    delta = probe["obstacle_delta"]
    assert delta["hash_unchanged"] is True
    assert delta["hits"] == 0
    assert delta["misses"] == 1
    assert result["record"]["deterministic_cache"]["misses"] >= 2


def test_production_changed_tolerances_produces_cache_miss(
    monkeypatch, tmp_path
):
    with CAP08._load_align("cap40a_cache_tolerances") as align03:
        probe = {"probe_tolerances": True}
        result, probe = _run_recovery(
            align03, monkeypatch, tmp_path, probe=probe
        )
    delta = probe["tolerance_delta"]
    assert delta["hits"] == 0
    assert delta["misses"] == 1
    assert result["record"]["deterministic_cache"]["misses"] >= 2


def test_production_different_episodes_cannot_share_cache_entries(
    monkeypatch, tmp_path
):
    with CAP08._load_align("cap40a_cache_episodes") as align03:
        probe1 = {}
        result1, probe1 = _run_recovery(
            align03, monkeypatch, tmp_path / "episode-1", probe=probe1
        )
        probe2 = {}
        result2, probe2 = _run_recovery(
            align03, monkeypatch, tmp_path / "episode-2", probe=probe2
        )
    assert probe1["builder_cache"] is not probe2["builder_cache"]
    assert probe1["builder_episode_id"] != probe2["builder_episode_id"]
    # Neither episode starts with entries/hits from the other episode.
    assert probe1["initial_hits"] == 0
    assert probe1["initial_entries"] == 0
    assert probe2["initial_hits"] == 0
    assert probe2["initial_entries"] == 0
    assert probe1["builder_cache"].stats["hits"] >= 1
    assert probe2["builder_cache"].stats["hits"] >= 1
    assert result1["record"]["deterministic_cache_episode_id"] != (
        result2["record"]["deterministic_cache_episode_id"]
    )
    # Each episode's cache accumulated its own local entries only.
    assert probe1["builder_cache"].stats["entries"] > 0
    assert probe2["builder_cache"].stats["entries"] > 0


def test_expired_evidence_remains_expired_after_cache_hit():
    route, _ = _real_route()
    captured = datetime(2026, 12, 16, 3, 0, 0, tzinfo=timezone.utc)
    deadline = build_evidence_deadline(
        extra_sources=[
            {
                "name": "steering",
                "captured_at": captured.isoformat(),
                "max_age_s": 1800.0,
            }
        ]
    )
    now = [captured + timedelta(seconds=10.0)]
    clock = lambda: now[0]  # noqa: E731
    with deterministic_cache_scope("cap40a-expired-evidence") as cache:
        with evidence_deadline_scope(deadline, clock):
            route_geometry_audit(route)  # populate fresh
            route_geometry_audit(route)  # cache hit while fresh
        assert cache.stats["hits"] == 1
        now[0] = captured + timedelta(seconds=1800.5)
        with evidence_deadline_scope(deadline, clock):
            with pytest.raises(EvidenceDeadlineExpired):
                route_geometry_audit(route)
        # Rejected at deadline gate before the cached value is returned.
        assert cache.stats["hits"] == 1
    assert current_cache() is None


def test_expired_authorization_blocks_production_recovery_execution(
    monkeypatch, tmp_path
):
    with CAP08._load_align("cap40a_expired_auth") as align03:
        authorization = _expired_authorization(align03)
        called = {"execution": False}

        def refuse_execution(**kwargs):
            called["execution"] = True
            raise AssertionError("expired authorization must block execution")

        monkeypatch.setattr(
            align03, "execute_reposition_plan", refuse_execution
        )
        probe = {}
        result, probe = _run_recovery(
            align03,
            monkeypatch,
            tmp_path,
            authorization=authorization,
            probe=probe,
        )

    assert result["ok"] is False
    assert result["reason"] == "alignment_authorization_inactive"
    assert result["record"]["authorization_gate"] == "pre_planning"
    assert probe.get("builder_calls", 0) == 0
    assert probe.get("staging_calls", 0) == 0
    assert probe.get("selection_calls", 0) == 0
    assert called["execution"] is False
    assert current_cache() is None


def test_production_recovery_exception_clears_cache_context(
    monkeypatch, tmp_path
):
    with CAP08._load_align("cap40a_cache_exception") as align03:
        probe = {"raise_in_staging": True}
        with pytest.raises(RuntimeError, match="cap40a staging failure"):
            _run_recovery(
                align03, monkeypatch, tmp_path, probe=probe
            )
    assert current_cache() is None
    assert probe["builder_cache"] is not None
    # The cache scope still persisted its stats on exceptional exit.
    assert (tmp_path / "reposition_cache_stats.json").is_file()
    assert (
        json.loads(
            (tmp_path / "reposition_cache_stats.json").read_text()
        )["episode_id"]
        == probe["builder_episode_id"]
    )


def test_cache_disabled_production_execution_preserves_behavior(
    monkeypatch, tmp_path
):
    with CAP08._load_align("cap40a_cache_disabled") as align03:
        probe = {}
        result, probe = _run_recovery(
            align03,
            monkeypatch,
            tmp_path,
            probe=probe,
            disable_cache=True,
        )
    assert current_cache() is None
    assert probe["builder_cache"] is None
    assert probe["staging_cache"] is None
    assert probe["selection_cache"] is None
    assert result["reason"] == "no_robust_staging:NOMINAL_ONLY"
    assert result["record"]["deterministic_cache_enabled"] is False
    cache_stats = result["record"]["deterministic_cache"]
    assert cache_stats["enabled"] is False
    assert cache_stats["hits"] == 0
    assert cache_stats["misses"] == 0
    assert cache_stats["entries"] == 0
    # No instrumentation record claims a cache hit in disabled mode.
    records = [
        json.loads(line)
        for line in (tmp_path / "reposition_performance.jsonl")
        .read_text()
        .splitlines()
    ]
    route_records = [
        item
        for item in records
        if item["operation"] == "route_geometry_audit"
    ]
    assert route_records
    assert all(item["cache_hit"] is False for item in route_records)


def test_production_instrumentation_distinguishes_no_cache_hit_and_miss(
    monkeypatch, tmp_path
):
    with CAP08._load_align("cap40a_cache_instrumentation") as align03:
        probe = {}
        result, probe = _run_recovery(
            align03, monkeypatch, tmp_path, probe=probe
        )
    records = [
        json.loads(line)
        for line in (tmp_path / "reposition_performance.jsonl")
        .read_text()
        .splitlines()
    ]
    route_records = [
        item
        for item in records
        if item["operation"] == "route_geometry_audit"
    ]
    assert any(
        item["cache_hit"] is True and item["result"] == "cache_hit"
        for item in route_records
    )
    assert any(
        item["cache_hit"] is False and item["result"] == "computed"
        for item in route_records
    )
    assert result["record"]["performance"]["total_records"] > 0
