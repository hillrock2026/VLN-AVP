"""CAP-18.03-08-39-D2: evidence deadline, deterministic cache and performance tests."""

from __future__ import annotations

import copy
import math
from datetime import datetime, timedelta, timezone
from types import SimpleNamespace

import pytest

from vln.carla import entry_maneuvers as em
from vln.carla import joint_staging_feasibility as joint
from vln.carla.deterministic_cache import (
    CACHE_ALGORITHM_VERSION,
    DeterministicCache,
    cache_disabled,
    current_cache,
    deterministic_cache_scope,
)
from vln.carla.entry_maneuvers import find_executable_entry_staging_pose
from vln.carla.entry_reachability import (
    ClosedLoopEvidence,
    DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
    SteeringEvidenceExpectation,
)
from vln.carla.entry_route import route_geometry_audit
from vln.carla.entry_scene import bay03_entry_route
from vln.carla.evidence_deadline import (
    EvidenceDeadlineExpired,
    active_deadline_snapshot,
    build_evidence_deadline,
    deadline_snapshot,
    evidence_deadline_scope,
    raise_if_active_deadline_expired,
)
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.performance_instrumentation import (
    PerformanceRecorder,
    active_recorder,
    fingerprint_payload,
    performance_scope,
    traced_operation,
)
from vln.parking.entry import EntryBudget, EntryRoute, EntryTolerances

BASE = datetime(2026, 12, 16, 3, 0, 0, tzinfo=timezone.utc)
CAPTURED = BASE - timedelta(seconds=178.0)
POSE = (0.0, 0.0, math.radians(90.0))
CURRENT = (-4.0633, -17.1743, math.radians(-89.7112))
STAGING_POSE = (-3.4, -16.19, math.radians(-90.0))
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))


def _evidence(captured=CAPTURED, *, window_last=None, max_phase_age_s=None):
    low = 0.7899152161911336
    evidence = ClosedLoopEvidence(
        source_id="paired_telemetry_analysis",
        provenance=("run-01",),
        quality="REAL_CARLA_INFERRED_FROM_YAW",
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.10, 0.15),
        sample_count=341,
        high_command_sample_count=66,
        response_ratio_low=low,
        response_ratio_median=low,
        response_ratio_high=low,
        max_observed_command=0.757488,
        notes="D2 test",
        scope_notes="offline",
        captured_at=captured.isoformat(),
        source_episode_id="run-01",
        source_telemetry_ref="alignment/kernel_bridge_transactions.live.jsonl",
        measurement_method="delta_eff = atan(wheelbase * yaw_rate / speed)",
        support_envelope_deg=31.991566255740914,
    )
    if window_last is not None:
        object.__setattr__(
            evidence,
            "phase_qualification",
            {
                "schema": "vln.carla.motion_phase_qualification.v1",
                "max_phase_age_s": max_phase_age_s or 1800.0,
                "qualified_capture_window": {
                    "first_utc": (
                        window_last - timedelta(seconds=5)
                    ).isoformat(),
                    "last_utc": window_last.isoformat(),
                },
            },
        )
    return evidence


def _row(pose=STAGING_POSE, candidate_id="NOMINAL"):
    return {
        "pose": {
            "x": pose[0],
            "y": pose[1],
            "yaw_deg": math.degrees(pose[2]),
        },
        "candidate_id": candidate_id,
        "family": "FAKE",
        "production_route_hash": f"route-{candidate_id}",
        "route_length_m": 8.5,
        "predicted_executed_clearance_m": 0.30,
        "min_obstacle_clearance_m": 0.30,
        "required_steer_deg": 26.0,
        "margins": {"steer_margin_deg": 14.0},
        "start_heading_error_deg": 0.3,
        "start_offset_m": 0.0,
        "execution_ready": True,
        "overall_reachability": "FEASIBLE_CLOSED_LOOP",
    }


def _fake_route(pose):
    from vln.parking.entry import entry_route_hash
    from vln.carla.route_control import cumulative_lengths
    from vln.carla.entry_route import build_segments

    x, y, yaw = pose
    forward = (math.cos(yaw), math.sin(yaw))
    points = [
        (x, y),
        (x + forward[0] * 1.0, y + forward[1] * 1.0),
        (x + forward[0] * 2.0, y + forward[1] * 2.0),
        (x + forward[0] * 3.0, y + forward[1] * 3.0),
    ]
    points = tuple(points)
    cumulative = tuple(cumulative_lengths(points))
    segments = build_segments(
        points,
        cumulative,
        max_segment_distance_m=4.2,
        target_heading_rad=yaw,
    )
    route_hash = entry_route_hash(
        points=points,
        segments=segments,
        target_pose=points[-1],
        target_heading_rad=yaw,
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
    )
    return EntryRoute(
        task_id="cap18-03-08-39-d2",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        start_pose=pose,
        points=points,
        cumulative=cumulative,
        segments=segments,
        target_pose=points[-1],
        target_heading_rad=yaw,
        bay_polygon=tuple(BAY03_POLYGON),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=EntryTolerances(),
        route_hash=route_hash,
        route_id=f"bay03-entry-{route_hash[:12]}",
        source="cap18-03-08-39-d2 test route",
    )


def _fake_audit(*, clearance=0.30, selected=True):
    return {
        "ok": selected,
        "candidate_selection": {
            "status": "SELECTED" if selected else "INFEASIBLE",
            "selected": (
                {"candidate_id": "FAKE", "family": "FAKE"} if selected else None
            ),
            "reasons": [] if selected else ["no_feasible_executable_entry_candidate"],
        },
        "execution_ready": selected,
        "reachability": {
            "overall_reachability": (
                "FEASIBLE_CLOSED_LOOP" if selected else "INFEASIBLE"
            ),
            "execution_ready": selected,
            "required_command": 0.6,
            "support_envelope_deg": 32.0,
            "reasons": [] if selected else ["no_feasible_executable_entry_candidate"],
        },
        "turn": {
            "max_required_steer_deg": 26.6,
            "min_radius_m": 6.0,
            "max_steer_deg": 45.0,
        },
        "min_obstacle_clearance_m": clearance,
        "terminal_footprint_inside_bay": True,
        "corridor_violations": 0,
        "planned_max_wall_penetration_m": 0.10,
        "local_curvature_required_steer_deg": 26.6,
        "tracking_preview": {
            "ok": selected,
            "max_cross_track_m": 0.05,
            "min_obstacle_clearance_m": clearance,
            "reached_route_end": True,
            "route_deviation_m": 0.5,
        },
    }


def _planner(*, ok=True):
    maneuver = SimpleNamespace(
        maneuver_id="FORWARD_S_CURVE_TEST",
        topology="FORWARD_S_CURVE",
        gear_sequence=("REVERSE", "FORWARD"),
        path_length_m=3.3,
    )
    selected = SimpleNamespace(
        maneuver=maneuver,
        endpoint_position_error_m=0.0,
        endpoint_heading_error_deg=0.2,
        min_obstacle_clearance_m=0.30,
        remaining_budget_m=5.0,
    )
    plan = SimpleNamespace(
        ok=ok,
        status="FEASIBLE" if ok else "INFEASIBLE",
        reasons=() if ok else ("no_feasible",),
        selected=selected if ok else None,
    )
    return lambda **kwargs: plan


def _validity(evidence):
    from vln.carla.entry_reachability import evaluate_steering_evidence_validity

    return evaluate_steering_evidence_validity(evidence)


# ---------------------------------------------------------------------------
# WP2: evidence deadline semantics
# ---------------------------------------------------------------------------


def test_policy_ttl_is_unchanged():
    assert DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY.max_age_s == 1800.0


def test_deadline_uses_earliest_source_and_strict_expiry_boundary():
    evidence = _evidence(
        window_last=CAPTURED - timedelta(seconds=100),
    )
    validity = SimpleNamespace(
        captured_at=CAPTURED,
        max_age_s=1800.0,
        policy_id="policy.v2",
    )
    deadline = build_evidence_deadline(validity=validity, evidence=evidence)
    assert deadline.has_deadline
    # earliest source = phase qualification window last_utc + 1800 s
    expected = CAPTURED - timedelta(seconds=100) + timedelta(seconds=1800.0)
    assert deadline.deadline_utc == expected
    assert len(deadline.sources) >= 2
    # age == max_age_s remains eligible (matches validity policy)
    assert deadline.expired(expected) is False
    assert deadline.expired(expected + timedelta(microseconds=1)) is True
    assert deadline.expired_sources(expected + timedelta(microseconds=1)) == (
        "phase_qualification_window",
    )


def test_any_expired_source_expires_deadline():
    evidence = _evidence(window_last=CAPTURED)
    validity = SimpleNamespace(
        captured_at=CAPTURED - timedelta(seconds=500),
        max_age_s=1800.0,
        policy_id="policy.v2",
    )
    deadline = build_evidence_deadline(validity=validity, evidence=evidence)
    # validity expires 500 s earlier than evidence
    assert deadline.deadline_utc == CAPTURED - timedelta(seconds=500) + timedelta(
        seconds=1800.0
    )
    at_deadline = CAPTURED - timedelta(seconds=500) + timedelta(seconds=1800.0)
    assert deadline.expired(at_deadline) is False
    assert deadline.expired(at_deadline + timedelta(microseconds=1)) is True
    assert deadline.expired(CAPTURED + timedelta(seconds=1299)) is False


def test_missing_deadline_is_never_eligible():
    snapshot = deadline_snapshot(None, BASE)
    assert snapshot["eligible"] is False
    assert snapshot["expired"] is True
    assert "evidence_deadline_missing" in snapshot["reasons"]
    assert deadline_snapshot(build_evidence_deadline(), BASE)["eligible"] is False


def test_deadline_scope_raises_after_expiry():
    deadline = build_evidence_deadline(
        extra_sources=[
            {
                "name": "steering",
                "captured_at": CAPTURED.isoformat(),
                "max_age_s": 1800.0,
            }
        ]
    )
    before = [CAPTURED + timedelta(seconds=1799.0)]
    clock = lambda: before[0]  # noqa: E731
    with evidence_deadline_scope(deadline, clock):
        assert active_deadline_snapshot()["eligible"] is True
        raise_if_active_deadline_expired("unit")  # no raise
        before[0] = CAPTURED + timedelta(seconds=1800.001)
        with pytest.raises(EvidenceDeadlineExpired):
            raise_if_active_deadline_expired("unit")
    # scope is reset
    raise_if_active_deadline_expired("unit")


# ---------------------------------------------------------------------------
# WP3: deterministic cache
# ---------------------------------------------------------------------------


def test_deterministic_cache_hit_miss_and_deepcopy_isolation():
    cache = DeterministicCache("episode-A")
    calls = {"n": 0}

    def compute():
        calls["n"] += 1
        return {"value": [1, 2, 3], "call": calls["n"]}

    key = {"pose": [1.0, 2.0, 0.5], "obstacles": [[3.0, 4.0]]}
    first, hit1, compute_ms = cache.get_or_compute("ns", key, compute)
    assert hit1 is False
    assert calls["n"] == 1
    assert compute_ms >= 0.0
    first["value"].append(99)  # mutate result; must not poison cache

    second, hit2, saved_ms = cache.get_or_compute("ns", key, compute)
    assert hit2 is True
    assert calls["n"] == 1
    assert second == {"value": [1, 2, 3], "call": 1}
    assert saved_ms >= 0.0
    metadata = cache.to_metadata()
    assert metadata["hits"] == 1
    assert metadata["misses"] == 1
    assert metadata["entries"] == 1
    assert metadata["by_namespace"]["ns"]["hits"] == 1


def test_deterministic_cache_key_sensitivity_and_version_episode_scope():
    base_key = {
        "start_pose": [0.0, 0.0, 0.0],
        "end_pose": [1.0, 0.0, 0.0],
        "obstacles": [[2.0, 2.0]],
        "threshold": 0.20,
    }
    cache = DeterministicCache("episode-A")
    calls = {"n": 0}

    def compute():
        calls["n"] += 1
        return calls["n"]

    cache.get_or_compute("ns", base_key, compute)
    _, hit, _ = cache.get_or_compute("ns", copy.deepcopy(base_key), compute)
    assert hit is True
    assert calls["n"] == 1

    for field, changed in (
        ("start_pose", [0.0, 0.1, 0.0]),
        ("end_pose", [1.1, 0.0, 0.0]),
        ("obstacles", [[2.5, 2.0]]),
        ("threshold", 0.21),
    ):
        key = copy.deepcopy(base_key)
        key[field] = changed
        _, hit, _ = cache.get_or_compute("ns", key, compute)
        assert hit is False, f"{field} change must miss"
    assert calls["n"] == 5

    # Different algorithm version is a distinct cache entry.
    other_version = DeterministicCache("episode-A", version="cap18_03_08_39_d2.v2")
    _, hit, _ = other_version.get_or_compute("ns", base_key, compute)
    assert hit is False
    assert CACHE_ALGORITHM_VERSION == "cap18_03_08_39_d2.v1"

    # Episode-scoped: a fresh episode cache never sees episode-A entries.
    other_episode = DeterministicCache("episode-B")
    _, hit, _ = other_episode.get_or_compute("ns", base_key, compute)
    assert hit is False


def test_cache_scope_and_disable_control():
    with deterministic_cache_scope("episode-A") as cache:
        assert current_cache() is cache
        with cache_disabled():
            assert current_cache() is None
        assert current_cache() is cache
    assert current_cache() is None
    with deterministic_cache_scope("episode-A", enabled=False):
        assert current_cache() is None
    with deterministic_cache_scope("episode-A", enabled=False):
        with deterministic_cache_scope("episode-B"):
            assert current_cache().episode_id == "episode-B"


# ---------------------------------------------------------------------------
# WP3/WP2 integration: cached route audit/preview with deadline gating
# ---------------------------------------------------------------------------


def _bay03_route():
    route, _audit = bay03_entry_route(
        task_id="cap18-03-08-39-d2",
        actual_pose=(-3.9959, -17.1843, math.radians(-89.5386)),
        obstacle_points=(),
    )
    return route


def test_route_geometry_audit_cache_hit_miss_and_key_changes():
    route = _bay03_route()
    with deterministic_cache_scope("episode-A") as cache:
        first = route_geometry_audit(route)
        second = route_geometry_audit(route)
        assert first == second
        stats = cache.to_metadata()
        assert stats["by_namespace"]["route_geometry_audit"]["hits"] == 1
        assert stats["by_namespace"]["route_geometry_audit"]["misses"] == 1

        # obstacle change alters the cache key -> miss
        modified = EntryRoute(
            **{
                **route.__dict__,
                "obstacle_points": tuple(FAR_OBSTACLES),
            }
        )
        route_geometry_audit(modified)
        stats = cache.to_metadata()
        assert stats["by_namespace"]["route_geometry_audit"]["misses"] == 2

        # tolerance change alters the cache key -> miss
        tol_changed = EntryRoute(
            **{
                **route.__dict__,
                "tolerances": EntryTolerances(obstacle_clearance_m=0.21),
            }
        )
        route_geometry_audit(tol_changed)
        stats = cache.to_metadata()
        assert stats["by_namespace"]["route_geometry_audit"]["misses"] == 3


def test_tracking_preview_cache_hit_miss_and_key_changes():
    route = _bay03_route()
    start_pose = route.start_pose
    tolerances = EntryTolerances()
    budget = EntryBudget()
    with deterministic_cache_scope("episode-A") as cache:
        first = em._tracking_preview(
            route, start_pose, tolerances=tolerances, budget=budget
        )
        second = em._tracking_preview(
            route, start_pose, tolerances=tolerances, budget=budget
        )
        assert first == second
        stats = cache.to_metadata()
        assert stats["by_namespace"]["tracking_preview"]["hits"] == 1
        assert stats["by_namespace"]["tracking_preview"]["misses"] == 1

        # start pose change -> miss
        shifted = (start_pose[0] + 0.05, start_pose[1], start_pose[2])
        em._tracking_preview(
            route, shifted, tolerances=tolerances, budget=budget
        )
        stats = cache.to_metadata()
        assert stats["by_namespace"]["tracking_preview"]["misses"] == 2

        # route obstacle change -> miss
        modified = EntryRoute(
            **{
                **route.__dict__,
                "obstacle_points": tuple(FAR_OBSTACLES),
            }
        )
        em._tracking_preview(
            modified, start_pose, tolerances=tolerances, budget=budget
        )
        stats = cache.to_metadata()
        assert stats["by_namespace"]["tracking_preview"]["misses"] == 3

        # tolerance change -> miss
        em._tracking_preview(
            route,
            start_pose,
            tolerances=EntryTolerances(obstacle_clearance_m=0.21),
            budget=budget,
        )
        stats = cache.to_metadata()
        assert stats["by_namespace"]["tracking_preview"]["misses"] == 4


def test_cached_route_audit_is_rejected_after_deadline_expiry():
    route = _bay03_route()
    deadline = build_evidence_deadline(
        extra_sources=[
            {
                "name": "steering",
                "captured_at": CAPTURED.isoformat(),
                "max_age_s": 1800.0,
            }
        ]
    )
    now = [CAPTURED + timedelta(seconds=10)]
    clock = lambda: now[0]  # noqa: E731
    with deterministic_cache_scope("episode-A") as cache:
        with evidence_deadline_scope(deadline, clock):
            route_geometry_audit(route)  # populate cache while eligible
        now[0] = CAPTURED + timedelta(seconds=1800.001)
        with evidence_deadline_scope(deadline, clock):
            with pytest.raises(EvidenceDeadlineExpired):
                route_geometry_audit(route)
        assert cache.to_metadata()["by_namespace"]["route_geometry_audit"][
            "hits"
        ] == 0


# ---------------------------------------------------------------------------
# WP2/WP5: staging search deadline propagation and instrumentation
# ---------------------------------------------------------------------------


def _install_staging_fakes(monkeypatch):
    monkeypatch.setattr(
        em,
        "build_entry_route_from_points",
        lambda **kwargs: _fake_route(kwargs["start_pose"]),
    )

    def fake_generate(**kwargs):
        return [
            SimpleNamespace(
                candidate_id="ORDINARY_CANDIDATE",
                family="DUBINS_DIRECT",
                route=_fake_route(kwargs["start_pose"]),
                status=em.ENTRY_CANDIDATE_VALIDATED,
                audit={
                    "min_obstacle_clearance_m": 0.47,
                    "terminal_footprint_inside_bay": True,
                    "corridor_violations": 0,
                },
            )
        ]

    monkeypatch.setattr(em, "generate_entry_candidates", fake_generate)
    monkeypatch.setattr(
        em,
        "evaluate_entry_reachability",
        lambda *args, **kwargs: SimpleNamespace(
            execution_ready=False,
            required_steer_deg=33.7,
            required_command=0.75,
            overall_reachability="FEASIBLE_ACTUATOR",
            support_envelope_deg=31.0,
            reasons=("required_steer_inside_gap",),
        ),
    )


def _staging_search(
    *,
    selector,
    evidence_deadline=None,
    evidence_clock=None,
    performance_recorder=None,
    max_poses=2,
    max_selector_invocations=2,
    labels=(0.0, -1.0),
):
    evidence = _evidence()
    return find_executable_entry_staging_pose(
        task_id="cap18-03-08-39-d2",
        current_pose=POSE,
        production_route=_fake_route(POSE),
        entry_xy=(0.0, 1.0),
        target_pose=(0.0, 2.0),
        target_heading_rad=POSE[2],
        bay_polygon=tuple(BAY03_POLYGON),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=((10.0, 10.0),),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        alignment_reference_xy=(POSE[0], POSE[1]),
        alignment_reference_heading_rad=POSE[2],
        closed_loop_evidence=evidence,
        entry_route_selector=selector,
        evidence_validity=SimpleNamespace(
            live_eligible=True,
            reasons=(),
            to_metadata=lambda: {"valid": True, "live_eligible": True},
        ),
        lateral_offsets=labels,
        longitudinal_offsets=(0.0,),
        heading_offsets_deg=(0.0,),
        max_poses=max_poses,
        max_selector_invocations=max_selector_invocations,
        require_tracking_preview=True,
        max_candidates=None,
        evidence_deadline=evidence_deadline,
        evidence_clock=evidence_clock,
        performance_recorder=performance_recorder,
    )


def test_staging_search_aborts_expired_deadline_without_later_results(monkeypatch):
    _install_staging_fakes(monkeypatch)
    deadline = build_evidence_deadline(
        extra_sources=[
            {
                "name": "steering",
                "captured_at": CAPTURED.isoformat(),
                "max_age_s": 1800.0,
            }
        ]
    )
    now = [CAPTURED + timedelta(seconds=10)]
    clock = lambda: now[0]  # noqa: E731
    recorder = PerformanceRecorder(
        "episode-deadline", evidence_deadline=deadline, clock=clock
    )

    def selector(**kwargs):
        pose = tuple(kwargs["actual_pose"])
        now[0] = CAPTURED + timedelta(seconds=1801.0)
        return _fake_route(pose), _fake_audit()

    result = _staging_search(
        selector=selector,
        evidence_deadline=deadline,
        evidence_clock=clock,
        performance_recorder=recorder,
    )
    assert result["status"] == "EVIDENCE_INSUFFICIENT"
    assert result["selected"] is None
    assert result["candidates"] == []
    assert result["termination_reason"] == "evidence_expired_during_staging_search"
    deadline_block = result["evidence_deadline"]
    assert deadline_block["expired"] is True
    assert deadline_block["eligible"] is False
    assert recorder.summary()["total_records"] > 0
    operations = {
        record["operation"] for record in recorder.records
    }
    assert "staging_search" in operations
    assert any(
        record["evidence_eligible_exit"] is False
        for record in recorder.records
        if record["operation"] == "staging_search"
    )


def test_staging_search_performance_instrumentation_is_noop_on_results(
    monkeypatch,
):
    _install_staging_fakes(monkeypatch)

    def selector(**kwargs):
        pose = tuple(kwargs["actual_pose"])
        return _fake_route(pose), _fake_audit()

    baseline = _staging_search(selector=selector)
    recorder = PerformanceRecorder("episode-instrumented")
    with deterministic_cache_scope("episode-instrumented"):
        instrumented = _staging_search(
            selector=selector, performance_recorder=recorder
        )
    assert baseline["status"] == instrumented["status"] == "EXECUTABLE_STAGING_FOUND"
    assert baseline["selected"]["pose"] == instrumented["selected"]["pose"]
    assert baseline["selector_invocations"] == instrumented["selector_invocations"]
    assert baseline["rejected_pose_count"] == instrumented["rejected_pose_count"]
    summary = recorder.summary()
    assert summary["total_records"] > 0
    operations = {record["operation"] for record in recorder.records}
    assert "staging_search" in operations
    assert "staging_pose_screen" in operations
    for record in recorder.records:
        assert record["episode_id"] == "episode-instrumented"
        assert record["operation"]
        assert record["start_monotonic_ns"] <= record["end_monotonic_ns"]
        assert record["elapsed_ms"] >= 0.0
        assert record["input_fingerprint"]
        assert "evidence_eligible_entry" in record
        assert "evidence_eligible_exit" in record


# ---------------------------------------------------------------------------
# WP2/WP5: joint selection deadline propagation and robustness preservation
# ---------------------------------------------------------------------------


def _select(selector, rows, **overrides):
    base = dict(
        task_id="cap18-03-08-39-d2",
        staging_result={
            "status": "EXECUTABLE_STAGING_FOUND",
            "candidates": rows,
            "selector_invocations": len(rows),
            "search_bounds": {"poses_enumerated": 105},
        },
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=_evidence(),
        evidence_expectation=SteeringEvidenceExpectation(
            vehicle_id="vehicle.dodge.charger",
            map_name="Carla/Maps/UndergroundCarPark",
        ),
        evidence_validity=_validity(_evidence()),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        telemetry={"evidence_valid": True},
        endpoint_scenarios=[
            joint.EndpointScenario(
                "bounded_heading",
                joint.EndpointError(0.0, 0.0, 1.0),
                joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
            )
        ],
        restaging_planner=_planner(),
        stop_on_first_robust=False,
        evidence_clock=lambda: CAPTURED + timedelta(seconds=10),
    )
    base.update(overrides)
    return joint.select_robust_staging(**base)


def _simple_selector():
    def selector(**kwargs):
        pose = tuple(float(v) for v in kwargs["actual_pose"])
        return _fake_route(pose), _fake_audit(selected=True, clearance=0.30)

    return selector


def test_joint_selection_rejects_expired_evidence_even_with_cache(monkeypatch):
    selector = _simple_selector()
    deadline = build_evidence_deadline(
        extra_sources=[
            {
                "name": "steering",
                "captured_at": CAPTURED.isoformat(),
                "max_age_s": 1800.0,
            }
        ]
    )
    now = [CAPTURED + timedelta(seconds=10)]
    clock = lambda: now[0]  # noqa: E731
    recorder = PerformanceRecorder(
        "episode-joint", evidence_deadline=deadline, clock=clock
    )
    # expiry happens after the nominal evaluation starts
    original_selector = selector

    def expiring_selector(**kwargs):
        result = original_selector(**kwargs)
        now[0] = CAPTURED + timedelta(seconds=1801.0)
        return result

    with deterministic_cache_scope("episode-joint"):
        selection = _select(
            expiring_selector,
            [_row()],
            evidence_validity=_validity(_evidence()),
            evidence_deadline=deadline,
            evidence_clock=clock,
            performance_recorder=recorder,
        )
    assert selection.status == joint.JOINT_STATUS_EVIDENCE_INSUFFICIENT
    assert selection.robust is False
    assert selection.selected is None
    assert selection.robust_candidates == ()
    assert selection.termination_reason == "evidence_expired_during_search"
    assert recorder.summary()["total_records"] > 0
    assert any(
        record["operation"] == "joint_selection"
        and record["evidence_eligible_exit"] is False
        for record in recorder.records
    )


def test_joint_selection_robust_requires_all_endpoint_scenarios():
    scenarios = joint.production_endpoint_scenarios()
    # Scenario count is not reduced: observed/mirrored/axis scenarios plus the
    # upstream Alignment tolerance envelope.
    assert len(scenarios) >= 4
    assert {
        "observed",
        "observed_mirrored",
        "observed_longitudinal_only",
        "observed_heading_only",
    }.issubset({item.label for item in scenarios})
    assert any(
        item.evidence_grade == joint.ENDPOINT_EVIDENCE_ALIGNMENT_TOLERANCE
        for item in scenarios
    )
    selector = _simple_selector()
    selection = _select(selector, [_row()], endpoint_scenarios=scenarios)
    assert selection.status == joint.JOINT_STATUS_ROBUST_EXECUTABLE
    assert len(selection.evaluations) == 1
    evaluation = selection.evaluations[0]
    assert len(evaluation.endpoints) == len(scenarios)
    assert all(item.ok for item in evaluation.endpoints)

    # A single failing endpoint perturbation must prevent ROBUST_EXECUTABLE.
    calls = {"n": 0}

    def one_failure_selector(**kwargs):
        calls["n"] += 1
        pose = tuple(float(v) for v in kwargs["actual_pose"])
        # fail only the mirrored scenario endpoint
        if calls["n"] == 3:
            return _fake_route(pose), _fake_audit(selected=False, clearance=0.15)
        return _fake_route(pose), _fake_audit(selected=True, clearance=0.30)

    selection = _select(
        one_failure_selector,
        [_row()],
        endpoint_scenarios=scenarios,
        error_aware_candidates=False,
    )
    assert selection.status == joint.JOINT_STATUS_NOMINAL_ONLY
    assert selection.robust_candidates == ()


def test_performance_record_schema_and_trace_isolation():
    recorder = PerformanceRecorder("episode-schema")
    deadline = build_evidence_deadline(
        extra_sources=[
            {
                "name": "steering",
                "captured_at": CAPTURED.isoformat(),
                "max_age_s": 1800.0,
            }
        ]
    )
    clock = lambda: CAPTURED + timedelta(seconds=20)  # noqa: E731
    recorder = PerformanceRecorder(
        "episode-schema", evidence_deadline=deadline, clock=clock
    )
    with performance_scope(recorder):
        with traced_operation(
            "unit_op",
            candidate_id="cand-1",
            input_fingerprint=fingerprint_payload({"a": 1}),
        ) as ctx:
            ctx.cache_hit = True
            ctx.result = "ok"
    records = recorder.records
    assert len(records) == 1
    record = records[0]
    expected_fields = {
        "episode_id",
        "candidate_id",
        "operation",
        "start_monotonic_ns",
        "end_monotonic_ns",
        "elapsed_ms",
        "input_fingerprint",
        "cache_hit",
        "evidence_age_entry_s",
        "evidence_age_exit_s",
        "evidence_eligible_entry",
        "evidence_eligible_exit",
        "result",
        "failure_reason",
    }
    assert expected_fields.issubset(record)
    assert record["episode_id"] == "episode-schema"
    assert record["candidate_id"] == "cand-1"
    assert record["operation"] == "unit_op"
    assert record["cache_hit"] is True
    assert record["evidence_eligible_entry"] is True
    assert record["evidence_eligible_exit"] is True
    assert record["evidence_age_entry_s"] == pytest.approx(20.0)
    summary = recorder.summary()
    assert summary["total_records"] == 1
    assert summary["by_operation"]["unit_op"]["cache_hits"] == 1
    # No active recorder outside the scope: tracer is a no-op.
    assert active_recorder() is None


def test_performance_scope_recorder_only_does_not_enforce_deadline():
    deadline = build_evidence_deadline(
        extra_sources=[
            {
                "name": "steering",
                "captured_at": CAPTURED.isoformat(),
                "max_age_s": 1800.0,
            }
        ]
    )
    expired_clock = lambda: CAPTURED + timedelta(seconds=1801.0)  # noqa: E731
    recorder = PerformanceRecorder(
        "episode-recorder-only",
        evidence_deadline=deadline,
        clock=expired_clock,
    )
    with performance_scope(recorder):
        # Instrumentation records the expiry state but does not enforce it.
        raise_if_active_deadline_expired("unit")
        with traced_operation("record_only_op") as ctx:
            ctx.result = "ok"
    record = recorder.records[0]
    assert record["evidence_eligible_entry"] is False
    assert record["evidence_eligible_exit"] is False
    # Explicit deadline scope enforces it.
    with performance_scope(recorder, deadline=deadline, clock=expired_clock):
        with pytest.raises(EvidenceDeadlineExpired):
            raise_if_active_deadline_expired("unit")


def test_cache_compute_exception_is_not_cached_and_propagates():
    cache = DeterministicCache("episode-error")
    calls = {"n": 0}

    def failing():
        calls["n"] += 1
        raise RuntimeError("compute failed")

    with pytest.raises(RuntimeError):
        cache.get_or_compute("ns", {"key": 1}, failing)
    metadata = cache.to_metadata()
    assert metadata["entries"] == 0
    assert metadata["hits"] == 0
    assert calls["n"] == 1


def test_staging_search_aborts_before_any_selector_call_when_already_expired(
    monkeypatch,
):
    _install_staging_fakes(monkeypatch)
    deadline = build_evidence_deadline(
        extra_sources=[
            {
                "name": "steering",
                "captured_at": CAPTURED.isoformat(),
                "max_age_s": 1800.0,
            }
        ]
    )
    now = [CAPTURED + timedelta(seconds=1801.0)]
    clock = lambda: now[0]  # noqa: E731
    calls = []

    def selector(**kwargs):
        calls.append(kwargs)
        pose = tuple(kwargs["actual_pose"])
        return _fake_route(pose), _fake_audit()

    result = _staging_search(
        selector=selector,
        evidence_deadline=deadline,
        evidence_clock=clock,
    )
    assert calls == []
    assert result["status"] == "EVIDENCE_INSUFFICIENT"
    assert result["selector_invocations"] == 0
    assert result["selected"] is None
    assert result["evidence_deadline"]["expired"] is True
    assert result["termination_reason"] == "evidence_expired_during_staging_search"
