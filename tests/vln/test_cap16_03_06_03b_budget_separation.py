"""CAP-16.03.06-03B: route budget vs experiment execution budget.

All tests are offline. The real-scene tests read the archived CAP-16-01-03-02
run-05 Entry evidence (a real CARLA episode); they never connect to CARLA and
skip if that evidence is absent. No Kernel session, permit or command is made.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import experiment_integration as integration
from vln.carla.entry_maneuvers import generate_entry_candidates, select_entry_route
from vln.carla.entry_reachability import (
    PRODUCTION_CLOSED_LOOP_EVIDENCE,
    STATUS_FEASIBLE_CLOSED_LOOP,
    evaluate_entry_reachability,
)
from vln.carla.entry_route import build_segments
from vln.carla.entry_scene import build_bay03_entry_route
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.route_control import cumulative_lengths
from vln.carla.underground_carpark_parking import (
    PARKING_ENTRY_XY,
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_XY,
)
from vln.parking.entry import (
    EntryBudget,
    EntryRoute,
    EntryTolerances,
    entry_route_hash,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
RUN05_ENTRY = (
    REPO_ROOT
    / "docs/evidence/cap-16-01-03-02/carla/run-05-live-pipeline/entry/result.json"
)
# The CAP-16.03.06-03A nominal bay03 Alignment pose. The static obstacle
# points are the archived real CAP-16-01-03-02 run-05 scene.
ACTIVE_ENTRY_START = (-4.0, -17.19, math.radians(-90.0))

# The reachability module scales the closed-loop band by the command clamp.
OBSERVED_RESPONSE_UPPER_DEG = (
    PRODUCTION_CLOSED_LOOP_EVIDENCE.response_ratio_high * 45.0 * 0.9
)

_SEPARATED = dict(
    max_segments=8,
    route_max_segments=2,
    experiment_max_segments=1,
)


# ---------------------------------------------------------------------------
# Budget semantics
# ---------------------------------------------------------------------------


def test_legacy_single_budget_keeps_its_historical_meaning() -> None:
    budget = EntryBudget(max_segments=4)
    assert budget.route_max_segments is None
    assert budget.experiment_max_segments is None
    assert budget.effective_route_max_segments == 4
    assert budget.effective_execution_max_segments == 4
    assert budget.to_metadata()["max_segments"] == 4


def test_production_default_is_unchanged() -> None:
    budget = EntryBudget()
    assert budget.effective_route_max_segments == 8
    assert budget.effective_execution_max_segments == 8


def test_route_and_experiment_budgets_are_independent() -> None:
    budget = EntryBudget(**_SEPARATED)
    assert budget.effective_route_max_segments == 2
    assert budget.effective_execution_max_segments == 1
    assert budget.route_max_segments == 2
    assert budget.experiment_max_segments == 1
    assert budget.can_start_segment is True

    after_one = budget.record_segment(1.0, 2.0)
    assert after_one.segments_used == 1
    assert after_one.can_start_segment is False
    assert after_one.effective_route_max_segments == 2
    assert after_one.effective_execution_max_segments == 1
    with pytest.raises(ValueError):
        after_one.record_segment(0.5, 1.0)


def test_route_budget_does_not_rewrite_the_execution_budget() -> None:
    budget = EntryBudget(route_max_segments=2)
    assert budget.effective_route_max_segments == 2
    assert budget.effective_execution_max_segments == 8
    explicit = EntryBudget(max_segments=1, route_max_segments=2)
    assert explicit.effective_route_max_segments == 2
    assert explicit.effective_execution_max_segments == 1


@pytest.mark.parametrize(
    "kwargs",
    [
        {"route_max_segments": 0},
        {"route_max_segments": -1},
        {"route_max_segments": 1.0},
        {"route_max_segments": True},
        {"route_max_segments": "2"},
        {"experiment_max_segments": 0},
        {"experiment_max_segments": -2},
        {"experiment_max_segments": 1.0},
        {"experiment_max_segments": False},
        {"experiment_max_segments": 3, "route_max_segments": 2},
        {"experiment_max_segments": 9},
    ],
)
def test_invalid_or_contradictory_budgets_fail_closed(kwargs) -> None:
    with pytest.raises(ValueError):
        EntryBudget(**kwargs)


def test_experiment_budget_must_be_declared_in_experiment_mode() -> None:
    with pytest.raises(
        integration.ExperimentIntegrationError,
        match="EXPERIMENT_MAX_SEGMENTS_REQUIRED",
    ):
        integration.validate_experiment_budget(EntryBudget(max_segments=2))
    path = integration.validate_experiment_budget(EntryBudget(**_SEPARATED))
    assert path["route_max_segments"] == 2
    assert path["experiment_max_segments"] == 1
    assert path["route_planning_truncated"] is False


def test_authorization_budget_uses_the_execution_limit() -> None:
    route = _bay03_route_for_authorization()
    completion = _alignment_completion(route)
    authorization = _authorize(route, completion, EntryBudget(**_SEPARATED))
    assert authorization.max_segments == 1
    production = _authorize(route, completion, EntryBudget())
    assert production.max_segments == 8


# ---------------------------------------------------------------------------
# Real-scene candidate generation (archived CAP-16-01-03-02 run-05 evidence)
# ---------------------------------------------------------------------------


@pytest.fixture(scope="module")
def run05():
    if not RUN05_ENTRY.is_file():
        pytest.skip(
            f"real CAP-16-01-03-02 run-05 evidence is absent: {RUN05_ENTRY}"
        )
    payload = json.loads(RUN05_ENTRY.read_text(encoding="utf-8"))
    obstacles = tuple(tuple(point) for point in payload["obstacles"])
    route, audit = build_bay03_entry_route(
        task_id="cap16-03-06-03b",
        actual_pose=ACTIVE_ENTRY_START,
        obstacle_points=obstacles,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
    )
    legacy = generate_entry_candidates(
        task_id="cap16-03-06-03b",
        start_pose=ACTIVE_ENTRY_START,
        production_route=route,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        tolerances=EntryTolerances(),
        budget=EntryBudget(max_segments=1),
        max_scene_maneuvers=0,
        include_tangent=False,
        include_reverse=False,
    )
    budget = EntryBudget(**_SEPARATED)
    selection = select_entry_route(
        task_id="cap16-03-06-03b",
        start_pose=ACTIVE_ENTRY_START,
        production_route=route,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        tolerances=EntryTolerances(),
        budget=budget,
    )
    return {
        "route": route,
        "audit": audit,
        "obstacles": obstacles,
        "legacy": legacy,
        "selection": selection,
        "budget": budget,
    }


def _reasons(candidates):
    return [reason for candidate in candidates for reason in candidate.reasons]


def test_legacy_experiment_budget_one_rejects_two_segment_planning(run05) -> None:
    assert len(run05["route"].segments) == 2
    legacy_route_reasons = [
        reason
        for reason in _reasons(run05["legacy"])
        if reason.startswith("route_segments_exceed_budget:2>1")
    ]
    assert legacy_route_reasons, (
        "the legacy shared max_segments=1 must reproduce the planning-time "
        "two-segment rejection"
    )


def test_separated_route_budget_allows_the_full_two_segment_plan(run05) -> None:
    selection = run05["selection"]
    candidates = selection.candidates
    assert selection.status == "SELECTED"
    assert all(
        not reason.startswith("route_segments_exceed_budget")
        for reason in _reasons(candidates)
    )
    assert any(
        candidate.route is not None and len(candidate.route.segments) == 2
        for candidate in candidates
    )
    validated = [
        candidate
        for candidate in candidates
        if candidate.status == "VALIDATED" and candidate.execution_supported
    ]
    assert validated, "full-route candidates must reach the production audit"
    assert run05["budget"].effective_execution_max_segments == 1


def test_route_audit_success_is_not_execution_readiness(run05) -> None:
    selected = run05["selection"].selected
    assert selected is not None
    assert selected.audit.get("ok") is True
    assert selected.route is not None
    assert len(selected.route.segments) == 2
    assert run05["selection"].execution_ready is False
    reachability = selected.audit.get("reachability") or {}
    assert reachability.get("execution_ready") is False
    assert reachability.get("overall_reachability") != STATUS_FEASIBLE_CLOSED_LOOP


def test_candidates_rejected_for_command_and_response_limits(run05) -> None:
    candidates = run05["selection"].candidates
    over_clamp = [
        candidate
        for candidate in candidates
        if (candidate.audit.get("reachability") or {}).get("required_command")
        is not None
        and (candidate.audit["reachability"]["required_command"]) > 0.900
    ]
    assert over_clamp
    assert all(
        candidate.audit["reachability"].get("execution_ready") is False
        for candidate in over_clamp
    )

    above_observed = [
        candidate
        for candidate in candidates
        if (candidate.audit.get("reachability") or {}).get("required_steer_deg")
        is not None
        and candidate.audit["reachability"]["required_steer_deg"]
        > OBSERVED_RESPONSE_UPPER_DEG
    ]
    assert above_observed
    assert all(
        candidate.audit["reachability"].get("execution_ready") is False
        for candidate in above_observed
    )


def test_clearance_failing_candidates_keep_their_reasons(run05) -> None:
    reasons = _reasons(run05["selection"].candidates)
    assert any(reason.startswith("obstacle_clearance_at_s=") for reason in reasons)
    assert any(
        reason.startswith("local_curvature_required_steer_exceeds_limit")
        or reason.startswith("required_steer_exceeds_limit")
        for reason in reasons
    )


def test_production_route_reachability_is_infeasible(run05) -> None:
    reachability = evaluate_entry_reachability(run05["route"])
    assert reachability.overall_reachability == "INFEASIBLE"
    assert reachability.execution_ready is False
    assert reachability.required_command > 0.900
    assert reachability.required_steer_deg > OBSERVED_RESPONSE_UPPER_DEG
    assert any(
        reason.startswith("required_command_exceeds_clamp")
        for reason in reachability.reasons
    )
    assert any(
        reason.startswith("required_steer_exceeds_observed_response")
        for reason in reachability.reasons
    )


# ---------------------------------------------------------------------------
# Execution boundary at the handler
# ---------------------------------------------------------------------------


def _load_test_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


A02 = _load_test_module(
    "cap16_0306_03b_fake_carla",
    REPO_ROOT / "tests/vln/test_cap16_02_03_02a02_steering_telemetry.py",
)
ENTRY_SCRIPT = REPO_ROOT / "scripts/carla_cap07b04_entry.py"


def _two_segment_route() -> EntryRoute:
    points = ((0.0, 0.0), (6.0, 0.0))
    cumulative = tuple(cumulative_lengths(points))
    heading = 0.0
    segments = build_segments(
        points,
        cumulative,
        max_segment_distance_m=4.2,
        target_heading_rad=heading,
    )
    assert [segment.index for segment in segments] == [1, 2]
    route_hash = entry_route_hash(
        points=points,
        segments=segments,
        target_pose=(6.0, 0.0),
        target_heading_rad=heading,
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
    )
    return EntryRoute(
        task_id="cap16-03-06-03b",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        start_pose=(0.0, 0.0, heading),
        points=points,
        cumulative=cumulative,
        segments=segments,
        target_pose=(6.0, 0.0),
        target_heading_rad=heading,
        bay_polygon=((-2.0, -3.0), (10.0, -3.0), (10.0, 3.0), (-2.0, 3.0)),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=EntryTolerances(),
        route_hash=route_hash,
        route_id="cap16-03-06-03b-two-segment",
        source="cap16-03-06-03b offline execution-boundary test",
    )


def test_handler_refuses_a_segment_outside_the_experiment_budget() -> None:
    with A02._load_script(
        "cap16_0306_03b_entry", ENTRY_SCRIPT
    ) as entry04:
        route = _two_segment_route()
        ego = A02._TickEgo(None, x=0.0, y=0.0, yaw_deg=0.0)
        world = A02._TickWorld(ego)
        ego.world = world
        session = A02._TickSession(ego)
        experiment = SimpleNamespace(executable=True)
        result = entry04._drive_entry_segment(
            session,
            ego,
            route,
            route.segments[1],
            start_s=route.segments[0].end_s,
            budget=EntryBudget(**_SEPARATED),
            baseline_collisions=0,
            collision_events=[],
            experiment=experiment,
        )

    assert result["status"] == "failed"
    assert result["stop_reason"] == "experiment_segment_budget_reached"
    assert result["safety_stop"] is True
    assert result["moved_m"] == 0.0
    assert result["records"] == []
    assert ego.controls
    assert ego.controls[-1].brake == 1.0
    assert ego.controls[-1].throttle == 0.0


def test_experiment_budget_allows_only_the_first_segment() -> None:
    budget = EntryBudget(**_SEPARATED)
    assert budget.effective_execution_max_segments == 1
    assert budget.can_start_segment is True
    budget = budget.record_segment(4.2, 20.0)
    assert budget.can_start_segment is False


def test_experiment_mode_does_not_inherit_the_legacy_execution_cap() -> None:
    with A02._load_script(
        "cap16_0306_03b_entry_budget", ENTRY_SCRIPT
    ) as entry04:
        legacy_experiment = entry04._entry_budget_for_run(
            max_segments=1, route_max_segments=None, experiment=True
        )
        explicit_route = entry04._entry_budget_for_run(
            max_segments=1, route_max_segments=2, experiment=True
        )
        production = entry04._entry_budget_for_run(
            max_segments=1, route_max_segments=None, experiment=False
        )

    # 03A's legacy `--max-segments 1` must not truncate the two-segment plan.
    assert legacy_experiment.effective_route_max_segments == 8
    assert legacy_experiment.effective_execution_max_segments == 1
    assert explicit_route.effective_route_max_segments == 2
    assert explicit_route.effective_execution_max_segments == 1
    # Ordinary production keeps the legacy shared limit.
    assert production.effective_route_max_segments == 1
    assert production.effective_execution_max_segments == 1


def test_invalid_legacy_cli_budget_fails_closed() -> None:
    with A02._load_script(
        "cap16_0306_03b_entry_budget_invalid", ENTRY_SCRIPT
    ) as entry04:
        with pytest.raises(ValueError):
            entry04._entry_budget_for_run(
                max_segments=0, route_max_segments=None, experiment=True
            )
        with pytest.raises(ValueError):
            entry04._entry_budget_for_run(
                max_segments=1, route_max_segments=0, experiment=False
            )


def test_budget_reached_record_keeps_the_unexecuted_remainder() -> None:
    with A02._load_script(
        "cap16_0306_03b_entry_boundary", ENTRY_SCRIPT
    ) as entry04:
        route = _two_segment_route()
        budget = EntryBudget(**_SEPARATED).record_segment(4.2, 20.0)
        boundary = entry04._experiment_execution_boundary(route, 4.2, budget)

    assert boundary["segments_planned"] == 2
    assert boundary["segments_executed"] == 1
    assert boundary["segments_remaining"] == 1
    assert boundary["route_max_segments"] == 2
    assert boundary["experiment_max_segments"] == 1
    assert boundary["remaining_route_m"] == pytest.approx(
        route.length_m - 4.2, abs=1e-3
    )


# ---------------------------------------------------------------------------
# Authorization helpers
# ---------------------------------------------------------------------------


def _bay03_route_for_authorization() -> EntryRoute:
    route, _audit = build_bay03_entry_route(
        task_id="cap16-03-06-03b-auth",
        actual_pose=(-3.9959, -17.1843, math.radians(-89.5386)),
        obstacle_points=(),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
    )
    return route


class _Binding:
    status = "bound"
    bay_id = "bay03"
    slot_node_id = "park_slot"


def _alignment_completion(route: EntryRoute):
    from vln.parking.entry import (
        ALIGNMENT_COMPLETED_STAGE,
        AlignmentCompletion,
        compute_alignment_completion_id,
    )

    created_at = "2026-10-30T12:00:00+00:00"
    values = dict(
        task_id="cap07b-03",
        target_id="bay03",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        final_pose=route.start_pose,
        final_speed_mps=0.0,
        verification_stage=ALIGNMENT_COMPLETED_STAGE,
        alignment_authorization_id="a" * 64,
        alignment_result_sha256="r" * 64,
        alignment_authorization_sha256="s" * 64,
    )
    completion_id = compute_alignment_completion_id(
        task_id=values["task_id"],
        target_id=values["target_id"],
        bay_id=values["bay_id"],
        slot_node_id=values["slot_node_id"],
        approach_node_id=values["approach_node_id"],
        final_pose={
            "x": route.start_pose[0],
            "y": route.start_pose[1],
            "yaw": route.start_pose[2],
        },
        final_speed_mps=0.0,
        verification_stage=values["verification_stage"],
        alignment_authorization_id=values["alignment_authorization_id"],
        alignment_result_sha256=values["alignment_result_sha256"],
        alignment_authorization_sha256=values[
            "alignment_authorization_sha256"
        ],
    )
    return AlignmentCompletion(
        **values, completion_id=completion_id, created_at=created_at
    )


def _authorize(route, completion, budget):
    from vln.parking.entry import authorize_entry

    return authorize_entry(
        completion,
        route,
        binding=_Binding(),
        task_id="cap16-03-06-03b-auth",
        ttl_s=600.0,
        budget=budget,
        actual_pose=route.start_pose,
        now="2026-10-30T12:00:00+00:00",
    )