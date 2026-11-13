"""Offline tests for evidence-gated decision-point-aware route continuation.

These tests exercise only the deterministic graph/route/evidence rule. No
CARLA, model or Kernel process is contacted.
"""

from __future__ import annotations

import pytest

from vln.carla import RouteGraph, WaypointNode
from vln.carla.route_arbitration import (
    ApproachContinuationMode,
    RouteClearanceStatus,
    RouteContinuationStatus,
    RouteEdgeClearance,
    approach_continuation_enabled,
    approach_continuation_target_index,
    decision_point_aware_target_index,
    route_node_progress_s,
)
from vln.carla.underground_carpark_parking import (
    underground_carpark_parking_graph,
)


def _graph(
    nodes: dict[str, tuple[float, float]],
    edges: list[tuple[str, str]],
) -> RouteGraph:
    return RouteGraph(
        {
            name: WaypointNode(name, x, y)
            for name, (x, y) in nodes.items()
        },
        edges,
    )


def _clearance(
    route: tuple[str, ...],
    *,
    status: str = RouteClearanceStatus.CLEAR,
    age_frames: int = 0,
    frame_id: int = 1,
) -> dict[tuple[str, str], RouteEdgeClearance]:
    return {
        (from_node_id, to_node_id): RouteEdgeClearance(
            from_node_id=from_node_id,
            to_node_id=to_node_id,
            status=status,
            source="test.safety_check",
            frame_id=frame_id,
            age_frames=age_frames,
            reason=f"test_{status}",
        )
        for from_node_id, to_node_id in zip(route, route[1:])
    }


def _replace_edge(
    evidence: dict[tuple[str, str], RouteEdgeClearance],
    edge: tuple[str, str],
    *,
    status: str,
    age_frames: int = 0,
) -> dict[tuple[str, str], RouteEdgeClearance]:
    evidence = dict(evidence)
    evidence[edge] = RouteEdgeClearance(
        from_node_id=edge[0],
        to_node_id=edge[1],
        status=status,
        source="test.safety_check",
        frame_id=1,
        age_frames=age_frames,
        reason=f"test_{status}",
    )
    return evidence


def _linear_graph() -> RouteGraph:
    return _graph(
        {
            "a": (0.0, 0.0),
            "b": (5.0, 0.0),
            "c": (10.0, 0.0),
            "goal": (15.0, 0.0),
        },
        [("a", "b"), ("b", "c"), ("c", "goal")],
    )


def test_linear_route_extends_through_all_intermediate_nodes() -> None:
    route = ("a", "b", "c", "goal")
    result = decision_point_aware_target_index(
        _linear_graph(),
        route,
        fallback_index=2,
        clearance_evidence=_clearance(route),
    )
    assert result.target_index == 3
    assert result.target_node_id == "goal"
    assert result.stop_reason == RouteContinuationStatus.GOAL
    assert result.inspected_node_ids == ("b", "c")
    assert result.fallback_index == 2


def test_two_node_route_targets_the_goal_directly() -> None:
    route = ("c", "goal")
    result = decision_point_aware_target_index(
        _linear_graph(),
        route,
        fallback_index=1,
        clearance_evidence=_clearance(route),
    )
    assert result.target_index == 1
    assert result.target_node_id == "goal"
    assert result.stop_reason == RouteContinuationStatus.GOAL
    assert result.inspected_node_ids == ()


def test_genuine_branch_stops_at_the_branch_node() -> None:
    graph = _graph(
        {
            "a": (0.0, 0.0),
            "b": (5.0, 0.0),
            "c": (10.0, 0.0),
            "d": (5.0, 5.0),
            "goal": (15.0, 5.0),
        },
        [
            ("a", "b"),
            ("b", "c"),
            ("c", "goal"),
            ("b", "d"),
            ("d", "goal"),
        ],
    )
    route = ("a", "b", "c", "goal")
    evidence = _clearance(route)
    evidence = _replace_edge(
        evidence, ("b", "d"), status=RouteClearanceStatus.UNKNOWN
    )
    result = decision_point_aware_target_index(
        graph,
        route,
        fallback_index=2,
        clearance_evidence=evidence,
    )
    assert result.target_index == 1
    assert result.target_node_id == "b"
    assert result.stop_reason == RouteContinuationStatus.DECISION_POINT
    assert result.inspected_node_ids == ("b",)
    assert result.fallback_index == 2


def test_blocked_intermediate_edge_stops_before_using_it() -> None:
    route = ("a", "b", "c", "goal")
    evidence = _replace_edge(
        _clearance(route), ("b", "c"), status=RouteClearanceStatus.BLOCKED
    )
    result = decision_point_aware_target_index(
        _linear_graph(),
        route,
        fallback_index=2,
        clearance_evidence=evidence,
    )
    assert result.target_index == 1
    assert result.target_node_id == "b"
    assert result.stop_reason == RouteContinuationStatus.BLOCKED
    assert result.inspected_node_ids == ("b",)


def test_unknown_route_edge_stops_before_it() -> None:
    route = ("a", "b", "c", "goal")
    evidence = _replace_edge(
        _clearance(route), ("b", "c"), status=RouteClearanceStatus.UNKNOWN
    )
    result = decision_point_aware_target_index(
        _linear_graph(),
        route,
        fallback_index=2,
        clearance_evidence=evidence,
    )
    assert result.target_index == 1
    assert result.target_node_id == "b"
    assert result.stop_reason == RouteContinuationStatus.UNKNOWN
    assert result.inspected_node_ids == ("b",)


def test_unreachable_downstream_node_stops_at_the_last_reachable_node() -> None:
    route = ("a", "b", "c", "goal")
    result = decision_point_aware_target_index(
        _linear_graph(),
        route,
        fallback_index=2,
        clearance_evidence=_clearance(route),
        excluded_nodes={"c"},
    )
    assert result.target_index == 1
    assert result.target_node_id == "b"
    assert result.stop_reason == RouteContinuationStatus.UNREACHABLE
    assert result.inspected_node_ids == ("b",)


def test_uncertain_node_localization_stops_at_that_node() -> None:
    graph = _graph(
        {
            "a": (0.0, 0.0),
            "b": (5.0, 0.0),
            "b_near": (5.2, 0.0),
            "goal": (10.0, 0.0),
        },
        [("a", "b"), ("b", "goal"), ("b_near", "goal")],
    )
    route = ("a", "b", "goal")
    result = decision_point_aware_target_index(
        graph,
        route,
        fallback_index=1,
        clearance_evidence=_clearance(route),
    )
    assert result.target_index == 1
    assert result.target_node_id == "b"
    assert result.stop_reason == RouteContinuationStatus.LOCALIZATION_UNCERTAIN
    assert result.inspected_node_ids == ("b",)


def test_route_candidate_suffix_disagreement_stops_extension() -> None:
    graph = _graph(
        {
            "a": (0.0, 0.0),
            "b": (5.0, 0.0),
            "c": (10.0, 0.0),
            "d": (10.0, 5.0),
            "goal": (15.0, 0.0),
        },
        [
            ("a", "b"),
            ("b", "c"),
            ("c", "goal"),
            ("c", "d"),
            ("d", "goal"),
        ],
    )
    route = ("a", "b", "c", "d", "goal")
    result = decision_point_aware_target_index(
        graph,
        route,
        fallback_index=2,
        clearance_evidence=_clearance(route),
    )
    assert result.target_index == 1
    assert result.target_node_id == "b"
    assert result.stop_reason == RouteContinuationStatus.ROUTE_MISMATCH
    assert result.inspected_node_ids == ("b",)


def test_missing_clearance_evidence_uses_fallback_budget() -> None:
    route = ("a", "b", "c", "goal")
    for evidence in (None, {}):
        result = decision_point_aware_target_index(
            _linear_graph(),
            route,
            fallback_index=2,
            clearance_evidence=evidence,
        )
        assert result.target_index == 2
        assert result.target_node_id == "c"
        assert result.stop_reason == RouteContinuationStatus.EVIDENCE_UNAVAILABLE
        assert result.inspected_node_ids == ()


def test_stale_clearance_is_unknown_and_stops_extension() -> None:
    route = ("a", "b", "c", "goal")
    evidence = _replace_edge(
        _clearance(route), ("b", "c"), status=RouteClearanceStatus.CLEAR, age_frames=5
    )
    result = decision_point_aware_target_index(
        _linear_graph(),
        route,
        fallback_index=2,
        clearance_evidence=evidence,
        max_clearance_age_frames=2,
    )
    assert result.target_index == 1
    assert result.target_node_id == "b"
    assert result.stop_reason == RouteContinuationStatus.UNKNOWN


def test_first_edge_blocked_returns_zero_without_motion() -> None:
    route = ("a", "b", "c", "goal")
    evidence = _replace_edge(
        _clearance(route), ("a", "b"), status=RouteClearanceStatus.BLOCKED
    )
    result = decision_point_aware_target_index(
        _linear_graph(),
        route,
        fallback_index=2,
        clearance_evidence=evidence,
    )
    assert result.target_index == 0
    assert result.target_node_id == "a"
    assert result.stop_reason == RouteContinuationStatus.BLOCKED


def test_downstream_clear_does_not_override_first_blocked_edge() -> None:
    route = ("a", "b", "c", "goal")
    evidence = _replace_edge(
        _clearance(route), ("a", "b"), status=RouteClearanceStatus.BLOCKED
    )
    result = decision_point_aware_target_index(
        _linear_graph(),
        route,
        fallback_index=2,
        clearance_evidence=evidence,
    )
    assert result.target_index == 0
    assert result.stop_reason == RouteContinuationStatus.BLOCKED
    assert result.evidence[0]["edge"] == ["a", "b"]


def test_conflicting_upstream_unknown_stops_conservatively() -> None:
    route = ("a", "b", "c", "goal")
    evidence = _replace_edge(
        _clearance(route), ("b", "c"), status=RouteClearanceStatus.UNKNOWN
    )
    result = decision_point_aware_target_index(
        _linear_graph(),
        route,
        fallback_index=2,
        clearance_evidence=evidence,
    )
    assert result.target_index == 1
    assert result.stop_reason == RouteContinuationStatus.UNKNOWN


def test_graph_mismatch_uses_fallback_budget() -> None:
    route = ("a", "b", "missing", "goal")
    result = decision_point_aware_target_index(
        _linear_graph(),
        route,
        fallback_index=2,
        clearance_evidence=_clearance(route),
    )
    assert result.target_index == 2
    assert result.target_node_id == "missing"
    assert result.stop_reason == RouteContinuationStatus.GRAPH_MISMATCH


def test_route_node_progress_handles_single_node_prefix() -> None:
    graph = _linear_graph()
    assert route_node_progress_s(graph, ("a",)) == (0.0,)
    assert route_node_progress_s(graph, ("a", "b", "c")) == (0.0, 5.0, 10.0)


def test_approach_continuation_modes_are_validated() -> None:
    assert approach_continuation_enabled(
        ApproachContinuationMode.BASELINE
    ) is False
    assert approach_continuation_enabled(
        ApproachContinuationMode.OPTIMIZED
    ) is True
    with pytest.raises(ValueError):
        approach_continuation_enabled("progressive")


def test_baseline_keeps_the_fixed_segment_budget() -> None:
    route = ("a", "b", "c", "goal")
    result = approach_continuation_target_index(
        ApproachContinuationMode.BASELINE,
        _linear_graph(),
        route,
        fallback_index=2,
        clearance_evidence=_clearance(route),
    )
    assert result.target_index == 2
    assert result.target_node_id == "c"
    assert result.stop_reason == RouteContinuationStatus.BASELINE_BUDGET
    assert result.evidence == ()


def test_optimized_extends_to_a_verified_goal() -> None:
    route = ("a", "b", "c", "goal")
    result = approach_continuation_target_index(
        ApproachContinuationMode.OPTIMIZED,
        _linear_graph(),
        route,
        fallback_index=2,
        clearance_evidence=_clearance(route),
    )
    assert result.target_index == 3
    assert result.target_node_id == "goal"
    assert result.stop_reason == RouteContinuationStatus.GOAL


def test_optimized_stops_when_clearance_is_stale() -> None:
    route = ("a", "b", "c", "goal")
    evidence = _replace_edge(
        _clearance(route),
        ("a", "b"),
        status=RouteClearanceStatus.CLEAR,
        age_frames=5,
    )
    result = approach_continuation_target_index(
        ApproachContinuationMode.OPTIMIZED,
        _linear_graph(),
        route,
        fallback_index=2,
        clearance_evidence=evidence,
        max_clearance_age_frames=2,
    )
    assert result.target_index == 0
    assert result.stop_reason == RouteContinuationStatus.UNKNOWN


def test_optimized_stops_at_a_real_decision_point() -> None:
    graph = _graph(
        {
            "a": (0.0, 0.0),
            "b": (5.0, 0.0),
            "c": (10.0, 0.0),
            "d": (5.0, 5.0),
            "goal": (15.0, 5.0),
        },
        [
            ("a", "b"),
            ("b", "c"),
            ("c", "goal"),
            ("b", "d"),
            ("d", "goal"),
        ],
    )
    route = ("a", "b", "c", "goal")
    evidence = _replace_edge(
        _clearance(route), ("b", "d"), status=RouteClearanceStatus.UNKNOWN
    )
    result = approach_continuation_target_index(
        ApproachContinuationMode.OPTIMIZED,
        graph,
        route,
        fallback_index=2,
        clearance_evidence=evidence,
    )
    assert result.target_index == 1
    assert result.target_node_id == "b"
    assert result.stop_reason == RouteContinuationStatus.DECISION_POINT


def test_optimized_without_valid_out_edges_uses_the_budget() -> None:
    route = ("a", "b", "missing", "goal")
    result = approach_continuation_target_index(
        ApproachContinuationMode.OPTIMIZED,
        _linear_graph(),
        route,
        fallback_index=2,
        clearance_evidence=_clearance(route),
    )
    assert result.target_index == 2
    assert result.stop_reason == RouteContinuationStatus.GRAPH_MISMATCH


def test_actual_parking_route_extends_to_park_entry() -> None:
    graph = underground_carpark_parking_graph()
    route = ("w6", "w7", "w8", "park_entry")
    result = decision_point_aware_target_index(
        graph,
        route,
        fallback_index=2,
        clearance_evidence=_clearance(route),
        straight_tolerance_deg=10.0,
        turn_limit_deg=150.0,
        excluded_nodes={"park_slot", "bay11_slot"},
    )
    assert result.target_index == 3
    assert result.target_node_id == "park_entry"
    assert result.stop_reason == RouteContinuationStatus.GOAL
    assert result.inspected_node_ids == ("w7", "w8")
    assert [item["status"] for item in result.evidence if "status" in item] == [
        "clear",
        "continue",
        "continue",
    ]


def test_actual_short_parking_route_extends_to_park_entry() -> None:
    graph = underground_carpark_parking_graph()
    route = ("w7", "w8", "park_entry")
    result = decision_point_aware_target_index(
        graph,
        route,
        fallback_index=2,
        clearance_evidence=_clearance(route),
        straight_tolerance_deg=10.0,
        turn_limit_deg=150.0,
        excluded_nodes={"park_slot", "bay11_slot"},
    )
    assert result.target_index == 2
    assert result.target_node_id == "park_entry"
    assert result.stop_reason == RouteContinuationStatus.GOAL
    assert result.inspected_node_ids == ("w8",)
