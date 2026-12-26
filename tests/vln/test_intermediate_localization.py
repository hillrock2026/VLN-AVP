"""Offline tests for intermediate-node localization confirmation."""

from __future__ import annotations

import math

from vln.carla import RouteGraph, WaypointNode
from vln.carla.route_arbitration import (
    RouteNodeLocalizationStatus,
    confirm_intermediate_node,
)
from vln.nav import VehiclePose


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


def _linear_graph() -> RouteGraph:
    return _graph(
        {
            "a": (0.0, 0.0),
            "b": (5.0, 0.0),
            "c": (10.0, 0.0),
        },
        [("a", "b"), ("b", "c")],
    )


def _pose(x: float, y: float, heading_deg: float = 0.0) -> VehiclePose:
    return VehiclePose(x=x, y=y, heading=math.radians(heading_deg))


def test_real_pose_at_expected_node_is_confirmed() -> None:
    result = confirm_intermediate_node(
        _linear_graph(),
        _pose(5.0, 0.0),
        "b",
        next_node_id="c",
        cross_track_m=0.0,
    )
    assert result.status == RouteNodeLocalizationStatus.CONFIRMED
    assert result.matched_node_id == "b"
    assert result.distance_m == 0.0
    assert result.heading_error_deg == 0.0


def test_pose_short_of_expected_node_is_not_confirmed() -> None:
    result = confirm_intermediate_node(
        _linear_graph(),
        _pose(2.0, 0.0),
        "b",
        next_node_id="c",
        cross_track_m=0.0,
    )
    assert result.status != RouteNodeLocalizationStatus.CONFIRMED
    assert result.status in {
        RouteNodeLocalizationStatus.MISMATCH,
        RouteNodeLocalizationStatus.UNCERTAIN,
    }


def test_cross_track_beyond_existing_limit_stops() -> None:
    result = confirm_intermediate_node(
        _linear_graph(),
        _pose(5.0, 0.0),
        "b",
        next_node_id="c",
        cross_track_m=2.51,
        max_cross_track_m=2.5,
    )
    assert result.status == RouteNodeLocalizationStatus.CROSS_TRACK_EXCEEDED


def test_heading_mismatch_stops() -> None:
    result = confirm_intermediate_node(
        _linear_graph(),
        _pose(5.0, 0.0, heading_deg=90.0),
        "b",
        next_node_id="c",
        cross_track_m=0.0,
        heading_tolerance_deg=30.0,
    )
    assert result.status == RouteNodeLocalizationStatus.HEADING_MISMATCH
    assert result.heading_error_deg is not None


def test_ambiguous_node_localization_is_uncertain() -> None:
    graph = _graph(
        {
            "a": (0.0, 0.0),
            "b": (5.0, 0.0),
            "b_near": (5.2, 0.0),
            "c": (10.0, 0.0),
        },
        [("a", "b"), ("b", "c"), ("b_near", "c")],
    )
    result = confirm_intermediate_node(
        graph,
        _pose(5.0, 0.0),
        "b",
        next_node_id="c",
        cross_track_m=0.0,
    )
    assert result.status == RouteNodeLocalizationStatus.UNCERTAIN


def test_expected_node_mismatch_stops() -> None:
    result = confirm_intermediate_node(
        _linear_graph(),
        _pose(5.0, 0.0),
        "c",
        next_node_id="c",
        cross_track_m=0.0,
    )
    assert result.status == RouteNodeLocalizationStatus.MISMATCH


def test_missing_pose_evidence_is_never_confirmed() -> None:
    result = confirm_intermediate_node(
        _linear_graph(),
        object(),
        "b",
        next_node_id="c",
        cross_track_m=0.0,
    )
    assert result.status == RouteNodeLocalizationStatus.EVIDENCE_MISSING


def test_missing_next_edge_evidence_is_never_confirmed() -> None:
    result = confirm_intermediate_node(
        _linear_graph(),
        _pose(5.0, 0.0),
        "b",
        next_node_id="not_a_node",
        cross_track_m=0.0,
    )
    assert result.status == RouteNodeLocalizationStatus.EVIDENCE_MISSING
