"""CAP-18.02-05: boundary support verification and UNKNOWN occupancy analysis.

Synthetic CARLA responses are used only for unit tests; the live evaluation is
performed by ``scripts/cap18_02_05_east11_boundary_route.py`` against the real
world. No vehicle motion or Kernel session is involved.
"""

from __future__ import annotations

import math

import pytest

from vln.carla.boundary_verification import (
    BOUNDARY_UNVERIFIED,
    BOUNDARY_VERIFIED,
    ENTRY_BLOCKED,
    ENTRY_OPEN,
    verify_boundary_support,
)
from vln.carla.occupancy_unknown_analysis import (
    analyze_unknown_cells,
    assess_occupancy_freshness,
)

POLYGON = ((0.0, 0.0), (0.0, 4.0), (6.0, 4.0), (6.0, 0.0))
ENTRY = (0.0, 2.0)
FLOOR = 5.8


class _Location:
    def __init__(self, x, y, z):
        self.x = x
        self.y = y
        self.z = z


class _Carla:
    Location = _Location


class _Hit:
    def __init__(self, location):
        self.location = location
        self.label = "NONE"


class _World:
    def __init__(self, callback):
        self.callback = callback
        self.calls = []

    def cast_ray(self, start, end):
        self.calls.append((start, end))
        return self.callback(start, end)


def _wall_except_entry(start, end):
    # Entry edge is the x=0 edge (endpoint outside toward -x). Other outward
    # rays hit a physical wall just outside the painted polygon.
    if end.x < 0.0:
        return []
    return [_Hit(_Location(end.x, end.y, end.z))]


def test_complete_physical_support_verifies_boundary_except_entry() -> None:
    result = verify_boundary_support(
        _World(_wall_except_entry),
        _Carla,
        bay_id="synthetic",
        slot_node_id="slot",
        polygon=POLYGON,
        entry_xy=ENTRY,
        floor_z_m=FLOOR,
        timestamp_utc="2026-01-01T00:00:00+00:00",
        frame=1,
    )
    assert result.entry_edge_id == "edge_0"
    assert result.entry_status == ENTRY_OPEN
    assert result.boundary_verified is True
    assert result.status == BOUNDARY_VERIFIED
    assert all(edge.verified for edge in result.edges if edge.required)


def test_painted_only_boundary_stays_unverified() -> None:
    result = verify_boundary_support(
        _World(lambda start, end: []),
        _Carla,
        bay_id="synthetic",
        slot_node_id="slot",
        polygon=POLYGON,
        entry_xy=ENTRY,
        floor_z_m=FLOOR,
        timestamp_utc="2026-01-01T00:00:00+00:00",
        frame=2,
    )
    assert result.entry_status == ENTRY_OPEN
    assert result.boundary_verified is False
    assert result.status == BOUNDARY_UNVERIFIED
    required = [edge for edge in result.edges if edge.required]
    assert required and all(not edge.verified for edge in required)
    assert all(
        any(reason.startswith("NO_COMPLETE_PHYSICAL_SUPPORT") for reason in edge.reasons)
        for edge in required
    )


def test_partial_physical_support_gap_is_not_verified() -> None:
    def partial(start, end):
        if end.x < 0.0:
            return []
        # Leave the far half of the rear edge unsupported.
        if end.y > 2.0 and end.x > 3.0:
            return []
        return [_Hit(_Location(end.x, end.y, end.z))]

    result = verify_boundary_support(
        _World(partial),
        _Carla,
        bay_id="synthetic",
        slot_node_id="slot",
        polygon=POLYGON,
        entry_xy=ENTRY,
        floor_z_m=FLOOR,
        timestamp_utc="2026-01-01T00:00:00+00:00",
        frame=3,
    )
    assert result.boundary_verified is False
    rear = next(edge for edge in result.edges if edge.role == "REAR")
    assert rear.verified is False
    assert rear.full_support_fraction < 0.9
    assert rear.max_unsupported_run_m > 0.5


def test_blocked_entry_opening_is_not_verified() -> None:
    def all_walls(start, end):
        return [_Hit(_Location(end.x, end.y, end.z))]

    result = verify_boundary_support(
        _World(all_walls),
        _Carla,
        bay_id="synthetic",
        slot_node_id="slot",
        polygon=POLYGON,
        entry_xy=ENTRY,
        floor_z_m=FLOOR,
        timestamp_utc="2026-01-01T00:00:00+00:00",
        frame=4,
    )
    assert result.entry_status == ENTRY_BLOCKED
    assert result.boundary_verified is False


def _occupancy_payload():
    return {
        "origin_xy_m": [0.0, 0.0],
        "step_m": 1.0,
        "unknown_cells": [
            {"ix": 1, "iy": 1},  # target
            {"ix": 5, "iy": 5},  # adjacent
            {"ix": 9, "iy": 9},  # outside
        ],
        "source_run_id": "test-grid",
        "frame_before": 10,
        "frame_after": 11,
    }


def _capture_payload():
    return {
        "frame_before": 10,
        "frame_after": 11,
        "cell_evidence": [
            {
                "ix": 1,
                "iy": 1,
                "status": "UNKNOWN",
                "cause": "HORIZONTAL_EVIDENCE_UNKNOWN:TARGETED_OBJECT_MESH_UNRESOLVED",
                "evidence_timestamp_utc": "2026-01-01T00:00:00+00:00",
                "query_ids": ["q1"],
            },
            {
                "ix": 5,
                "iy": 5,
                "status": "UNKNOWN",
                "cause": "HORIZONTAL_EVIDENCE_UNKNOWN:CONFIRMED_OBJECT_BBOX_OVERLAPS_CELL_SQUARE",
                "query_ids": ["q2"],
            },
            {
                "ix": 9,
                "iy": 9,
                "status": "UNKNOWN",
                "cause": "BODY_HIT_UNATTRIBUTED_OR_NON_VOLUMETRIC",
                "query_ids": ["q3"],
            },
        ],
    }


def test_unknown_cells_are_explained_and_never_promoted() -> None:
    analysis = analyze_unknown_cells(
        _occupancy_payload(),
        _capture_payload(),
        target_polygon=((0.0, 0.0), (0.0, 3.0), (3.0, 3.0), (3.0, 0.0)),
        target_envelope=(0.0, 3.0, 0.0, 3.0),
        adjacent_margin_m=3.0,
        swept_path=((0.5, 0.5), (0.5, 6.5)),
        swept_half_width_m=1.2,
    )
    assert analysis.unknown_total == 3
    assert analysis.target_unknown == 1
    assert analysis.adjacent_unknown == 1
    assert analysis.scope_counts["OUTSIDE"] == 1
    assert analysis.cause_counts["OBJECT_MESH_UNRESOLVED"] == 1
    assert analysis.cause_counts["OBB_OVERLAP_AMBIGUOUS"] == 1
    assert analysis.cause_counts["BODY_HIT_UNATTRIBUTED"] == 1
    assert analysis.swept_path_unknown == 1
    target_cell = next(cell for cell in analysis.cells if cell.scope == "TARGET")
    assert target_cell.on_swept_path is True
    assert analysis.to_metadata()["promotion"].startswith("NONE")


def test_unknown_analysis_preserves_unrecorded_cause() -> None:
    analysis = analyze_unknown_cells(
        _occupancy_payload(),
        {"cell_evidence": []},
        target_polygon=((0.0, 0.0), (0.0, 3.0), (3.0, 3.0), (3.0, 0.0)),
        target_envelope=(0.0, 3.0, 0.0, 3.0),
    )
    assert analysis.cause_counts["UNRECORDED"] == 3
    assert analysis.swept_path_unknown is None

def test_stale_occupancy_evidence_is_rejected() -> None:
    fresh = assess_occupancy_freshness(
        "2026-01-01T00:00:00+00:00",
        now_utc=__import__("datetime").datetime(
            2026, 1, 1, 0, 0, 30, tzinfo=__import__("datetime").timezone.utc
        ),
        max_age_s=120.0,
    )
    assert fresh["fresh"] is True
    stale = assess_occupancy_freshness(
        "2026-01-01T00:00:00+00:00",
        now_utc=__import__("datetime").datetime(
            2026, 1, 1, 0, 5, 0, tzinfo=__import__("datetime").timezone.utc
        ),
        max_age_s=120.0,
    )
    assert stale["fresh"] is False
    assert stale["reason"] == "OCCUPANCY_EVIDENCE_STALE"
