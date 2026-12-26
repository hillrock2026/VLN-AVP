"""Checks for the machine-readable 07D lane-staging candidate.

These tests validate the candidate geometry only. They do not execute a
vehicle, claim a controller is validated, or certify safety.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla import Footprint, footprint_clearance, footprint_polygon_clearance

ROOT = Path(__file__).resolve().parents[2]
CANDIDATE = ROOT / "docs" / "evidence" / "carla-07d" / "candidate_trajectory.json"
PROBE = ROOT / "docs" / "evidence" / "carla-07a" / "geometry_probe.json"
BOUNDARY = ROOT / "docs" / "evidence" / "carla-07c" / "bay03_boundary_estimate.json"


def _candidate():
    return json.loads(CANDIDATE.read_text(encoding="utf-8"))


def test_candidate_segments_are_contiguous_and_alternate_gear() -> None:
    data = _candidate()
    segments = data["segments"]
    assert len(segments) >= 3
    for previous, following in zip(segments, segments[1:]):
        assert previous["end"]["x"] == pytest.approx(
            following["start"]["x"], abs=1e-3
        )
        assert previous["end"]["y"] == pytest.approx(
            following["start"]["y"], abs=1e-3
        )
        assert previous["end"]["heading_deg"] == pytest.approx(
            following["start"]["heading_deg"], abs=1e-3
        )
        assert previous["direction"] != following["direction"]
    assert all(segment["length_m"] > 0.0 for segment in segments)
    assert data["final_segment"]["direction"] == "reverse"
    alignment = data["pre_entry_alignment"]
    assert alignment["status"] == "GEOMETRIC_PENDING_CONTROLLER"
    assert alignment["end"]["x"] == pytest.approx(
        data["final_segment"]["start"][0], abs=1e-3
    )
    assert alignment["end"]["y"] == pytest.approx(
        data["final_segment"]["start"][1], abs=1e-3
    )
    assert alignment["end"]["heading_deg"] == pytest.approx(
        data["final_segment"]["start"][2], abs=1e-3
    )


def test_candidate_footprint_clearance_to_measured_obstacles() -> None:
    data = _candidate()
    obstacles = json.loads(PROBE.read_text(encoding="utf-8"))["obstacle_points"]
    footprint = Footprint(2.503, 0.94)
    for segment in data["segments"]:
        for x, y, heading_deg in segment["points"]:
            clearance = footprint_clearance(
                x, y, math.radians(heading_deg), footprint, obstacles
            )
            assert clearance["min_clearance_m"] is not None
            assert clearance["min_clearance_m"] >= 0.2


def test_final_straight_reverse_is_inside_the_conservative_boundary() -> None:
    boundary = json.loads(BOUNDARY.read_text(encoding="utf-8"))
    footprint = Footprint(2.503, 0.94)
    final = footprint_polygon_clearance(
        -9.5,
        -21.14,
        0.0,
        footprint,
        boundary["points"],
    )
    assert final["min_clearance_m"] is not None
    assert final["min_clearance_m"] >= 0.2
    # The conservative side/back line clearance used by the runtime guard.
    guard = footprint_clearance(
        -9.5, -21.14, 0.0, footprint, boundary["guard_points"]
    )
    assert guard["min_clearance_m"] is not None
    assert guard["min_clearance_m"] >= 0.2
