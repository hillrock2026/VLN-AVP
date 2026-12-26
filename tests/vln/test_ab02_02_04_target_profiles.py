"""AB-02-02-04: target profiles, joint permit wiring and grid merge guards."""

from __future__ import annotations

import importlib
import sys
from pathlib import Path

import pytest

from vln.carla.north_w6_connector_search import CellGrid
from vln.carla.parking_verdict import (
    BAY03_CENTER,
    BAY03_POLYGON,
    BAY11_CENTER,
    BAY11_POLYGON,
    BAY11_SLOT_NODE_ID,
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_NODE_ID,
)
from vln.carla.target_profiles import (
    PARKING_TARGET_PROFILES,
    require_target_profile,
    resolve_target_profile,
)
from vln.carla.underground_carpark_parking import (
    BAY11_ARC_START_XY,
    BAY11_SLOT_XY,
    BAY11_TURN_NODE_ID,
    PARKING_ENTRY_XY,
    PARKING_SLOT_XY,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))


def test_bay03_profile_preserves_the_existing_geometry() -> None:
    profile = require_target_profile("bay03", PARKING_SLOT_NODE_ID)
    assert profile.approach_node_id == "park_entry"
    assert profile.bay_polygon == tuple(BAY03_POLYGON)
    assert profile.bay_center == tuple(BAY03_CENTER)
    assert profile.slot_pose == (*PARKING_SLOT_XY, PARKING_SLOT_HEADING_RAD)
    assert profile.entry_xy == tuple(PARKING_ENTRY_XY)
    assert profile.alignment_target.__name__ == "bay03_alignment_target"
    assert profile.entry_route.__name__ == "build_bay03_entry_route"


def test_bay11_profile_uses_measured_geometry() -> None:
    profile = require_target_profile("bay11", BAY11_SLOT_NODE_ID)
    assert profile.approach_node_id == BAY11_TURN_NODE_ID
    assert profile.bay_polygon == tuple(BAY11_POLYGON)
    assert profile.bay_center == tuple(BAY11_CENTER)
    assert profile.slot_pose == (*BAY11_SLOT_XY, PARKING_SLOT_HEADING_RAD)
    assert profile.entry_xy == tuple(BAY11_ARC_START_XY)
    assert profile.alignment_target.__name__ == "bay11_alignment_target"
    assert profile.entry_route.__name__ == "build_bay11_entry_route"


def test_unknown_target_identity_is_refused_not_substituted() -> None:
    assert resolve_target_profile("bay11", PARKING_SLOT_NODE_ID) is None
    with pytest.raises(KeyError, match="no measured production target profile"):
        require_target_profile("bay11", PARKING_SLOT_NODE_ID)
    assert set(PARKING_TARGET_PROFILES) == {
        ("bay03", PARKING_SLOT_NODE_ID),
        ("bay11", BAY11_SLOT_NODE_ID),
        ("east11", "east11_slot"),
    }


def test_fixed_route_permit_fields_round_trip_through_the_handler_reader() -> None:
    from vln.carla.joint_execution import (
        fixed_route_handler_kwargs,
        fixed_route_permit_fields,
    )

    route = (
        ("w6", "bay11_turn"),
        [[-5.1, -9.9], [-4.2, -11.7], [-4.145, -10.958]],
    )
    context = fixed_route_permit_fields(
        fixed_route=route,
        fixed_target_pose=(-4.145, -10.958, -1.4411),
        skip_terminal_suffix=True,
    )
    kwargs = fixed_route_handler_kwargs(context)
    assert kwargs["fixed_route"][0] == ["w6", "bay11_turn"]
    assert kwargs["fixed_route"][1] == [
        [-5.1, -9.9],
        [-4.2, -11.7],
        [-4.145, -10.958],
    ]
    assert kwargs["fixed_target_pose"] == [-4.145, -10.958, -1.4411]
    assert kwargs["skip_terminal_suffix"] is True

    empty = fixed_route_handler_kwargs(fixed_route_permit_fields())
    assert empty == {
        "fixed_route": None,
        "fixed_target_pose": None,
        "skip_terminal_suffix": False,
        # CAP-16-01-02A: the permit carries the terminal fine-approach stage
        # selector; default False keeps the existing controller.
        "terminal_fine": False,
    }


def _grid() -> CellGrid:
    # 3x3 at (0,0) step 0.2: one measured clear cell, one known obstacle,
    # one unknown.
    statuses = [
        "KNOWN_CLEAR_AT_TESTED_QUERY",
        "KNOWN_OBSTACLE",
        "UNKNOWN",
        "KNOWN_CLEAR_AT_TESTED_QUERY",
        "KNOWN_CLEAR_AT_TESTED_QUERY",
        "KNOWN_CLEAR_AT_TESTED_QUERY",
        "KNOWN_CLEAR_AT_TESTED_QUERY",
        "KNOWN_CLEAR_AT_TESTED_QUERY",
        "KNOWN_CLEAR_AT_TESTED_QUERY",
    ]
    return CellGrid(
        origin_x=0.0, origin_y=0.0, step_m=0.2, nx=3, ny=3, statuses=tuple(statuses)
    )


def _capture(cells, *, ny: int = 3) -> dict:
    return {
        "grid": {
            "origin_xy_m": [0.0, 0.0],
            "step_m": 0.2,
            "nx": 3,
            "ny": ny,
        },
        "cells": cells,
    }


def test_grid_merge_refuses_to_overwrite_original_measured_evidence() -> None:
    module = importlib.import_module("ab02_02_03_joint_planning")
    capture = _capture(
        [
            {"ix": 0, "iy": 0, "status": "KNOWN_OBSTACLE"},
        ]
    )
    with pytest.raises(ValueError, match="not overwritten"):
        module._extend_with_capture(_grid(), capture)
    # The original grid object is unchanged.
    assert _grid().status(0, 0) == "KNOWN_CLEAR_AT_TESTED_QUERY"


def test_grid_merge_refines_unknown_and_appends_new_rows_only() -> None:
    module = importlib.import_module("ab02_02_03_joint_planning")
    capture = _capture(
        [
            {"ix": 2, "iy": 0, "status": "KNOWN_CLEAR_AT_TESTED_QUERY"},
            {"ix": 2, "iy": 3, "status": "KNOWN_CLEAR_AT_TESTED_QUERY"},
        ],
        ny=4,
    )
    merged, meta = module._extend_with_capture(_grid(), capture)
    assert merged.ny == 4
    assert merged.status(2, 0) == "KNOWN_CLEAR_AT_TESTED_QUERY"
    assert merged.status(2, 3) == "KNOWN_CLEAR_AT_TESTED_QUERY"
    assert merged.status(0, 0) == "KNOWN_CLEAR_AT_TESTED_QUERY"
    assert merged.status(1, 0) == "KNOWN_OBSTACLE"
    assert merged.status(0, 3) == "UNKNOWN"
    assert meta["cells_written"] == 2
    assert meta["extended_rows"] == 1
