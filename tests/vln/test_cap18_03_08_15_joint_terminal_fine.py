"""CAP-18.03-08-15: live joint Approach must use the two-stage terminal stage.

The single open-loop coarse joint connector overshoots the production 0.10 m
Approach endpoint (CAP-18.03-08-15 run-01 measured 0.180 m). The CAP-13 graph
entry already forces the existing two-stage terminal stage for every joint
connector; the live parking orchestrator defined the ``_run_approach``
parameters but never enabled them. These tests pin the wiring without a CARLA
server.
"""

from __future__ import annotations

import ast
from pathlib import Path

from vln.carla.terminal_approach import (
    joint_terminal_offset_for_length,
    joint_terminal_stage_required,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
LIVE = REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py"


def _run_approach_calls() -> list[ast.Call]:
    tree = ast.parse(LIVE.read_text(encoding="utf-8"))
    calls = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        if isinstance(func, ast.Name) and func.id == "_run_approach":
            calls.append(node)
        elif isinstance(func, ast.Attribute) and func.attr == "_run_approach":
            calls.append(node)
    return calls


def test_live_joint_approach_enables_the_terminal_fine_stage():
    calls = _run_approach_calls()
    assert len(calls) == 1, "expected exactly one production _run_approach call"
    keywords = {item.arg: item.value for item in calls[0].keywords}
    fine = keywords.get("joint_terminal_fine_approach")
    assert fine is not None, "joint Approach must select the terminal stage"
    assert isinstance(fine, ast.Call), ast.dump(fine)
    assert isinstance(fine.func, ast.Name)
    assert fine.func.id == "joint_terminal_stage_required"
    present = {item.arg: item.value for item in fine.keywords}.get(
        "joint_connector_present"
    )
    assert isinstance(present, ast.Compare), ast.dump(present if present else fine)
    # The decision is derived from the real joint connector argument, never a
    # hard-coded True.
    assert "joint_connector_plan" in ast.unparse(present)

    offset = keywords.get("joint_terminal_staging_offset_m")
    assert isinstance(offset, ast.Name) and offset.id == "joint_terminal_offset_m"
    source = LIVE.read_text(encoding="utf-8")
    assert "joint_terminal_offset_for_length(" in source
    assert "_joint_connector_length_m(joint_plan)" in source


def test_joint_connector_requires_the_terminal_stage():
    assert joint_terminal_stage_required(joint_connector_present=True) is True
    assert joint_terminal_stage_required(joint_connector_present=False) is False
    # A loosely-gated caller may still choose the single stage.
    assert (
        joint_terminal_stage_required(
            joint_connector_present=True, position_tolerance_m=0.5
        )
        is False
    )


def test_short_joint_connector_clamps_the_coarse_stop():
    """run-04 aborted because 2.4 m > the 1.83 m evaluated connector."""

    assert joint_terminal_offset_for_length(1.8302) == 1.7802
    assert joint_terminal_offset_for_length(5.409) == 2.4
    # A connector shorter than the safety margin has no valid coarse stage.
    assert joint_terminal_offset_for_length(0.04) == 0.0

    try:
        joint_terminal_offset_for_length(-1.0)
    except ValueError:
        pass
    else:  # pragma: no cover - fail closed
        raise AssertionError("negative connector length must be refused")
