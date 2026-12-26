"""CAP-18.03-08-18 WP3: closed-loop restaging lifecycle ordering.

The authoritative Entry gate must run after fresh Reobservation, target
revalidation and a route rebuild from the measured pose. The pre-Reobservation
feasibility probe is diagnostic only.
"""

from __future__ import annotations

import ast
import json
from pathlib import Path

import vln.carla  # noqa: F401 - initialise the package before circular submodules
from vln.parking.entry_restaging import merge_transaction_files
from vln.parking.restage_lifecycle import (
    RESTAGE_LOOP_COMPLETE,
    finalize_restage_recovery,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
LIVE_SCRIPT = REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py"
ALIGN_SCRIPT = REPO_ROOT / "scripts" / "carla_cap07b03_align.py"


def test_entry_feasibility_may_be_deferred_to_the_post_reobservation_gate():
    ok, reason = finalize_restage_recovery(
        loop_status=RESTAGE_LOOP_COMPLETE,
        final_verification_completed=True,
        entry_feasibility_ok=None,
        stopped=True,
        collision_count=0,
    )

    assert ok is True
    assert reason == "entry_feasibility_deferred_to_post_reobservation"


def test_explicit_entry_infeasibility_still_fails_closed():
    ok, reason = finalize_restage_recovery(
        loop_status=RESTAGE_LOOP_COMPLETE,
        final_verification_completed=True,
        entry_feasibility_ok=False,
        stopped=True,
        collision_count=0,
    )

    assert ok is False
    assert reason == "entry_not_feasible_after_restage"


def _run_entry_restaging_calls():
    tree = ast.parse(LIVE_SCRIPT.read_text(encoding="utf-8"))
    function = next(
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef)
        and node.name == "_run_entry_restaging"
    )
    calls: dict[str, list[int]] = {}
    for node in ast.walk(function):
        if not isinstance(node, ast.Call):
            continue
        name = None
        if isinstance(node.func, ast.Name):
            name = node.func.id
        elif isinstance(node.func, ast.Attribute):
            name = node.func.attr
        if name in {
            "_execute_wide_reposition_recovery",
            "_run_restaging_reobservation",
            "qualify_production_entry_route",
            "authorize_alignment",
            "main",
        }:
            calls.setdefault(name, []).append(node.lineno)
    return calls


def test_final_entry_gate_runs_after_reobservation_and_before_entry_motion():
    calls = _run_entry_restaging_calls()

    reobservation = min(calls["_run_restaging_reobservation"])
    rebuild_gate = min(calls["qualify_production_entry_route"])
    alignment_authorization = min(calls["authorize_alignment"])
    entry_retry = min(calls["main"])

    assert reobservation < rebuild_gate
    assert rebuild_gate < alignment_authorization
    assert alignment_authorization < entry_retry


def test_early_feasibility_is_not_a_blocking_finalize_gate():
    tree = ast.parse(ALIGN_SCRIPT.read_text(encoding="utf-8"))
    function = next(
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef)
        and node.name == "_execute_wide_reposition_recovery"
    )
    finalize_calls = [
        node
        for node in ast.walk(function)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == "finalize_restage_recovery"
    ]
    assert finalize_calls
    keywords = {
        keyword.arg: keyword.value for keyword in finalize_calls[0].keywords
    }
    value = keywords.get("entry_feasibility_ok")
    assert isinstance(value, ast.Constant)
    assert value.value is None


def test_merge_keeps_every_phase_and_the_richest_transaction_copy(tmp_path):
    first = tmp_path / "first.jsonl"
    second = tmp_path / "second.jsonl"
    first.write_text(
        "\n".join(
            [
                json.dumps(
                    {
                        "request_id": "fwd",
                        "vehicle": {"records": [{"step": 1}]},
                    }
                ),
                json.dumps(
                    {
                        "request_id": "rev",
                        "vehicle": {"records": [{"step": 1}]},
                    }
                ),
            ]
        )
        + "\n",
        encoding="utf-8",
    )
    second.write_text(
        json.dumps(
            {
                "request_id": "fwd",
                "vehicle": {"records": [{"step": 1}, {"step": 2}]},
            }
        )
        + "\n",
        encoding="utf-8",
    )
    out = tmp_path / "merged.jsonl"

    merged = merge_transaction_files([first, second], out)

    assert merged == out
    rows = [json.loads(line) for line in out.read_text().splitlines()]
    by_id = {row["request_id"]: row for row in rows}
    # The reverse phase is not filtered out by request-id substring.
    assert set(by_id) == {"fwd", "rev"}
    assert len(by_id["fwd"]["vehicle"]["records"]) == 2
