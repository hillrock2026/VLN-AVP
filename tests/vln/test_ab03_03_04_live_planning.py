"""AB-03-03-04: live planning authority and pre-session gate tests.

These tests are offline. The identity association uses the real AB-03-02-01
constraints file; the CLI gate tests run the production script before any
CARLA connection, so they do not spawn or move anything.
"""

from __future__ import annotations

import os
import subprocess
from pathlib import Path

import pytest

from vln.carla.live_planning import (
    derive_live_bay_identities,
    qualified_identity_mappings,
)
from vln.carla.scene_constraints import load_scene_constraints

REPO_ROOT = Path(__file__).resolve().parents[2]
REAL_CONSTRAINTS = (
    REPO_ROOT / "docs" / "evidence" / "ab-03-02-01" / "run-01" / "scene_constraints.json"
)
CARLA_PYTHON = Path("/home/gaosong/workspace/.venv-carla010/bin/python")
SCRIPT = REPO_ROOT / "scripts" / "cap130102_graph_parking.py"
SCENARIO = REPO_ROOT / "configs" / "cap12_w7_yaw90_scenario.json"


def _run_script(*args, timeout=120):
    env = os.environ.copy()
    env["PYTHONPATH"] = f"{REPO_ROOT / 'src'}:{REPO_ROOT / 'scripts'}"
    return subprocess.run(
        [str(CARLA_PYTHON), str(SCRIPT), *args],
        cwd=REPO_ROOT,
        env=env,
        capture_output=True,
        text=True,
        timeout=timeout,
    )


@pytest.mark.skipif(
    not REAL_CONSTRAINTS.is_file(), reason="real AB-03-02-01 constraints absent"
)
def test_identity_association_uses_unique_discovered_candidate():
    constraints = load_scene_constraints(REAL_CONSTRAINTS)
    identities = derive_live_bay_identities(constraints)
    by_bay = {identity.bay_id: identity for identity in identities}
    assert by_bay["bay03"].qualified is True
    assert by_bay["bay03"].candidate_status == "DISCOVERED"
    assert by_bay["bay03"].candidate_key
    assert by_bay["bay11"].qualified is True
    mappings = qualified_identity_mappings(identities)
    assert {mapping.bay_id for mapping in mappings} == {"bay03", "bay11"}
    for mapping in mappings:
        assert mapping.source
        assert mapping.evidence_ref


@pytest.mark.skipif(
    not REAL_CONSTRAINTS.is_file(), reason="real AB-03-02-01 constraints absent"
)
def test_partial_candidates_cannot_qualify_a_production_identity():
    from dataclasses import replace

    constraints = load_scene_constraints(REAL_CONSTRAINTS)
    candidates = tuple(
        replace(
            candidate,
            candidate_status="PARTIAL",
            is_effective_constraint_candidate=False,
        )
        for candidate in constraints.candidates
    )
    demoted = replace(
        constraints,
        candidates=candidates,
        candidate_status_counts={
            "DISCOVERED": 0,
            "PARTIAL": len(candidates),
            "UNKNOWN": 0,
            "REJECTED": 0,
        },
    )
    identities = derive_live_bay_identities(demoted)
    for identity in identities:
        assert identity.qualified is False
        assert identity.candidate_key is None
        assert "PRODUCTION_IDENTITY_NOT_MAPPED" in identity.reasons
    assert qualified_identity_mappings(identities) == ()


@pytest.mark.skipif(
    not (CARLA_PYTHON.is_file() and SCRIPT.is_file()),
    reason="CARLA venv or production script absent",
)
def test_live_planning_and_historical_replay_are_mutually_exclusive(tmp_path):
    result = _run_script(
        "--live-planning",
        "--planner-adapter-result",
        str(
            REPO_ROOT
            / "docs"
            / "evidence"
            / "ab-03-02-05"
            / "run-01"
            / "adapter-01.json"
        ),
        "--scenario-config",
        str(SCENARIO),
        "--output-dir",
        str(tmp_path / "run"),
        "--session-id",
        "ab03-03-04-exclusive",
        "--runtime-observation",
        "off",
    )
    assert result.returncode != 0
    assert "mutually exclusive" in (result.stderr + result.stdout)


@pytest.mark.skipif(
    not (CARLA_PYTHON.is_file() and SCRIPT.is_file()),
    reason="CARLA venv or production script absent",
)
def test_live_planning_cannot_compose_offline(tmp_path):
    result = _run_script(
        "--live-planning",
        "--compose-only",
        "--scenario-config",
        str(SCENARIO),
        "--output-dir",
        str(tmp_path / "run"),
        "--session-id",
        "ab03-03-04-compose",
    )
    assert result.returncode != 0
    assert "requires the live session" in (result.stderr + result.stdout)