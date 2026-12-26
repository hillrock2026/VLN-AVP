"""CAP-18.03-08-17: Entry restaging lifecycle contracts.

Pure tests; the real restaging motion is validated by the CARLA episode, not
by these tests.
"""

from __future__ import annotations

import json
from pathlib import Path

from vln.parking.entry_restaging import (
    restaging_eligibility,
    restaging_failure_class,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
REAL_SUGGESTION = (
    REPO_ROOT
    / "artifacts"
    / "cap-18-03-08-16"
    / "runs"
    / "run-09"
    / "entry"
    / "entry_staging_suggestion.json"
)


def _entry_result(**overrides):
    payload = {
        "decision": "ENTRY_REJECTED",
        "entry_completed": False,
        "kernel_executions": 0,
        "entry_staging_suggestion": {
            "status": "EXECUTABLE_STAGING_FOUND",
            "selected": {
                "pose": {"x": -2.1907, "y": -15.1863, "yaw_deg": -88.2758},
                "candidate_id": "DUBINS_DIRECT_RSL_r6.00",
                "route_length_m": 10.9194,
                "required_steer_deg": 26.5654,
            },
        },
    }
    payload.update(overrides)
    return payload


def test_real_run09_staging_suggestion_is_eligible():
    suggestion = json.loads(REAL_SUGGESTION.read_text(encoding="utf-8"))
    eligible, reason, failure = restaging_eligibility(
        _entry_result(entry_staging_suggestion=suggestion)
    )
    assert eligible is True, (reason, failure)
    assert reason is None and failure is None


def test_eligibility_rejects_missing_suggestion():
    assert restaging_eligibility(None)[0] is False
    eligible, reason, failure = restaging_eligibility(
        _entry_result(entry_staging_suggestion={"status": "NO_STAGING"})
    )
    assert eligible is False
    assert "staging" in str(reason).lower()
    assert failure == "STAGING"


def test_eligibility_rejects_entry_motion_or_non_rejection():
    for overrides in (
        {"entry_completed": True},
        {"kernel_executions": 1},
        {"decision": "ENTRY_COMPLETED"},
    ):
        eligible, reason, failure = restaging_eligibility(_entry_result(**overrides))
        assert eligible is False, overrides
        assert failure == "ENTRY_PLANNING"


def test_eligibility_requires_selected_pose():
    suggestion = {
        "status": "EXECUTABLE_STAGING_FOUND",
        "selected": {"candidate_id": "x"},
    }
    eligible, reason, failure = restaging_eligibility(
        _entry_result(entry_staging_suggestion=suggestion)
    )
    assert eligible is False
    assert failure == "STAGING"


def test_failure_taxonomy_maps_earliest_gate():
    assert restaging_failure_class("telemetry_evidence_unavailable") == "EVIDENCE"
    assert (
        restaging_failure_class("no_executable_entry_staging_pose") == "STAGING"
    )
    assert restaging_failure_class("no_feasible_reposition_maneuver") == "STAGING"
    assert (
        restaging_failure_class("lateral_correction_failed:x") == "ALIGNMENT"
    )
    assert (
        restaging_failure_class("post_reposition_alignment_failed:x") == "ALIGNMENT"
    )
    assert restaging_failure_class("final_verification:x") == "ALIGNMENT"
    assert (
        restaging_failure_class("entry_not_feasible_after_reposition:x")
        == "ENTRY_PLANNING"
    )


def test_run18_restaging_classification_prefers_the_route_gate():
    reason = (
        "entry_not_feasible_after_reposition:"
        "entry_recovery_no_execution_ready_candidate,"
        "no_feasible_executable_entry_candidate,"
        "PRODUCTION_ROUTE:entry_route_start_heading_error:25.203>5.0,"
        "entry_route_not_execution_ready,closed_loop_evidence_expired"
    )
    assert restaging_failure_class(reason) == "ENTRY_PLANNING"

    evidence_only = (
        "entry_not_feasible_after_reposition:closed_loop_evidence_expired"
    )
    assert restaging_failure_class(evidence_only) == "EVIDENCE"


def test_eligibility_allows_a_budget_exhausted_staging_search():
    entry_result = _entry_result(
        entry_staging_suggestion={
            "status": "SEARCH_BUDGET_EXHAUSTED",
            "selected": None,
            "selector_invocations": 12,
            "search_bounds": {"max_poses": 63, "domain_pose_count": 105},
        }
    )

    eligible, reason, failure_class = restaging_eligibility(entry_result)

    assert eligible is True
    assert reason is None and failure_class is None


def test_eligibility_rejects_evidence_insufficient_staging():
    entry_result = _entry_result(
        entry_staging_suggestion={
            "status": "EVIDENCE_INSUFFICIENT",
            "selected": None,
        }
    )

    eligible, _, failure_class = restaging_eligibility(entry_result)

    assert eligible is False
    assert failure_class == "STAGING"
