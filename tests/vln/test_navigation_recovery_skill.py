"""Unit tests for the minimal vln.navigation.recovery skill.

No CARLA and no model: the skill is a decision wrapper over the existing
candidate/blocked-evidence/policy chain. Real closed-loop coverage lives in
docs/evidence/vln-carla-cap-06/.
"""

from __future__ import annotations

from dataclasses import dataclass

import pytest

from vln.navigation.recovery import (
    NAVIGATION_RECOVERY_SKILL,
    RecoverySkillInput,
    RecoverySkillStatus,
    evaluate_navigation_recovery,
)


@dataclass(frozen=True)
class _Candidate:
    from_node_id: str
    to_node_id: str
    turn_class: str
    reachable: bool
    blocked: bool


def _candidate(to_node: str, *, blocked: bool = False, reachable: bool = True) -> _Candidate:
    return _Candidate("j", to_node, "RIGHT", reachable, blocked)


def _payload(**overrides) -> RecoverySkillInput:
    values = dict(
        goal_node_id="goal",
        observation_frame_id=101,
        observation_image_sha256="a" * 64,
        stop_reason="safety_precheck",
        executed=False,
        stopped=None,
        goal_reached=False,
        matched_node_id="j",
        candidates=(
            _candidate("blocked_edge", blocked=True),
            _candidate("clear_edge", blocked=False),
        ),
        failed_edge=("j", "blocked_edge"),
        blocking_evidence="fresh",
        attempts=0,
        max_attempts=2,
        recovery_enabled=True,
    )
    values.update(overrides)
    return RecoverySkillInput(**values)


def test_skill_recovers_with_one_unblocked_alternative() -> None:
    result = evaluate_navigation_recovery(_payload())
    assert result.status == RecoverySkillStatus.RECOVER
    assert result.new_observation_allowed is True
    assert (result.forward_candidates, result.blocked_candidates, result.eligible_candidates) == (
        2,
        1,
        1,
    )
    assert result.decision is not None and result.decision.allowed is True
    metadata = result.to_metadata()
    assert metadata["skill"] == NAVIGATION_RECOVERY_SKILL
    assert metadata["policy"]["status"] == "eligible"


def test_skill_stops_when_every_forward_candidate_is_confirmed_blocked() -> None:
    result = evaluate_navigation_recovery(
        _payload(
            candidates=(
                _candidate("a", blocked=True),
                _candidate("b", blocked=True),
            ),
            failed_edge=("j", "a"),
        )
    )
    assert result.status == RecoverySkillStatus.SAFE_STOP
    assert result.new_observation_allowed is False
    assert (result.forward_candidates, result.blocked_candidates, result.eligible_candidates) == (
        2,
        2,
        0,
    )
    assert "every forward candidate" in result.reason


def test_skill_requires_a_new_observation_when_evidence_is_unavailable() -> None:
    result = evaluate_navigation_recovery(
        _payload(
            blocking_evidence="unavailable",
            candidates=(_candidate("a", blocked=False), _candidate("b", blocked=False)),
            failed_edge=("j", "a"),
        )
    )
    assert result.status == RecoverySkillStatus.NEED_OBSERVATION
    assert result.new_observation_allowed is True
    assert result.blocked_candidates == 0
    assert result.eligible_candidates == 1
    assert result.to_metadata()["blocking_evidence"] == "unavailable"


def test_skill_stops_when_budget_is_exhausted() -> None:
    result = evaluate_navigation_recovery(_payload(attempts=2))
    assert result.status == RecoverySkillStatus.SAFE_STOP
    assert "budget" in result.reason


def test_skill_stops_when_recovery_is_disabled() -> None:
    result = evaluate_navigation_recovery(_payload(recovery_enabled=False))
    assert result.status == RecoverySkillStatus.SAFE_STOP


def test_skill_never_counts_the_failed_edge_as_an_alternative() -> None:
    result = evaluate_navigation_recovery(
        _payload(
            candidates=(_candidate("failed", blocked=False),),
            failed_edge=("j", "failed"),
        )
    )
    assert result.status == RecoverySkillStatus.SAFE_STOP
    assert result.eligible_candidates == 0


@pytest.mark.parametrize("reason", ["timeout", "stuck", "collision"])
def test_skill_stops_on_non_recoverable_failures(reason: str) -> None:
    result = evaluate_navigation_recovery(
        _payload(executed=True, stopped=True, stop_reason=reason)
    )
    assert result.status == RecoverySkillStatus.SAFE_STOP
    assert "not a recoverable" in result.reason


def test_skill_reports_failed_when_inputs_break_the_pipeline() -> None:
    result = evaluate_navigation_recovery(
        _payload(candidates=(object(),))  # no candidate attributes
    )
    assert result.status == RecoverySkillStatus.FAILED
    assert result.new_observation_allowed is False
    assert result.decision is not None and result.decision.allowed is False


def test_skill_rejects_a_non_payload_argument() -> None:
    with pytest.raises(TypeError):
        evaluate_navigation_recovery({})  # type: ignore[arg-type]
