"""CAP-16-01-03-02: Alignment acceptance consistency with Entry feasibility.

The multi-candidate Entry planner can make the Alignment final pose
Entry-feasible without a restage. The production recovery policy already
documents that, once the final verification and the production Entry route are
available, the cumulative alignment improvement is evidence rather than a
blocker. These tests lock the same policy for the non-recovery path without
changing any absolute check.
"""

from __future__ import annotations

import pytest

from vln.carla.alignment_control import alignment_completion_succeeded

_BASE = dict(
    final_verification_completed=True,
    entry_feasibility_ok=True,
    overall_improvement_ok=True,
    recovery_used=False,
    recovery_ok=True,
    trajectory_violation_count=0,
    collision_count=0,
    stopped=True,
    stable=True,
)


def test_entry_feasible_pose_is_accepted_when_only_the_relative_metric_worsened():
    # CAP-16-01-03-02 run-02: lateral -0.0344 -> -0.0633 (+0.0289 > 0.02),
    # while every absolute Alignment check and the Entry route audit passed.
    assert alignment_completion_succeeded(
        **{**_BASE, "overall_improvement_ok": False}
    ) is True


def test_infeasible_entry_without_recovery_still_blocks():
    assert alignment_completion_succeeded(
        **{
            **_BASE,
            "entry_feasibility_ok": False,
            "overall_improvement_ok": False,
        }
    ) is False


def test_a_failed_recovery_still_blocks():
    assert alignment_completion_succeeded(
        **{
            **_BASE,
            "overall_improvement_ok": False,
            "recovery_used": True,
            "recovery_ok": False,
        }
    ) is False


def test_absolute_failures_still_block_even_with_entry_feasible():
    assert alignment_completion_succeeded(
        **{**_BASE, "final_verification_completed": False}
    ) is False
    assert alignment_completion_succeeded(
        **{**_BASE, "trajectory_violation_count": 1}
    ) is False
    assert alignment_completion_succeeded(
        **{**_BASE, "collision_count": 1}
    ) is False
    assert alignment_completion_succeeded(**{**_BASE, "stopped": False}) is False
    assert alignment_completion_succeeded(**{**_BASE, "stable": False}) is False


def test_arguments_are_strict():
    with pytest.raises(TypeError):
        alignment_completion_succeeded(**{**_BASE, "stopped": 1})
    with pytest.raises(ValueError):
        alignment_completion_succeeded(**{**_BASE, "collision_count": -1})
    with pytest.raises(ValueError):
        alignment_completion_succeeded(
            **{**_BASE, "trajectory_violation_count": True}
        )