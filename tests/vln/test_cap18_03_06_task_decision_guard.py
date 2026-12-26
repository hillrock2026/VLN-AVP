from __future__ import annotations

import sys
from dataclasses import dataclass, field
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.task_decision_guard import (  # noqa: E402
    floor_mentioned,
    production_decision,
    unprompted_floor_selection,
)


def _task(floor=None, decision=None, eligible=()):
    return SimpleNamespace(
        filters=SimpleNamespace(floor_requirement=floor),
        model_understanding=(
            None if decision is None else SimpleNamespace(decision=decision)
        ),
        eligible_candidate_keys=tuple(eligible),
    )


def test_floor_detection() -> None:
    assert floor_mentioned("请停到 L5.785 层的空位") is True
    assert floor_mentioned("请停到 B1 车位") is True
    assert floor_mentioned("请停到 3 层") is True
    assert floor_mentioned("请停到地下一层的空位") is True
    assert floor_mentioned("请停到东侧靠近后墙的空位") is False


def test_unprompted_floor_is_a_conflict() -> None:
    task = _task(floor="L5.785", decision="REQUEST_OBSERVATION")
    reason = unprompted_floor_selection("请停到东侧靠近后墙的空位", task)
    assert reason is not None
    assert reason.startswith("MODEL_UNPROMPTED_FLOOR_SELECTION")


def test_prompted_floor_is_not_a_conflict() -> None:
    task = _task(floor="L5.785", decision="REQUEST_OBSERVATION")
    assert unprompted_floor_selection("请停到 L5.785 的空位", task) is None


def test_production_decision_never_executes() -> None:
    assert production_decision(_task(decision="REQUEST_OBSERVATION")) == (
        "REQUEST_OBSERVATION"
    )
    assert production_decision(_task(decision="SAFE_STOP")) == "SAFE_STOP"
    assert production_decision(_task(decision=None), conflicts=("x",)) == (
        "REQUEST_OBSERVATION"
    )
    assert production_decision(
        _task(decision="START_TASK", eligible=("k",))
    ) == "READY_FOR_NEXT_PRODUCTION_GATE"
    assert production_decision(
        _task(decision="START_TASK", eligible=())
    ) == "SAFE_STOP"

def test_production_decision_ignores_model_suggestion_notes() -> None:
    task = _task(decision="START_TASK", eligible=("k",))
    assert (
        production_decision(
            task,
            conflicts=("MODEL_UNPROMPTED_FLOOR_SELECTION:model chose L5.785",),
        )
        == "READY_FOR_NEXT_PRODUCTION_GATE"
    )


def test_sanitize_unprompted_model_constraints() -> None:
    from types import SimpleNamespace

    from vln.carla.task_decision_guard import sanitize_task_understanding

    raw = SimpleNamespace(
        target_selection="nearest_available",
        target_bay_id="",
        floor_requirement="L5.785",
        preferred_entry_side="LEFT",
        raw_text="raw",
    )
    clean, conflicts = sanitize_task_understanding(
        "请把车停到东侧靠近后墙的空车位", raw
    )
    assert clean is not raw
    assert clean.floor_requirement == "UNKNOWN"
    assert clean.target_selection == "any_available"
    assert clean.preferred_entry_side == "UNKNOWN"
    assert any("MODEL_UNPROMPTED_FLOOR_SELECTION" in item for item in conflicts)
    assert any("MODEL_UNPROMPTED_NEAREST_SELECTION" in item for item in conflicts)
    assert any("MODEL_UNPROMPTED_ENTRY_SIDE" in item for item in conflicts)
    assert raw.floor_requirement == "L5.785"  # raw object is not mutated


def test_sanitize_keeps_prompted_constraints() -> None:
    from types import SimpleNamespace

    from vln.carla.task_decision_guard import sanitize_task_understanding

    raw = SimpleNamespace(
        target_selection="nearest_available",
        target_bay_id="",
        floor_requirement="L5.785",
        preferred_entry_side="LEFT",
        raw_text="raw",
    )
    clean, conflicts = sanitize_task_understanding(
        "请找最近的 L5.785 层车位，并从左侧进入", raw
    )
    assert clean.floor_requirement == "L5.785"
    assert clean.target_selection == "nearest_available"
    assert clean.preferred_entry_side == "LEFT"
    assert conflicts == ()
