"""The recovery path writes round events, never a second formal round."""

from __future__ import annotations

import importlib.util
import inspect
import sys
import types
from contextlib import contextmanager
from pathlib import Path

from vln.stm import NavigationTaskMemory, RoundOutcome

REPO_ROOT = Path(__file__).resolve().parents[2]
_STUBBED_SCRIPTS = (
    "carla_parking_nav",
    "carla_video_recorder",
    "carla_vln_observe",
)


@contextmanager
def _navigate_module():
    saved = {name: sys.modules.get(name) for name in ("carla", *_STUBBED_SCRIPTS)}
    sys.modules["carla"] = types.ModuleType("carla")
    for name in _STUBBED_SCRIPTS:
        sys.modules[name] = types.ModuleType(name)
    sys.modules["carla_video_recorder"].VideoRecorder = object
    sys.modules["carla_vln_observe"].sha256_bytes = (
        lambda data: "sha256:" + str(len(data))
    )
    module_name = "carla_vln_navigate_recovery_events_under_test"
    try:
        spec = importlib.util.spec_from_file_location(
            module_name, REPO_ROOT / "scripts" / "carla_vln_navigate.py"
        )
        module = importlib.util.module_from_spec(spec)
        sys.modules[module_name] = module
        spec.loader.exec_module(module)
        yield module
    finally:
        sys.modules.pop(module_name, None)
        for name, original in saved.items():
            if original is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = original


def test_recovery_helper_records_a_round_event_not_a_round() -> None:
    with _navigate_module() as navigate:
        memory = NavigationTaskMemory("recovery-helper")
        collected: list[dict] = []
        navigate._record_recovery_stm_event(
            task_memory=memory,
            round_index=1,
            event_type="visual_recovery_rejected",
            outcome=RoundOutcome.REJECTED,
            collected=collected,
            payload={"attempt": 0, "status": "intent_rejected"},
        )

        assert memory.records == ()
        assert len(memory.events) == 1
        event = memory.events[0]
        assert event.round_index == 1
        assert event.event_type == "visual_recovery_rejected"
        assert collected == [event.to_payload()]

        memory.record_carla_round(
            round_index=1,
            intent_id="carla-r1",
            action="NAVIGATE_TO",
            target=None,
            visual_decision=None,
            directive=None,
            outcome=RoundOutcome.REJECTED,
            task_target="B1",
            execution=None,
            error="intent_rejected",
        )
        assert [record.round_index for record in memory.records] == [1]
        assert memory.next_round_index == 2


def test_recovery_event_then_round_record_is_the_cap11a03_p5_sequence() -> None:
    with _navigate_module() as navigate:
        memory = NavigationTaskMemory("cap11a03-p5-sequence")
        round_result: dict = {"stm": {}}
        navigate._record_recovery_stm_event(
            task_memory=memory,
            round_index=1,
            event_type="visual_recovery_rejected",
            outcome=RoundOutcome.REJECTED,
            collected=round_result["stm"].setdefault("events", []),
            payload={"attempt": 0, "status": "intent_rejected"},
        )
        navigate._record_stm_round(
            task_memory=memory,
            round_result=round_result,
            round_index=1,
            task_target="B1",
            final_outcome=None,
            execution=None,
            outcome=RoundOutcome.REJECTED,
            error="intent_rejected: TargetNotVisibleError",
        )

    assert [record.round_index for record in memory.records] == [1]
    assert memory.next_round_index == 2
    assert round_result["stm"]["record"]["round_index"] == 1
    assert [item["type"] for item in round_result["stm"]["events"]] == [
        "visual_recovery_rejected"
    ]
    assert len(memory.events_for_round(1)) == 1


def test_recovery_helper_surfaces_a_failed_stm_write() -> None:
    class FailingMemory:
        def record_round_event(self, **_kwargs):
            raise RuntimeError("ledger unavailable")

    with _navigate_module() as navigate:
        collected: list[dict] = []
        result = navigate._record_recovery_stm_event(
            task_memory=FailingMemory(),
            round_index=1,
            event_type="visual_recovery_observation",
            collected=collected,
            payload={"frame_id": 7},
        )

    assert result is None
    assert collected == [
        {
            "type": "visual_recovery_observation",
            "round": 1,
            "stm_write_error": "RuntimeError: ledger unavailable",
        }
    ]


def test_recovery_function_has_no_second_round_record_write() -> None:
    with _navigate_module() as navigate:
        source = inspect.getsource(navigate._attempt_visual_recovery)

    assert "record_carla_round" not in source
    assert "_record_recovery_stm_event" in source
    for event_type in (
        "visual_recovery_rejected",
        "visual_recovery_observation",
        "visual_recovery_model_result",
        "visual_recovery_succeeded",
        "visual_recovery_refused",
        "visual_recovery_finished",
    ):
        assert event_type in source


def test_request_summary_keeps_identity_not_the_full_prompt() -> None:
    with _navigate_module() as navigate:
        summary = navigate._stm_request_summary(
            {
                "server_response_id": "srv-1",
                "planner_request_id": "2",
                "final_prompt": "very long prompt",
                "usage": {"prompt_tokens": 10},
            }
        )

    assert summary == {
        "planner_request_id": "2",
        "server_response_id": "srv-1",
        "usage": {"prompt_tokens": 10},
    }
