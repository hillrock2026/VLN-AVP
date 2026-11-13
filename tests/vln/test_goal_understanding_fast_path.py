"""Deterministic Goal Understanding fast path and its driver integration.

The tests separate three claims:

* the deterministic grammar accepts only the audited instructions;
* the unified orchestration result never fabricates a goal or model metadata;
* the live driver skips image capture/Taichu on a hit, keeps the Memory
  experiment on the original Taichu path, and refuses unsupported targets
  before any bay03 binding can start.

No CARLA process, model service, or Kernel host is used here.
"""

from __future__ import annotations

import importlib.util
import json
import sys
import types
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.nav.parking_request import (
    LANDMARK_NEAR_EXIT,
    OCCUPANCY_UNSPECIFIED,
    OCCUPANCY_VACANT,
    SIDE_LEFT,
    ParkingInstruction,
    ParkingInstructionError,
    parse_parking_instruction,
)
from vln.observability.trace import (
    TraceRecorder,
    configure_recorder,
    reset_recorder,
    span,
)
from vln.parking.goal_understanding import (
    SOURCE_DETERMINISTIC,
    SOURCE_TAICHU,
    FallbackReason,
    GoalUnderstandingResult,
    ParkingGoal,
    TARGET_SELECTION_ANY_AVAILABLE,
    TARGET_SELECTION_CONSTRAINTS,
    TARGET_SELECTION_EXPLICIT_BAY,
    TARGET_SELECTION_NEAREST_AVAILABLE,
    binding_instruction_for_goal,
    parse_deterministic_goal,
    resolve_goal_understanding,
    taichu_goal_result,
)
from vln.parking.session_decision import TaskUnderstandingAction

REPO_ROOT = Path(__file__).resolve().parents[2]

_SCRIPT_DEPENDENCIES = (
    "carla_cap07b03_align",
    "carla_cap07b04_entry",
    "carla_cap07b05_refine",
    "carla_cap07b06_final_verify",
    "carla_cap08b01_planner_navigation",
    "carla_cap08c01_session_parking",
    "carla_parking_nav",
    "carla_vln_bind_target",
    "carla_vln_navigate",
)


@pytest.fixture(autouse=True)
def _reset_trace_recorder():
    reset_recorder()
    yield
    reset_recorder()


def _goal(text: str) -> ParkingGoal:
    parsed = parse_deterministic_goal(text)
    assert parsed.goal is not None, parsed.fallback_reason
    return parsed.goal


# ---------------------------------------------------------------------------
# Deterministic grammar
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "instruction",
    [
        "停入03号车位",
        "停在03号车位",
        "停入车位03",
        "停入B03车位",
        "停入B03号车位",
        "停入 03 号 车位",
    ],
)
def test_chinese_explicit_bay03_hits(instruction: str) -> None:
    goal = _goal(instruction)
    assert goal.target_selection == TARGET_SELECTION_EXPLICIT_BAY
    assert goal.target_bay_id == "bay03"
    assert goal.occupancy == OCCUPANCY_UNSPECIFIED
    assert goal.side == "unspecified"


@pytest.mark.parametrize(
    "instruction",
    [
        "Park in bay 03",
        "Park in bay03",
        "Park in parking space 03",
        "Park in B03",
    ],
)
def test_english_explicit_bay03_forms_hit(instruction: str) -> None:
    goal = _goal(instruction)
    assert goal.target_selection == TARGET_SELECTION_EXPLICIT_BAY
    assert goal.target_bay_id == "bay03"


def test_chinese_any_available_hits() -> None:
    goal = _goal("找一个空闲车位")
    assert goal.target_selection == TARGET_SELECTION_ANY_AVAILABLE
    assert goal.target_bay_id is None
    assert goal.occupancy == OCCUPANCY_VACANT


def test_english_any_available_hits() -> None:
    goal = _goal("Find an available parking space")
    assert goal.target_selection == TARGET_SELECTION_ANY_AVAILABLE
    assert goal.target_bay_id is None
    assert goal.occupancy == OCCUPANCY_VACANT


def test_chinese_nearest_available_hits() -> None:
    goal = _goal("停入最近的空闲车位")
    assert goal.target_selection == TARGET_SELECTION_NEAREST_AVAILABLE
    assert goal.target_bay_id is None
    assert goal.occupancy == OCCUPANCY_VACANT


def test_english_nearest_available_hits() -> None:
    goal = _goal("Park in the nearest available space")
    assert goal.target_selection == TARGET_SELECTION_NEAREST_AVAILABLE
    assert goal.target_bay_id is None
    assert goal.occupancy == OCCUPANCY_VACANT


def test_side_and_landmark_templates() -> None:
    chinese_side = _goal("停在左侧的空车位")
    assert chinese_side.target_selection == TARGET_SELECTION_CONSTRAINTS
    assert chinese_side.side == SIDE_LEFT
    assert chinese_side.occupancy == OCCUPANCY_VACANT

    chinese_default = _goal("请将车辆停入左侧靠近出口的空闲车位")
    assert chinese_default.target_selection == TARGET_SELECTION_CONSTRAINTS
    assert chinese_default.side == SIDE_LEFT
    assert chinese_default.landmark == LANDMARK_NEAR_EXIT

    english_left = _goal("Park in the left vacant parking space")
    assert english_left.target_selection == TARGET_SELECTION_CONSTRAINTS
    assert english_left.side == "LEFT"
    assert english_left.occupancy == OCCUPANCY_VACANT

    english_right = _goal("Park in the vacant space on the right")
    assert english_right.target_selection == TARGET_SELECTION_CONSTRAINTS
    assert english_right.side == "RIGHT"

    english_landmark = _goal("Park in the vacant parking space near the exit")
    assert english_landmark.target_selection == TARGET_SELECTION_CONSTRAINTS
    assert english_landmark.landmark == LANDMARK_NEAR_EXIT
    assert english_landmark.side == "unspecified"


@pytest.mark.parametrize(
    "instruction",
    [
        "Park in bay 03 or bay 11",
        "停入03号车位或11号车位",
    ],
)
def test_multiple_ids_fall_back(instruction: str) -> None:
    parsed = parse_deterministic_goal(instruction)
    assert parsed.goal is None
    assert parsed.fallback_reason == FallbackReason.CONFLICTING_TARGETS


@pytest.mark.parametrize(
    "instruction",
    [
        "Do not park in bay 03",
        "不要停入03号车位",
        "Park in bay 03 if it is empty",
    ],
)
def test_negation_or_condition_falls_back(instruction: str) -> None:
    parsed = parse_deterministic_goal(instruction)
    assert parsed.goal is None
    assert parsed.fallback_reason == FallbackReason.NEGATION_OR_CONDITION


def test_conflicting_constraints_fall_back() -> None:
    parsed = parse_deterministic_goal("停在左侧右侧的车位")
    assert parsed.goal is None
    assert parsed.fallback_reason == FallbackReason.CONFLICTING_CONSTRAINTS


@pytest.mark.parametrize(
    "instruction",
    [
        "Park in bay 3",
        "停入3号车位",
        "Park in parking space 003",
        "停在车位编号12",
    ],
)
def test_unknown_id_syntax_is_not_normalized(instruction: str) -> None:
    parsed = parse_deterministic_goal(instruction)
    assert parsed.goal is None
    assert parsed.fallback_reason == FallbackReason.UNSUPPORTED_TARGET_ID


def test_missing_required_slot_falls_back() -> None:
    parsed = parse_deterministic_goal("请把车停进车位")
    assert parsed.goal is None
    assert parsed.fallback_reason == FallbackReason.MISSING_REQUIRED_SLOT


@pytest.mark.parametrize("instruction", ["", "   ", None, 42])
def test_invalid_input_falls_back(instruction: object) -> None:
    parsed = parse_deterministic_goal(instruction)
    assert parsed.goal is None
    assert parsed.fallback_reason == FallbackReason.INVALID_INPUT


def test_parser_exception_falls_back(monkeypatch: pytest.MonkeyPatch) -> None:
    import vln.parking.goal_understanding as module

    def _boom(_raw: str):
        raise RuntimeError("boom")

    monkeypatch.setattr(module, "_parse_deterministic_goal_impl", _boom)
    parsed = module.parse_deterministic_goal("Park in bay 03")
    assert parsed.goal is None
    assert parsed.fallback_reason == FallbackReason.PARSER_ERROR


def test_existing_parser_still_refuses_explicit_ids() -> None:
    with pytest.raises(ParkingInstructionError):
        parse_parking_instruction("停入03号车位")
    with pytest.raises(ParkingInstructionError):
        parse_parking_instruction("Park in bay 03")


# ---------------------------------------------------------------------------
# Contracts and result validation
# ---------------------------------------------------------------------------


def test_parking_goal_contract() -> None:
    with pytest.raises(ValueError):
        ParkingGoal(
            raw_instruction="x",
            target_selection=TARGET_SELECTION_EXPLICIT_BAY,
            target_bay_id=None,
        )
    with pytest.raises(ValueError):
        ParkingGoal(
            raw_instruction="x",
            target_selection=TARGET_SELECTION_ANY_AVAILABLE,
            target_bay_id="bay03",
        )
    with pytest.raises(ValueError):
        ParkingGoal(raw_instruction="x", target_selection="unknown")
    with pytest.raises(ValueError):
        ParkingGoal(raw_instruction="x", occupancy="maybe")


def test_result_error_implies_incomplete() -> None:
    goal = ParkingGoal(raw_instruction="x")
    with pytest.raises(ValueError):
        GoalUnderstandingResult(
            source=SOURCE_DETERMINISTIC,
            complete=True,
            goal=goal,
            unresolved_fields=(),
            fallback_reason=None,
            duration_ms=1.0,
            taichu_called=False,
            error="boom",
        )

    failed = taichu_goal_result(
        instruction="x",
        decision=TaskUnderstandingAction.START_TASK,
        goal=goal,
        error="boom",
    )
    assert failed.complete is False
    assert failed.error == "boom"
    assert failed.goal is None


def test_deterministic_result_cannot_carry_model_metadata() -> None:
    goal = ParkingGoal(raw_instruction="x")
    with pytest.raises(ValueError):
        GoalUnderstandingResult(
            source=SOURCE_DETERMINISTIC,
            complete=True,
            goal=goal,
            unresolved_fields=(),
            fallback_reason=None,
            duration_ms=1.0,
            taichu_called=True,
        )
    with pytest.raises(ValueError):
        GoalUnderstandingResult(
            source=SOURCE_DETERMINISTIC,
            complete=True,
            goal=goal,
            unresolved_fields=(),
            fallback_reason=None,
            duration_ms=1.0,
            taichu_called=False,
            model_request_id="srv-1",
        )


# ---------------------------------------------------------------------------
# Binding hand-off gate
# ---------------------------------------------------------------------------


def test_explicit_bay03_becomes_a_parking_instruction() -> None:
    instruction, error = binding_instruction_for_goal(
        _goal("Park in bay 03"),
        supported_explicit_bay_ids={"bay03"},
    )
    assert error == ""
    assert isinstance(instruction, ParkingInstruction)
    assert instruction.raw == "Park in bay 03"
    assert instruction.target_kind == "车位"
    assert instruction.occupancy == OCCUPANCY_UNSPECIFIED
    assert instruction.side == "unspecified"


def test_unsupported_explicit_bay_is_refused() -> None:
    instruction, error = binding_instruction_for_goal(
        _goal("Park in bay 11"),
        supported_explicit_bay_ids={"bay03"},
    )
    assert instruction is None
    assert error == "unsupported_explicit_bay:bay11"


@pytest.mark.parametrize(
    "text,reason",
    [
        ("Find an available parking space", "any_available"),
        ("Park in the nearest available space", "nearest_available"),
        ("找一个空闲车位", "any_available"),
        ("停入最近的空闲车位", "nearest_available"),
    ],
)
def test_search_selections_are_refused_by_the_current_driver(
    text: str, reason: str
) -> None:
    instruction, error = binding_instruction_for_goal(
        _goal(text),
        supported_explicit_bay_ids={"bay03"},
    )
    assert instruction is None
    assert error == f"unsupported_target_selection:{reason}"


def test_constraints_require_an_enforceable_side() -> None:
    allowed, error = binding_instruction_for_goal(
        _goal("请将车辆停入左侧靠近出口的空闲车位"),
        supported_explicit_bay_ids={"bay03"},
    )
    assert error == ""
    assert allowed is not None
    assert allowed.side == "LEFT"
    assert allowed.landmark == LANDMARK_NEAR_EXIT
    assert allowed.landmark_verified is False

    refused, reason = binding_instruction_for_goal(
        _goal("Park in the vacant parking space near the exit"),
        supported_explicit_bay_ids={"bay03"},
    )
    assert refused is None
    assert reason == "constraints_without_enforceable_side"


# ---------------------------------------------------------------------------
# Unified orchestration
# ---------------------------------------------------------------------------


def test_deterministic_resolution_does_not_call_fallback() -> None:
    calls = []

    def _fallback():
        calls.append(True)
        return taichu_goal_result(
            instruction="Park in bay 03",
            decision=TaskUnderstandingAction.START_TASK,
            goal=ParkingGoal(raw_instruction="Park in bay 03"),
        )

    result = resolve_goal_understanding(
        "Park in bay 03",
        taichu_fallback=_fallback,
    )
    assert calls == []
    assert result.source == SOURCE_DETERMINISTIC
    assert result.complete is True
    assert result.taichu_called is False
    assert result.model_request_id is None
    assert result.model_duration_ms is None


def test_incomplete_resolution_uses_and_overlays_the_fallback() -> None:
    def _fallback():
        return taichu_goal_result(
            instruction="Wash the car",
            decision=TaskUnderstandingAction.START_TASK,
            goal=ParkingGoal(raw_instruction="Wash the car"),
            model_request_id="srv-1",
            model_duration_ms=12.5,
        )

    result = resolve_goal_understanding("Wash the car", taichu_fallback=_fallback)
    assert result.source == SOURCE_TAICHU
    assert result.complete is True
    assert result.taichu_called is True
    assert result.fallback_reason == FallbackReason.UNSUPPORTED_ACTION
    assert result.model_request_id == "srv-1"
    assert result.model_duration_ms == 12.5
    assert result.duration_ms >= 0.0


def test_fast_path_disabled_still_uses_taichu() -> None:
    calls = []

    def _fallback():
        calls.append(True)
        return taichu_goal_result(
            instruction="Park in bay 03",
            decision=TaskUnderstandingAction.START_TASK,
            goal=ParkingGoal(raw_instruction="Park in bay 03"),
        )

    result = resolve_goal_understanding(
        "Park in bay 03",
        taichu_fallback=_fallback,
        fast_path_enabled=False,
    )
    assert calls == [True]
    assert result.source == SOURCE_TAICHU
    assert result.fallback_reason == FallbackReason.FAST_PATH_DISABLED


def test_fallback_exception_is_safe_and_not_fabricated() -> None:
    def _fallback():
        raise RuntimeError("boom")

    result = resolve_goal_understanding("Wash the car", taichu_fallback=_fallback)
    assert result.source == SOURCE_TAICHU
    assert result.complete is False
    assert result.goal is None
    assert result.taichu_called is True
    assert result.model_request_id is None
    assert "RuntimeError" in (result.error or "")


def test_invalid_fallback_type_is_safe() -> None:
    result = resolve_goal_understanding(
        "Wash the car",
        taichu_fallback=lambda: None,
    )
    assert result.complete is False
    assert result.goal is None
    assert "invalid result type" in (result.error or "")


def test_trace_metadata_has_the_required_fields() -> None:
    result = resolve_goal_understanding("Park in bay 03")
    metadata = result.to_trace_metadata()
    assert metadata["source"] == "deterministic"
    assert metadata["complete"] is True
    assert metadata["fallback_reason"] is None
    assert metadata["taichu_called"] is False
    assert metadata["model_request_id"] is None
    assert metadata["model_duration_ms"] is None
    assert metadata["duration_ms"] >= 0.0


def test_deterministic_resolution_emits_no_planner_exchange(
    tmp_path: Path,
) -> None:
    recorder = TraceRecorder(tmp_path / "trace.jsonl", session_id="s-fast")
    configure_recorder(recorder)
    try:
        with span("stage.GOAL_UNDERSTANDING") as item:
            result = resolve_goal_understanding("Park in bay 03")
            item.set(**result.to_trace_metadata())
        recorder.close()
    finally:
        reset_recorder()

    rows = [
        json.loads(line)
        for line in (tmp_path / "trace.jsonl").read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    assert [row["event_name"] for row in rows] == ["stage.GOAL_UNDERSTANDING"]
    assert rows[0]["metadata"]["source"] == "deterministic"
    assert rows[0]["metadata"]["taichu_called"] is False


# ---------------------------------------------------------------------------
# Driver integration (no CARLA, no model service)
# ---------------------------------------------------------------------------


@contextmanager
def _live_driver():
    saved = {}
    for name in ("carla", *_SCRIPT_DEPENDENCIES):
        saved[name] = sys.modules.get(name)
    sys.modules["carla"] = types.ModuleType("carla")
    for name in _SCRIPT_DEPENDENCIES:
        sys.modules[name] = types.ModuleType(name)
    module_name = "carla_cap08c02_live_parking_fast_path_under_test"
    try:
        spec = importlib.util.spec_from_file_location(
            module_name,
            REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py",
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


def _fake_capture(*_args, **_kwargs):
    return {
        "raw_image": "/tmp/fake-goal.png",
        "raw_image_sha256": "fake-sha256",
        "frame_id": 1,
    }


def _configure_driver(module) -> None:
    module.binder.parse_parking_instruction = parse_parking_instruction
    module.session01.GOAL_VIEWS = (
        ("goal_a", (0.0, 0.0, 0.0), 0.0, 0.0, 90.0),
    )
    module.session01._context_payload = lambda _state: {}
    module.session01._capture_view = _fake_capture
    module.entry04.CONTEXT_REVISION = None
    module.entry04._state = lambda _session, _ego: {
        "x": 0.0,
        "y": 0.0,
        "yaw_deg": 0.0,
        "speed": 0.0,
    }


class _HostSpy:
    def __init__(self) -> None:
        self.calls = []

    def send(self, request):
        self.calls.append(request)
        raise AssertionError("the fast path must not call the host")


class _ExplodingPlannerClient:
    def __init__(self, *_args, **_kwargs) -> None:
        raise AssertionError("the fast path must not construct HostPlannerModelClient")


class _FakePlannerClient:
    raw_output = (
        "Task: AUTONOMOUS_VALET_PARKING\n"
        "Constraints: keep the goal explicit\n"
        "Decision: START_TASK\n"
        "Evidence: fake image evidence\n"
    )
    instances = []

    def __init__(self, *_args, **_kwargs) -> None:
        self.context_revision_after = None
        self.last_exchange = None
        type(self).instances.append(self)

    def generate(self, _observation, instruction: str) -> str:
        self.last_exchange = SimpleNamespace(
            request_id="goal-req-1",
            planner_request_id="planner-1",
            context_revision=None,
            output={
                "prompt": instruction,
                "prompt_sha256": "prompt-sha",
                "context_selection": {},
                "server_response": {"server_response_id": "srv-goal-1"},
                "bridge_latency_ms": 12.5,
                "model": {"backend": "fake"},
            },
        )
        return self.raw_output


def test_driver_bay03_hit_skips_model_and_has_binding_input(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    with _live_driver() as module:
        _configure_driver(module)
        monkeypatch.setattr(module, "HostPlannerModelClient", _ExplodingPlannerClient)
        host = _HostSpy()
        task = module._run_task_understanding(
            session=None,
            ego=None,
            host_client=host,
            session_id="s-fast",
            state={},
            out_dir=tmp_path,
            instruction="Park in bay 03",
            fast_path_enabled=True,
            supported_explicit_bay_ids={"bay03"},
        )

        assert host.calls == []
        assert task["ok"] is True
        assert task["source"] == "deterministic"
        assert task["taichu_called"] is False
        assert task["attempts"] == []
        assert task["fallback_reason"] is None
        assert task["binding_instruction_error"] == ""
        binding = task.pop("_binding_instruction")
        assert isinstance(binding, ParkingInstruction)
        assert binding.raw == "Park in bay 03"
        assert task["binding_instruction_metadata"]["raw"] == "Park in bay 03"
        assert task["trace_metadata"]["source"] == "deterministic"
        assert task["trace_metadata"]["model_request_id"] is None


def test_driver_unsupported_explicit_bay_has_no_binding_input(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    with _live_driver() as module:
        _configure_driver(module)
        monkeypatch.setattr(module, "HostPlannerModelClient", _ExplodingPlannerClient)
        task = module._run_task_understanding(
            session=None,
            ego=None,
            host_client=_HostSpy(),
            session_id="s-fast",
            state={},
            out_dir=tmp_path,
            instruction="Park in bay 11",
            fast_path_enabled=True,
            supported_explicit_bay_ids={"bay03"},
        )

        assert task["ok"] is True
        assert task["_binding_instruction"] is None
        assert task["binding_instruction_metadata"] is None
        assert task["binding_instruction_error"] == "unsupported_explicit_bay:bay11"


@pytest.mark.parametrize(
    "instruction,reason",
    [
        ("Find an available parking space", "any_available"),
        ("Park in the nearest available space", "nearest_available"),
        ("找一个空闲车位", "any_available"),
        ("停入最近的空闲车位", "nearest_available"),
    ],
)
def test_driver_search_goals_do_not_enter_the_bay03_binding_path(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    instruction: str,
    reason: str,
) -> None:
    with _live_driver() as module:
        _configure_driver(module)
        monkeypatch.setattr(module, "HostPlannerModelClient", _ExplodingPlannerClient)
        task = module._run_task_understanding(
            session=None,
            ego=None,
            host_client=_HostSpy(),
            session_id="s-fast",
            state={},
            out_dir=tmp_path,
            instruction=instruction,
            fast_path_enabled=True,
            supported_explicit_bay_ids={"bay03"},
        )

        assert task["ok"] is True
        assert task["_binding_instruction"] is None
        assert task["binding_instruction_error"] == (
            f"unsupported_target_selection:{reason}"
        )


def test_driver_landmark_only_constraint_blocks_before_binding(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    with _live_driver() as module:
        _configure_driver(module)
        monkeypatch.setattr(module, "HostPlannerModelClient", _ExplodingPlannerClient)
        task = module._run_task_understanding(
            session=None,
            ego=None,
            host_client=_HostSpy(),
            session_id="s-fast",
            state={},
            out_dir=tmp_path,
            instruction="Park in the vacant parking space near the exit",
            fast_path_enabled=True,
            supported_explicit_bay_ids={"bay03"},
        )

        assert task["ok"] is True
        assert task["_binding_instruction"] is None
        assert task["binding_instruction_error"] == (
            "constraints_without_enforceable_side"
        )


def test_driver_memory_switch_forces_the_taichu_path(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    with _live_driver() as module:
        _configure_driver(module)
        _FakePlannerClient.instances.clear()
        monkeypatch.setattr(module, "HostPlannerModelClient", _FakePlannerClient)
        host = _HostSpy()
        task = module._run_task_understanding(
            session=object(),
            ego=object(),
            host_client=host,
            session_id="s-memory",
            state={},
            out_dir=tmp_path,
            instruction="Park in bay 03",
            fast_path_enabled=False,
            supported_explicit_bay_ids={"bay03"},
        )

        assert host.calls == []
        assert len(_FakePlannerClient.instances) == 1
        assert task["source"] == "taichu"
        assert task["taichu_called"] is True
        assert len(task["attempts"]) == 1
        assert task["fallback_reason"] == FallbackReason.FAST_PATH_DISABLED
        assert task["trace_metadata"]["model_request_id"] == "srv-goal-1"
        assert task["trace_metadata"]["model_duration_ms"] == 12.5
        assert module._fast_path_enabled_for_memory(()) is True
        assert module._fast_path_enabled_for_memory(("exp-1",)) is False


def test_driver_invalid_instruction_reaches_the_taichu_fallback(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    with _live_driver() as module:
        _configure_driver(module)
        _FakePlannerClient.instances.clear()
        monkeypatch.setattr(module, "HostPlannerModelClient", _FakePlannerClient)
        task = module._run_task_understanding(
            session=object(),
            ego=object(),
            host_client=_HostSpy(),
            session_id="s-fallback",
            state={},
            out_dir=tmp_path,
            instruction="Wash the car",
            fast_path_enabled=True,
            supported_explicit_bay_ids={"bay03"},
        )

        assert len(_FakePlannerClient.instances) == 1
        assert task["source"] == "taichu"
        assert task["attempts"]
        assert task["fallback_reason"] == FallbackReason.UNSUPPORTED_ACTION
        # Taichu ran, but the deterministic Binding constraint is unavailable:
        # the driver must not guess a bay and must stop before Binding.
        assert task["_binding_instruction"] is None
        assert task["binding_instruction_error"]


def test_driver_deterministic_path_has_no_planner_exchange(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    with _live_driver() as module:
        _configure_driver(module)
        monkeypatch.setattr(module, "HostPlannerModelClient", _ExplodingPlannerClient)
        recorder = TraceRecorder(tmp_path / "trace.jsonl", session_id="s-trace")
        configure_recorder(recorder)
        try:
            with span("stage.GOAL_UNDERSTANDING") as item:
                task = module._run_task_understanding(
                    session=None,
                    ego=None,
                    host_client=_HostSpy(),
                    session_id="s-trace",
                    state={},
                    out_dir=tmp_path,
                    instruction="Park in bay 03",
                    fast_path_enabled=True,
                    supported_explicit_bay_ids={"bay03"},
                )
                item.set(**task["trace_metadata"])
            recorder.close()
        finally:
            reset_recorder()

        rows = [
            json.loads(line)
            for line in (tmp_path / "trace.jsonl")
            .read_text(encoding="utf-8")
            .splitlines()
            if line.strip()
        ]
        names = [row["event_name"] for row in rows]
        assert names == ["stage.GOAL_UNDERSTANDING"]
        assert rows[0]["metadata"]["source"] == "deterministic"
        assert rows[0]["metadata"]["taichu_called"] is False
        assert "planner.exchange" not in names
