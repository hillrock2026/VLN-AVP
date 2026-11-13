"""Model HTTP accounting from the real trace, not from convenience lists."""

from __future__ import annotations

import importlib.util
import json
import sys
import types
from pathlib import Path

from vln.carla.parking_scenarios import ParkingScenario
from vln.observability.model_calls import (
    model_http_rows,
    model_http_stats,
    read_trace_jsonl,
)

REPO_ROOT = Path(__file__).resolve().parents[2]


def _span(
    *,
    span_id: str,
    response_id: str | None = None,
    image_path: str | None = None,
    http_status: int | None = 200,
    error: str | None = None,
    status: str = "ok",
    prompt_tokens: int = 10,
    completion_tokens: int = 5,
    phase: str = "image",
    duration_ms: float = 100.0,
) -> dict:
    metadata = {
        "phase": phase,
        "http_status": http_status,
        "server_response_id": response_id,
        "image_path": image_path,
        "finish_reason": "stop" if response_id else None,
        "usage": {
            "prompt_tokens": prompt_tokens,
            "completion_tokens": completion_tokens,
            "total_tokens": prompt_tokens + completion_tokens,
        },
    }
    if error:
        metadata["error"] = error
    return {
        "schema": "vln.trace.span.v1",
        "producer": "planner_bridge",
        "trace_id": "trace-1",
        "span_id": span_id,
        "parent_span_id": None,
        "event_name": "model.http",
        "duration_ms": duration_ms,
        "status": status,
        "metadata": metadata,
    }


def _evidence(
    *,
    stage: str,
    request_id: str,
    response_id: str | None,
    image_path: str | None = None,
) -> dict:
    return {
        "stage": stage,
        "request_id": request_id,
        "server_response_id": response_id,
        "image_path": image_path,
        "prompt": "prompt text",
        "prompt_sha256": "p" * 64,
        "raw_output": "Target: B1",
    }


def test_normal_request_is_counted_once_with_stage_and_tokens() -> None:
    trace = [_span(span_id="s1", response_id="srv-1")]
    evidence = [
        _evidence(stage="APPROACH", request_id="1", response_id="srv-1")
    ]
    rows = model_http_rows(trace, evidence)
    stats = model_http_stats(rows)

    assert len(rows) == 1
    assert rows[0]["stage"] == "APPROACH"
    assert rows[0]["request_id"] == "1"
    assert stats["requests"] == 1
    assert stats["successes"] == 1
    assert stats["failures"] == 0
    assert stats["responses_received"] == 1
    assert stats["by_stage"] == {"APPROACH": 1}
    assert stats["prompt_tokens"] == 10
    assert stats["completion_tokens"] == 5


def test_rejected_model_response_still_counts_as_a_real_http_request() -> None:
    trace = [_span(span_id="s1", response_id="srv-rejected")]
    evidence = [
        _evidence(
            stage="APPROACH_RECOVERY",
            request_id="vr-1",
            response_id="srv-rejected",
        )
    ]
    stats = model_http_stats(model_http_rows(trace, evidence))

    assert stats["requests"] == 1
    assert stats["successes"] == 1
    assert stats["responses_received"] == 1


def test_recovery_before_and_after_calls_are_both_counted() -> None:
    trace = [
        _span(span_id="s1", response_id="srv-initial"),
        _span(span_id="s2", response_id="srv-recovery"),
    ]
    evidence = [
        _evidence(
            stage="APPROACH_RECOVERY",
            request_id="vr-0",
            response_id="srv-initial",
        ),
        _evidence(
            stage="APPROACH_RECOVERY",
            request_id="vr-1",
            response_id="srv-recovery",
        ),
    ]
    stats = model_http_stats(model_http_rows(trace, evidence))

    assert stats["requests"] == 2
    assert stats["by_stage"] == {"APPROACH_RECOVERY": 2}


def test_timeout_or_http_exception_is_counted_as_a_failure() -> None:
    trace = [
        _span(
            span_id="s1",
            response_id=None,
            http_status=None,
            error="TimeoutError: timed out",
            status="error",
        )
    ]
    stats = model_http_stats(model_http_rows(trace, []))

    assert stats["requests"] == 1
    assert stats["successes"] == 0
    assert stats["failures"] == 1
    assert stats["responses_received"] == 0


def test_duplicate_spans_and_duplicate_evidence_do_not_double_count() -> None:
    trace = [
        _span(span_id="s1", response_id="srv-1"),
        _span(span_id="s1", response_id="srv-1"),
    ]
    evidence = [
        _evidence(stage="APPROACH", request_id="1", response_id="srv-1"),
        _evidence(stage="APPROACH", request_id="1", response_id="srv-1"),
    ]
    rows = model_http_rows(trace, evidence)

    assert len(rows) == 1
    assert model_http_stats(rows)["requests"] == 1


def test_stage_falls_back_to_the_real_image_directory() -> None:
    trace = [
        _span(
            span_id="s1",
            response_id="srv-1",
            image_path="/runs/run_01/approach/round_01_frame.png",
        )
    ]
    rows = model_http_rows(trace, [])
    assert rows[0]["stage"] == "APPROACH"


def test_read_trace_skips_malformed_lines(tmp_path: Path) -> None:
    trace_path = tmp_path / "trace.jsonl"
    trace_path.write_text(
        json.dumps(_span(span_id="s1", response_id="srv-1")) + "\n"
        + "not json\n"
        + "[]\n",
        encoding="utf-8",
    )
    rows = read_trace_jsonl(trace_path)
    assert [row["span_id"] for row in rows] == ["s1"]


# -- production benchmark integration --------------------------------------


def _load_benchmark():
    saved = sys.modules.get("carla")
    sys.modules["carla"] = types.ModuleType("carla")
    try:
        name = "cap10a01_benchmark_model_calls_under_test"
        spec = importlib.util.spec_from_file_location(
            name, REPO_ROOT / "scripts" / "cap10a01_benchmark.py"
        )
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)
        return module
    finally:
        if saved is None:
            sys.modules.pop("carla", None)
        else:
            sys.modules["carla"] = saved


benchmark = _load_benchmark()


def _scenario() -> ParkingScenario:
    return ParkingScenario(
        scenario_id="S1_w6_reference",
        start_node="w6",
        start_previous_node="w5",
        start_yaw_deg=-75.0,
        spawn={"x": -5.1, "y": -9.9, "z": 6.7, "yaw_deg": -75.0},
        target_bay="bay03",
        target_slot_node="park_slot",
        parked_obstacle_bay="bay11",
        instruction="停入左侧空闲车位",
        expected_navigable_approach=("w6", "w7", "w8", "park_entry", "park_slot"),
        success_conditions=("parking_completed",),
    )


def _write_trace(run_dir: Path, spans: list[dict]) -> None:
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / "trace.jsonl").write_text(
        "".join(json.dumps(item) + "\n" for item in spans),
        encoding="utf-8",
    )


def _recovery_result() -> dict:
    return {
        "approach": {
            "result": {
                "rounds": [
                    {
                        "round": 1,
                        "request": {
                            "planner_request_id": "2",
                            "planner_context_revision": 3,
                            "server_response_id": "srv-recovery",
                        },
                        "decision": {
                            "status": "success",
                            "raw_model_output": "Target: B1",
                        },
                        "visual_recovery": {
                            "attempts": [
                                {
                                    "attempt": 0,
                                    "phase": "initial_failure",
                                    "request": {
                                        "planner_request_id": "1",
                                        "planner_context_revision": 2,
                                        "server_response_id": "srv-initial",
                                    },
                                    "decision": {
                                        "status": "intent_rejected",
                                        "raw_model_output": "Target: B1",
                                    },
                                },
                                {
                                    "attempt": 1,
                                    "phase": "reobservation",
                                    "request": {
                                        "planner_request_id": "2",
                                        "planner_context_revision": 3,
                                        "server_response_id": "srv-recovery",
                                    },
                                    "decision": {
                                        "status": "success",
                                        "raw_model_output": "Target: B1",
                                    },
                                },
                            ]
                        },
                    }
                ]
            }
        }
    }


def test_evidence_rows_include_the_initial_rejected_call_once() -> None:
    rows = benchmark._model_call_rows(_recovery_result())
    assert len(rows) == 2
    assert [row["stage"] for row in rows] == [
        "APPROACH_RECOVERY",
        "APPROACH_RECOVERY",
    ]
    assert [row["request_id"] for row in rows] == ["1", "2"]


def test_run_summary_uses_trace_count_not_the_round_count(tmp_path: Path) -> None:
    _write_trace(
        tmp_path,
        [
            _span(span_id="s1", response_id="srv-initial"),
            _span(span_id="s2", response_id="srv-recovery"),
        ],
    )
    metrics = benchmark._metrics(
        _recovery_result(), _scenario(), tmp_path, exit_code=3
    )

    assert metrics["model_calls_source"] == "trace.model.http"
    assert metrics["model_calls"] == 2
    assert metrics["model_http_requests"] == 2
    assert metrics["model_http_failures"] == 0
    assert metrics["model_responses_received"] == 2
    assert metrics["model_calls_by_stage"] == {"APPROACH_RECOVERY": 2}


def test_run_summary_labels_the_evidence_fallback_when_trace_is_absent(
    tmp_path: Path,
) -> None:
    metrics = benchmark._metrics(
        _recovery_result(), _scenario(), tmp_path, exit_code=3
    )

    assert metrics["model_calls_source"] == "evidence_fallback_no_trace"
    assert metrics["model_calls"] == 2
    assert metrics["model_http_requests"] is None


def test_model_calls_jsonl_is_trace_shaped(tmp_path: Path) -> None:
    _write_trace(
        tmp_path,
        [_span(span_id="s1", response_id="srv-initial")],
    )
    benchmark._write_run_evidence(tmp_path, _recovery_result())
    rows = [
        json.loads(line)
        for line in (tmp_path / "model_calls.jsonl").read_text().splitlines()
        if line.strip()
    ]
    assert len(rows) == 1
    assert rows[0]["trace_id"] == "trace-1"
    assert rows[0]["span_id"] == "s1"
    assert rows[0]["server_response_id"] == "srv-initial"
