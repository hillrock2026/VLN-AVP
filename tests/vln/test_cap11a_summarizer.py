"""Tests for the CAP-11A trace summariser using a synthetic but linked trace."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
_SCRIPT = REPO_ROOT / "scripts" / "benchmarks" / "summarize_cap11a.py"


def _load_module():
    spec = importlib.util.spec_from_file_location("cap11a_summarizer", _SCRIPT)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    import sys

    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


summarizer = _load_module()


def _span(
    name: str,
    start_ms: float,
    end_ms: float,
    *,
    span_id: str,
    parent: str | None = None,
    session: str = "s-1",
    metadata: dict | None = None,
    producer: str = "live_parking",
) -> dict:
    return {
        "schema": "vln.trace.span.v1",
        "producer": producer,
        "session_id": session,
        "trace_id": "t-1",
        "span_id": span_id,
        "parent_span_id": parent,
        "event_name": name,
        "start_time": "2026-11-01T00:00:00+00:00",
        "end_time": "2026-11-01T00:00:01+00:00",
        "start_monotonic_ns": int(start_ms * 1_000_000),
        "end_monotonic_ns": int(end_ms * 1_000_000),
        "duration_ms": end_ms - start_ms,
        "status": "ok",
        "metadata": metadata or {},
    }


def _campaign(tmp_path: Path) -> Path:
    run_dir = tmp_path / "run_01"
    run_dir.mkdir(parents=True)
    spans = [
        _span("task.e2e", 0, 1000, span_id="root"),
        _span("stage.TARGET_BINDING", 0, 600, span_id="stage-bind", parent="root"),
        _span(
            "planner.exchange",
            10,
            590,
            span_id="exchange",
            parent="stage-bind",
            metadata={
                "request_id": "outer-1",
                "planner_request_id": "42",
                "domain_stage": "TARGET_BINDING",
            },
        ),
        _span(
            "kernel.request",
            20,
            580,
            span_id="kernel-plan",
            parent="exchange",
            metadata={"request_id": "outer-1", "capability_id": "planner.plan"},
        ),
        _span(
            "planner.bridge_request",
            30,
            570,
            span_id="bridge-req",
            producer="planner_bridge",
            metadata={"request_id": "42", "planner_request_id": "42"},
        ),
        _span(
            "planner.model_call",
            40,
            550,
            span_id="bridge-model",
            parent="bridge-req",
            producer="planner_bridge",
            metadata={"request_id": "42"},
        ),
        _span(
            "model.http",
            50,
            540,
            span_id="http",
            parent="bridge-model",
            producer="planner_bridge",
            metadata={
                "phase": "image",
                "image_bytes": 1000,
                "usage": {
                    "prompt_tokens": 10,
                    "completion_tokens": 5,
                    "total_tokens": 15,
                },
                "usage_source": "server_response_usage",
            },
        ),
        _span("stage.ENTRY", 600, 1000, span_id="stage-entry", parent="root"),
        _span(
            "kernel.request",
            620,
            980,
            span_id="kernel-move",
            parent="stage-entry",
            metadata={"request_id": "req-move", "capability_id": "parking.move"},
        ),
        _span(
            "carla.bridge_request",
            630,
            970,
            span_id="carla-bridge",
            metadata={"request_id": "req-move"},
        ),
        _span(
            "carla.execution",
            640,
            960,
            span_id="carla-exec",
            parent="carla-bridge",
            metadata={
                "request_id": "req-move",
                "moved_m": 2.0,
                "wall_seconds": 0.32,
                "sim_seconds": 0.16,
            },
        ),
    ]
    (run_dir / "trace.jsonl").write_text(
        "\n".join(json.dumps(span) for span in spans) + "\n", encoding="utf-8"
    )
    gpu_rows = [
        {
            "schema": "vln.cap11a.gpu_sample.v1",
            "record_type": "header",
            "run_id": "r1",
            "interval_s": 1.0,
            "taichu_pid": 100,
        },
        {
            "schema": "vln.cap11a.gpu_sample.v1",
            "record_type": "sample",
            "run_id": "r1",
            "index": 0,
            "gpus": [
                {
                    "index": 0,
                    "utilization_gpu_pct": 80,
                    "memory_used_mib": 15000,
                    "power_draw_w": 200,
                    "temperature_c": 60,
                }
            ],
            "compute_apps": [
                {"pid": 100, "process_name": "python", "gpu_uuid": "gpu-0"},
                {"pid": 200, "process_name": "CarlaUnreal", "gpu_uuid": "gpu-1"},
            ],
            "taichu": {"cpu_ticks": 10},
            "sample_cost_ms": 30,
        },
        {
            "schema": "vln.cap11a.gpu_sample.v1",
            "record_type": "footer",
            "run_id": "r1",
            "samples": 1,
        },
    ]
    (run_dir / "gpu_samples.jsonl").write_text(
        "\n".join(json.dumps(row) for row in gpu_rows) + "\n", encoding="utf-8"
    )
    result = {
        "schema": "vln.cap08c02.live_parking.v1",
        "session_id": "s-1",
        "status": "PASS",
        "parking_completed": True,
        "final": {
            "verifier": {"decision": "FINAL_PARKING_VERIFIED"},
            "gate": {"decision": "PARKING_COMPLETED"},
        },
        "session": {"close": {"session_state": "DESTROYED"}},
    }
    (run_dir / "result.json").write_text(json.dumps(result), encoding="utf-8")
    campaign = {
        "schema": "vln.cap11a.campaign.v1",
        "scenario_id": "S1_w6_reference",
        "kernel_host": "kernel_host",
        "python": "python",
        "experiment_group": "baseline",
        "planned_repeats": 1,
        "executed_repeats": 1,
        "status_counts": {"SUCCESS": 1},
        "runs": [
            {
                "run_id": "r1",
                "status": "SUCCESS",
                "elapsed_s": 1.0,
                "trace_path": str(run_dir / "trace.jsonl"),
                "gpu_samples_path": str(run_dir / "gpu_samples.jsonl"),
                "result_path": str(run_dir / "result.json"),
                "metrics": {"parking_completed": True},
            }
        ],
    }
    path = tmp_path / "campaign_summary.json"
    path.write_text(json.dumps(campaign), encoding="utf-8")
    return path


def test_cross_process_linkage_and_decomposition(tmp_path: Path) -> None:
    campaign = _campaign(tmp_path)
    output = tmp_path / "analysis"
    assert summarizer.main(["--campaign", str(campaign), "--output-dir", str(output)]) == 0

    analysis = json.loads((output / "analysis.json").read_text(encoding="utf-8"))
    trace = analysis["runs"][0]["trace"]
    assert trace["root_duration_ms"] == 1000.0
    assert trace["model"]["calls"] == 1
    assert trace["model"]["prompt_tokens"] == 10
    assert trace["model"]["completion_tokens"] == 5
    assert trace["model"]["image_calls"] == 1
    assert trace["carla"]["executions"] == 1
    assert trace["carla"]["moved_m"] == 2.0

    decomposition = trace["decomposition_ms"]
    assert decomposition["model_http"] == 490.0
    assert decomposition["carla_execution"] == 320.0
    # kernel.request own time excludes the linked bridge/CARLA subtrees.
    assert decomposition["kernel_overhead"] == 20.0 + 20.0
    assert trace["kernel"]["overhead_ms"] == 40.0
    assert trace["decomposition_pct"]["model_http"] == 49.0
    # Cross-process bridge spans are no longer counted as unlinked noise.
    assert "unlinked_process_spans" not in decomposition

    gpu = analysis["runs"][0]["gpu"]
    assert gpu["available"] is True
    assert gpu["sample_count"] == 1
    assert gpu["gpus"]["0"]["utilization_gpu_pct"]["max"] == 80.0
    assert gpu["taichu_gpu_uuids"] == ["gpu-0"]
    assert gpu["carla_gpu_uuids"] == ["gpu-1"]

    assert (output / "summary.csv").is_file()
    assert (output / "trace_all.jsonl").is_file()
    rows = (output / "trace_all.jsonl").read_text(encoding="utf-8").splitlines()
    assert len(rows) == 11
    assert all(json.loads(row)["run_id"] == "r1" for row in rows)
