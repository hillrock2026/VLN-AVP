#!/usr/bin/env python3
"""Aggregate CAP-11A park-run traces, GPU samples and result metrics.

The output deliberately separates what was measured, what was derived by
subtracting nested spans, and what the system cannot expose (TTFT, server
queueing, Kernel-internal authorization timing). Percentiles use the
nearest-rank definition; with five runs p95 is therefore the maximum, and the
report must say so rather than imply a large sample.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Optional

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CAMPAIGN = REPO_ROOT / "docs" / "evidence" / "vln-avp-cap-11a" / "campaign_summary.json"
DEFAULT_OUTPUT = REPO_ROOT / "docs" / "evidence" / "vln-avp-cap-11a"

_STAGE_PREFIX = "stage."
_CONTAINER_EVENTS = {
    "task.e2e",
    "session.lifecycle",
    "planner.exchange",
    "kernel.request",
    "planner.bridge_request",
    "planner.model_call",
    "carla.bridge_request",
    "binding.model_call",
    "occupancy.model_call",
    "memory.pipeline",
    "memory.retrieve_and_filter",
}


@dataclass
class Node:
    span: dict
    children: list["Node"] = field(default_factory=list)
    parent: Optional["Node"] = None
    own_ms: float = 0.0
    category: str = "other"

    @property
    def start(self) -> int:
        return int(self.span["start_monotonic_ns"])

    @property
    def end(self) -> int:
        return int(self.span["end_monotonic_ns"])

    @property
    def duration_ms(self) -> float:
        return float(self.span.get("duration_ms") or 0.0)


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False),
        encoding="utf-8",
    )


def _percentile(values: Iterable[float], p: float) -> Optional[float]:
    data = sorted(float(value) for value in values)
    if not data:
        return None
    rank = max(1, math.ceil(p / 100.0 * len(data)))
    return round(data[rank - 1], 3)


def _stats(values: Iterable[float]) -> dict:
    data = list(values)
    if not data:
        return {"n": 0, "p50": None, "p95": None, "min": None, "max": None, "sum": 0.0}
    return {
        "n": len(data),
        "p50": _percentile(data, 50),
        "p95": _percentile(data, 95),
        "min": round(min(data), 3),
        "max": round(max(data), 3),
        "sum": round(sum(data), 3),
        "mean": round(statistics.fmean(data), 3),
    }


def _category(event: str) -> str:
    if event == "model.http":
        return "model_http"
    if event == "carla.execution":
        return "carla_execution"
    if event == "carla.measure":
        return "carla_measure"
    if event.startswith("vision."):
        return "vision"
    if event.startswith("context."):
        return "context"
    if event.startswith("memory."):
        return "memory"
    if event.startswith("verification."):
        return "verification"
    if event.startswith("refinement."):
        return "refinement"
    if event == "kernel.request":
        return "kernel_overhead"
    if event == "planner.exchange":
        return "kernel_client_overhead"
    if event in (
        "planner.bridge_request",
        "planner.model_call",
        "planner.image_read",
        "planner.context_select",
        "planner.prompt_compose",
    ):
        return "bridge_overhead"
    if event == "carla.bridge_request":
        return "carla_bridge_overhead"
    if event.startswith("session."):
        return "session"
    if event.startswith(_STAGE_PREFIX):
        return "stage_overhead"
    if (
        event.startswith("planner_bridge.")
        or event.startswith("kernel.host.")
        or event.startswith("carla.execution_bridge.")
        or event in ("carla.session_setup", "carla.cleanup")
    ):
        return "setup_cleanup"
    if event == "task.e2e":
        return "uninstrumented"
    return "other"


def _union_ms(intervals: list[tuple[int, int]], *, clip: Optional[tuple[int, int]] = None) -> float:
    if not intervals:
        return 0.0
    if clip is not None:
        low, high = clip
        clipped = []
        for start, end in intervals:
            start = max(start, low)
            end = min(end, high)
            if end > start:
                clipped.append((start, end))
        intervals = clipped
    if not intervals:
        return 0.0
    intervals.sort()
    total = 0
    current_start, current_end = intervals[0]
    for start, end in intervals[1:]:
        if start <= current_end:
            current_end = max(current_end, end)
        else:
            total += current_end - current_start
            current_start, current_end = start, end
    total += current_end - current_start
    return total / 1e6


def _build_tree(spans: list[dict]) -> tuple[list[Node], dict[str, Node]]:
    nodes = [Node(span=span) for span in spans]
    by_id = {node.span["span_id"]: node for node in nodes}
    roots = []
    for node in nodes:
        parent_id = node.span.get("parent_span_id")
        parent = by_id.get(parent_id) if parent_id else None
        if parent is not None and parent is not node:
            node.parent = parent
            parent.children.append(node)
        else:
            roots.append(node)
    return roots, by_id


def _attach(parent: Node, child: Node) -> None:
    if child is parent:
        return
    if child.parent is parent:
        return
    if child.parent is not None and child in child.parent.children:
        child.parent.children.remove(child)
    child.parent = parent
    parent.children.append(child)


def _link_cross_process(nodes: list[Node]) -> None:
    planner_bridges: dict[str, Node] = {}
    carla_bridges: dict[str, Node] = {}
    for node in nodes:
        event = node.span["event_name"]
        meta = node.span.get("metadata") or {}
        if event == "planner.bridge_request" and meta.get("planner_request_id"):
            planner_bridges[str(meta["planner_request_id"])] = node
        if event == "carla.bridge_request" and meta.get("request_id"):
            carla_bridges[str(meta["request_id"])] = node

    for node in nodes:
        event = node.span["event_name"]
        if event != "planner.exchange":
            continue
        meta = node.span.get("metadata") or {}
        planner_request_id = meta.get("planner_request_id")
        if not planner_request_id:
            continue
        bridge = planner_bridges.get(str(planner_request_id))
        if bridge is None:
            continue
        kernel_child = next(
            (
                child
                for child in node.children
                if child.span["event_name"] == "kernel.request"
                and (child.span.get("metadata") or {}).get("capability_id")
                == "planner.plan"
            ),
            None,
        )
        if kernel_child is not None:
            _attach(kernel_child, bridge)

    kernels: dict[str, Node] = {}
    for node in nodes:
        if node.span["event_name"] != "kernel.request":
            continue
        request_id = (node.span.get("metadata") or {}).get("request_id")
        if request_id:
            kernels[str(request_id)] = node
    for request_id, bridge in carla_bridges.items():
        kernel = kernels.get(request_id)
        if kernel is not None:
            _attach(kernel, bridge)

    # Fallback for process-external spans that carry no explicit request id
    # (the committed-baseline shim): the model call is contained in the
    # planner.plan Kernel round-trip. This is a derived correlation, recorded
    # in the span metadata, and used only when no explicit link exists.
    planner_kernels = [
        node
        for node in nodes
        if node.span["event_name"] == "kernel.request"
        and (node.span.get("metadata") or {}).get("capability_id")
        == "planner.plan"
    ]
    for node in nodes:
        if node.span["event_name"] not in (
            "model.http",
            "planner.context_select",
            "planner.prompt_compose",
        ):
            continue
        if node.parent is not None:
            continue
        containing = [
            kernel
            for kernel in planner_kernels
            if kernel.start <= node.start and kernel.end >= node.end
        ]
        if containing:
            parent = min(containing, key=lambda item: item.duration_ms)
            _attach(parent, node)
            node.span.setdefault("metadata", {})[
                "correlation"
            ] = "time_containment"


def _compute_own_times(node: Node, seen: set[str]) -> float:
    if node.span["span_id"] in seen:
        return 0.0
    seen.add(node.span["span_id"])
    child_intervals = [(child.start, child.end) for child in node.children]
    covered = _union_ms(child_intervals, clip=(node.start, node.end))
    node.own_ms = max(0.0, node.duration_ms - covered)
    node.category = _category(node.span["event_name"])
    for child in node.children:
        _compute_own_times(child, seen)
    return node.own_ms


def _walk(node: Node) -> Iterable[Node]:
    yield node
    for child in node.children:
        yield from _walk(child)


def _run_span_analysis(trace_path: Path) -> dict:
    spans = [
        json.loads(line)
        for line in trace_path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    roots, by_id = _build_tree(spans)
    _link_cross_process(list(by_id.values()))
    root = next(
        (node for node in roots if node.span["event_name"] == "task.e2e"),
        None,
    )
    if root is None:
        candidates = [
            node for node in roots if node.span["event_name"] == "session.lifecycle"
        ]
        root = max(candidates, key=lambda item: item.duration_ms, default=None)
    if root is not None:
        _compute_own_times(root, set())
    own_by_category: dict[str, float] = defaultdict(float)
    stage_self: dict[str, float] = defaultdict(float)
    stage_model: dict[str, float] = defaultdict(float)
    stage_carla: dict[str, float] = defaultdict(float)

    def _stage_ancestor(node: Node) -> Optional[str]:
        current = node.parent
        while current is not None:
            if current.span["event_name"].startswith(_STAGE_PREFIX):
                return current.span["event_name"]
            current = current.parent
        return None

    if root is not None:
        for node in _walk(root):
            own_by_category[node.category] += node.own_ms
            event = node.span["event_name"]
            if event.startswith(_STAGE_PREFIX):
                stage_self[event] += node.own_ms
            elif event == "model.http":
                stage = _stage_ancestor(node)
                if stage:
                    stage_model[stage] += node.duration_ms
            elif event == "carla.execution":
                stage = _stage_ancestor(node)
                if stage:
                    stage_carla[stage] += node.duration_ms
    linked = set()
    if root is not None:
        linked = {node.span["span_id"] for node in _walk(root)}
    unlinked_roots = []
    for node in by_id.values():
        if node.span["span_id"] in linked:
            continue
        parent_id = None if node.parent is None else node.parent.span["span_id"]
        if parent_id is None or parent_id not in linked:
            unlinked_roots.append(node)
    for node in unlinked_roots:
        own_by_category["unlinked_process_spans"] += node.duration_ms

    events = defaultdict(list)
    for span in spans:
        events[span["event_name"]].append(span)
    stages = {
        name: round(sum(item.get("duration_ms") or 0.0 for item in items), 3)
        for name, items in events.items()
        if name.startswith(_STAGE_PREFIX)
    }

    model_calls = 0
    image_calls = 0
    image_bytes = 0
    prompt_tokens = 0
    completion_tokens = 0
    total_tokens = 0
    token_sources = defaultdict(int)
    http_ms = []
    for span in events.get("model.http", []):
        meta = span.get("metadata") or {}
        model_calls += 1
        http_ms.append(float(span.get("duration_ms") or 0.0))
        if meta.get("image_bytes") is not None:
            image_calls += 1
            image_bytes += int(meta.get("image_bytes") or 0)
        usage = meta.get("usage")
        if isinstance(usage, dict):
            prompt_tokens += int(usage.get("prompt_tokens") or 0)
            completion_tokens += int(usage.get("completion_tokens") or 0)
            total_tokens += int(usage.get("total_tokens") or 0)
            token_sources[str(meta.get("usage_source") or "unknown")] += 1
        else:
            token_sources["unavailable"] += 1

    context_updates = events.get("context.update", [])
    context_bytes = [
        int((span.get("metadata") or {}).get("payload_bytes") or 0)
        for span in context_updates
    ]
    context_chars = [
        int((span.get("metadata") or {}).get("payload_chars") or 0)
        for span in context_updates
    ]
    memory_host_calls = events.get("memory.host_call", [])
    memory_pipeline = events.get("memory.pipeline", [])
    memory_counts = {
        "host_calls": len(memory_host_calls),
        "host_call_ms": round(
            sum(float(item.get("duration_ms") or 0.0) for item in memory_host_calls),
            3,
        ),
        "pipelines": len(memory_pipeline),
        "candidates": sum(
            int((item.get("metadata") or {}).get("candidate_count") or 0)
            for item in events.get("memory.retrieve_and_filter", [])
        ),
        "injected": sum(
            len(
                (item.get("metadata") or {}).get("injected_experience_ids") or []
            )
            for item in memory_pipeline
        ),
        "retrieval_status": [
            (item.get("metadata") or {}).get("retrieval_status")
            for item in memory_pipeline
        ],
    }

    carla_spans = events.get("carla.execution", [])
    carla = {
        "executions": len(carla_spans),
        "handler_ms": round(
            sum(float(item.get("duration_ms") or 0.0) for item in carla_spans), 3
        ),
        "moved_m": round(
            sum(float((item.get("metadata") or {}).get("moved_m") or 0.0) for item in carla_spans),
            3,
        ),
        "motion_wall_s": round(
            sum(
                float((item.get("metadata") or {}).get("wall_seconds") or 0.0)
                for item in carla_spans
            ),
            3,
        ),
        "motion_sim_s": round(
            sum(
                float((item.get("metadata") or {}).get("sim_seconds") or 0.0)
                for item in carla_spans
            ),
            3,
        ),
        "statuses": defaultdict(int),
        "safety_stops": 0,
    }
    for span in carla_spans:
        meta = span.get("metadata") or {}
        carla["statuses"][str(meta.get("status"))] += 1
        if meta.get("safety_stop"):
            carla["safety_stops"] += 1
    carla["statuses"] = dict(carla["statuses"])

    vision = {
        name: len(items) for name, items in events.items() if name.startswith("vision.")
    }
    vision_ms = round(own_by_category.get("vision", 0.0), 3)
    verification_ms = round(
        own_by_category.get("verification", 0.0), 3
    )
    kernel = {
        "requests": len(events.get("kernel.request", [])),
        "request_ms": round(
            sum(
                float(item.get("duration_ms") or 0.0)
                for item in events.get("kernel.request", [])
            ),
            3,
        ),
        "overhead_ms": round(own_by_category.get("kernel_overhead", 0.0), 3),
        "planner_exchanges": len(events.get("planner.exchange", [])),
        "planner_input_parse_ms": round(
            own_by_category.get("kernel_client_overhead", 0.0), 3
        ),
    }
    decomposition = {
        key: round(value, 3) for key, value in sorted(own_by_category.items())
    }
    root_ms = None if root is None else round(root.duration_ms, 3)
    if root_ms:
        decomposition_pct = {
            key: round(value / root_ms * 100.0, 2)
            for key, value in decomposition.items()
        }
    else:
        decomposition_pct = {}
    return {
        "schema": "vln.cap11a.trace_analysis.v1",
        "trace_path": str(trace_path),
        "span_count": len(spans),
        "root_duration_ms": root_ms,
        "stage_durations_ms": stages,
        "stage_self_ms": {
            key: round(value, 3) for key, value in sorted(stage_self.items())
        },
        "stage_model_ms": {
            key: round(value, 3) for key, value in sorted(stage_model.items())
        },
        "stage_carla_ms": {
            key: round(value, 3) for key, value in sorted(stage_carla.items())
        },
        "decomposition_ms": decomposition,
        "decomposition_pct": decomposition_pct,
        "model": {
            "calls": model_calls,
            "image_calls": image_calls,
            "image_bytes": image_bytes,
            "http_ms": _stats(http_ms),
            "http_ms_list": [round(value, 3) for value in http_ms],
            "prompt_tokens": prompt_tokens,
            "completion_tokens": completion_tokens,
            "total_tokens": total_tokens,
            "token_sources": dict(token_sources),
        },
        "context": {
            "updates": len(context_updates),
            "payload_bytes_sum": sum(context_bytes),
            "payload_bytes_max": max(context_bytes, default=0),
            "payload_chars_sum": sum(context_chars),
            "build_ms": round(
                sum(
                    float(item.get("duration_ms") or 0.0)
                    for item in events.get("context.build", [])
                ),
                3,
            ),
            "verify_ms": round(
                sum(
                    float(item.get("duration_ms") or 0.0)
                    for item in events.get("context.verify", [])
                ),
                3,
            ),
        },
        "memory": memory_counts,
        "carla": carla,
        "kernel": kernel,
        "verification_ms": verification_ms,
        "vision": vision,
        "vision_ms": vision_ms,
    }


def _gpu_analysis(path: Path) -> dict:
    if not path.is_file():
        return {"available": False}
    rows = [
        json.loads(line)
        for line in path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    header = next((row for row in rows if row.get("record_type") == "header"), {})
    samples = [row for row in rows if row.get("record_type") == "sample"]
    by_gpu: dict[int, dict[str, list[float]]] = defaultdict(
        lambda: defaultdict(list)
    )
    cpu_app: dict[int, list[float]] = defaultdict(list)
    taichu_pid = header.get("taichu_pid")
    taichu_gpus: set[str] = set()
    carla_gpus: set[str] = set()
    for sample in samples:
        for gpu in sample.get("gpus") or []:
            index = int(gpu.get("index"))
            for key in (
                "utilization_gpu_pct",
                "memory_used_mib",
                "power_draw_w",
                "temperature_c",
            ):
                value = gpu.get(key)
                if isinstance(value, (int, float)):
                    by_gpu[index][key].append(float(value))
        for app in sample.get("compute_apps") or []:
            pid = app.get("pid")
            uuid = app.get("gpu_uuid")
            if pid == taichu_pid and uuid:
                taichu_gpus.add(uuid)
            if "CarlaUnreal" in str(app.get("process_name")) and uuid:
                carla_gpus.add(uuid)
            if pid == taichu_pid:
                proc = sample.get("taichu") or {}
                if isinstance(proc.get("cpu_ticks"), int):
                    cpu_app[0].append(float(proc["cpu_ticks"]))
    gpu_summary = {}
    for index, values in by_gpu.items():
        gpu_summary[str(index)] = {
            key: _stats(items) for key, items in values.items()
        }
    return {
        "available": True,
        "header": header,
        "sample_count": len(samples),
        "interval_s": header.get("interval_s"),
        "sample_cost_ms": _stats(
            [
                float(row.get("sample_cost_ms") or 0.0)
                for row in samples
                if row.get("sample_cost_ms") is not None
            ]
        ),
        "gpus": gpu_summary,
        "taichu_gpu_uuids": sorted(taichu_gpus),
        "carla_gpu_uuids": sorted(carla_gpus),
        "cpu_ticks_samples": len(cpu_app.get(0, [])),
    }


def _run_record(run: dict, trace: dict, gpu: dict, result: Optional[dict]) -> dict:
    metrics = run.get("metrics") or {}
    return {
        "run_id": run.get("run_id"),
        "status": run.get("status"),
        "reasons": run.get("reasons"),
        "process_error": run.get("process_error"),
        "exit_code": run.get("exit_code"),
        "elapsed_s": run.get("elapsed_s"),
        "experiment_group": run.get("experiment_group"),
        "trace": trace,
        "gpu": gpu,
        "result": {
            "status": None if result is None else result.get("status"),
            "parking_completed": (
                None if result is None else result.get("parking_completed")
            ),
            "session_id": None if result is None else result.get("session_id"),
            "error": None if result is None else result.get("error"),
            "final": {
                "verifier": (
                    ((result or {}).get("final") or {}).get("verifier") or {}
                ).get("decision"),
                "gate": (
                    ((result or {}).get("final") or {}).get("gate") or {}
                ).get("decision"),
                "measurement": (
                    ((result or {}).get("final") or {}).get("verifier") or {}
                ).get("measurement"),
                "carla_state": (
                    (result or {}).get("final") or {}
                ).get("carla_state"),
            },
            "cleanup": (
                (result or {}).get("entry_result") or {}
            ).get("cleanup")
            or (result or {}).get("cleanup"),
            "memory": (result or {}).get("memory"),
            "session": (result or {}).get("session"),
        },
        "metrics": metrics,
    }


def _aggregate(run_records: list[dict], campaign: dict) -> dict:
    traces = [item["trace"] for item in run_records]
    walls = [t["root_duration_ms"] for t in traces if t.get("root_duration_ms")]
    stage_names = sorted(
        {name for t in traces for name in t.get("stage_durations_ms", {})}
    )
    stage_stats = {
        name: _stats(
            [
                t["stage_durations_ms"][name]
                for t in traces
                if name in t.get("stage_durations_ms", {})
            ]
        )
        for name in stage_names
    }
    stage_detail = {
        name: {
            "inclusive_ms": _stats(
                [
                    t["stage_durations_ms"].get(name, 0.0)
                    for t in traces
                ]
            ),
            "model_ms": _stats(
                [t.get("stage_model_ms", {}).get(name, 0.0) for t in traces]
            ),
            "carla_ms": _stats(
                [t.get("stage_carla_ms", {}).get(name, 0.0) for t in traces]
            ),
            "residual_ms": _stats(
                [t.get("stage_self_ms", {}).get(name, 0.0) for t in traces]
            ),
        }
        for name in stage_names
    }
    category_names = sorted(
        {name for t in traces for name in t.get("decomposition_ms", {})}
    )
    categories = {
        name: {
            "ms": _stats(
                [
                    t["decomposition_ms"].get(name, 0.0)
                    for t in traces
                ]
            ),
            "share_pct": _stats(
                [
                    t.get("decomposition_pct", {}).get(name, 0.0)
                    for t in traces
                ]
            ),
        }
        for name in category_names
    }
    all_http = [
        value
        for trace in traces
        for value in trace.get("model", {}).get("http_ms_list", [])
    ]
    gpu_campaign = _gpu_campaign(run_records)
    return {
        "runs": len(run_records),
        "status_counts": campaign.get("status_counts"),
        "wall_ms": _stats(walls),
        "model_call_ms": _stats(all_http),
        "stage_stats": stage_stats,
        "stage_detail": stage_detail,
        "decomposition": categories,
        "model_calls": _stats([t["model"]["calls"] for t in traces]),
        "model_http_ms": _stats(
            [
                t["model"]["http_ms"]["sum"]
                for t in traces
                if t["model"]["http_ms"]["n"]
            ]
        ),
        "prompt_tokens": _stats([t["model"]["prompt_tokens"] for t in traces]),
        "completion_tokens": _stats(
            [t["model"]["completion_tokens"] for t in traces]
        ),
        "image_calls": _stats([t["model"]["image_calls"] for t in traces]),
        "image_bytes": _stats([t["model"]["image_bytes"] for t in traces]),
        "context_updates": _stats([t["context"]["updates"] for t in traces]),
        "context_bytes": _stats(
            [t["context"]["payload_bytes_sum"] for t in traces]
        ),
        "memory_host_calls": _stats([t["memory"]["host_calls"] for t in traces]),
        "carla_executions": _stats([t["carla"]["executions"] for t in traces]),
        "carla_moved_m": _stats([t["carla"]["moved_m"] for t in traces]),
        "carla_handler_ms": _stats(
            [t["carla"]["handler_ms"] for t in traces]
        ),
        "carla_motion_wall_s": _stats(
            [t["carla"]["motion_wall_s"] for t in traces]
        ),
        "carla_motion_sim_s": _stats(
            [t["carla"]["motion_sim_s"] for t in traces]
        ),
        "gpu": gpu_campaign,
        "kernel_requests": _stats([t["kernel"]["requests"] for t in traces]),
        "kernel_overhead_ms": _stats(
            [t["kernel"]["overhead_ms"] for t in traces]
        ),
        "verification_ms": _stats([t["verification_ms"] for t in traces]),
        "vision_ms": _stats([t["vision_ms"] for t in traces]),
        "session_destroyed": {
            "n": len(run_records),
            "count": sum(
                1
                for item in run_records
                if ((item.get("result") or {}).get("session") or {}).get(
                    "close", {}
                ).get("session_state")
                == "DESTROYED"
            ),
        },
    }


def _gpu_campaign(run_records: list[dict]) -> dict:
    per_gpu: dict[str, dict[str, list[float]]] = defaultdict(
        lambda: defaultdict(list)
    )
    sample_counts = []
    costs = []
    taichu_gpus: set[str] = set()
    carla_gpus: set[str] = set()
    for record in run_records:
        gpu = record.get("gpu") or {}
        if not gpu.get("available"):
            continue
        if gpu.get("sample_count") is not None:
            sample_counts.append(gpu["sample_count"])
        cost = (gpu.get("sample_cost_ms") or {}).get("mean")
        if cost is not None:
            costs.append(cost)
        taichu_gpus.update(gpu.get("taichu_gpu_uuids") or ())
        carla_gpus.update(gpu.get("carla_gpu_uuids") or ())
        for index, payload in (gpu.get("gpus") or {}).items():
            for key in (
                "utilization_gpu_pct",
                "memory_used_mib",
                "power_draw_w",
                "temperature_c",
            ):
                stats = payload.get(key) or {}
                if stats.get("p50") is not None:
                    per_gpu[index][f"{key}_p50"].append(stats["p50"])
                if stats.get("max") is not None:
                    per_gpu[index][f"{key}_max"].append(stats["max"])
    return {
        "available_runs": len(sample_counts),
        "samples": _stats([float(value) for value in sample_counts]),
        "sample_cost_ms": _stats(costs),
        "taichu_gpu_uuids": sorted(taichu_gpus),
        "carla_gpu_uuids": sorted(carla_gpus),
        "gpus": {
            index: {key: _stats(values) for key, values in payload.items()}
            for index, payload in sorted(per_gpu.items())
        },
    }


def _write_csv(path: Path, aggregate: dict) -> None:
    rows = []

    def add(metric: str, unit: str, stats: dict) -> None:
        rows.append(
            {
                "metric": metric,
                "unit": unit,
                "n": stats.get("n"),
                "p50": stats.get("p50"),
                "p95": stats.get("p95"),
                "min": stats.get("min"),
                "max": stats.get("max"),
                "sum": stats.get("sum"),
                "mean": stats.get("mean"),
            }
        )

    add("end_to_end_wall", "ms", aggregate["wall_ms"])
    for name, stats in aggregate["stage_stats"].items():
        add(f"stage.{name}", "ms", stats)
    for name, payload in aggregate["decomposition"].items():
        add(f"own.{name}", "ms", payload["ms"])
        add(f"share.{name}", "pct", payload["share_pct"])
    add("model.calls", "count", aggregate["model_calls"])
    add("model.http", "ms", aggregate["model_http_ms"])
    add("model.prompt_tokens", "tokens", aggregate["prompt_tokens"])
    add("model.completion_tokens", "tokens", aggregate["completion_tokens"])
    add("vision.image_calls", "count", aggregate["image_calls"])
    add("vision.image_bytes", "bytes", aggregate["image_bytes"])
    add("context.updates", "count", aggregate["context_updates"])
    add("context.payload_bytes", "bytes", aggregate["context_bytes"])
    add("memory.host_calls", "count", aggregate["memory_host_calls"])
    add("carla.executions", "count", aggregate["carla_executions"])
    add("carla.moved_m", "m", aggregate["carla_moved_m"])
    add("carla.handler", "ms", aggregate["carla_handler_ms"])
    add("kernel.requests", "count", aggregate["kernel_requests"])
    add("kernel.overhead", "ms", aggregate["kernel_overhead_ms"])
    add("verification", "ms", aggregate["verification_ms"])
    add("vision", "ms", aggregate["vision_ms"])
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--campaign", default=str(DEFAULT_CAMPAIGN))
    parser.add_argument("--output-dir", default=str(DEFAULT_OUTPUT))
    args = parser.parse_args(argv)
    campaign_path = Path(args.campaign)
    campaign = _read_json(campaign_path)
    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    run_records = []
    all_spans = []
    for run in campaign.get("runs") or []:
        trace_path = run.get("trace_path")
        result_path = run.get("result_path")
        result = _read_json(Path(result_path)) if result_path and Path(result_path).is_file() else None
        trace = (
            _run_span_analysis(Path(trace_path))
            if trace_path and Path(trace_path).is_file()
            else {"available": False}
        )
        trace["run_id"] = run.get("run_id")
        if trace_path and Path(trace_path).is_file():
            for line in Path(trace_path).read_text(encoding="utf-8").splitlines():
                if not line.strip():
                    continue
                span = json.loads(line)
                span["run_id"] = run.get("run_id")
                all_spans.append(span)
        gpu = _gpu_analysis(Path(run["gpu_samples_path"])) if run.get("gpu_samples_path") else {"available": False}
        run_records.append(_run_record(run, trace, gpu, result))
    all_spans.sort(
        key=lambda span: (str(span.get("run_id")), int(span.get("start_monotonic_ns") or 0))
    )
    with (output_dir / "trace_all.jsonl").open("w", encoding="utf-8") as handle:
        for span in all_spans:
            handle.write(json.dumps(span, ensure_ascii=False) + "\n")
    aggregate = _aggregate(run_records, campaign)
    success_records = [
        record for record in run_records if record.get("status") == "SUCCESS"
    ]
    aggregate_success = _aggregate(
        success_records,
        {
            "status_counts": {"SUCCESS": len(success_records)},
            "planned_repeats": campaign.get("planned_repeats"),
            "executed_repeats": len(success_records),
        },
    )
    analysis = {
        "schema": "vln.cap11a.analysis.v1",
        "campaign_path": str(campaign_path),
        "campaign": {
            "scenario_id": campaign.get("scenario_id"),
            "kernel_host": campaign.get("kernel_host"),
            "python": campaign.get("python"),
            "experiment_group": campaign.get("experiment_group"),
            "planned_repeats": campaign.get("planned_repeats"),
            "executed_repeats": campaign.get("executed_repeats"),
            "status_counts": campaign.get("status_counts"),
        },
        "runs": run_records,
        "aggregate": aggregate,
        "aggregate_success": aggregate_success,
        "percentile_method": "nearest-rank; with n=5 p95 is the maximum",
        "availability": {
            "measured": [
                "end-to-end wall-clock (root span)",
                "per-stage inclusive duration",
                "model HTTP request duration and exact server usage tokens",
                "image count/bytes presented to the model",
                "Context update payload size and revision",
                "Memory host-call and retrieval timings (when memory is enabled)",
                "CARLA handler duration, moved distance, simulated time",
                "Kernel request round-trip",
                "FinalParkingVerifier / completion-gate durations",
                "GPU utilization, memory, power, temperature and processes",
            ],
            "estimated": [
                "Kernel scheduling overhead = kernel.request duration minus linked model/CARLA spans",
                "decode throughput = completion_tokens / HTTP duration (not a server-side decode timer)",
                "p95 with five samples is the nearest-rank maximum",
            ],
            "unavailable": [
                "TTFT, prefill and decode stage times: the server is non-streaming and exposes no metrics",
                "server-side request queue and concurrency: /metrics returns 404",
                "Kernel-internal authorization/dispatch sub-timings: the host emits no timestamped phases",
                "Context injection inside the Kernel: only the surrounding round-trip is observable",
                "per-check FinalParkingVerifier timings: only the whole verifier is timed",
            ],
        },
        "notes": [
            "Every run is one Kernel Session on the CAP-08C-02 S1 reference scene.",
            "Failed and invalid runs remain in the campaign; they are not silently dropped.",
            "Single-executor CARLA simulation results are not a production safety certification.",
        ],
    }
    _write_json(output_dir / "analysis.json", analysis)
    _write_csv(output_dir / "summary.csv", aggregate)
    print(
        json.dumps(
            {
                "analysis": str(output_dir / "analysis.json"),
                "summary_csv": str(output_dir / "summary.csv"),
                "trace_all": str(output_dir / "trace_all.jsonl"),
                "executed_repeats": campaign.get("executed_repeats"),
                "status_counts": campaign.get("status_counts"),
            },
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
