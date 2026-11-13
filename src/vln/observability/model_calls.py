"""Model HTTP request accounting derived from the real trace.

The trace is the auditable source of truth: ``server_client`` emits one
``model.http`` span per real POST, including requests that are later rejected,
timed out or refused by the visual-recovery path. This module turns those
spans into per-request rows and aggregate counters, and never sums the
convenience attempt lists a driver happens to keep.
"""

from __future__ import annotations

import json
import statistics
from collections import Counter
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional

__all__ = [
    "MODEL_HTTP_EVENT",
    "read_trace_jsonl",
    "model_http_rows",
    "model_http_stats",
]

MODEL_HTTP_EVENT = "model.http"

_STAGE_DIRECTORIES = {
    "goal_understanding": "GOAL_UNDERSTANDING",
    "target_binding": "TARGET_BINDING",
    "approach": "APPROACH",
    "target_verification": "TARGET_VERIFICATION",
    "alignment": "ALIGNMENT",
    "entry": "ENTRY",
    "refinement": "POSE_REFINEMENT",
    "final": "FINAL_VERIFICATION",
}


def read_trace_jsonl(path: str | Path) -> list[dict]:
    """Read trace spans, skipping malformed or non-object lines."""

    path = Path(path)
    if not path.is_file():
        return []
    rows: list[dict] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        try:
            value = json.loads(line)
        except ValueError:
            continue
        if isinstance(value, dict):
            rows.append(value)
    return rows


def _stage_from_image_path(image_path: object) -> Optional[str]:
    if not isinstance(image_path, str) or not image_path:
        return None
    parts = Path(image_path).parts
    for part in reversed(parts):
        stage = _STAGE_DIRECTORIES.get(part)
        if stage is not None:
            return stage
    return None


def _evidence_indexes(
    evidence_rows: Iterable[Mapping[str, Any]],
) -> tuple[dict[str, Mapping[str, Any]], dict[str, Mapping[str, Any]]]:
    by_response: dict[str, Mapping[str, Any]] = {}
    by_request: dict[str, Mapping[str, Any]] = {}
    for row in evidence_rows:
        response_id = row.get("server_response_id")
        if isinstance(response_id, str) and response_id:
            by_response.setdefault(response_id, row)
        request_id = row.get("request_id")
        if isinstance(request_id, str) and request_id:
            by_request.setdefault(request_id, row)
    return by_response, by_request


def _span_response_id(span: Mapping[str, Any]) -> Optional[str]:
    meta = span.get("metadata")
    if not isinstance(meta, Mapping):
        return None
    value = meta.get("server_response_id")
    return value if isinstance(value, str) and value else None


def model_http_rows(
    trace_rows: Iterable[Mapping[str, Any]],
    evidence_rows: Iterable[Mapping[str, Any]] = (),
) -> list[dict]:
    """Return one row per distinct real ``model.http`` span.

    Evidence rows only enrich a span with the stage/prompt/raw output already
    stored elsewhere. They never add a row on their own, so a convenience list
    that repeats the same request cannot inflate the count.
    """

    by_response, by_request = _evidence_indexes(evidence_rows)
    rows: list[dict] = []
    seen_spans: set[str] = set()
    seen_responses: set[str] = set()
    for span in trace_rows:
        if span.get("event_name") != MODEL_HTTP_EVENT:
            continue
        span_id = span.get("span_id")
        if isinstance(span_id, str) and span_id in seen_spans:
            continue
        response_id = _span_response_id(span)
        if response_id is not None and response_id in seen_responses:
            continue
        meta = span.get("metadata")
        meta = meta if isinstance(meta, Mapping) else {}
        evidence = None
        if response_id is not None:
            evidence = by_response.get(response_id)
        if evidence is None:
            request_id = meta.get("request_id")
            if isinstance(request_id, str):
                evidence = by_request.get(request_id)
        stage = None if evidence is None else evidence.get("stage")
        if stage is None:
            stage = _stage_from_image_path(meta.get("image_path"))
        if stage is None:
            stage = "MODEL_TEXT" if meta.get("phase") == "text" else "UNKNOWN"
        usage = meta.get("usage")
        usage = usage if isinstance(usage, Mapping) else {}
        row = {
            "stage": stage,
            "request_id": (
                evidence.get("request_id")
                if evidence is not None
                else meta.get("request_id")
            ),
            "context_revision": (
                evidence.get("context_revision")
                if evidence is not None
                else meta.get("context_revision")
            ),
            "trace_id": span.get("trace_id"),
            "span_id": span_id,
            "producer": span.get("producer"),
            "phase": meta.get("phase"),
            "status": span.get("status"),
            "http_status": meta.get("http_status"),
            "error": meta.get("error"),
            "duration_ms": span.get("duration_ms"),
            "image_path": meta.get("image_path"),
            "server_response_id": response_id,
            "finish_reason": meta.get("finish_reason"),
            "prompt_tokens": usage.get("prompt_tokens"),
            "completion_tokens": usage.get("completion_tokens"),
            "total_tokens": usage.get("total_tokens"),
            "prompt": None if evidence is None else evidence.get("prompt"),
            "prompt_sha256": (
                None if evidence is None else evidence.get("prompt_sha256")
            ),
            "raw_output": (
                None if evidence is None else evidence.get("raw_output")
            ),
            "observation_id": (
                None if evidence is None else evidence.get("observation_id")
            ),
        }
        rows.append(row)
        if isinstance(span_id, str):
            seen_spans.add(span_id)
        if response_id is not None:
            seen_responses.add(response_id)
    return rows


def _http_success(row: Mapping[str, Any]) -> bool:
    if row.get("error"):
        return False
    if row.get("status") not in (None, "ok"):
        return False
    status = row.get("http_status")
    if isinstance(status, int):
        return 200 <= status < 300
    return True


def model_http_stats(rows: Iterable[Mapping[str, Any]]) -> dict:
    """Aggregate the request rows without hiding rejected or failed calls."""

    rows = list(rows)
    by_stage = Counter(str(row.get("stage") or "UNKNOWN") for row in rows)
    durations = [
        float(row["duration_ms"])
        for row in rows
        if isinstance(row.get("duration_ms"), (int, float))
    ]
    prompt_tokens = sum(
        int(row.get("prompt_tokens") or 0) for row in rows
    )
    completion_tokens = sum(
        int(row.get("completion_tokens") or 0) for row in rows
    )
    total_tokens = sum(int(row.get("total_tokens") or 0) for row in rows)
    successes = sum(1 for row in rows if _http_success(row))
    responses = sum(
        1
        for row in rows
        if row.get("server_response_id") or row.get("finish_reason")
    )
    return {
        "requests": len(rows),
        "successes": successes,
        "failures": len(rows) - successes,
        "responses_received": responses,
        "by_stage": dict(sorted(by_stage.items())),
        "prompt_tokens": prompt_tokens,
        "completion_tokens": completion_tokens,
        "total_tokens": total_tokens,
        "duration_ms": {
            "count": len(durations),
            "sum": round(sum(durations), 3) if durations else 0.0,
            "p50": round(statistics.median(durations), 3) if durations else None,
            "max": round(max(durations), 3) if durations else None,
        },
    }
