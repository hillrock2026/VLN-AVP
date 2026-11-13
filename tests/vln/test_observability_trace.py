"""Unit tests for the fail-safe JSONL trace recorder.

These tests pin the properties the profiler relies on:

* one line per span, with trace/session/span/parent identifiers;
* monotonic durations and wall-clock display fields;
* exception and unfinished spans never report success;
* two Sessions or two processes do not share a parent stack;
* a broken trace target degrades to a no-op instead of failing the task.
"""

from __future__ import annotations

import json
import threading
import time
from pathlib import Path

import pytest

from vln.observability import trace
from vln.observability.trace import (
    ENV_ENABLED,
    ENV_PATH,
    ENV_SESSION_ID,
    ENV_TRACE_ID,
    TraceRecorder,
    configure_recorder,
    get_recorder,
    reset_recorder,
    span,
)


def _lines(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    return [
        json.loads(line)
        for line in path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]


@pytest.fixture(autouse=True)
def _clean_recorder():
    reset_recorder()
    yield
    reset_recorder()


def test_parent_child_identifiers_and_monotonic_duration(tmp_path: Path) -> None:
    recorder = TraceRecorder(
        tmp_path / "trace.jsonl", session_id="s-1", trace_id="trace-1"
    )
    configure_recorder(recorder)
    with span("outer", metadata={"stage": "A"}) as outer:
        time.sleep(0.002)
        with span("inner", metadata={"request_id": "r-1"}) as inner:
            assert inner.parent_span_id == outer.span_id
    recorder.close()

    rows = _lines(tmp_path / "trace.jsonl")
    assert len(rows) == 2
    by_name = {row["event_name"]: row for row in rows}
    assert by_name["outer"]["parent_span_id"] is None
    assert by_name["inner"]["parent_span_id"] == by_name["outer"]["span_id"]
    assert by_name["inner"]["span_id"] != by_name["outer"]["span_id"]
    for row in rows:
        assert row["trace_id"] == "trace-1"
        assert row["session_id"] == "s-1"
        assert row["status"] == "ok"
        assert row["duration_ms"] >= 0.0
        assert row["start_time"] and row["end_time"]
        assert row["end_monotonic_ns"] >= row["start_monotonic_ns"]


def test_exception_marks_span_error_and_reraises(tmp_path: Path) -> None:
    recorder = TraceRecorder(tmp_path / "trace.jsonl", session_id="s-err")
    configure_recorder(recorder)
    with pytest.raises(RuntimeError):
        with span("explodes"):
            raise RuntimeError("boom")
    recorder.close()

    row = _lines(tmp_path / "trace.jsonl")[0]
    assert row["status"] == "error"
    assert row["metadata"]["error_type"] == "RuntimeError"
    assert "boom" in row["metadata"]["error_message"]


def test_unfinished_span_is_incomplete_not_success(tmp_path: Path) -> None:
    recorder = TraceRecorder(tmp_path / "trace.jsonl")
    recorder.start_span("never-finished")
    recorder.close()

    row = _lines(tmp_path / "trace.jsonl")[0]
    assert row["status"] == "incomplete"


def test_explicit_finish_and_status(tmp_path: Path) -> None:
    recorder = TraceRecorder(tmp_path / "trace.jsonl")
    span_obj = recorder.start_span("manual")
    span_obj.set(decision="SAFE_STOP")
    span_obj.finish("error")
    recorder.close()

    row = _lines(tmp_path / "trace.jsonl")[0]
    assert row["status"] == "error"
    assert row["metadata"]["decision"] == "SAFE_STOP"


def test_two_sessions_do_not_cross_talk(tmp_path: Path) -> None:
    first = TraceRecorder(tmp_path / "a.jsonl", session_id="a")
    second = TraceRecorder(tmp_path / "b.jsonl", session_id="b")

    configure_recorder(first)
    with span("a-root"):
        with span("a-child"):
            pass

    configure_recorder(second)
    with span("b-root"):
        pass

    first.close()
    second.close()

    a_rows = _lines(tmp_path / "a.jsonl")
    b_rows = _lines(tmp_path / "b.jsonl")
    assert {row["session_id"] for row in a_rows} == {"a"}
    assert {row["session_id"] for row in b_rows} == {"b"}
    assert {row["event_name"] for row in a_rows} == {"a-root", "a-child"}
    b_row = b_rows[0]
    assert b_row["event_name"] == "b-root"
    assert b_row["parent_span_id"] is None
    assert b_row["trace_id"] != a_rows[0]["trace_id"]


def test_parent_stack_is_thread_local(tmp_path: Path) -> None:
    recorder = TraceRecorder(tmp_path / "trace.jsonl", session_id="threads")
    configure_recorder(recorder)
    barrier = threading.Barrier(2)
    parents: dict[str, str | None] = {}

    def worker(name: str) -> None:
        with span(name):
            barrier.wait(timeout=5)
            with span(f"{name}-child") as child:
                parents[name] = child.parent_span_id

    threads = [
        threading.Thread(target=worker, args=("t1",)),
        threading.Thread(target=worker, args=("t2",)),
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=5)
    recorder.close()

    rows = {row["event_name"]: row for row in _lines(tmp_path / "trace.jsonl")}
    assert parents["t1"] == rows["t1"]["span_id"]
    assert parents["t2"] == rows["t2"]["span_id"]
    assert rows["t1-child"]["parent_span_id"] != rows["t2"]["span_id"]
    assert rows["t2-child"]["parent_span_id"] != rows["t1"]["span_id"]


def test_disabled_recorder_is_a_noop(tmp_path: Path) -> None:
    recorder = TraceRecorder(tmp_path / "trace.jsonl", enabled=False)
    configure_recorder(recorder)
    with span("ignored") as item:
        item.set(value=1)
    recorder.close()
    assert not (tmp_path / "trace.jsonl").exists()
    assert recorder.stats["enabled"] is False


def test_broken_trace_target_degrades_to_noop(tmp_path: Path) -> None:
    blocking_file = tmp_path / "not-a-directory"
    blocking_file.write_text("x", encoding="utf-8")
    recorder = TraceRecorder(blocking_file / "trace.jsonl")
    assert recorder.enabled is False
    assert recorder.init_error
    configure_recorder(recorder)
    with span("still-safe") as item:
        item.set(ok=True)
    recorder.close()


def test_metadata_is_bounded_and_binary_is_hashed(tmp_path: Path) -> None:
    recorder = TraceRecorder(tmp_path / "trace.jsonl")
    configure_recorder(recorder)
    with span(
        "bounded",
        metadata={
            "long": "x" * 5000,
            "blob": b"abc",
            "nan": float("nan"),
        },
    ):
        pass
    recorder.close()

    row = _lines(tmp_path / "trace.jsonl")[0]
    metadata = row["metadata"]
    assert "truncated chars=5000" in metadata["long"]
    assert metadata["blob"]["bytes"] == 3
    assert metadata["nan"] == "nan"


def test_from_env_shares_trace_and_session(tmp_path: Path, monkeypatch) -> None:
    path = tmp_path / "shared.jsonl"
    monkeypatch.setenv(ENV_PATH, str(path))
    monkeypatch.setenv(ENV_TRACE_ID, "shared-trace")
    monkeypatch.setenv(ENV_SESSION_ID, "shared-session")
    monkeypatch.setenv(ENV_ENABLED, "1")

    parent = TraceRecorder.from_env(producer="parent")
    child = TraceRecorder.from_env(producer="child")
    assert parent.trace_id == child.trace_id == "shared-trace"
    assert parent.session_id == child.session_id == "shared-session"

    configure_recorder(parent)
    with span("parent-span"):
        pass
    configure_recorder(child)
    with span("child-span"):
        pass
    parent.close()
    child.close()

    rows = {row["event_name"]: row for row in _lines(path)}
    assert rows["parent-span"]["producer"] == "parent"
    assert rows["child-span"]["producer"] == "child"
    assert rows["child-span"]["trace_id"] == "shared-trace"
    # Cross-process parentage is deliberately not guessed.
    assert rows["child-span"]["parent_span_id"] is None


def test_export_env_contains_correlation_ids(tmp_path: Path) -> None:
    recorder = TraceRecorder(tmp_path / "trace.jsonl", session_id="s-export")
    env = recorder.export_env()
    assert env[ENV_TRACE_ID] == recorder.trace_id
    assert env[ENV_SESSION_ID] == "s-export"
    assert env[ENV_PATH] == str(tmp_path / "trace.jsonl")
    assert env[ENV_ENABLED] == "1"


def test_temporary_recorder_restores_previous(monkeypatch, tmp_path: Path) -> None:
    previous = TraceRecorder(tmp_path / "previous.jsonl")
    configure_recorder(previous)
    other = TraceRecorder(tmp_path / "other.jsonl")
    with trace.temporary_recorder(other):
        assert get_recorder() is other
    assert get_recorder() is previous


def test_concurrent_appends_produce_valid_json_lines(tmp_path: Path) -> None:
    path = tmp_path / "concurrent.jsonl"
    first = TraceRecorder(path, session_id="p1", producer="p1")
    second = TraceRecorder(path, session_id="p2", producer="p2")
    configure_recorder(first)
    stop = threading.Event()

    def writer(name: str) -> None:
        for index in range(50):
            with span(f"{name}-{index}", metadata={"i": index}):
                pass

    threads = [
        threading.Thread(target=writer, args=("a",)),
        threading.Thread(target=writer, args=("b",)),
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=10)
    configure_recorder(second)
    with span("second", metadata={"k": "v"}):
        pass
    first.close()
    second.close()
    stop.set()

    rows = _lines(path)
    assert len(rows) == 101
    assert all(row["schema"] == trace.SCHEMA for row in rows)


def test_host_client_emits_kernel_request_span(tmp_path: Path) -> None:
    from vln.client.host_client import HostClient
    from vln.ipc.envelope import Request, Response

    recorder = TraceRecorder(tmp_path / "trace.jsonl", session_id="driver")
    configure_recorder(recorder)
    response = Response(
        request_id="r-1",
        host_kind="kernel",
        accepted=True,
        submission_status="completed",
        observation_status="success",
        execution_status=None,
        output="{}",
        error=None,
        session_id="s-request",
        session_state="ACTIVE",
        context_revision=4,
        turn=2,
        context_updated=True,
    )
    client = HostClient(["unused"])
    client.request_line = lambda text: response  # type: ignore[assignment]
    try:
        result = client.send(
            Request(
                request_id="r-1",
                capability_id="parking.move",
                payload='{"a":1}',
                session_id="s-request",
                expected_context_revision=3,
                domain={"stage": "ENTRY", "skill": "vln.parking.entry"},
            )
        )
    finally:
        recorder.close()

    assert result is response
    row = _lines(tmp_path / "trace.jsonl")[0]
    assert row["event_name"] == "kernel.request"
    assert row["session_id"] == "s-request"
    assert row["status"] == "ok"
    meta = row["metadata"]
    assert meta["capability_id"] == "parking.move"
    assert meta["request_id"] == "r-1"
    assert meta["expected_context_revision"] == 3
    assert meta["domain_stage"] == "ENTRY"
    assert meta["context_revision"] == 4
    assert meta["session_state"] == "ACTIVE"


def test_host_client_marks_a_rejected_exchange_as_error(tmp_path: Path) -> None:
    from vln.client.host_client import HostClient
    from vln.ipc.envelope import Request, Response

    recorder = TraceRecorder(tmp_path / "trace.jsonl")
    configure_recorder(recorder)
    response = Response(
        request_id="r-2",
        host_kind="kernel",
        accepted=False,
        submission_status="rejected",
        observation_status=None,
        execution_status=None,
        output=None,
        error={"code": "capability-not-found", "message": "no"},
        session_id="s-reject",
    )
    client = HostClient(["unused"])
    client.request_line = lambda text: response  # type: ignore[assignment]
    try:
        client.send(
            Request(
                request_id="r-2",
                capability_id="missing",
                payload="{}",
                session_id="s-reject",
            )
        )
    finally:
        recorder.close()

    row = _lines(tmp_path / "trace.jsonl")[0]
    assert row["status"] == "error"
    assert row["metadata"]["accepted"] is False
    assert row["metadata"]["error_code"] == "capability-not-found"
