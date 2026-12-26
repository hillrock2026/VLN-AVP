"""CAP-SIM-LOOP-13-WP4-A6-C1-R1 Phase 1: persistent operator abort channel.

Offline simulated-input tests only: real pipes/FIFOs and a failing reader
stream are used; no CARLA, Kernel, Taichu or vehicle motion is created.
"""

from __future__ import annotations

import json
import os
import threading
import time
from pathlib import Path

import pytest

from vln.carla.operator_abort import (
    OperatorAbortChannel,
    OperatorInputListener,
    read_operator_abort,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
LIVE_SCRIPT = REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py"


def _wait_until(predicate, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return bool(predicate())


def _fifo_fds_for(path: Path) -> list[str]:
    matches = []
    for name in os.listdir("/proc/self/fd"):
        try:
            target = os.readlink(f"/proc/self/fd/{name}")
        except OSError:
            continue
        if str(path) in target:
            matches.append(name)
    return matches


def _write_fifo(path: Path, text: str) -> None:
    fd = os.open(str(path), os.O_WRONLY | os.O_NONBLOCK)
    try:
        os.write(fd, text.encode("utf-8"))
    finally:
        os.close(fd)


# TEST-1
def test_test1_normal_hold_keeps_channel_available_without_false_abort(
    tmp_path,
) -> None:
    fifo = tmp_path / "operator_abort.fifo"
    os.mkfifo(fifo)
    holder = os.open(str(fifo), os.O_RDWR | os.O_NONBLOCK)
    channel = OperatorAbortChannel(source="test_r1_fifo_hold")
    listener = OperatorInputListener(
        channel,
        input_fifo=str(fifo),
        select_timeout_s=0.05,
    )
    try:
        metadata = listener.start()
        assert metadata["started"] is True
        assert metadata["thread_alive"] is True
        assert metadata["input_kind"] == "fifo"
        state = read_operator_abort(channel)
        assert state["available"] is True
        assert state["abort_requested"] is False
        # Non-command operator text must not trigger abort while held open.
        _write_fifo(fifo, "status\n")
        time.sleep(0.2)
        state = read_operator_abort(channel)
        assert state["available"] is True
        assert state["abort_requested"] is False
        assert channel() is False
        assert listener.metadata()["thread_alive"] is True
    finally:
        listener.close()
        os.close(holder)


# TEST-2
def test_test2_manual_abort_via_persistent_fifo_triggers_stop(
    tmp_path,
) -> None:
    fifo = tmp_path / "operator_abort.fifo"
    os.mkfifo(fifo)
    holder = os.open(str(fifo), os.O_RDWR | os.O_NONBLOCK)
    channel = OperatorAbortChannel(source="test_r1_fifo_abort")
    listener = OperatorInputListener(
        channel,
        input_fifo=str(fifo),
        select_timeout_s=0.05,
    )
    try:
        listener.start()
        assert read_operator_abort(channel)["abort_requested"] is False
        _write_fifo(fifo, "ABORT\n")
        assert _wait_until(
            lambda: read_operator_abort(channel)["abort_requested"] is True
        )
        state = read_operator_abort(channel)
        assert state["available"] is True
        assert state["abort_requested"] is True
        assert state["trigger_source"] == "operator_fifo"
        assert "operator_input:abort" in str(state["trigger_reason"])
        assert channel() is True
    finally:
        listener.close()
        os.close(holder)


# TEST-3
def test_test3_stream_eof_fails_closed_safe_stop() -> None:
    read_fd, write_fd = os.pipe()
    stream = os.fdopen(read_fd, "r", encoding="utf-8", buffering=1)
    channel = OperatorAbortChannel(source="test_r1_stream_eof")
    listener = OperatorInputListener(
        channel,
        input_stream=stream,
        select_timeout_s=0.05,
    )
    try:
        listener.start()
        assert read_operator_abort(channel)["available"] is True
        os.close(write_fd)
        assert _wait_until(
            lambda: read_operator_abort(channel)["available"] is False
        )
        state = read_operator_abort(channel)
        assert state["available"] is False
        assert state["abort_requested"] is False
        assert "operator_input_eof" in str(state["reason"])
        metadata = listener.metadata()
        assert metadata["input_eof"] is True
        assert metadata["last_error"] == "operator_input_eof"
        assert _wait_until(
            lambda: listener.metadata()["thread_alive"] is False
        )
    finally:
        listener.close()
        try:
            os.close(write_fd)
        except OSError:
            pass
        stream.close()


# TEST-4
def test_test4_fifo_writer_disconnect_fails_closed_safe_stop(tmp_path) -> None:
    fifo = tmp_path / "operator_abort.fifo"
    os.mkfifo(fifo)
    holder = os.open(str(fifo), os.O_RDWR | os.O_NONBLOCK)
    channel = OperatorAbortChannel(source="test_r1_fifo_disconnect")
    listener = OperatorInputListener(
        channel,
        input_fifo=str(fifo),
        select_timeout_s=0.05,
    )
    try:
        listener.start()
        assert read_operator_abort(channel)["available"] is True
        os.close(holder)
        holder = None
        assert _wait_until(
            lambda: read_operator_abort(channel)["available"] is False
        )
        state = read_operator_abort(channel)
        assert state["available"] is False
        assert "operator_input_eof" in str(state["reason"])
        metadata = listener.metadata()
        assert metadata["input_eof"] is True
        assert metadata["last_error"] == "operator_input_eof"
        assert metadata["channel_snapshot"]["closed_reason"] == (
            "operator_input_eof"
        )
    finally:
        listener.close()
        if holder is not None:
            os.close(holder)


# TEST-5
def test_test5_read_exception_fails_closed_safe_stop() -> None:
    class _FailingStream:
        def fileno(self):
            raise OSError("no selectable descriptor")

        def readline(self):
            raise OSError("simulated read failure")

    channel = OperatorAbortChannel(source="test_r1_read_error")
    listener = OperatorInputListener(
        channel,
        input_stream=_FailingStream(),
        select_timeout_s=0.05,
    )
    try:
        listener.start()
        assert _wait_until(
            lambda: read_operator_abort(channel)["available"] is False
        )
        state = read_operator_abort(channel)
        assert state["available"] is False
        assert state["abort_requested"] is False
        metadata = listener.metadata()
        assert metadata["last_error"] is not None
        assert "operator_input_read_error" in metadata["last_error"]
        assert "simulated read failure" in metadata["last_error"]
        assert metadata["thread_alive"] is False
        assert "simulated read failure" in str(
            metadata["channel_snapshot"]["closed_reason"]
        )
    finally:
        listener.close()


# TEST-6
def test_test6_normal_close_cleans_thread_fd_and_fifo(tmp_path) -> None:
    fifo = tmp_path / "operator_abort.fifo"
    os.mkfifo(fifo)
    holder = os.open(str(fifo), os.O_RDWR | os.O_NONBLOCK)
    channel = OperatorAbortChannel(source="test_r1_cleanup")
    listener = OperatorInputListener(
        channel,
        input_fifo=str(fifo),
        select_timeout_s=0.05,
    )
    listener.start()
    assert len(_fifo_fds_for(fifo)) == 2  # holder + listener-owned fd
    listener_names_before = [
        thread.name
        for thread in threading.enumerate()
        if thread.name == "vln-operator-abort-listener"
    ]
    assert listener_names_before
    listener.close()
    metadata = listener.metadata()
    assert metadata["closed"] is True
    assert metadata["thread_alive"] is False
    assert metadata["fifo_fd_closed"] is True
    assert metadata["channel_snapshot"]["available"] is False
    assert len(_fifo_fds_for(fifo)) == 1  # listener fd closed, holder remains
    os.close(holder)
    assert _fifo_fds_for(fifo) == []
    listener.close()  # idempotent cleanup
    assert not [
        thread
        for thread in threading.enumerate()
        if thread.name == "vln-operator-abort-listener"
        and thread.is_alive()
    ]
    os.unlink(fifo)
    assert not fifo.exists()


def test_missing_fifo_fails_closed_without_starting_thread(tmp_path) -> None:
    missing = tmp_path / "missing.fifo"
    channel = OperatorAbortChannel(source="test_r1_missing_fifo")
    listener = OperatorInputListener(channel, input_fifo=str(missing))
    metadata = listener.start()
    assert metadata["started"] is False
    assert metadata["thread_alive"] is False
    assert metadata["last_error"] == "operator_fifo_missing"
    state = read_operator_abort(channel)
    assert state["available"] is False
    assert "operator_fifo_missing" in str(state["reason"])
    listener.close()


def test_orchestrator_wires_persistent_fifo_and_fails_closed_at_startup() -> None:
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    assert "--operator-abort-fifo" in source
    listener_start = source.index(
        "result[\"operator_abort_channel\"] = operator_abort_listener.start()"
    )
    startup_check = source.index(
        "startup_abort_state = read_operator_abort(operator_abort_channel)",
        listener_start,
    )
    fail_closed = source.index(
        "operator_abort_channel_unavailable:", startup_check
    )
    raise_at = source.index(
        'raise RuntimeError(run_state["failure"])', fail_closed
    )
    carla_session = source.index("session = nav01b.Session(", raise_at)
    assert listener_start < startup_check < fail_closed < raise_at < carla_session
    segment = source[startup_check:raise_at]
    assert 'run_state["failure"]' in segment
    assert "if not startup_abort_state.get(\"available\")" in segment
    assert "operator_abort_requested_before_start" in source
    assert "input_fifo=operator_abort_fifo" in source
