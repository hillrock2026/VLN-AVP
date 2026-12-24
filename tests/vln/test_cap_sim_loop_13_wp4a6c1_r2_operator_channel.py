"""CAP-SIM-LOOP-13-WP4-A6-C1-R2: operator abort channel startup and lifecycle.

Offline simulated-input tests only (real pipes/FIFOs and /dev/null); no
CARLA, Kernel, Taichu or vehicle motion is created.  Covers normal hold,
manual ABORT, EOF, writer disconnect and the deterministic fail-closed
startup check that previously raced with the readiness flag.
"""

from __future__ import annotations

import os
import time
from pathlib import Path

from vln.carla.operator_abort import (
    OperatorAbortChannel,
    OperatorInputListener,
    read_operator_abort,
)


def _wait_until(predicate, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return bool(predicate())


def _write_fifo(path: Path, text: str) -> None:
    fd = os.open(str(path), os.O_WRONLY | os.O_NONBLOCK)
    try:
        os.write(fd, text.encode("utf-8"))
    finally:
        os.close(fd)


def test_devnull_stdin_fails_closed_before_startup_check_returns() -> None:
    for _ in range(30):
        with open(os.devnull, "r", encoding="utf-8") as stream:
            channel = OperatorAbortChannel(source="test_r2_devnull")
            listener = OperatorInputListener(
                channel, input_stream=stream, select_timeout_s=0.01
            )
            metadata = listener.start()
            state = read_operator_abort(channel)
            try:
                assert metadata["input_kind"] == "stream"
                assert metadata["last_error"] == "operator_input_eof"
                assert metadata["input_eof"] is True
                assert state["available"] is False
                assert state["abort_requested"] is False
                assert "operator_input_eof" in str(state["reason"])
            finally:
                listener.close()


def test_closed_pipe_eof_fails_closed_without_waiting_for_poll_timeout() -> None:
    read_fd, write_fd = os.pipe()
    os.close(write_fd)
    with os.fdopen(read_fd, "r", encoding="utf-8", buffering=1) as stream:
        channel = OperatorAbortChannel(source="test_r2_closed_pipe")
        listener = OperatorInputListener(
            channel,
            input_stream=stream,
            start_timeout_s=1.0,
            select_timeout_s=5.0,
        )
        try:
            metadata = listener.start()
            state = read_operator_abort(channel)
            assert metadata["last_error"] == "operator_input_eof"
            assert metadata["channel_snapshot"]["closed_reason"] == (
                "operator_input_eof"
            )
            assert state["available"] is False
            assert state["abort_requested"] is False
        finally:
            listener.close()


def test_fifo_disconnect_stays_unavailable_after_writer_reappears(
    tmp_path,
) -> None:
    fifo = tmp_path / "operator_abort.fifo"
    os.mkfifo(fifo)
    holder = os.open(str(fifo), os.O_RDWR | os.O_NONBLOCK)
    channel = OperatorAbortChannel(source="test_r2_no_reconnect")
    listener = OperatorInputListener(
        channel,
        input_fifo=str(fifo),
        select_timeout_s=0.05,
    )
    try:
        metadata = listener.start()
        assert metadata["thread_alive"] is True
        assert read_operator_abort(channel)["available"] is True

        os.close(holder)
        holder = None
        assert _wait_until(lambda: not listener.metadata()["thread_alive"])
        assert read_operator_abort(channel)["available"] is False
        assert listener.metadata()["last_error"] == "operator_input_eof"

        # A new writer opening the FIFO must not revive the dead listener or
        # resume a stale motion transaction.
        revived = os.open(str(fifo), os.O_RDWR | os.O_NONBLOCK)
        try:
            time.sleep(0.15)
            state = read_operator_abort(channel)
            metadata = listener.metadata()
            assert state["available"] is False
            assert state["abort_requested"] is False
            assert metadata["thread_alive"] is False
            assert metadata["input_eof"] is True
        finally:
            os.close(revived)
    finally:
        listener.close()
        if holder is not None:
            os.close(holder)


def test_fifo_hold_normal_manual_abort_and_disconnect(tmp_path) -> None:
    fifo = tmp_path / "operator_abort.fifo"
    os.mkfifo(fifo)
    holder = os.open(str(fifo), os.O_RDWR | os.O_NONBLOCK)
    channel = OperatorAbortChannel(source="test_r2_fifo_lifecycle")
    listener = OperatorInputListener(
        channel,
        input_fifo=str(fifo),
        select_timeout_s=0.05,
    )
    try:
        listener.start()
        _write_fifo(fifo, "status\n")
        time.sleep(0.15)
        state = read_operator_abort(channel)
        assert state["available"] is True
        assert state["abort_requested"] is False
        assert listener.metadata()["thread_alive"] is True

        _write_fifo(fifo, "ABORT\n")
        assert _wait_until(
            lambda: read_operator_abort(channel)["abort_requested"] is True
        )
        state = read_operator_abort(channel)
        assert state["available"] is True
        assert state["trigger_source"] == "operator_fifo"
    finally:
        listener.close()
        os.close(holder)
