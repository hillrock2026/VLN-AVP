"""CAP-18.03-08-42-R2: production operator abort channel.

The production `live_parking` task is a synchronous, operator-supervised CARLA
run.  Before R2 there was no real operator cancellation source: the runtime
only consumed an optional parameter that no production layer populated.

This module provides the production interface in two parts:

* :class:`OperatorAbortChannel` -- a thread-safe zero-argument callable backed
  by ``threading.Event``.  It is the single public channel object passed from
  the live_parking task to Alignment main/recovery/calibration and to the
  execution handler thread.
* :class:`OperatorInputListener` -- a daemon listener thread over an operator
  input stream (normally the live_parking process ``stdin`` or an operator-held
  persistent FIFO).  A real operator types one of ``abort`` / ``stop`` /
  ``cancel`` and presses Enter while the task runs; the listener calls
  ``channel.request(...)``.  Because it runs in its own thread, the
  cancellation is observable from the bridge handler thread even while the
  main Alignment thread is blocked in a synchronous Kernel request.  EOF,
  FIFO writer disconnect and read errors leave the channel permanently
  unavailable (fail-closed, never auto-reconnected).

The public read function :func:`read_operator_abort` is the only way consumers
inspect a channel.  Its contract is deliberately strict and fail-closed:

* only a zero-argument callable is accepted;
* a raw ``threading.Event`` or any other object is ``invalid`` (the caller must
  wrap it), so layers can never mix ``event.is_set()`` and ``callable()``;
* exceptions while reading are ``unreadable``;
* a non-``bool`` return is ``non_boolean``;
* a closed/invalidated channel is unavailable.

Any of those states make ``abort_requested`` fail closed in the caller.  No
CARLA, Kernel, Session, Permit, HMAC or motion is created here.
"""

from __future__ import annotations

import os
import select
import stat
import sys
import threading
from datetime import datetime, timezone
from typing import Any, Mapping, Optional, Sequence

__all__ = [
    "OPERATOR_ABORT_SCHEMA",
    "DEFAULT_ABORT_COMMANDS",
    "OperatorAbortChannel",
    "OperatorInputListener",
    "read_operator_abort",
]

OPERATOR_ABORT_SCHEMA = "vln.carla.operator_abort_read.v1"
DEFAULT_ABORT_COMMANDS: tuple[str, ...] = ("abort", "stop", "cancel")


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


class OperatorAbortChannel:
    """Thread-safe zero-argument callable cancellation channel.

    The channel is created by the live_parking task owner, remains valid for
    the whole task lifecycle and is released in the task ``finally`` block via
    :meth:`close`.  After close, reads fail closed (raise), never silently
    return ``False``.
    """

    def __init__(self, *, source: str = "live_parking_operator_input") -> None:
        if type(source) is not str or not source.strip():
            raise ValueError("operator abort channel source must be non-blank")
        self._source = source
        self._lock = threading.Lock()
        self._event = threading.Event()
        self._reason: Optional[str] = None
        self._requested_at: Optional[str] = None
        self._trigger_source: Optional[str] = None
        self._closed_reason: Optional[str] = None

    @property
    def source(self) -> str:
        return self._source

    def request(
        self, reason: str = "operator_abort", *, source: Optional[str] = None
    ) -> None:
        """Record an operator abort request from the real input listener."""

        if type(reason) is not str or not reason.strip():
            reason = "operator_abort"
        with self._lock:
            if self._closed_reason is not None:
                raise RuntimeError(
                    f"operator_abort_channel_closed:{self._closed_reason}"
                )
            if self._reason is None:
                self._reason = reason
                self._requested_at = _utc_now()
                self._trigger_source = source or self._source
            self._event.set()

    def __call__(self) -> bool:
        with self._lock:
            if self._closed_reason is not None:
                raise RuntimeError(
                    f"operator_abort_channel_closed:{self._closed_reason}"
                )
            return bool(self._event.is_set())

    def mark_unavailable(self, reason: str) -> None:
        if type(reason) is not str or not reason.strip():
            reason = "operator_abort_channel_unavailable"
        with self._lock:
            if self._closed_reason is None:
                self._closed_reason = reason

    def close(self, reason: str = "operator_input_listener_closed") -> None:
        self.mark_unavailable(reason)

    def snapshot(self) -> dict:
        with self._lock:
            return {
                "schema": "vln.carla.operator_abort_channel.v1",
                "source": self._source,
                "available": self._closed_reason is None,
                "abort_requested": bool(self._event.is_set()),
                "trigger_reason": self._reason,
                "trigger_source": self._trigger_source,
                "requested_at_utc": self._requested_at,
                "closed_reason": self._closed_reason,
            }


class OperatorInputListener:
    """Independent daemon thread reading an operator abort source.

    The listener parses whole lines from either ``input_stream`` (default
    ``sys.stdin``) or a persistent ``input_fifo`` path created by the operator.
    A line whose stripped lower-case text, or first token, is in ``commands``
    triggers ``channel.request("operator_input:<text>")``.  EOF before
    shutdown (including a FIFO writer disconnect), a read error, or a FIFO
    opening error invalidates the channel (fail-closed) unless an abort was
    already requested.  The channel is never reopened or reconnected after an
    error: consumers must stop instead of continuing stale motion.

    For selectable descriptors (terminal, pipe, FIFO) the listener uses
    ``select`` with a bounded timeout and raw non-buffered reads, so a quiet
    channel never blocks the thread and ``close()`` returns promptly.  FIFO
    descriptors opened by the listener are owned and closed on cleanup; a
    caller-provided stream remains caller-owned.
    """

    def __init__(
        self,
        channel: OperatorAbortChannel,
        *,
        input_stream: Any = None,
        input_fifo: Optional[str] = None,
        commands: Sequence[str] = DEFAULT_ABORT_COMMANDS,
        start_timeout_s: float = 1.0,
        select_timeout_s: float = 0.2,
    ) -> None:
        if not isinstance(channel, OperatorAbortChannel):
            raise TypeError("channel must be an OperatorAbortChannel")
        if input_stream is not None and input_fifo is not None:
            raise ValueError(
                "provide either input_stream or input_fifo, not both"
            )
        normalized = tuple(
            str(item).strip().lower()
            for item in commands
            if str(item).strip()
        )
        if not normalized:
            raise ValueError("at least one abort command is required")
        if (
            isinstance(start_timeout_s, bool)
            or not isinstance(start_timeout_s, (int, float))
            or float(start_timeout_s) <= 0.0
        ):
            raise ValueError("start_timeout_s must be a positive number")
        if (
            isinstance(select_timeout_s, bool)
            or not isinstance(select_timeout_s, (int, float))
            or float(select_timeout_s) <= 0.0
        ):
            raise ValueError("select_timeout_s must be a positive number")
        self._channel = channel
        self._input_stream = input_stream
        self._input_fifo = None if input_fifo is None else str(input_fifo)
        self._input_kind = (
            "fifo"
            if input_fifo is not None
            else ("stdin" if input_stream is None else "stream")
        )
        self._trigger_source = (
            "operator_fifo" if input_fifo is not None else "operator_stdin"
        )
        self._commands = frozenset(normalized)
        self._start_timeout_s = float(start_timeout_s)
        self._select_timeout_s = float(select_timeout_s)
        self._thread: Optional[threading.Thread] = None
        self._ready = threading.Event()
        self._stop = threading.Event()
        self._lock = threading.RLock()
        self._started = False
        self._closed = False
        self._last_error: Optional[str] = None
        self._input_eof = False
        self._owned_fifo_fd: Optional[int] = None
        self._fifo_fd_closed = False

    @property
    def channel(self) -> OperatorAbortChannel:
        return self._channel

    def start(self) -> dict:
        """Start the listener and wait until it has completed one poll cycle."""

        with self._lock:
            if self._closed:
                return self.metadata()
            if self._started and self._thread is not None:
                return self.metadata()
            if self._input_fifo is not None:
                try:
                    info = os.stat(self._input_fifo)
                except FileNotFoundError:
                    self._last_error = "operator_fifo_missing"
                    self._channel.mark_unavailable(self._last_error)
                    return self.metadata()
                except OSError as error:
                    self._last_error = (
                        "operator_fifo_unavailable:"
                        f"{type(error).__name__}:{error}"
                    )
                    self._channel.mark_unavailable(self._last_error)
                    return self.metadata()
                if not stat.S_ISFIFO(info.st_mode):
                    self._last_error = "operator_fifo_invalid:not_a_fifo"
                    self._channel.mark_unavailable(self._last_error)
                    return self.metadata()
                try:
                    self._owned_fifo_fd = os.open(
                        self._input_fifo, os.O_RDONLY | os.O_NONBLOCK
                    )
                except OSError as error:
                    self._last_error = (
                        "operator_fifo_open_failed:"
                        f"{type(error).__name__}:{error}"
                    )
                    self._channel.mark_unavailable(self._last_error)
                    return self.metadata()
            else:
                stream = (
                    sys.stdin
                    if self._input_stream is None
                    else self._input_stream
                )
                if stream is None:
                    self._channel.mark_unavailable(
                        "operator_input_unavailable"
                    )
                    self._last_error = "operator_input_unavailable"
                    return self.metadata()
                self._input_stream = stream
            self._thread = threading.Thread(
                target=self._run,
                name="vln-operator-abort-listener",
                daemon=True,
            )
            self._started = True
            self._thread.start()
        if not self._ready.wait(self._start_timeout_s):
            self._channel.mark_unavailable(
                "operator_input_listener_not_ready"
            )
            self._last_error = "operator_input_listener_not_ready"
        return self.metadata()

    def _run(self) -> None:
        stream = self._input_stream
        fd = self._owned_fifo_fd
        use_fd = fd is not None
        if not use_fd:
            try:
                fileno = stream.fileno()
                if isinstance(fileno, int) and fileno >= 0:
                    fd = fileno
                    use_fd = True
            except Exception:  # noqa: BLE001 - non-fd streams use readline
                use_fd = False
        pending = ""
        first_cycle = True
        try:
            while not self._stop.is_set():
                kind, payload = self._poll(stream, fd, use_fd)
                if kind == "timeout":
                    if first_cycle:
                        first_cycle = False
                        self._ready.set()
                    continue
                if kind == "error":
                    if not self._stop.is_set():
                        self._last_error = (
                            "operator_input_read_error:"
                            f"{type(payload).__name__}:{payload}"
                        )
                        self._channel.mark_unavailable(self._last_error)
                    break
                if kind == "eof":
                    self._input_eof = True
                    if self._stop.is_set():
                        break
                    if pending:
                        if self._process_line(pending):
                            break
                        pending = ""
                    snapshot = self._channel.snapshot()
                    if not snapshot.get("abort_requested"):
                        self._last_error = "operator_input_eof"
                        self._channel.mark_unavailable(
                            "operator_input_eof"
                        )
                    break
                pending += str(payload)
                while "\n" in pending:
                    line, pending = pending.split("\n", 1)
                    if self._process_line(line):
                        return
                if first_cycle:
                    first_cycle = False
                    self._ready.set()
        except Exception as error:  # noqa: BLE001 - unexpected exit fails closed
            if not self._stop.is_set():
                self._last_error = (
                    "operator_input_listener_exception:"
                    f"{type(error).__name__}:{error}"
                )
                self._channel.mark_unavailable(self._last_error)
        finally:
            self._ready.set()

    def _poll(
        self,
        stream: Any,
        fd: Optional[int],
        use_fd: bool,
    ) -> tuple[str, Any]:
        if use_fd:
            assert fd is not None
            try:
                readable, _, _ = select.select(
                    [fd], [], [], self._select_timeout_s
                )
            except Exception as error:  # noqa: BLE001 - fail closed
                return "error", error
            if not readable:
                return "timeout", None
            try:
                chunk = os.read(fd, 4096)
            except BlockingIOError:
                return "timeout", None
            except OSError as error:
                return "error", error
            if chunk == b"":
                return "eof", None
            try:
                return "data", chunk.decode("utf-8")
            except UnicodeDecodeError as error:
                return "error", error
        try:
            line = stream.readline()
        except Exception as error:  # noqa: BLE001 - fail closed
            return "error", error
        if line == "":
            return "eof", None
        if line is None:
            return "timeout", None
        return "data", str(line)

    def _process_line(self, line: str) -> bool:
        text = line.strip().lower()
        if not text:
            return False
        tokens = text.split()
        if text in self._commands or (
            tokens and tokens[0] in self._commands
        ):
            try:
                self._channel.request(
                    f"operator_input:{text}",
                    source=self._trigger_source,
                )
            except RuntimeError:
                return True
        return False

    def close(self, *, reason: str = "operator_input_listener_closed") -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
            self._stop.set()
            thread = self._thread
            owned_fd = self._owned_fifo_fd
            self._owned_fifo_fd = None
        if owned_fd is not None:
            try:
                os.close(owned_fd)
            except OSError:
                pass
            self._fifo_fd_closed = True
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)
        self._channel.close(reason)

    def metadata(self) -> dict:
        with self._lock:
            return {
                "schema": "vln.carla.operator_abort_listener.v1",
                "channel_snapshot": self._channel.snapshot(),
                "started": self._started,
                "closed": self._closed,
                "thread_alive": bool(
                    self._thread is not None and self._thread.is_alive()
                ),
                "input_eof": self._input_eof,
                "input_kind": self._input_kind,
                "input_fifo": self._input_fifo,
                "fifo_fd_closed": self._fifo_fd_closed,
                "commands": sorted(self._commands),
                "last_error": self._last_error,
                "thread_name": "vln-operator-abort-listener",
            }


def read_operator_abort(channel: Any) -> dict:
    """The single public, fail-closed reader for a cancellation channel."""

    metadata: dict[str, Any] = {
        "schema": OPERATOR_ABORT_SCHEMA,
        "channel_present": channel is not None,
        "channel_type": None,
        "available": False,
        "abort_requested": False,
        "reason": None,
        "trigger_reason": None,
        "trigger_source": None,
        "requested_at_utc": None,
    }
    if channel is None:
        metadata["reason"] = "operator_abort_channel_unavailable"
        return metadata
    if not callable(channel):
        metadata["channel_type"] = type(channel).__name__
        metadata["reason"] = (
            "operator_abort_channel_invalid:not_zero_arg_callable"
        )
        return metadata
    metadata["channel_type"] = "zero_arg_callable"
    snapshot_getter = getattr(channel, "snapshot", None)
    if callable(snapshot_getter):
        try:
            snapshot = snapshot_getter()
        except Exception as error:  # noqa: BLE001 - fail closed
            metadata["reason"] = (
                "operator_abort_channel_snapshot_failed:"
                f"{type(error).__name__}:{error}"
            )
            return metadata
        if isinstance(snapshot, Mapping):
            metadata["trigger_reason"] = snapshot.get("trigger_reason")
            metadata["trigger_source"] = snapshot.get("trigger_source")
            metadata["requested_at_utc"] = snapshot.get("requested_at_utc")
    try:
        value = channel()
    except Exception as error:  # noqa: BLE001 - unreadable channel fails closed
        metadata["reason"] = (
            "operator_abort_channel_unreadable:"
            f"{type(error).__name__}:{error}"
        )
        return metadata
    if type(value) is not bool:
        metadata["reason"] = "operator_abort_channel_non_boolean"
        return metadata
    metadata["available"] = True
    metadata["abort_requested"] = value
    return metadata
