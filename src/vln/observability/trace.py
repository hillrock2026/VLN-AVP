"""Minimal, fail-safe runtime tracing for VLN-AVP.

One JSONL line per completed span. Durations always come from a monotonic
clock; wall-clock timestamps exist only for display and cross-process ordering.
The recorder never raises into the caller: a missing directory, a full disk or
a malformed metadata value degrades to a dropped line, not a failed task.

Cross-process correlation is explicit. The parent exports ``VLN_TRACE_PATH``,
``VLN_TRACE_ID`` and ``VLN_TRACE_SESSION_ID``; a child process calls
:meth:`TraceRecorder.from_env` and appends to the same file. A parent span id is
never guessed: when the parent lives in another process, ``parent_span_id``
stays ``null`` and the correlation key (``request_id`` / ``planner_request_id``)
is written into ``metadata`` instead.
"""

from __future__ import annotations

import fcntl
import hashlib
import json
import math
import os
import threading
import time
import uuid
from contextlib import contextmanager
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterator, Mapping, Optional

__all__ = [
    "SCHEMA",
    "ENV_ENABLED",
    "ENV_PATH",
    "ENV_PRODUCER",
    "ENV_SESSION_ID",
    "ENV_TRACE_ID",
    "Span",
    "TraceRecorder",
    "configure_recorder",
    "get_recorder",
    "reset_recorder",
    "span",
    "trace_span",
]

SCHEMA = "vln.trace.span.v1"

ENV_ENABLED = "VLN_TRACE_ENABLED"
ENV_PATH = "VLN_TRACE_PATH"
ENV_PRODUCER = "VLN_TRACE_PRODUCER"
ENV_SESSION_ID = "VLN_TRACE_SESSION_ID"
ENV_TRACE_ID = "VLN_TRACE_ID"

_MAX_STRING_CHARS = 512
_MAX_METADATA_CHARS = 8192
_MAX_LIST_ITEMS = 50
_MAX_DEPTH = 4
_UNSET = object()

_clock = time.monotonic_ns


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _new_id() -> str:
    return uuid.uuid4().hex[:16]


def _sha256_text(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8", "replace")).hexdigest()


def _short(value: Any, limit: int = _MAX_STRING_CHARS) -> Any:
    if not isinstance(value, str) or len(value) <= limit:
        return value
    return (
        value[:limit]
        + f"...<truncated chars={len(value)} sha256={_sha256_text(value)}>"
    )


def _jsonable(value: Any, depth: int = 0) -> Any:
    if value is None or isinstance(value, (bool, int)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else str(value)
    if isinstance(value, str):
        return _short(value)
    if isinstance(value, (bytes, bytearray)):
        data = bytes(value)
        return {
            "bytes": len(data),
            "sha256": hashlib.sha256(data).hexdigest(),
        }
    if depth >= _MAX_DEPTH:
        return _short(str(value))
    if isinstance(value, Mapping):
        return {
            str(key): _jsonable(item, depth + 1)
            for key, item in list(value.items())[:_MAX_LIST_ITEMS]
        }
    if isinstance(value, (list, tuple, set, frozenset)):
        return [
            _jsonable(item, depth + 1)
            for item in list(value)[:_MAX_LIST_ITEMS]
        ]
    return _short(str(value))


def _bounded_metadata(metadata: Mapping[str, Any] | None) -> dict:
    if not metadata:
        return {}
    try:
        clean = {str(key): _jsonable(value) for key, value in metadata.items()}
    except Exception:
        return {"_metadata_error": True}
    try:
        encoded = json.dumps(clean, ensure_ascii=False, separators=(",", ":"))
    except Exception:
        return {"_metadata_error": True, "keys": sorted(clean)}
    if len(encoded) <= _MAX_METADATA_CHARS:
        return clean
    return {
        "_truncated": True,
        "keys": sorted(clean),
        "chars": len(encoded),
        "sha256": _sha256_text(encoded),
    }


@dataclass
class _Record:
    session_id: Optional[str]
    trace_id: str
    span_id: str
    parent_span_id: Optional[str]
    event_name: str
    start_time: str
    start_monotonic_ns: int
    status: str
    metadata: dict = field(default_factory=dict)


class Span:
    """One open span. Use it as a context manager or call :meth:`finish`."""

    __slots__ = (
        "_recorder",
        "_record",
        "_start_ns",
        "_finished",
        "_status",
        "_lock",
    )

    def __init__(self, recorder: "TraceRecorder", record: _Record) -> None:
        self._recorder = recorder
        self._record = record
        self._start_ns = record.start_monotonic_ns
        self._finished = False
        self._status: Optional[str] = None
        self._lock = threading.Lock()

    # -- identity ------------------------------------------------------
    @property
    def trace_id(self) -> str:
        return self._record.trace_id

    @property
    def span_id(self) -> str:
        return self._record.span_id

    @property
    def parent_span_id(self) -> Optional[str]:
        return self._record.parent_span_id

    @property
    def session_id(self) -> Optional[str]:
        return self._record.session_id

    @property
    def event_name(self) -> str:
        return self._record.event_name

    @property
    def start_time(self) -> str:
        return self._record.start_time

    @property
    def finished(self) -> bool:
        return self._finished

    # -- mutable metadata ----------------------------------------------
    def set(self, **metadata: Any) -> "Span":
        with self._lock:
            if not self._finished:
                self._record.metadata.update(metadata)
        return self

    add_metadata = set

    def set_status(self, status: str) -> "Span":
        if status not in ("ok", "error", "cancelled", "incomplete"):
            raise ValueError(f"unsupported span status: {status!r}")
        self._status = status
        return self

    # -- lifecycle -----------------------------------------------------
    def finish(self, status: Optional[str] = None) -> "Span":
        with self._lock:
            if self._finished:
                return self
            self._finished = True
            chosen = status or self._status or "ok"
        self._recorder._finish(self, chosen)
        return self

    def __enter__(self) -> "Span":
        return self

    def __exit__(self, exc_type, exc, tb) -> bool:
        if exc_type is not None:
            with self._lock:
                if not self._finished:
                    self._record.metadata["error_type"] = exc_type.__name__
                    self._record.metadata["error_message"] = _short(str(exc))
            self.finish("cancelled" if exc_type is GeneratorExit else "error")
        else:
            self.finish()
        return False


class TraceRecorder:
    """Append-only JSONL span writer.

    ``enabled=False`` (or a construction failure) turns every span into a
    no-op. The recorder is safe to share between threads; the parent stack is
    thread-local, so two concurrent requests never adopt each other's parent.
    """

    def __init__(
        self,
        path: str | os.PathLike[str] | None,
        *,
        session_id: Optional[str] = None,
        trace_id: Optional[str] = None,
        producer: str = "python",
        enabled: bool = True,
    ) -> None:
        self._path = None if path is None else str(path)
        self.session_id = session_id
        self.trace_id = trace_id or _new_id()
        self.producer = producer
        self.enabled = bool(enabled) and bool(self._path)
        self._closed = False
        self._lock = threading.RLock()
        self._local = threading.local()
        self._open: dict[str, Span] = {}
        self._emitted = 0
        self._write_errors = 0
        self.init_error: Optional[str] = None
        if self.enabled:
            try:
                parent = Path(self._path).parent
                parent.mkdir(parents=True, exist_ok=True)
            except Exception as error:  # tracing must never block the task
                self.enabled = False
                self.init_error = f"{type(error).__name__}: {error}"

    # -- construction --------------------------------------------------
    @classmethod
    def from_env(
        cls,
        *,
        producer: str = "python",
        session_id: Optional[str] = None,
    ) -> "TraceRecorder":
        enabled_env = os.environ.get(ENV_ENABLED, "1").strip().lower()
        enabled = enabled_env not in ("0", "false", "no", "off")
        return cls(
            os.environ.get(ENV_PATH),
            session_id=session_id or os.environ.get(ENV_SESSION_ID),
            trace_id=os.environ.get(ENV_TRACE_ID),
            producer=producer,
            enabled=enabled,
        )

    def export_env(self) -> dict:
        env = {
            ENV_TRACE_ID: self.trace_id,
            ENV_PRODUCER: self.producer,
        }
        if self.session_id is not None:
            env[ENV_SESSION_ID] = self.session_id
        if self._path is not None:
            env[ENV_PATH] = self._path
        env[ENV_ENABLED] = "1" if self.enabled else "0"
        return env

    # -- span creation -------------------------------------------------
    def start_span(
        self,
        event_name: str,
        *,
        session_id: Any = _UNSET,
        metadata: Mapping[str, Any] | None = None,
        parent_span_id: Any = _UNSET,
    ) -> Span:
        if not self.enabled or self._closed:
            return _NOOP_SPAN
        parent = (
            self._current_span_id()
            if parent_span_id is _UNSET
            else parent_span_id
        )
        record = _Record(
            session_id=self.session_id if session_id is _UNSET else session_id,
            trace_id=self.trace_id,
            span_id=_new_id(),
            parent_span_id=parent,
            event_name=event_name,
            start_time=_utc_now(),
            start_monotonic_ns=_clock(),
            status="running",
            metadata=dict(metadata or {}),
        )
        span = Span(self, record)
        with self._lock:
            self._open[span.span_id] = span
        self._stack().append(span.span_id)
        return span

    def span(
        self,
        event_name: str,
        *,
        session_id: Any = _UNSET,
        metadata: Mapping[str, Any] | None = None,
        parent_span_id: Any = _UNSET,
    ) -> Span:
        return self.start_span(
            event_name,
            session_id=session_id,
            metadata=metadata,
            parent_span_id=parent_span_id,
        )

    # -- completion ----------------------------------------------------
    def _finish(self, span: Span, status: str) -> None:
        record = span._record
        end_ns = _clock()
        record.status = status
        with self._lock:
            self._open.pop(span.span_id, None)
            self._pop(span.span_id)
            if self._closed:
                return
        self._emit(record, end_ns)

    def _emit(self, record: _Record, end_ns: int) -> None:
        duration_ms = round((end_ns - record.start_monotonic_ns) / 1_000_000.0, 3)
        payload = {
            "schema": SCHEMA,
            "producer": self.producer,
            "session_id": record.session_id,
            "trace_id": record.trace_id,
            "span_id": record.span_id,
            "parent_span_id": record.parent_span_id,
            "event_name": record.event_name,
            "start_time": record.start_time,
            "end_time": _utc_now(),
            "start_monotonic_ns": record.start_monotonic_ns,
            "end_monotonic_ns": end_ns,
            "duration_ms": duration_ms,
            "status": record.status,
            "metadata": _bounded_metadata(record.metadata),
        }
        try:
            line = json.dumps(
                payload, ensure_ascii=False, separators=(",", ":"), allow_nan=False
            )
            data = (line + "\n").encode("utf-8")
        except Exception:
            with self._lock:
                self._write_errors += 1
            return
        try:
            fd = os.open(
                self._path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644
            )
            try:
                fcntl.flock(fd, fcntl.LOCK_EX)
                os.write(fd, data)
                fcntl.flock(fd, fcntl.LOCK_UN)
            finally:
                os.close(fd)
            with self._lock:
                self._emitted += 1
        except Exception:
            with self._lock:
                self._write_errors += 1

    # -- thread-local parent stack ------------------------------------
    def _stack(self) -> list[str]:
        stack = getattr(self._local, "stack", None)
        if stack is None:
            stack = []
            self._local.stack = stack
        return stack

    def _current_span_id(self) -> Optional[str]:
        stack = self._stack()
        return stack[-1] if stack else None

    def _pop(self, span_id: str) -> None:
        stack = self._stack()
        if span_id not in stack:
            return
        index = len(stack) - 1 - stack[::-1].index(span_id)
        del stack[index:]

    # -- shutdown ------------------------------------------------------
    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
            open_spans = list(self._open.values())
            self._open.clear()
        for span in open_spans:
            if not span.finished:
                span._finished = True
                span._record.status = "incomplete"
                self._emit(span._record, _clock())

    @property
    def stats(self) -> dict:
        with self._lock:
            return {
                "enabled": self.enabled,
                "path": self._path,
                "trace_id": self.trace_id,
                "producer": self.producer,
                "emitted": self._emitted,
                "write_errors": self._write_errors,
                "open": len(self._open),
                "init_error": self.init_error,
            }

    def __enter__(self) -> "TraceRecorder":
        return self

    def __exit__(self, exc_type, exc, tb) -> bool:
        self.close()
        return False


class _NoopSpan(Span):
    """A span that does nothing and always reports itself as finished."""

    def __init__(self) -> None:
        self._finished = True
        self._status = None
        self._lock = threading.Lock()
        self._recorder = None  # type: ignore[assignment]
        self._record = _Record(
            session_id=None,
            trace_id="",
            span_id="",
            parent_span_id=None,
            event_name="",
            start_time="",
            start_monotonic_ns=0,
            status="noop",
        )
        self._start_ns = 0

    def set(self, **metadata: Any) -> "_NoopSpan":
        return self

    add_metadata = set

    def set_status(self, status: str) -> "_NoopSpan":
        self._status = status
        return self

    def finish(self, status: Optional[str] = None) -> "_NoopSpan":
        return self

    def __enter__(self) -> "_NoopSpan":
        return self

    def __exit__(self, exc_type, exc, tb) -> bool:
        return False


_NOOP_SPAN = _NoopSpan()


class _NoopRecorder:
    enabled = False
    trace_id = ""
    session_id = None
    producer = "noop"

    def start_span(self, event_name: str, **kwargs: Any) -> _NoopSpan:
        return _NOOP_SPAN

    def span(self, event_name: str, **kwargs: Any) -> _NoopSpan:
        return _NOOP_SPAN

    def close(self) -> None:
        return None

    @property
    def stats(self) -> dict:
        return {"enabled": False, "emitted": 0, "write_errors": 0}

    def export_env(self) -> dict:
        return {}


_NOOP_RECORDER = _NoopRecorder()
_RECORDER: Any = _NOOP_RECORDER
_RECORDER_LOCK = threading.Lock()


def configure_recorder(recorder: Any) -> Any:
    global _RECORDER
    with _RECORDER_LOCK:
        _RECORDER = recorder if recorder is not None else _NOOP_RECORDER
        return _RECORDER


def get_recorder() -> Any:
    return _RECORDER


def reset_recorder() -> None:
    global _RECORDER
    with _RECORDER_LOCK:
        _RECORDER = _NOOP_RECORDER


def span(
    event_name: str,
    *,
    session_id: Any = _UNSET,
    metadata: Mapping[str, Any] | None = None,
    parent_span_id: Any = _UNSET,
) -> Span:
    return get_recorder().span(
        event_name,
        session_id=session_id,
        metadata=metadata,
        parent_span_id=parent_span_id,
    )


trace_span = span


@contextmanager
def temporary_recorder(recorder: Any) -> Iterator[Any]:
    previous = get_recorder()
    configure_recorder(recorder)
    try:
        yield recorder
    finally:
        configure_recorder(previous)
