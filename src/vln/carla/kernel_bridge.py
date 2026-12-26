"""Authorized CARLA execution bridge for the Agent-Kernel ``parking.move``.

The real Kernel host is a C++ process (:file:`runtime_host/kernel_host.cpp`).
It cannot import the CARLA Python API. This module closes that gap with the
smallest possible adapter:

* The runnable CARLA script owns the world, the ego vehicle and the validated
  route. It starts a loopback-only TCP server and registers a **single-use
  execution permit** for one round.
* The Kernel host reaches the registered ``parking.move`` capability through
  its normal Runtime authorization path. When a bridge is configured, that
  capability sends one JSON request to this server and blocks for the answer.
* The permit binds the Kernel request_id, intent_id, capability, target and
  payload to the already-arbitrated route. A request that does not match the
  permit, arrives without the token, is duplicated, or arrives concurrently is
  rejected **before** the controller callback runs.
* AgentIntent v2 experimental requests additionally require a Kernel
  HMAC-SHA256 proof over the exact ``raw_payload`` bytes. The bridge verifies
  the proof (constant-time), then binds experiment_id, schedule_schema_version,
  schedule_digest, binding_digest, session id and context revision to the
  single-use permit. A missing/invalid proof never reaches the callback.
* Only an accepted request invokes the callback. The callback is the existing
  CARLA constrained controller path; it returns the real pre/post state read
  from CARLA after braking.

This module is stdlib-only and never imports ``carla``. It is not a general
RPC framework: one host, one capability, one in-flight execution, no retry and
no idempotency claim. ``request_id`` is a correlation id, not a dedup key.
"""

from __future__ import annotations

import hmac
import json
import math
import secrets
import socket
import socketserver
import sys
import threading
import time
from dataclasses import dataclass, field, replace
from datetime import datetime, timezone
from typing import Any, Callable, Mapping, Optional

from vln.observability.trace import get_recorder

from .authorization import (
    AuthorizationError,
    ExperimentAuthorizationExpectation,
    VerifiedAuthorization,
    verify_experimental_request,
)

__all__ = [
    "CAPABILITY_ID",
    "KernelBridgeError",
    "ExecutionPermit",
    "CarlaExecutionBridge",
    "ExperimentAuthorizationExpectation",
    "VerifiedAuthorization",
]

CAPABILITY_ID = "parking.move"
PROTOCOL_VERSION = "1"
OUTPUT_VERSION = "2"
MAX_REQUEST_BYTES = 256 * 1024
MAX_RESPONSE_BYTES = 1024 * 1024
REQUEST_TIMEOUT_S = 30.0

_ALLOWED_STATUSES = frozenset({"completed", "stopped", "failed"})
_STATE_KEYS = ("x", "y", "speed")


class KernelBridgeError(Exception):
    """The bridge could not accept or complete one execution request."""


@dataclass
class _ExecutionLifecycle:
    request_id: str
    intent_id: str
    handler_started: bool = False
    handler_started_monotonic_ns: Optional[int] = None
    handler_finished: bool = False
    handler_finished_monotonic_ns: Optional[int] = None
    handler_terminated: bool = False
    handler_terminated_monotonic_ns: Optional[int] = None
    handler_error: Optional[str] = None
    stop_verified: Optional[bool] = None
    stop_verification: Optional[dict] = None
    host_failure: Optional[str] = None
    host_unresolved: bool = False
    resolved: bool = False


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _log(message: str) -> None:
    sys.stderr.write(f"carla-bridge: {message}\n")
    sys.stderr.flush()


def _finite_number(value: object) -> bool:
    if type(value) is int:
        return True
    return type(value) is float and math.isfinite(value)


def _state(value: object, name: str) -> dict:
    if not isinstance(value, Mapping):
        raise KernelBridgeError(f"{name} must be an object")
    missing = [key for key in _STATE_KEYS if key not in value]
    if missing:
        raise KernelBridgeError(f"{name} is missing {missing}")
    for key in _STATE_KEYS:
        if not _finite_number(value[key]):
            raise KernelBridgeError(f"{name}.{key} must be a finite number")
    return dict(value)


def _exact_target(value: object) -> dict:
    if not isinstance(value, Mapping) or set(value) != {"x", "y", "heading"}:
        raise KernelBridgeError("target must be an object with exactly x, y, heading")
    for key in ("x", "y", "heading"):
        if not _finite_number(value[key]):
            raise KernelBridgeError(f"target.{key} must be a finite number")
    return {"x": value["x"], "y": value["y"], "heading": value["heading"]}


def _targets_equal(a: Mapping[str, Any], b: Mapping[str, Any]) -> bool:
    try:
        return all(float(a[key]) == float(b[key]) for key in ("x", "y", "heading"))
    except (KeyError, TypeError, ValueError):
        return False


@dataclass(frozen=True)
class ExecutionPermit:
    """One round's authorization to move the vehicle through ``parking.move``.

    ``context`` is opaque to the bridge and is handed to the execution callback
    (for the 01E runner it carries the arbitrated route and limits). The bridge
    itself never interprets it.
    """

    request_id: str
    intent_id: str
    target: Mapping[str, Any]
    payload: str
    context: Any = field(default=None, compare=False, repr=False)
    # Experimental (v2) binding. v1 permits leave these at their defaults.
    session_id: Optional[str] = None
    context_revision: Optional[int] = None
    expected_authorization: Optional[ExperimentAuthorizationExpectation] = field(
        default=None, compare=False, repr=False
    )
    # Bridge-owned verified result; never supplied by a request.
    authorization: Optional[VerifiedAuthorization] = field(
        default=None, compare=False, repr=False
    )

    def authorization_mismatch_reason(
        self,
        verified: Optional[VerifiedAuthorization],
        raw_payload: Optional[str],
    ) -> str:
        """Return "" when the verified request matches this permit, else a reason.

        This is the permit's own trusted-binding check. It is called only by
        the bridge after the Kernel HMAC has already been verified.
        """

        expected = self.expected_authorization
        if expected is None:
            if verified is not None:
                return "unexpected_experimental_authorization"
            return ""
        if verified is None:
            return "experimental_authorization_missing"
        if raw_payload != self.payload:
            return "raw_payload_mismatch"
        if verified.experiment_id != expected.experiment_id:
            return "experiment_id_mismatch"
        if (
            verified.schedule_schema_version
            != expected.schedule_schema_version
        ):
            return "schedule_schema_version_mismatch"
        if verified.schedule_digest != expected.schedule_digest:
            return "schedule_digest_mismatch"
        if verified.binding_digest != expected.binding_digest:
            return "binding_digest_mismatch"
        if verified.session_id != self.session_id:
            return "session_id_mismatch"
        if verified.context_revision != self.context_revision:
            return "context_revision_mismatch"
        return ""


class CarlaExecutionBridge:
    """Loopback JSON-lines server guarded by a token and single-use permits.

    Usage::

        with CarlaExecutionBridge(handler, token=token) as bridge:
            bridge.register_permit(...)
            response = host_client.send(request)
            transaction = bridge.get_transaction(request.request_id)
    """

    def __init__(
        self,
        handler: Callable[[ExecutionPermit], Mapping[str, Any]],
        *,
        token: Optional[str] = None,
        host: str = "127.0.0.1",
        port: int = 0,
        request_timeout_s: float = REQUEST_TIMEOUT_S,
        authorization_key: Optional[bytes] = None,
        authorization_key_id: Optional[str] = None,
        stop_verifier: Optional[
            Callable[[ExecutionPermit], Mapping[str, Any]]
        ] = None,
    ) -> None:
        if not callable(handler):
            raise TypeError("handler must be callable")
        if stop_verifier is not None and not callable(stop_verifier):
            raise TypeError("stop_verifier must be callable or None")
        if type(host) is not str or host.strip() == "":
            raise ValueError("host must be a non-blank str")
        if type(port) is not int or not 0 <= port <= 65535:
            raise ValueError("port must be an int in [0, 65535]")
        self._handler = handler
        self._token = token if token is not None else secrets.token_hex(32)
        if type(self._token) is not str or self._token.strip() == "":
            raise ValueError("token must be a non-blank str")
        if (authorization_key is None) != (authorization_key_id is None):
            raise ValueError(
                "authorization_key and authorization_key_id must be set "
                "together"
            )
        if authorization_key is not None:
            if type(authorization_key) is not bytes or len(authorization_key) < 32:
                raise ValueError("authorization_key must be >= 32 bytes")
            if (
                type(authorization_key_id) is not str
                or authorization_key_id.strip() == ""
            ):
                raise ValueError("authorization_key_id must be a non-blank str")
        self._authorization_key = authorization_key
        self._authorization_key_id = authorization_key_id
        self._stop_verifier = stop_verifier
        self._host = host
        self._port = port
        self._request_timeout_s = float(request_timeout_s)
        self._lock = threading.Lock()
        self._permits: dict[str, ExecutionPermit] = {}
        self._transactions: list[dict] = []
        self._executing = False
        self._execution: Optional[_ExecutionLifecycle] = None
        self._execution_records: dict[str, _ExecutionLifecycle] = {}
        self._server: Optional[_BridgeServer] = None
        self._thread: Optional[threading.Thread] = None

    # -- lifecycle ------------------------------------------------------

    def set_handler(self, handler: Callable[[ExecutionPermit], Mapping[str, Any]]) -> None:
        """Select the stage handler for the next single-use permit.

        The session driver reuses one bridge across navigation, alignment and
        Entry; each stage registers its own permits and installs its handler
        before submitting. Changing the handler while an execution is in
        flight is refused.
        """

        if not callable(handler):
            raise TypeError("handler must be callable")
        with self._lock:
            reason = self._unresolved_reason_locked()
            if reason is not None:
                raise KernelBridgeError(
                    f"cannot change the bridge handler while {reason}"
                )
            if self._executing:
                raise KernelBridgeError(
                    "cannot change the bridge handler while executing"
                )
            self._handler = handler

    def start(self) -> "CarlaExecutionBridge":
        if self._server is not None:
            return self
        server = _BridgeServer(
            (self._host, self._port), _BridgeRequestHandler, self
        )
        server.timeout = 0.5
        self._server = server
        self._thread = threading.Thread(
            target=server.serve_forever,
            name="carla-kernel-bridge",
            daemon=True,
        )
        self._thread.start()
        _log(f"listening on {self.endpoint} (token required)")
        return self

    @property
    def endpoint(self) -> str:
        if self._server is None:
            raise KernelBridgeError("bridge is not started")
        host, port = self._server.server_address[:2]
        return f"{host}:{port}"

    @property
    def token(self) -> str:
        return self._token

    def close(self) -> None:
        with self._lock:
            reason = self._unresolved_reason_locked()
        if reason is not None:
            raise KernelBridgeError(
                f"cannot close the bridge while {reason}"
            )
        server = self._server
        if server is None:
            return
        server.shutdown()
        server.server_close()
        if self._thread is not None:
            self._thread.join(timeout=5.0)
        self._server = None
        self._thread = None
        _log("stopped")

    def __enter__(self) -> "CarlaExecutionBridge":
        return self.start()

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    # -- permits and evidence ------------------------------------------

    def register_permit(
        self,
        *,
        request_id: str,
        intent_id: str,
        target: Mapping[str, Any],
        payload: str,
        context: Any = None,
        session_id: Optional[str] = None,
        context_revision: Optional[int] = None,
        expected_authorization: Optional[
            ExperimentAuthorizationExpectation
        ] = None,
    ) -> ExecutionPermit:
        """Authorize exactly one execution for ``request_id``.

        Callers must do this only after the route was arbitrated and the
        pre-execution safety gate passed. Registering a permit performs no
        motion; it only allows a matching Kernel request to reach the callback.

        An experimental (v2) permit additionally requires the trusted-side
        expected experiment binding, session id and context revision. The
        bridge compares those against the Kernel-verified request.
        """

        for name, value in (("request_id", request_id), ("intent_id", intent_id)):
            if type(value) is not str or value.strip() == "":
                raise ValueError(f"{name} must be a non-blank str")
        if type(payload) is not str or payload.strip() == "":
            raise ValueError("payload must be a non-blank str")
        if expected_authorization is not None:
            if not isinstance(
                expected_authorization, ExperimentAuthorizationExpectation
            ):
                raise TypeError(
                    "expected_authorization must be an "
                    "ExperimentAuthorizationExpectation"
                )
            if type(session_id) is not str or session_id.strip() == "":
                raise ValueError(
                    "experimental permits require a non-blank session_id"
                )
            if type(context_revision) is not int or context_revision < 0:
                raise ValueError(
                    "experimental permits require a non-negative "
                    "context_revision"
                )
            if expected_authorization.session_id != session_id:
                raise ValueError(
                    "expected_authorization.session_id does not match the permit"
                )
            if (
                expected_authorization.context_revision != context_revision
            ):
                raise ValueError(
                    "expected_authorization.context_revision does not match "
                    "the permit"
                )
        normalized_target = _exact_target(target)
        permit = ExecutionPermit(
            request_id=request_id,
            intent_id=intent_id,
            target=normalized_target,
            payload=payload,
            context=context,
            session_id=session_id,
            context_revision=context_revision,
            expected_authorization=expected_authorization,
        )
        with self._lock:
            reason = self._unresolved_reason_locked()
            if reason is not None:
                raise KernelBridgeError(
                    f"cannot register a new permit while {reason}"
                )
            if request_id in self._permits:
                raise KernelBridgeError(f"permit already registered for {request_id!r}")
            self._permits[request_id] = permit
        return permit

    def _unresolved_reason_locked(self) -> Optional[str]:
        record = self._execution
        if record is None:
            return None
        if not record.handler_terminated:
            return (
                f"execution unresolved: {record.request_id!r} "
                "handler has not terminated"
            )
        if (
            self._stop_verifier is not None
            and record.stop_verified is not True
        ):
            return (
                f"execution unresolved: {record.request_id!r} "
                "stop verification not confirmed"
            )
        return None

    def _snapshot_record_locked(
        self, record: _ExecutionLifecycle
    ) -> dict:
        lifecycle_unresolved = (
            record is self._execution
            and self._unresolved_reason_locked() is not None
        )
        unresolved = bool(lifecycle_unresolved or record.host_unresolved)
        if lifecycle_unresolved:
            classification = "execution_unresolved"
        elif record.host_unresolved:
            classification = "host_failure_while_handler_active"
        elif record.handler_terminated and (
            self._stop_verifier is None or record.stop_verified is True
        ):
            classification = "terminal"
        else:
            classification = "unresolved"
        stop_verification = record.stop_verification
        if stop_verification is not None:
            try:
                stop_verification = json.loads(
                    json.dumps(stop_verification)
                )
            except (TypeError, ValueError):
                stop_verification = {"error": "non_json_stop_verification"}
        return {
            "request_id": record.request_id,
            "intent_id": record.intent_id,
            "handler_started": record.handler_started,
            "handler_started_monotonic_ns": record.handler_started_monotonic_ns,
            "handler_finished": record.handler_finished,
            "handler_finished_monotonic_ns": record.handler_finished_monotonic_ns,
            "handler_terminated": record.handler_terminated,
            "handler_terminated_monotonic_ns": (
                record.handler_terminated_monotonic_ns
            ),
            "handler_error": record.handler_error,
            "stop_verified": record.stop_verified,
            "stop_verification": stop_verification,
            "host_failure": record.host_failure,
            "host_unresolved": record.host_unresolved,
            "lifecycle_unresolved": lifecycle_unresolved,
            "unresolved": unresolved,
            "classification": classification,
        }

    def unresolved_execution_reason(self) -> Optional[str]:
        """Why lifecycle closure is currently blocked, or ``None``."""

        with self._lock:
            return self._unresolved_reason_locked()

    @property
    def execution_unresolved(self) -> bool:
        return self.unresolved_execution_reason() is not None

    def require_no_unresolved_execution(self, operation: str) -> None:
        """Refuse *operation* while a handler/stop is still unresolved."""

        reason = self.unresolved_execution_reason()
        if reason is not None:
            raise KernelBridgeError(
                f"cannot {operation} while {reason}"
            )

    def get_execution_state(
        self, request_id: Optional[str] = None
    ) -> Optional[dict]:
        with self._lock:
            record = (
                self._execution
                if request_id is None
                else self._execution_records.get(request_id)
            )
            if record is None:
                return None
            return self._snapshot_record_locked(record)

    def note_host_response(
        self,
        request_id: str,
        *,
        ok: bool,
        error: Optional[str] = None,
    ) -> Optional[dict]:
        """Record the Host-side outcome for a request without closing a live
        handler.

        A Host error while the handler has not terminated is classified as an
        unresolved execution: the Host response is not proof that the handler
        stopped touching the CARLA world.
        """

        if type(request_id) is not str or not request_id.strip():
            return None
        with self._lock:
            record = self._execution_records.get(request_id)
            if record is None:
                return None
            if not ok:
                record.host_failure = error or "host_returned_error"
                if not record.handler_terminated:
                    record.host_unresolved = True
                elif (
                    self._stop_verifier is not None
                    and record.stop_verified is not True
                ):
                    record.host_unresolved = True
            return self._snapshot_record_locked(record)

    def _run_stop_verification(
        self, permit: ExecutionPermit
    ) -> tuple[Optional[bool], Optional[dict]]:
        if self._stop_verifier is None:
            return None, {"configured": False, "ok": None, "stopped": None}
        try:
            raw = self._stop_verifier(permit)
        except Exception as exc:  # noqa: BLE001 - fail closed
            error = f"{type(exc).__name__}: {exc}"
            return False, {"configured": True, "ok": False, "error": error}
        if not isinstance(raw, Mapping):
            return False, {
                "configured": True,
                "ok": False,
                "error": "stop_verifier must return an object",
            }
        stopped = raw.get("stopped")
        if type(stopped) is not bool:
            payload = dict(raw)
            payload.update(
                {
                    "configured": True,
                    "ok": False,
                    "error": "stop_verifier result.stopped must be a boolean",
                }
            )
            return False, payload
        payload = dict(raw)
        payload["configured"] = True
        payload["ok"] = True
        payload["stopped"] = stopped
        return stopped, payload

    def revoke_permit(self, request_id: str) -> None:
        with self._lock:
            self._permits.pop(request_id, None)

    def get_transaction(self, request_id: str) -> Optional[dict]:
        with self._lock:
            for transaction in reversed(self._transactions):
                if transaction["request_id"] == request_id:
                    return json.loads(json.dumps(transaction))
        return None

    @property
    def transactions(self) -> list[dict]:
        with self._lock:
            return json.loads(json.dumps(self._transactions))

    # -- request handling ----------------------------------------------

    def _consume_permit(
        self,
        request_id: str,
        intent_id: str,
        target: Mapping[str, Any],
        verified_authorization: Optional[VerifiedAuthorization] = None,
        raw_payload: Optional[str] = None,
    ) -> tuple[Optional[ExecutionPermit], str]:
        with self._lock:
            permit = self._permits.pop(request_id, None)
            if permit is None:
                return None, "no_execution_permit"
            if permit.intent_id != intent_id:
                return None, "intent_id_mismatch"
            if not _targets_equal(permit.target, target):
                return None, "target_mismatch"

            mismatch = permit.authorization_mismatch_reason(
                verified_authorization, raw_payload
            )
            if mismatch:
                return None, mismatch
            return replace(permit, authorization=verified_authorization), ""

    def _record(self, transaction: dict) -> None:
        with self._lock:
            transaction["index"] = len(self._transactions) + 1
            self._transactions.append(transaction)

    def _handle_line(self, raw: bytes) -> dict:
        received = _utc_now()
        received_ns = time.monotonic_ns()
        authorized_ns: Optional[int] = None
        handler_started_ns: Optional[int] = None
        handler_finished_ns: Optional[int] = None
        recorder = get_recorder()
        request_span = recorder.start_span(
            "carla.bridge_request",
            session_id=None,
            metadata={
                "request_id": None,
                "intent_id": None,
                "request_bytes": len(raw),
            },
        )
        base = {
            "received_utc": received,
            "received_monotonic_ns": received_ns,
            "request_id": None,
            "intent_id": None,
            "authorized": False,
            "authorized_monotonic_ns": None,
            "authorization_verified": False,
            "experiment_id": None,
            "schedule_digest": None,
            "binding_digest": None,
            "session_id": None,
            "context_revision": None,
            "authorization_key_id": None,
            "handler_started": False,
            "handler_started_monotonic_ns": None,
            "handler_finished": False,
            "handler_finished_monotonic_ns": None,
            "handler_terminated": False,
            "handler_terminated_monotonic_ns": None,
            "stop_verified": None,
            "stop_verification": None,
            "execution_unresolved": False,
            "execution_classification": None,
            "host_failure": None,
            "finished_monotonic_ns": None,
            "timing_ms": None,
            "status": "rejected",
            "reason": "",
            "vehicle": None,
            "error": None,
        }
        lifecycle: Optional[_ExecutionLifecycle] = None
        try:
            if len(raw) > MAX_REQUEST_BYTES:
                raise KernelBridgeError("request exceeds the bridge size limit")
            try:
                request = json.loads(raw.decode("utf-8"))
            except (UnicodeDecodeError, ValueError) as exc:
                raise KernelBridgeError(f"request is not valid JSON: {exc}") from exc
            if not isinstance(request, Mapping):
                raise KernelBridgeError("request must be a JSON object")

            request_id = request.get("request_id")
            intent_id = request.get("intent_id")
            if type(request_id) is str:
                base["request_id"] = request_id
            if type(intent_id) is str:
                base["intent_id"] = intent_id
            # Normal (v1) requests already carry the host session identity and
            # expected context revision. Record them as provenance; the
            # experimental path below still overwrites them with the
            # HMAC-verified values.
            request_session_id = request.get("session_id")
            if (
                type(request_session_id) is str
                and request_session_id.strip()
            ):
                base["session_id"] = request_session_id
            request_context_revision = request.get("expected_context_revision")
            if (
                type(request_context_revision) is int
                and request_context_revision >= 0
            ):
                base["context_revision"] = request_context_revision

            token = request.get("token")
            if type(token) is not str or not hmac.compare_digest(
                token, self._token
            ):
                raise KernelBridgeError("token mismatch")

            if request.get("protocol_version") != PROTOCOL_VERSION:
                raise KernelBridgeError("unsupported bridge protocol_version")
            if request.get("capability_id") != CAPABILITY_ID:
                raise KernelBridgeError("unsupported capability_id")
            if type(request_id) is not str or request_id.strip() == "":
                raise KernelBridgeError("request_id must be a non-blank str")
            if type(intent_id) is not str or intent_id.strip() == "":
                raise KernelBridgeError("intent_id must be a non-blank str")
            intent = request.get("payload")
            if not isinstance(intent, Mapping):
                raise KernelBridgeError("payload must be an AgentIntent object")
            raw_payload = request.get("raw_payload")
            has_authorization = "authorization" in request
            contract_version = intent.get("contract_version")
            experimental = has_authorization or contract_version == "2"

            verified_authorization: Optional[VerifiedAuthorization] = None
            if experimental:
                if (
                    self._authorization_key is None
                    or self._authorization_key_id is None
                ):
                    raise KernelBridgeError(
                        "experimental authorization is not configured"
                    )
                try:
                    verified_authorization = verify_experimental_request(
                        request,
                        authorization_key=self._authorization_key,
                        authorization_key_id=self._authorization_key_id,
                    )
                except AuthorizationError as exc:
                    raise KernelBridgeError(
                        f"authorization verification failed: {exc}"
                    ) from exc
                target = _exact_target(verified_authorization.target)
            else:
                if set(intent) != {
                    "contract_version",
                    "intent_id",
                    "action",
                    "target",
                }:
                    raise KernelBridgeError("unexpected AgentIntent field set")
                if contract_version != "1":
                    raise KernelBridgeError("unsupported contract_version")
                if intent.get("action") != CAPABILITY_ID:
                    raise KernelBridgeError("AgentIntent action is not parking.move")
                if intent.get("intent_id") != intent_id:
                    raise KernelBridgeError(
                        "payload intent_id does not match the envelope"
                    )
                if raw_payload is not None:
                    if type(raw_payload) is not str:
                        raise KernelBridgeError("raw_payload must be a string")
                    try:
                        raw_intent = json.loads(raw_payload)
                    except ValueError as exc:
                        raise KernelBridgeError(
                            f"raw_payload is not valid JSON: {exc}"
                        ) from exc
                    if raw_intent != dict(intent):
                        raise KernelBridgeError(
                            "payload does not match raw_payload"
                        )
                target = _exact_target(intent.get("target"))

            permit, reason = self._consume_permit(
                request_id,
                intent_id,
                target,
                verified_authorization,
                raw_payload if experimental else None,
            )
            if permit is None:
                raise KernelBridgeError(reason)
            if not experimental:
                try:
                    permitted_intent = json.loads(permit.payload)
                except ValueError as exc:
                    # The permit is consumed; a mismatch is terminal for this id.
                    raise KernelBridgeError(
                        f"permitted payload is not valid JSON: {exc}"
                    ) from exc
                if permitted_intent != intent:
                    raise KernelBridgeError("payload mismatch")
            base["authorized"] = True
            base["authorization_verified"] = verified_authorization is not None
            if verified_authorization is not None:
                base["experiment_id"] = verified_authorization.experiment_id
                base["schedule_digest"] = verified_authorization.schedule_digest
                base["binding_digest"] = verified_authorization.binding_digest
                base["session_id"] = verified_authorization.session_id
                base["context_revision"] = (
                    verified_authorization.context_revision
                )
                base["authorization_key_id"] = verified_authorization.key_id
            authorized_ns = time.monotonic_ns()
            base["authorized_monotonic_ns"] = authorized_ns

            with self._lock:
                unresolved_reason = self._unresolved_reason_locked()
                if unresolved_reason is not None:
                    raise KernelBridgeError(
                        f"previous execution unresolved: {unresolved_reason}"
                    )
                if self._executing:
                    raise KernelBridgeError("another execution is in progress")
                self._executing = True
                lifecycle = _ExecutionLifecycle(
                    request_id=request_id, intent_id=intent_id
                )
                self._execution = lifecycle
                self._execution_records[request_id] = lifecycle

            base["handler_started"] = True
            handler_started_ns = time.monotonic_ns()
            base["handler_started_monotonic_ns"] = handler_started_ns
            with self._lock:
                lifecycle.handler_started = True
                lifecycle.handler_started_monotonic_ns = handler_started_ns
            _log(
                "execution authorized "
                f"request_id={request_id} intent_id={intent_id}"
            )
            execution_span = recorder.start_span(
                "carla.execution",
                session_id=None,
                metadata={
                    "request_id": request_id,
                    "intent_id": intent_id,
                    "capability_id": CAPABILITY_ID,
                },
            )
            try:
                result = self._handler(permit)
            except Exception as exc:
                error_text = f"{type(exc).__name__}: {exc}"
                terminated_ns = time.monotonic_ns()
                base["handler_terminated"] = True
                base["handler_terminated_monotonic_ns"] = terminated_ns
                with self._lock:
                    lifecycle.handler_terminated = True
                    lifecycle.handler_terminated_monotonic_ns = terminated_ns
                    lifecycle.handler_error = error_text
                execution_span.set(error=error_text)
                stop_verified, stop_verification = self._run_stop_verification(
                    permit
                )
                base["stop_verified"] = stop_verified
                base["stop_verification"] = stop_verification
                with self._lock:
                    lifecycle.stop_verified = stop_verified
                    lifecycle.stop_verification = stop_verification
                execution_span.finish("error")
                raise
            handler_finished_ns = time.monotonic_ns()
            base["handler_finished"] = True
            base["handler_finished_monotonic_ns"] = handler_finished_ns
            base["handler_terminated"] = True
            base["handler_terminated_monotonic_ns"] = handler_finished_ns
            with self._lock:
                lifecycle.handler_finished = True
                lifecycle.handler_finished_monotonic_ns = handler_finished_ns
                lifecycle.handler_terminated = True
                lifecycle.handler_terminated_monotonic_ns = handler_finished_ns
            if isinstance(result, Mapping):
                pre_state_raw = result.get("pre_state")
                post_state_raw = result.get("post_state")
                moved_raw = None
                if isinstance(pre_state_raw, Mapping) and isinstance(
                    post_state_raw, Mapping
                ):
                    try:
                        moved_raw = math.hypot(
                            float(post_state_raw["x"]) - float(pre_state_raw["x"]),
                            float(post_state_raw["y"]) - float(pre_state_raw["y"]),
                        )
                    except (KeyError, TypeError, ValueError):
                        moved_raw = None
                execution_span.set(
                    status=result.get("status"),
                    stopped=result.get("stopped"),
                    stop_reason=result.get("stop_reason"),
                    moved_m=moved_raw,
                    wall_seconds=result.get("wall_seconds"),
                    sim_seconds=result.get("sim_seconds"),
                    collision_count=result.get("collision_count"),
                    safety_stop=result.get("safety_stop"),
                )
            stop_verified, stop_verification = self._run_stop_verification(
                permit
            )
            base["stop_verified"] = stop_verified
            base["stop_verification"] = stop_verification
            with self._lock:
                lifecycle.stop_verified = stop_verified
                lifecycle.stop_verification = stop_verification
            if self._stop_verifier is not None and stop_verified is not True:
                stop_failure = str(
                    (stop_verification or {}).get("error")
                    or "vehicle not confirmed stopped"
                )
                execution_span.set(
                    error=f"stop_verification_failed: {stop_failure}"
                )
                execution_span.finish("error")
                raise KernelBridgeError(
                    f"independent stop verification failed: {stop_failure}"
                )
            execution_span.finish(
                "ok" if base["handler_finished"] else "incomplete"
            )

            if not isinstance(result, Mapping):
                raise KernelBridgeError("execution handler returned a non-object")
            status = result.get("status")
            if status not in _ALLOWED_STATUSES:
                raise KernelBridgeError(f"invalid execution status {status!r}")
            pre_state = _state(result.get("pre_state"), "pre_state")
            post_state = _state(result.get("post_state"), "post_state")
            stop_reason = result.get("stop_reason")
            if type(stop_reason) is not str or stop_reason.strip() == "":
                raise KernelBridgeError("stop_reason must be a non-blank str")
            stopped = result.get("stopped")
            if type(stopped) is not bool:
                raise KernelBridgeError("stopped must be a boolean")

            moved = math.hypot(
                float(post_state["x"]) - float(pre_state["x"]),
                float(post_state["y"]) - float(pre_state["y"]),
            )
            if not math.isfinite(moved):
                raise KernelBridgeError("computed displacement is not finite")
            if status == "completed" and not stopped:
                raise KernelBridgeError(
                    "completed execution did not confirm a stopped vehicle"
                )

            vehicle = dict(result)
            vehicle["pre_state"] = pre_state
            vehicle["post_state"] = post_state
            vehicle["moved_m"] = moved
            vehicle["stopped"] = stopped
            vehicle["stop_reason"] = stop_reason

            base.update(
                {
                    "status": status,
                    "reason": "executed",
                    "vehicle": vehicle,
                    "error": result.get("error"),
                }
            )
            # The transaction keeps the full result (control records and the
            # parking alignment phases) for evidence. The Host response only
            # needs the validation summary: a full parking result can exceed
            # the 1 MB bridge limit and the Host correctly rejects it.
            host_vehicle = {
                "status": status,
                "pre_state": pre_state,
                "post_state": post_state,
                "stopped": stopped,
                "stop_reason": stop_reason,
                "moved_m": moved,
                "stop_verified": base["stop_verified"],
            }
            for key in (
                "target_node_id",
                "segment_success",
                "distance_to_target_m",
                "final_heading_error_deg",
                "parking_phase",
                "stop_diagnostics",
                "stop_detail",
                "brake_error",
            ):
                if key in result:
                    host_vehicle[key] = result[key]
            _log(
                f"execution finished request_id={request_id} status={status} "
                f"moved_m={moved:.3f} stopped={stopped}"
            )
            return {
                "protocol_version": PROTOCOL_VERSION,
                "request_id": request_id,
                "intent_id": intent_id,
                "capability_id": CAPABILITY_ID,
                "execution_mode": "carla",
                "status": status,
                "target": target,
                "vehicle": host_vehicle,
                "error": result.get("error"),
            }
        except Exception as exc:
            base["status"] = "rejected"
            base["reason"] = f"{type(exc).__name__}: {exc}"
            base["error"] = {"type": type(exc).__name__, "message": str(exc)}
            _log(
                "execution rejected "
                f"request_id={base['request_id']} reason={base['reason']}"
            )
            return {
                "protocol_version": PROTOCOL_VERSION,
                "request_id": base["request_id"],
                "intent_id": base["intent_id"],
                "capability_id": CAPABILITY_ID,
                "execution_mode": "carla",
                "status": "rejected",
                "reason": base["reason"],
                "error": base["error"],
            }
        finally:
            lifecycle_snapshot = None
            with self._lock:
                if lifecycle is not None:
                    if (
                        not lifecycle.handler_terminated
                        and not lifecycle.handler_started
                    ):
                        lifecycle.handler_terminated = True
                        lifecycle.handler_terminated_monotonic_ns = (
                            time.monotonic_ns()
                        )
                    if self._execution is lifecycle:
                        if self._unresolved_reason_locked() is None:
                            lifecycle.resolved = True
                            self._execution = None
                    lifecycle_snapshot = self._snapshot_record_locked(
                        lifecycle
                    )
                    self._executing = False
            if lifecycle_snapshot is not None:
                base["execution_unresolved"] = lifecycle_snapshot["unresolved"]
                base["execution_classification"] = lifecycle_snapshot[
                    "classification"
                ]
                base["host_failure"] = lifecycle_snapshot["host_failure"]
            finished_ns = time.monotonic_ns()
            base["finished_monotonic_ns"] = finished_ns
            timing = {"total": round((finished_ns - received_ns) / 1e6, 3)}
            if authorized_ns is not None:
                timing["authorization_and_validation"] = round(
                    (authorized_ns - received_ns) / 1e6, 3
                )
            if handler_started_ns is not None:
                timing["handler"] = round(
                    (
                        (handler_finished_ns or finished_ns)
                        - handler_started_ns
                    )
                    / 1e6,
                    3,
                )
            timing["validation_and_response_build"] = round(
                (
                    finished_ns
                    - (
                        handler_finished_ns
                        or authorized_ns
                        or received_ns
                    )
                )
                / 1e6,
                3,
            )
            base["timing_ms"] = timing
            request_span.set(
                request_id=base["request_id"],
                intent_id=base["intent_id"],
                authorized=base["authorized"],
                handler_started=base["handler_started"],
                handler_finished=base["handler_finished"],
                result_status=base["status"],
                reason=base["reason"],
                timing_ms=timing,
                moved_m=(
                    None
                    if not isinstance(base.get("vehicle"), Mapping)
                    else base["vehicle"].get("moved_m")
                ),
            )
            request_span.finish(
                "ok"
                if base["handler_finished"]
                and base["status"] in _ALLOWED_STATUSES
                else "error"
            )
            self._record(base)

    def _reject_without_line(self, reason: str) -> dict:
        self._record(
            {
                "received_utc": _utc_now(),
                "request_id": None,
                "intent_id": None,
                "authorized": False,
                "handler_started": False,
                "handler_finished": False,
                "status": "rejected",
                "reason": reason,
                "vehicle": None,
                "error": {"type": "BridgeReadError", "message": reason},
            }
        )
        return {
            "protocol_version": PROTOCOL_VERSION,
            "request_id": None,
            "intent_id": None,
            "capability_id": CAPABILITY_ID,
            "execution_mode": "carla",
            "status": "rejected",
            "reason": reason,
            "error": {"type": "BridgeReadError", "message": reason},
        }


class _BridgeServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, handler_class, bridge: CarlaExecutionBridge):
        self.bridge = bridge
        super().__init__(address, handler_class)


class _BridgeRequestHandler(socketserver.BaseRequestHandler):
    def handle(self) -> None:
        bridge: CarlaExecutionBridge = self.server.bridge  # type: ignore[attr-defined]
        self.request.settimeout(bridge._request_timeout_s)
        buffer = bytearray()
        try:
            while b"\n" not in buffer:
                chunk = self.request.recv(65536)
                if not chunk:
                    break
                buffer.extend(chunk)
                if len(buffer) > MAX_REQUEST_BYTES:
                    break
        except (socket.timeout, OSError):
            pass
        if b"\n" in buffer:
            raw = bytes(buffer).split(b"\n", 1)[0]
            response = bridge._handle_line(raw)
        else:
            response = bridge._reject_without_line("request line was not received")
        encoded = json.dumps(response, separators=(",", ":"), ensure_ascii=False)
        if len(encoded.encode("utf-8")) > MAX_RESPONSE_BYTES:
            encoded = json.dumps(
                {
                    "protocol_version": PROTOCOL_VERSION,
                    "request_id": response.get("request_id"),
                    "intent_id": response.get("intent_id"),
                    "capability_id": CAPABILITY_ID,
                    "execution_mode": "carla",
                    "status": "rejected",
                    "reason": "response exceeds the bridge size limit",
                    "error": {
                        "type": "BridgeResponseTooLarge",
                        "message": "response exceeds the bridge size limit",
                    },
                },
                separators=(",", ":"),
            )
        try:
            self.request.sendall(encoded.encode("utf-8") + b"\n")
        except OSError as exc:
            _log(f"failed to send bridge response: {exc}")
