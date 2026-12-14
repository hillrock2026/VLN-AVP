"""Graph motion dispatch through the *existing* Agent-Kernel session.

This module is the only place where the skill framework touches the Kernel
transport. It deliberately reuses the production pieces instead of adding a
parallel path:

* :func:`vln.client.request_builder.build_request` maps an ``AgentIntent`` onto
  the IPC v1 envelope (``capability_id = intent.action = "parking.move"``);
* :class:`vln.carla.kernel_bridge.CarlaExecutionBridge` owns the single-use
  permit and the HMAC token check;
* ``session.get`` / ``session.context.update`` are the existing session-control
  capabilities, and the Kernel's own ``context`` history is the only durable
  record of what was executed.

Kernel facts that shape this code (see ``runtime_host/kernel_host.cpp`` and
``protocol/v1/messages.md``):

* ``request_id`` is a correlation id, **not** an idempotency key. The Kernel
  performs no deduplication.
* The only single-use guard is the bridge permit, and it lives in the Python
  process that owns the bridge.
* ``expected_context_revision`` is an optimistic-concurrency guard; a mismatch
  is rejected before any execution.
* Session state is in-memory in the host process; after a ``kernel_host``
  restart the session is gone (``session-not-found``).

Consequently duplicate-motion protection here is: a client-side ledger plus a
``session.get`` verification of the Kernel's own execution history. When the
outcome cannot be confirmed, the result is ``UNKNOWN`` and the request is never
re-dispatched.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Mapping, Optional

from vln.client.request_builder import build_request
from vln.intent.agent_intent import AgentIntent
from vln.ipc.envelope import Request
from vln.ipc.errors import (
    HostTerminatedError,
    ProtocolViolation,
    ResponseMismatchError,
    TransportError,
    UncertainOutcomeError,
)

__all__ = [
    "KernelAuthorizationStatus",
    "KernelDispatchError",
    "KernelMotionDelegate",
    "KernelMotionResult",
    "KernelSessionLink",
    "LedgerEntryStatus",
    "MotionLedger",
    "MotionOutcome",
    "classify_kernel_outcome",
]

_SESSION_GET = "session.get"
_UNCERTAIN_ERRORS = (
    UncertainOutcomeError,
    HostTerminatedError,
    ResponseMismatchError,
    TransportError,
    ProtocolViolation,
)


class KernelDispatchError(RuntimeError):
    """The dispatch could not be performed safely."""


class KernelAuthorizationStatus:
    NOT_REQUESTED = "not_requested"
    GRANTED = "granted"
    DENIED = "denied"
    UNKNOWN = "unknown"


class MotionOutcome:
    """Node-level outcome of one Kernel motion dispatch.

    ``COMPLETED`` requires real execution evidence: the bridge transaction must
    report a finished handler with ``status="completed"`` **and** the Kernel
    response must report a successful submission/observation/execution. An
    authorization or a submission alone is never ``COMPLETED``.
    """

    COMPLETED = "COMPLETED"
    SAFE_STOP = "SAFE_STOP"
    FAILED = "FAILED"
    DENIED = "DENIED"
    UNKNOWN = "UNKNOWN"


class LedgerEntryStatus:
    DISPATCHED = "dispatched"
    COMPLETED = "completed"
    SAFE_STOP = "safe_stop"
    FAILED = "failed"
    DENIED = "denied"
    UNKNOWN = "unknown"

    TERMINAL = frozenset({COMPLETED, SAFE_STOP, FAILED, DENIED, UNKNOWN})


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


@dataclass(frozen=True)
class KernelMotionResult:
    """Everything the graph needs to know about one motion dispatch."""

    node_id: str
    skill_id: str
    request_id: str
    session_id: Optional[str]
    capability_id: str
    outcome: str
    kernel_authorization_status: str
    submission_status: Optional[str]
    observation_status: Optional[str]
    execution_status: Optional[str]
    bridge_status: Optional[str]
    vehicle: Optional[Mapping[str, Any]]
    actual_state_reference: Optional[str]
    failure_reason: Optional[str]
    context_revision_before: Optional[int]
    context_revision_after: Optional[int]
    moved_m: Optional[float]
    stop_reason: Optional[str]
    redispatched: bool = False
    verified_via_session_history: bool = False
    dispatched_at: Optional[str] = None
    finished_at: Optional[str] = None

    @property
    def completed(self) -> bool:
        return self.outcome == MotionOutcome.COMPLETED

    @property
    def executable_again(self) -> bool:
        """True only when nothing was executed and a fresh request is safe."""

        return self.outcome == MotionOutcome.DENIED

    def to_dict(self) -> dict:
        return {
            "node_id": self.node_id,
            "skill_id": self.skill_id,
            "request_id": self.request_id,
            "session_id": self.session_id,
            "capability_id": self.capability_id,
            "outcome": self.outcome,
            "kernel_authorization_status": self.kernel_authorization_status,
            "submission_status": self.submission_status,
            "observation_status": self.observation_status,
            "execution_status": self.execution_status,
            "bridge_status": self.bridge_status,
            "vehicle": None if self.vehicle is None else dict(self.vehicle),
            "actual_state_reference": self.actual_state_reference,
            "failure_reason": self.failure_reason,
            "context_revision_before": self.context_revision_before,
            "context_revision_after": self.context_revision_after,
            "moved_m": self.moved_m,
            "stop_reason": self.stop_reason,
            "redispatched": self.redispatched,
            "verified_via_session_history": self.verified_via_session_history,
            "dispatched_at": self.dispatched_at,
            "finished_at": self.finished_at,
        }


def classify_kernel_outcome(
    *,
    response: Any,
    transaction: Optional[Mapping[str, Any]],
    output: Optional[Mapping[str, Any]],
) -> tuple[str, str, Optional[str]]:
    """Map a Kernel response + bridge transaction onto ``(outcome, auth, reason)``.

    The bridge transaction is the authority on whether the vehicle actually
    moved; the Kernel response is the authority on authorization/submission.
    """

    error = getattr(response, "error", None)
    error_code = None
    error_message = None
    if isinstance(error, Mapping):
        error_code = error.get("code")
        error_message = error.get("message")

    accepted = bool(getattr(response, "accepted", False))
    submission = getattr(response, "submission_status", None)
    observation = getattr(response, "observation_status", None)
    execution = getattr(response, "execution_status", None)

    if error_code == "context-revision-mismatch":
        return (
            MotionOutcome.DENIED,
            KernelAuthorizationStatus.DENIED,
            f"context-revision-mismatch: {error_message or 'stale context'}",
        )
    if error_code in ("session-not-found", "session-closed"):
        return (
            MotionOutcome.DENIED,
            KernelAuthorizationStatus.DENIED,
            f"{error_code}: {error_message or ''}".strip(),
        )
    if not accepted or submission == "rejected":
        return (
            MotionOutcome.DENIED,
            KernelAuthorizationStatus.DENIED,
            f"submission rejected: {error_code or submission} "
            f"{error_message or ''}".strip(),
        )

    bridge_status = None if transaction is None else transaction.get("status")
    authorized = bool(transaction.get("authorized")) if transaction else False
    handler_started = bool(transaction.get("handler_started")) if transaction else False
    handler_finished = bool(transaction.get("handler_finished")) if transaction else False
    reason = None if transaction is None else transaction.get("reason")

    if transaction is None:
        # No bridge record at all: the capability failed before reaching the
        # vehicle (unknown capability, host-side rejection, ...).
        return (
            MotionOutcome.FAILED if submission == "failed" else MotionOutcome.DENIED,
            KernelAuthorizationStatus.DENIED if submission != "failed"
            else KernelAuthorizationStatus.GRANTED,
            f"no bridge transaction: {error_code or submission} "
            f"{error_message or reason or ''}".strip(),
        )
    if not authorized:
        return (
            MotionOutcome.DENIED,
            KernelAuthorizationStatus.DENIED,
            f"bridge refused the request: {reason or error_message or 'unknown'}",
        )
    if not handler_started:
        return (
            MotionOutcome.UNKNOWN,
            KernelAuthorizationStatus.GRANTED,
            "authorized but the execution handler never started",
        )
    if not handler_finished:
        return (
            MotionOutcome.UNKNOWN,
            KernelAuthorizationStatus.GRANTED,
            "execution handler started but never reported completion",
        )

    vehicle = None
    if isinstance(transaction.get("vehicle"), Mapping):
        vehicle = transaction["vehicle"]

    if bridge_status == "completed":
        kernel_success = (
            submission == "completed"
            and observation == "success"
            and execution == "completed"
            and isinstance(output, Mapping)
            and output.get("status") == "carla_completed"
        )
        if kernel_success:
            return (
                MotionOutcome.COMPLETED,
                KernelAuthorizationStatus.GRANTED,
                None,
            )
        # The vehicle moved and stopped, but the Kernel could not record a
        # successful execution (for example a context-update failure). The
        # motion happened, so it must never be repeated.
        return (
            MotionOutcome.UNKNOWN,
            KernelAuthorizationStatus.GRANTED,
            "bridge completed the motion but the Kernel did not confirm it: "
            f"{error_code or execution or observation}",
        )
    if bridge_status == "stopped":
        stop_reason = None if vehicle is None else vehicle.get("stop_reason")
        return (
            MotionOutcome.SAFE_STOP,
            KernelAuthorizationStatus.GRANTED,
            f"execution stopped before completion: {stop_reason or reason or ''}".strip(),
        )
    if bridge_status == "failed":
        return (
            MotionOutcome.FAILED,
            KernelAuthorizationStatus.GRANTED,
            f"execution failed: {reason or error_message or ''}".strip(),
        )
    return (
        MotionOutcome.FAILED,
        KernelAuthorizationStatus.GRANTED,
        f"unexpected bridge status {bridge_status!r}: {reason or error_message or ''}".strip(),
    )


@dataclass
class _LedgerEntry:
    request_id: str
    node_id: str
    skill_id: str
    status: str
    result: Optional[dict] = None
    dispatched_at: Optional[str] = None
    finished_at: Optional[str] = None
    note: str = ""

    def to_dict(self) -> dict:
        return {
            "request_id": self.request_id,
            "node_id": self.node_id,
            "skill_id": self.skill_id,
            "status": self.status,
            "result": self.result,
            "dispatched_at": self.dispatched_at,
            "finished_at": self.finished_at,
            "note": self.note,
        }


class MotionLedger:
    """Client-side record of motion requests, optionally persisted.

    The Kernel offers no deduplication, so this ledger plus ``session.get``
    history verification is what prevents a resumed graph from moving the
    vehicle twice for the same node.
    """

    def __init__(self, path: Optional[str | Path] = None) -> None:
        self.path = None if path is None else Path(path)
        self._entries: dict[str, _LedgerEntry] = {}
        if self.path is not None and self.path.is_file():
            self.load(self.path)

    def load(self, path: str | Path) -> "MotionLedger":
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
        for item in payload.get("entries", ()):
            entry = _LedgerEntry(
                request_id=item["request_id"],
                node_id=item.get("node_id", ""),
                skill_id=item.get("skill_id", ""),
                status=item.get("status", LedgerEntryStatus.UNKNOWN),
                result=item.get("result"),
                dispatched_at=item.get("dispatched_at"),
                finished_at=item.get("finished_at"),
                note=item.get("note", ""),
            )
            self._entries[entry.request_id] = entry
        return self

    def save(self) -> Optional[Path]:
        if self.path is None:
            return None
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(
            json.dumps(self.to_dict(), indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        return self.path

    def to_dict(self) -> dict:
        return {
            "schema": "vln.skill.motion_ledger.v1",
            "entries": [
                self._entries[key].to_dict() for key in sorted(self._entries)
            ],
        }

    def get(self, request_id: str) -> Optional[dict]:
        entry = self._entries.get(request_id)
        return None if entry is None else entry.to_dict()

    def mark_dispatched(self, request_id: str, node_id: str, skill_id: str) -> None:
        self._entries[request_id] = _LedgerEntry(
            request_id=request_id,
            node_id=node_id,
            skill_id=skill_id,
            status=LedgerEntryStatus.DISPATCHED,
            dispatched_at=_utc_now(),
        )
        self.save()

    def record(self, request_id: str, status: str, result: Mapping[str, Any], *, note: str = "") -> None:
        entry = self._entries.get(request_id)
        if entry is None:
            entry = _LedgerEntry(
                request_id=request_id,
                node_id=str(result.get("node_id", "")),
                skill_id=str(result.get("skill_id", "")),
                status=status,
                dispatched_at=_utc_now(),
            )
            self._entries[request_id] = entry
        entry.status = status
        entry.result = dict(result)
        entry.finished_at = _utc_now()
        entry.note = note
        self.save()

    def request_ids(self) -> tuple[str, ...]:
        return tuple(sorted(self._entries))


_OUTCOME_TO_LEDGER = {
    MotionOutcome.COMPLETED: LedgerEntryStatus.COMPLETED,
    MotionOutcome.SAFE_STOP: LedgerEntryStatus.SAFE_STOP,
    MotionOutcome.FAILED: LedgerEntryStatus.FAILED,
    MotionOutcome.DENIED: LedgerEntryStatus.DENIED,
    MotionOutcome.UNKNOWN: LedgerEntryStatus.UNKNOWN,
}


class KernelSessionLink:
    """One Agent-Kernel session, as seen by the graph runner.

    The link never creates a session: the caller supplies the ``session_id``
    produced by the existing ``session.create`` call. It tracks the current
    ``context_revision`` and refuses to dispatch motion without it.
    """

    def __init__(
        self,
        host_client: Any,
        *,
        session_id: str,
        task_id: str = "",
        bridge: Any = None,
        context_revision: Optional[int] = None,
        ledger: Optional[MotionLedger] = None,
        request_id_prefix: str = "sg",
    ) -> None:
        if type(session_id) is not str or not session_id.strip():
            raise ValueError("session_id must be a non-blank string")
        self.host_client = host_client
        self.session_id = session_id
        self.task_id = task_id
        self.bridge = bridge
        self.context_revision = context_revision
        self.ledger = ledger if ledger is not None else MotionLedger()
        self.request_id_prefix = request_id_prefix
        self._last_session_get: Optional[dict] = None
        self._control_counter = 0

    # -- session control ------------------------------------------------

    def _next_control_id(self, label: str) -> str:
        self._control_counter += 1
        return f"{self.request_id_prefix}-{label}-{self._control_counter}"

    def session_control(
        self,
        capability: str,
        payload: Mapping[str, Any],
        request_id: Optional[str] = None,
        *,
        expected_revision: Optional[int] = None,
    ) -> dict:
        """Send one existing session-control capability request."""

        text = json.dumps(dict(payload), separators=(",", ":"), ensure_ascii=False)
        response = self.host_client.send(
            Request(
                request_id=request_id or self._next_control_id(capability.replace(".", "-")),
                capability_id=capability,
                payload=text,
                session_id=self.session_id,
                expected_context_revision=expected_revision,
            )
        )
        output = None
        if isinstance(response.output, str):
            try:
                output = json.loads(response.output)
            except json.JSONDecodeError:
                output = None
        record = {
            "request_id": response.request_id,
            "capability_id": capability,
            "accepted": response.accepted,
            "submission_status": response.submission_status,
            "observation_status": response.observation_status,
            "session_id": response.session_id,
            "session_state": response.session_state,
            "context_revision": response.context_revision,
            "turn": response.turn,
            "context_after": response.context_after,
            "error": None if response.error is None else dict(response.error),
            "output": output,
        }
        if isinstance(response.context_revision, int):
            self.context_revision = response.context_revision
        self._last_session_get = record if capability == _SESSION_GET else self._last_session_get
        return record

    def session_get(self, request_id: Optional[str] = None) -> dict:
        record = self.session_control(
            _SESSION_GET, {"session_id": self.session_id}, request_id
        )
        if not record.get("accepted"):
            raise KernelDispatchError(
                f"session.get failed: {record.get('error') or record}"
            )
        return record

    def session_context(self) -> Mapping[str, Any]:
        record = self._last_session_get
        if record is None:
            record = self.session_get()
        output = record.get("output")
        context = output.get("context") if isinstance(output, Mapping) else None
        if isinstance(context, Mapping):
            return context
        after = record.get("context_after")
        return after if isinstance(after, Mapping) else {}

    def execution_history(self) -> tuple[Mapping[str, Any], ...]:
        context = self.session_context()
        history = context.get("history")
        if not isinstance(history, (list, tuple)):
            return ()
        return tuple(item for item in history if isinstance(item, Mapping))

    def find_execution(self, request_id: str, *, refresh: bool = True) -> Optional[dict]:
        """Look up one request in the Kernel's own session context."""

        if refresh:
            try:
                self.session_get()
            except KernelDispatchError:
                return None
        context = self.session_context()
        if context.get("request_id") == request_id:
            return {
                "source": "context",
                "request_id": request_id,
                "status": context.get("status"),
                "execution_status": context.get("execution_status"),
                "observation_status": context.get("observation_status"),
                "moved_m": context.get("moved_m"),
                "stop_reason": context.get("stop_reason"),
                "vehicle": context.get("vehicle"),
                "context_revision": context.get("context_revision"),
            }
        for entry in self.execution_history():
            if entry.get("request_id") == request_id:
                return {
                    "source": "history",
                    **{
                        key: entry.get(key)
                        for key in (
                            "request_id",
                            "status",
                            "execution_status",
                            "moved_m",
                            "stop_reason",
                            "pre_state",
                            "post_state",
                            "error",
                            "revision",
                            "turn",
                        )
                    },
                }
        return None

    # -- motion dispatch ------------------------------------------------

    def dispatch_motion(
        self,
        *,
        node_id: str,
        skill_id: str,
        intent: AgentIntent,
        request_id: Optional[str] = None,
        domain: Optional[Mapping[str, Any]] = None,
        permit_context: Any = None,
        expected_revision: Optional[int] = None,
        verify_before_dispatch: bool = True,
    ) -> KernelMotionResult:
        """Register one single-use permit and submit one ``parking.move``.

        Never retries. A request id already present in the ledger is resolved
        from the recorded result or from the Kernel session context; it is never
        submitted a second time.

        ``verify_before_dispatch`` additionally asks the Kernel itself whether it
        already executed this ``request_id``. That is the only cross-process
        guard available: the Kernel has no deduplication and the bridge permit
        registry dies with the Python process, so a restarted graph runner would
        otherwise be able to register a fresh permit and move the vehicle twice.
        The guard is bounded by the Kernel's context history window
        (``AppendHistory`` keeps the last 64 entries).
        """

        if not isinstance(intent, AgentIntent):
            raise TypeError("intent must be a validated AgentIntent")
        if self.bridge is None:
            raise KernelDispatchError(
                "motion dispatch requires the existing CarlaExecutionBridge"
            )
        if self.context_revision is None and expected_revision is None:
            raise KernelDispatchError(
                "motion dispatch requires the current context revision"
            )
        request_id = request_id or f"{self.request_id_prefix}-{node_id}"
        revision = (
            self.context_revision if expected_revision is None else expected_revision
        )
        dispatched_at = _utc_now()

        prior = self.ledger.get(request_id)
        if prior is not None:
            return self._resolve_known_request(
                node_id=node_id,
                skill_id=skill_id,
                request_id=request_id,
                intent=intent,
                prior=prior,
                revision=revision,
            )

        if verify_before_dispatch:
            evidence = self.find_execution(request_id)
            if evidence is not None:
                result = self._result_from_kernel_evidence(
                    node_id=node_id,
                    skill_id=skill_id,
                    request_id=request_id,
                    intent=intent,
                    evidence=evidence,
                    revision=revision,
                    note=(
                        "the Kernel session already recorded this request id; the "
                        "motion is not repeated"
                    ),
                )
                return self._finish(result, note="already executed per Kernel context")

        payload = intent.to_payload()
        try:
            self.bridge.register_permit(
                request_id=request_id,
                intent_id=intent.intent_id,
                target=intent.target.to_object(),
                payload=payload,
                context=permit_context,
            )
        except Exception as error:
            # A permit for this id already exists: something else may be about
            # to execute it, so refuse instead of consuming or duplicating it.
            return self._finish(
                KernelMotionResult(
                    node_id=node_id,
                    skill_id=skill_id,
                    request_id=request_id,
                    session_id=self.session_id,
                    capability_id=intent.action,
                    outcome=MotionOutcome.UNKNOWN,
                    kernel_authorization_status=KernelAuthorizationStatus.UNKNOWN,
                    submission_status=None,
                    observation_status=None,
                    execution_status=None,
                    bridge_status=None,
                    vehicle=None,
                    actual_state_reference=None,
                    failure_reason=(
                        "permit registration refused "
                        f"({type(error).__name__}: {error}); the request may "
                        "already be in flight"
                    ),
                    context_revision_before=revision,
                    context_revision_after=self.context_revision,
                    moved_m=None,
                    stop_reason=None,
                    dispatched_at=dispatched_at,
                    finished_at=_utc_now(),
                )
            )

        request = build_request(
            intent,
            request_id=request_id,
            session_id=self.session_id,
            expected_context_revision=revision,
            domain=None if domain is None else dict(domain),
        )
        self.ledger.mark_dispatched(request_id, node_id, skill_id)
        try:
            response = self.host_client.send(request)
        except _UNCERTAIN_ERRORS as error:
            return self._finish(
                KernelMotionResult(
                    node_id=node_id,
                    skill_id=skill_id,
                    request_id=request_id,
                    session_id=self.session_id,
                    capability_id=intent.action,
                    outcome=MotionOutcome.UNKNOWN,
                    kernel_authorization_status=KernelAuthorizationStatus.UNKNOWN,
                    submission_status=None,
                    observation_status=None,
                    execution_status=None,
                    bridge_status=None,
                    vehicle=None,
                    actual_state_reference=None,
                    failure_reason=(
                        f"{type(error).__name__}: {error}; the motion may have "
                        "executed, so it is never resubmitted"
                    ),
                    context_revision_before=revision,
                    context_revision_after=self.context_revision,
                    moved_m=None,
                    stop_reason=None,
                    dispatched_at=dispatched_at,
                    finished_at=_utc_now(),
                )
            )

        transaction = None
        if self.bridge is not None:
            try:
                transaction = self.bridge.get_transaction(request_id)
            except Exception:
                transaction = None
        output = None
        if isinstance(response.output, str):
            try:
                output = json.loads(response.output)
            except json.JSONDecodeError:
                output = None
        outcome, authorization, failure_reason = classify_kernel_outcome(
            response=response, transaction=transaction, output=output
        )
        vehicle = None
        if isinstance(transaction, Mapping) and isinstance(
            transaction.get("vehicle"), Mapping
        ):
            vehicle = dict(transaction["vehicle"])
        elif isinstance(output, Mapping) and isinstance(output.get("vehicle"), Mapping):
            vehicle = dict(output["vehicle"])
        moved_m = None
        stop_reason = None
        if isinstance(vehicle, Mapping):
            moved_m = vehicle.get("moved_m")
            stop_reason = vehicle.get("stop_reason")
        reference = None
        if isinstance(transaction, Mapping):
            reference = (
                f"bridge_transaction#{transaction.get('index')}"
                if transaction.get("index") is not None
                else "bridge_transaction"
            )
        result = KernelMotionResult(
            node_id=node_id,
            skill_id=skill_id,
            request_id=request_id,
            session_id=self.session_id,
            capability_id=intent.action,
            outcome=outcome,
            kernel_authorization_status=authorization,
            submission_status=response.submission_status,
            observation_status=response.observation_status,
            execution_status=response.execution_status,
            bridge_status=None if transaction is None else transaction.get("status"),
            vehicle=vehicle,
            actual_state_reference=reference,
            failure_reason=failure_reason,
            context_revision_before=revision,
            context_revision_after=response.context_revision,
            moved_m=moved_m,
            stop_reason=stop_reason,
            dispatched_at=dispatched_at,
            finished_at=_utc_now(),
        )
        if isinstance(response.context_revision, int):
            self.context_revision = response.context_revision
        return self._finish(result)

    def _resolve_known_request(
        self,
        *,
        node_id: str,
        skill_id: str,
        request_id: str,
        intent: AgentIntent,
        prior: Mapping[str, Any],
        revision: Optional[int],
    ) -> KernelMotionResult:
        """Resolve a ledger entry without submitting anything."""

        status = prior.get("status")
        recorded = prior.get("result")
        if (
            status in LedgerEntryStatus.TERMINAL
            and status != LedgerEntryStatus.UNKNOWN
            and isinstance(recorded, Mapping)
        ):
            result = KernelMotionResult(
                **{
                    **{
                        key: recorded.get(key)
                        for key in (
                            "node_id",
                            "skill_id",
                            "request_id",
                            "session_id",
                            "capability_id",
                            "outcome",
                            "kernel_authorization_status",
                            "submission_status",
                            "observation_status",
                            "execution_status",
                            "bridge_status",
                            "vehicle",
                            "actual_state_reference",
                            "failure_reason",
                            "context_revision_before",
                            "context_revision_after",
                            "moved_m",
                            "stop_reason",
                            "dispatched_at",
                            "finished_at",
                        )
                    },
                    "redispatched": False,
                    "verified_via_session_history": bool(
                        recorded.get("verified_via_session_history")
                    ),
                }
            )
            return result
        # Dispatched but never confirmed: ask the Kernel what it recorded.
        evidence = self.find_execution(request_id)
        if evidence is not None:
            result = self._result_from_kernel_evidence(
                node_id=node_id,
                skill_id=skill_id,
                request_id=request_id,
                intent=intent,
                evidence=evidence,
                revision=revision,
            )
            return self._finish(result, note="resolved from Kernel session context")
        result = KernelMotionResult(
            node_id=node_id,
            skill_id=skill_id,
            request_id=request_id,
            session_id=self.session_id,
            capability_id=intent.action,
            outcome=MotionOutcome.UNKNOWN,
            kernel_authorization_status=KernelAuthorizationStatus.UNKNOWN,
            submission_status=None,
            observation_status=None,
            execution_status=None,
            bridge_status=None,
            vehicle=None,
            actual_state_reference=None,
            failure_reason=(
                "a previous dispatch of this request id was never confirmed and "
                "the Kernel session context has no record of it; refusing to "
                "resubmit"
            ),
            context_revision_before=revision,
            context_revision_after=self.context_revision,
            moved_m=None,
            stop_reason=None,
            finished_at=_utc_now(),
        )
        return self._finish(result, note="unconfirmed dispatch")

    def _result_from_kernel_evidence(
        self,
        *,
        node_id: str,
        skill_id: str,
        request_id: str,
        intent: AgentIntent,
        evidence: Mapping[str, Any],
        revision: Optional[int],
        note: str = "",
    ) -> KernelMotionResult:
        """Build a motion result from what the Kernel itself recorded."""

        outcome = (
            MotionOutcome.COMPLETED
            if evidence.get("status") == "completed"
            else MotionOutcome.UNKNOWN
        )
        return KernelMotionResult(
            node_id=node_id,
            skill_id=skill_id,
            request_id=request_id,
            session_id=self.session_id,
            capability_id=intent.action,
            outcome=outcome,
            kernel_authorization_status=KernelAuthorizationStatus.GRANTED,
            submission_status=None,
            observation_status=evidence.get("observation_status"),
            execution_status=evidence.get("execution_status"),
            bridge_status=evidence.get("status"),
            vehicle=evidence.get("vehicle"),
            actual_state_reference=f"kernel_session_context:{evidence.get('source')}",
            failure_reason=(
                note
                if outcome == MotionOutcome.COMPLETED
                else note
                or "the Kernel recorded the request but not a completed "
                "execution; the outcome stays UNKNOWN"
            ),
            context_revision_before=revision,
            context_revision_after=self.context_revision,
            moved_m=evidence.get("moved_m"),
            stop_reason=evidence.get("stop_reason"),
            verified_via_session_history=True,
            finished_at=_utc_now(),
        )

    def _finish(self, result: KernelMotionResult, *, note: str = "") -> KernelMotionResult:
        self.ledger.record(
            result.request_id,
            _OUTCOME_TO_LEDGER.get(result.outcome, LedgerEntryStatus.UNKNOWN),
            result.to_dict(),
            note=note,
        )
        return result


class KernelMotionDelegate:
    """The only callable a motion skill contract may carry.

    A delegate cannot move a vehicle by itself: it runs an existing production
    stage (which performs its own Kernel dispatch through the single-use permit
    path) and then *verifies* against the Kernel session that the executions
    really happened in this session. Binding a plain function is rejected by the
    skill contract, so no direct CARLA control callable can be smuggled in.
    """

    requires_kernel_session = True

    def __init__(
        self,
        link: KernelSessionLink,
        stage: Callable[[Mapping[str, Any]], Mapping[str, Any]],
        *,
        stage_name: str,
        kernel_capability: str = "parking.move",
    ) -> None:
        if not isinstance(link, KernelSessionLink):
            raise TypeError("link must be a KernelSessionLink")
        if not callable(stage):
            raise TypeError("stage must be callable")
        if type(stage_name) is not str or not stage_name.strip():
            raise ValueError("stage_name must be non-blank")
        self.link = link
        self.stage = stage
        self.stage_name = stage_name
        self.kernel_capability = kernel_capability

    def __call__(self, inputs: Mapping[str, Any]) -> Mapping[str, Any]:
        if not self.link.session_id:
            raise KernelDispatchError(
                "a motion delegate requires an existing Agent-Kernel session"
            )
        revision_before = self.link.context_revision
        payload = self.stage(dict(inputs))
        if not isinstance(payload, Mapping):
            raise KernelDispatchError(
                f"stage {self.stage_name!r} returned a non-mapping result"
            )
        result = dict(payload)
        revision_after = self.link.context_revision
        try:
            session_record = self.link.session_get()
            revision_after = session_record.get("context_revision", revision_after)
            self.link.context_revision = revision_after
        except (KernelDispatchError, *_UNCERTAIN_ERRORS):
            session_record = None
        result.setdefault("outcome", "EXECUTION_FAILED")
        result["kernel_session"] = {
            "session_id": self.link.session_id,
            "stage": self.stage_name,
            "capability_id": self.kernel_capability,
            "context_revision_before": revision_before,
            "context_revision_after": revision_after,
            "session_state": None
            if session_record is None
            else session_record.get("session_state"),
            "kernel_recorded_executions": len(self.link.execution_history())
            if session_record is not None
            else None,
        }
        return result
