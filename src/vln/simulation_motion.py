"""Explicit simulation-only motion execution boundary for VLN-AVP.

This module is the single simulation-development motion path.  It exists only
when:

* the run mode is explicitly ``simulation_development``, **and**
* simulation motion was explicitly enabled by the caller
  (``motion_capability(..., simulation_motion_enabled=True)``).

It deliberately creates **no** production Agent-Kernel Host, Session, Context
Revision, ExecutionPermit, HMAC token or ``parking.move`` capability request.
Instead it is an in-process local gateway that reuses the existing CARLA stage
handlers (the same controllers, tracking loops, safety gates and verification
code) when a stage explicitly dispatches capability ``simulation.motion``.

Every simulation motion request must carry explicit simulation runtime
provenance in its domain; responses and bridge transactions are stamped with
the same provenance and with ``production_evidence_allowed=False``.  Any
production capability request (``parking.move`` / ``planner.plan``) is refused
fail-closed by the gateway, so a simulation runtime can never slip into the
production dispatch path and a production runtime can never use this gateway.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Callable, Mapping, Optional

from vln.ipc.envelope import (
    HostKind,
    ObservationStatus,
    Request,
    Response,
    SubmissionStatus,
)
from vln.intent.agent_intent import AgentIntent
from vln.runtime_mode import RuntimePolicy, RunMode, motion_capability, runtime_policy_for_mode

__all__ = [
    "SIMULATION_MOTION_CAPABILITY",
    "SimulationMotionError",
    "SimulationMotionNotAuthorized",
    "SimulationMotionGateway",
    "SimulationHostClient",
    "SimulationExecutionBridge",
    "SimulationSessionLink",
    "SimulationMotionDelegate",
    "SimulationExecutionPermit",
    "DirectTaichuModelClient",
    "simulation_provenance",
    "build_simulation_motion_request",
    "build_stage_motion_request",
    "is_simulation_motion_client",
]

SIMULATION_MOTION_CAPABILITY = "simulation.motion"
PRODUCTION_MOTION_CAPABILITY = "parking.move"
PLANNER_CAPABILITY_ID = "planner.plan"
_SESSION_CAPABILITIES = frozenset(
    {"session.create", "session.get", "session.context.update", "session.close"}
)
_ALLOWED_STATUSES = frozenset({"completed", "stopped", "failed"})
_STATE_KEYS = ("x", "y", "speed")


class SimulationMotionError(RuntimeError):
    """The simulation motion boundary refused an operation."""


class SimulationMotionNotAuthorized(SimulationMotionError):
    """Simulation motion was not explicitly authorized for this run mode."""


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _finite_number(value: object) -> bool:
    if type(value) is int:
        return True
    return type(value) is float and math.isfinite(value)


def _state(value: object, name: str) -> dict:
    if not isinstance(value, Mapping):
        raise SimulationMotionError(f"{name} must be an object")
    missing = [key for key in _STATE_KEYS if key not in value]
    if missing:
        raise SimulationMotionError(f"{name} is missing {missing}")
    for key in _STATE_KEYS:
        if not _finite_number(value[key]):
            raise SimulationMotionError(f"{name}.{key} must be a finite number")
    return dict(value)


def _exact_target(value: object) -> dict:
    if not isinstance(value, Mapping) or set(value) != {"x", "y", "heading"}:
        raise SimulationMotionError(
            "target must be an object with exactly x, y, heading"
        )
    for key in ("x", "y", "heading"):
        if not _finite_number(value[key]):
            raise SimulationMotionError(f"target.{key} must be a finite number")
    return {"x": value["x"], "y": value["y"], "heading": value["heading"]}


def simulation_provenance(
    *,
    run_id: Optional[str] = None,
    session_id: Optional[str] = None,
    source: str = "vln.simulation_motion",
) -> dict:
    """Non-secret provenance stamped on every simulation motion record."""

    return {
        "schema": "vln.simulation.motion_provenance.v1",
        "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
        "run_mode": RunMode.SIMULATION_DEVELOPMENT,
        "evidence_scope": RunMode.SIMULATION_DEVELOPMENT,
        "simulation_development": True,
        "simulation_motion": True,
        "production_evidence_allowed": False,
        "production_vehicle_connected": False,
        "production_execution_authorization": False,
        "production_session_created": False,
        "agent_kernel_authorization": False,
        "source": source,
        "run_id": run_id,
        "session_id": session_id,
    }


def is_simulation_motion_client(value: Any) -> bool:
    return bool(getattr(value, "is_simulation_motion_client", False))


def build_simulation_motion_request(
    intent: AgentIntent,
    *,
    request_id: str,
    session_id: Optional[str] = None,
    expected_context_revision: Optional[int] = None,
    domain: Optional[Mapping[str, Any]] = None,
    provenance: Optional[Mapping[str, Any]] = None,
) -> Request:
    """Build an IPC envelope for the simulation-only motion capability."""

    if not isinstance(intent, AgentIntent):
        raise TypeError("intent must be a validated AgentIntent")
    markers = dict(provenance or simulation_provenance(
        run_id=None, session_id=session_id
    ))
    metadata = dict(domain or {})
    metadata.setdefault("runtime_mode", RunMode.SIMULATION_DEVELOPMENT)
    metadata.setdefault("run_mode", RunMode.SIMULATION_DEVELOPMENT)
    metadata.setdefault("evidence_scope", RunMode.SIMULATION_DEVELOPMENT)
    metadata.setdefault("simulation_development", True)
    metadata.setdefault("simulation_motion", True)
    metadata.setdefault("production_evidence_allowed", False)
    metadata.setdefault("simulation_provenance", markers)
    return Request(
        request_id=request_id,
        capability_id=SIMULATION_MOTION_CAPABILITY,
        payload=intent.to_payload(),
        session_id=session_id,
        expected_context_revision=expected_context_revision,
        domain=metadata,
    )


def build_stage_motion_request(
    intent: AgentIntent,
    *,
    host_client: Any,
    request_id: str,
    session_id: Optional[str] = None,
    expected_context_revision: Optional[int] = None,
    domain: Optional[Mapping[str, Any]] = None,
) -> Request:
    """Route a stage motion request to the simulation or production builder.

    Production callers keep the exact existing ``build_request`` behavior;
    only a simulation motion gateway client switches the capability id.
    """

    if is_simulation_motion_client(host_client):
        return build_simulation_motion_request(
            intent,
            request_id=request_id,
            session_id=session_id,
            expected_context_revision=expected_context_revision,
            domain=domain,
            provenance=getattr(host_client, "simulation_provenance", None),
        )
    from vln.client.request_builder import build_request

    return build_request(
        intent,
        request_id=request_id,
        session_id=session_id,
        expected_context_revision=expected_context_revision,
        domain=None if domain is None else dict(domain),
    )


@dataclass(frozen=True)
class SimulationExecutionPermit:
    """Local single-use execution context for one simulation motion request.

    It is not an Agent-Kernel ``ExecutionPermit``: there is no HMAC proof, no
    Context Revision authority and no production authorization.
    """

    request_id: str
    intent_id: str
    target: Mapping[str, Any]
    payload: str
    context: Any = None
    session_id: Optional[str] = None
    context_revision: Optional[int] = None
    simulation_motion: bool = True
    simulation_provenance: Mapping[str, Any] = field(default_factory=dict)
    authorization: Any = None


class SimulationMotionGateway:
    """In-process simulation-only motion gateway.

    The gateway owns no network listener and no production authorization
    state. Its host-client and bridge facades are intentionally duck-typed to
    the interfaces the existing CARLA stage runners already use, so the real
    controllers/tracking/safety/verification code is reused unchanged.
    """

    is_simulation_motion_gateway = True

    def __init__(
        self,
        mode_or_policy: Any,
        *,
        simulation_motion_enabled: bool,
        run_id: Optional[str] = None,
        session_id: Optional[str] = None,
    ) -> None:
        policy = (
            mode_or_policy
            if isinstance(mode_or_policy, RuntimePolicy)
            else runtime_policy_for_mode(mode_or_policy)
        )
        capability = motion_capability(
            policy,
            production_authorization_configured=False,
            simulation_motion_enabled=simulation_motion_enabled,
        )
        if not (
            policy.simulation_development
            and capability.get("allowed") is True
            and capability.get("simulation_motion") is True
        ):
            raise SimulationMotionNotAuthorized(
                str(
                    capability.get("reason")
                    or "simulation_development_motion_disabled_by_default"
                )
            )
        if simulation_motion_enabled is not True:
            raise SimulationMotionNotAuthorized(
                "simulation_development_motion_disabled_by_default"
            )
        self.policy = policy
        self.run_id = run_id
        self._provenance = simulation_provenance(
            run_id=run_id, session_id=session_id
        )
        self._lock = threading.RLock()
        self._closed = False
        self._session_id: Optional[str] = None
        self._session_state = "READY"
        self._revision = 0
        self._turn = 0
        self._context: dict[str, Any] = {"domain": {}}
        self._history: list[dict[str, Any]] = []
        self._handler: Optional[Callable[[SimulationExecutionPermit], Mapping[str, Any]]] = None
        self._permits: dict[str, SimulationExecutionPermit] = {}
        self._transactions: list[dict[str, Any]] = []
        self._execution_records: dict[str, dict[str, Any]] = {}
        self._active_request_id: Optional[str] = None
        self._host_client = SimulationHostClient(self)
        self._bridge = SimulationExecutionBridge(self)

    # -- authorisation / provenance ------------------------------------

    @property
    def provenance(self) -> dict:
        return dict(self._provenance)

    @property
    def host_client(self) -> "SimulationHostClient":
        return self._host_client

    @property
    def bridge(self) -> "SimulationExecutionBridge":
        return self._bridge

    @property
    def closed(self) -> bool:
        return self._closed

    def close(self) -> None:
        with self._lock:
            self._closed = True
            self._permits.clear()
            self._handler = None

    def create_session(self, session_id: str) -> dict:
        if type(session_id) is not str or not session_id.strip():
            raise SimulationMotionError("session_id must be a non-blank string")
        with self._lock:
            if self._closed:
                raise SimulationMotionError("simulation motion gateway is closed")
            self._session_id = session_id.strip()
            self._session_state = "READY"
            self._revision = 0
            self._turn = 0
            self._context = {"domain": {}, "simulation_provenance": self.provenance}
            self._history = []
            self._provenance = simulation_provenance(
                run_id=self.run_id, session_id=self._session_id
            )
            return {
                "session_id": self._session_id,
                "session_state": self._session_state,
                "context_revision": self._revision,
                "turn": self._turn,
            }

    def session_snapshot(self) -> dict:
        with self._lock:
            return {
                "session_id": self._session_id,
                "session_state": self._session_state,
                "context_revision": self._revision,
                "turn": self._turn,
                "context": json.loads(json.dumps(self._context)),
            }

    def current_revision(self) -> int:
        with self._lock:
            return self._revision

    def session_get(self, session_id: Optional[str] = None) -> dict:
        response = self.handle_request(
            Request(
                request_id=f"sim-session-get-{time.monotonic_ns()}",
                capability_id="session.get",
                payload=json.dumps(
                    {"session_id": session_id or self._session_id or ""}
                ),
                session_id=session_id or self._session_id,
            )
        )
        output = None
        if isinstance(response.output, str):
            try:
                output = json.loads(response.output)
            except json.JSONDecodeError:
                output = None
        return {
            "accepted": response.accepted,
            "session_id": response.session_id,
            "session_state": response.session_state,
            "context_revision": response.context_revision,
            "turn": response.turn,
            "output": output,
            "context": (
                None if not isinstance(output, Mapping) else output.get("context")
            ),
            "error": None if response.error is None else dict(response.error),
        }

    def find_execution(self, request_id: str) -> Optional[dict]:
        return self._bridge.get_transaction(request_id)

    # -- permits / handlers --------------------------------------------

    def set_handler(
        self, handler: Callable[[SimulationExecutionPermit], Mapping[str, Any]]
    ) -> None:
        if not callable(handler):
            raise TypeError("handler must be callable")
        with self._lock:
            if self._closed:
                raise SimulationMotionError("simulation motion gateway is closed")
            if self._active_request_id is not None:
                raise SimulationMotionError(
                    "cannot change the simulation handler while executing"
                )
            self._handler = handler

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
        expected_authorization: Any = None,
    ) -> SimulationExecutionPermit:
        if expected_authorization is not None:
            raise SimulationMotionError(
                "simulation motion does not support experimental authorization"
            )
        for name, value in (("request_id", request_id), ("intent_id", intent_id)):
            if type(value) is not str or not value.strip():
                raise ValueError(f"{name} must be a non-blank str")
        if type(payload) is not str or not payload.strip():
            raise ValueError("payload must be a non-blank str")
        normalized_target = _exact_target(target)
        with self._lock:
            if self._closed:
                raise SimulationMotionError("simulation motion gateway is closed")
            if request_id in self._permits:
                raise SimulationMotionError(
                    f"permit already registered for {request_id!r}"
                )
            if self._active_request_id is not None:
                raise SimulationMotionError(
                    "another simulation execution is in progress"
                )
            permit = SimulationExecutionPermit(
                request_id=request_id,
                intent_id=intent_id,
                target=normalized_target,
                payload=payload,
                context=context,
                session_id=session_id or self._session_id,
                context_revision=context_revision,
                simulation_provenance=self.provenance,
            )
            self._permits[request_id] = permit
            return permit

    def revoke_permit(self, request_id: str) -> None:
        with self._lock:
            self._permits.pop(request_id, None)

    # -- request handling ----------------------------------------------

    def _response(
        self,
        request_id: Optional[str],
        *,
        accepted: bool,
        submission_status: Optional[str],
        observation_status: Optional[str],
        execution_status: Optional[str],
        output: Optional[Mapping[str, Any]] = None,
        error: Optional[Mapping[str, str]] = None,
        session_state: Optional[str] = None,
        context_revision: Optional[int] = None,
        context_before: Optional[Mapping[str, Any]] = None,
        context_after: Optional[Mapping[str, Any]] = None,
        turn: Optional[int] = None,
        context_updated: Optional[bool] = None,
    ) -> Response:
        payload = None
        if output is not None:
            enriched = dict(output)
            enriched.setdefault("runtime_mode", RunMode.SIMULATION_DEVELOPMENT)
            enriched.setdefault("simulation_provenance", self.provenance)
            payload = json.dumps(enriched, ensure_ascii=False, separators=(",", ":"))
        return Response(
            request_id=request_id,
            host_kind=HostKind.SIMULATION,
            accepted=accepted,
            submission_status=submission_status,
            observation_status=observation_status,
            execution_status=execution_status,
            output=payload,
            error=dict(error) if error is not None else None,
            session_id=self._session_id,
            session_state=session_state or self._session_state,
            context_revision=context_revision,
            context_before=context_before,
            context_after=context_after,
            turn=turn,
            context_updated=context_updated,
        )

    def _reject(
        self,
        request_id: Optional[str],
        code: str,
        message: str,
        *,
        session_state: Optional[str] = None,
        context_revision: Optional[int] = None,
    ) -> Response:
        return self._response(
            request_id,
            accepted=False,
            submission_status=SubmissionStatus.REJECTED,
            observation_status=ObservationStatus.FAILURE,
            execution_status="rejected",
            error={"code": code, "message": message},
            session_state=session_state,
            context_revision=context_revision,
        )

    def handle_request(self, request: Request) -> Response:
        if not isinstance(request, Request):
            raise TypeError("request must be a Request")
        with self._lock:
            if self._closed:
                return self._reject(
                    request.request_id,
                    "simulation-gateway-closed",
                    "simulation motion gateway is closed",
                )
        capability = request.capability_id
        if capability == PRODUCTION_MOTION_CAPABILITY:
            return self._reject(
                request.request_id,
                "production-capability-forbidden-in-simulation",
                "parking.move is a production capability and is refused in "
                "simulation_development",
            )
        if capability == PLANNER_CAPABILITY_ID:
            return self._reject(
                request.request_id,
                "planner-capability-unavailable-in-simulation",
                "planner.plan requires a production Kernel Host; simulation "
                "uses the direct Taichu client instead",
            )
        if capability in _SESSION_CAPABILITIES:
            return self._handle_session(request)
        if capability == SIMULATION_MOTION_CAPABILITY:
            return self._handle_motion(request)
        return self._reject(
            request.request_id,
            "capability-not-found",
            f"unsupported simulation capability {capability!r}",
        )

    def _session_state_locked(self) -> tuple[Optional[str], str, int, int, dict]:
        return (
            self._session_id,
            self._session_state,
            self._revision,
            self._turn,
            self._context,
        )

    def _handle_session(self, request: Request) -> Response:
        try:
            payload = json.loads(request.payload)
        except (TypeError, ValueError):
            payload = {}
        if not isinstance(payload, Mapping):
            payload = {}
        with self._lock:
            if self._closed:
                return self._reject(
                    request.request_id,
                    "simulation-gateway-closed",
                    "simulation motion gateway is closed",
                )
            capability = request.capability_id
            if capability == "session.create":
                session_id = request.session_id or payload.get("session_id")
                if not isinstance(session_id, str) or not session_id.strip():
                    return self._reject(
                        request.request_id,
                        "missing-field",
                        "session.create requires session_id",
                    )
                if self._session_id is not None and self._session_state == "READY":
                    return self._reject(
                        request.request_id,
                        "session-exists",
                        f"simulation session {session_id!r} already exists",
                    )
                self._session_id = session_id.strip()
                self._session_state = "READY"
                self._revision = 0
                self._turn = 0
                self._context = {
                    "domain": {},
                    "simulation_provenance": self.provenance,
                }
                self._history = []
                self._provenance = simulation_provenance(
                    run_id=self.run_id, session_id=self._session_id
                )
                return self._response(
                    request.request_id,
                    accepted=True,
                    submission_status=SubmissionStatus.COMPLETED,
                    observation_status=ObservationStatus.SUCCESS,
                    execution_status="completed",
                    output={
                        "session_id": self._session_id,
                        "session_state": self._session_state,
                        "context": self._context,
                    },
                    session_state="READY",
                    context_revision=self._revision,
                    turn=self._turn,
                    context_updated=False,
                )
            if capability == "session.get":
                session_id = request.session_id or payload.get("session_id")
                if (
                    self._session_id is None
                    or (session_id is not None and session_id != self._session_id)
                    or self._session_state != "READY"
                ):
                    return self._reject(
                        request.request_id,
                        "session-not-found",
                        "simulation session is not active",
                        session_state=self._session_state,
                    )
                return self._response(
                    request.request_id,
                    accepted=True,
                    submission_status=SubmissionStatus.COMPLETED,
                    observation_status=ObservationStatus.SUCCESS,
                    execution_status="completed",
                    output={
                        "session_id": self._session_id,
                        "session_state": self._session_state,
                        "context": self._context,
                        "history": list(self._history),
                    },
                    session_state=self._session_state,
                    context_revision=self._revision,
                    turn=self._turn,
                    context_updated=False,
                )
            if capability == "session.context.update":
                session_id = request.session_id or payload.get("session_id")
                if (
                    self._session_id is None
                    or (session_id is not None and session_id != self._session_id)
                    or self._session_state != "READY"
                ):
                    return self._reject(
                        request.request_id,
                        "session-not-found",
                        "simulation session is not active",
                    )
                expected = request.expected_context_revision
                if expected is not None and expected != self._revision:
                    return self._reject(
                        request.request_id,
                        "context-revision-mismatch",
                        f"expected context revision {expected}, current is {self._revision}",
                        context_revision=self._revision,
                    )
                before = json.loads(json.dumps(self._context))
                domain = payload.get("domain")
                if not isinstance(domain, Mapping):
                    domain = {}
                parking = payload.get("parking")
                merged_domain = dict(self._context.get("domain") or {})
                if isinstance(parking, Mapping):
                    merged_domain["parking"] = parking
                elif isinstance(domain.get("parking"), Mapping):
                    merged_domain["parking"] = domain.get("parking")
                for key, value in payload.items():
                    if key in ("parking", "domain"):
                        continue
                    merged_domain.setdefault(key, value)
                self._context = {
                    "session_id": self._session_id,
                    "domain": merged_domain,
                    "simulation_provenance": self.provenance,
                }
                self._revision += 1
                self._turn += 1
                entry = {
                    "request_id": request.request_id,
                    "capability_id": capability,
                    "turn": self._turn,
                    "context_revision": self._revision,
                    "status": str(payload.get("status") or "updated"),
                    "domain": merged_domain,
                }
                self._history.append(entry)
                after = json.loads(json.dumps(self._context))
                return self._response(
                    request.request_id,
                    accepted=True,
                    submission_status=SubmissionStatus.COMPLETED,
                    observation_status=ObservationStatus.SUCCESS,
                    execution_status="completed",
                    output={
                        "session_id": self._session_id,
                        "session_state": self._session_state,
                        "context": self._context,
                    },
                    session_state=self._session_state,
                    context_revision=self._revision,
                    context_before=before,
                    context_after=after,
                    turn=self._turn,
                    context_updated=True,
                )
            if capability == "session.close":
                if self._session_id is None:
                    return self._reject(
                        request.request_id,
                        "session-not-found",
                        "no simulation session exists",
                    )
                self._session_state = "DESTROYED"
                revision = self._revision
                return self._response(
                    request.request_id,
                    accepted=True,
                    submission_status=SubmissionStatus.COMPLETED,
                    observation_status=ObservationStatus.SUCCESS,
                    execution_status="completed",
                    output={
                        "session_id": self._session_id,
                        "session_state": self._session_state,
                    },
                    session_state="DESTROYED",
                    context_revision=revision,
                    turn=self._turn,
                    context_updated=False,
                )
        return self._reject(
            request.request_id,
            "capability-not-found",
            f"unsupported session capability {request.capability_id!r}",
        )

    def _validate_motion_domain(
        self, request: Request
    ) -> Optional[tuple[str, str]]:
        domain = request.domain
        if not isinstance(domain, Mapping):
            return (
                "simulation-provenance-missing",
                "simulation motion request has no domain provenance",
            )
        if domain.get("runtime_mode") != RunMode.SIMULATION_DEVELOPMENT:
            return (
                "simulation-provenance-missing",
                "simulation motion request domain lacks "
                "runtime_mode=simulation_development",
            )
        if (
            domain.get("simulation_development") is not True
            or domain.get("simulation_motion") is not True
        ):
            return (
                "simulation-provenance-missing",
                "simulation motion request domain lacks simulation_motion=true",
            )
        if domain.get("production_evidence_allowed") is not False:
            return (
                "simulation-provenance-conflict",
                "simulation motion request may not allow production evidence",
            )
        if domain.get("production_execution") is True:
            return (
                "simulation-provenance-conflict",
                "simulation motion request claims production_execution",
            )
        return None

    def _handle_motion(self, request: Request) -> Response:
        provenance_error = self._validate_motion_domain(request)
        if provenance_error is not None:
            code, message = provenance_error
            return self._reject(request.request_id, code, message)
        try:
            payload_object = json.loads(request.payload)
        except (TypeError, ValueError):
            return self._reject(
                request.request_id,
                "invalid-field",
                "simulation motion payload is not valid JSON",
            )
        if not isinstance(payload_object, Mapping):
            return self._reject(
                request.request_id,
                "invalid-field",
                "simulation motion payload must be a JSON object",
            )
        with self._lock:
            if self._closed:
                return self._reject(
                    request.request_id,
                    "simulation-gateway-closed",
                    "simulation motion gateway is closed",
                )
            if self._session_id is None or self._session_state != "READY":
                return self._reject(
                    request.request_id,
                    "session-not-found",
                    "simulation motion requires an active simulation session",
                )
            session_id = request.session_id or payload_object.get("session_id")
            if session_id is not None and session_id != self._session_id:
                return self._reject(
                    request.request_id,
                    "session-identity-mismatch",
                    f"request session {session_id!r} != simulation session "
                    f"{self._session_id!r}",
                )
            expected = request.expected_context_revision
            if expected is not None and expected != self._revision:
                return self._reject(
                    request.request_id,
                    "context-revision-mismatch",
                    f"expected context revision {expected}, current is "
                    f"{self._revision}",
                    context_revision=self._revision,
                )
            permit = self._permits.pop(request.request_id, None)
            if permit is None:
                return self._reject(
                    request.request_id,
                    "no-simulation-permit",
                    "no single-use simulation permit is registered for this "
                    "request id",
                )
            try:
                authorized_target = _exact_target(payload_object.get("target"))
                intent_id = payload_object.get("intent_id")
            except SimulationMotionError as error:
                return self._reject(
                    request.request_id, "invalid-field", str(error)
                )
            if not isinstance(intent_id, str) or not intent_id.strip():
                return self._reject(
                    request.request_id,
                    "invalid-field",
                    "payload intent_id is missing",
                )
            if permit.intent_id != intent_id:
                return self._reject(
                    request.request_id,
                    "permit-mismatch",
                    "permit intent_id does not match the payload",
                )
            if permit.payload != request.payload:
                return self._reject(
                    request.request_id,
                    "permit-mismatch",
                    "permit payload does not match the request payload",
                )
            if permit.target != authorized_target:
                return self._reject(
                    request.request_id,
                    "permit-mismatch",
                    "permit target does not match the payload target",
                )
            permit_metadata: dict[str, str] = {}
            context_value = getattr(permit, "context", None)
            if isinstance(context_value, Mapping):
                for key in ("maneuver_id", "calibration_id"):
                    value = context_value.get(key)
                    if isinstance(value, str) and value.strip():
                        permit_metadata[key] = value.strip()
            handler = self._handler
            if handler is None:
                return self._reject(
                    request.request_id,
                    "no-handler",
                    "no simulation motion handler is installed",
                )
            revision_before = self._revision
            self._active_request_id = request.request_id
            self._execution_records[request.request_id] = {
                "request_id": request.request_id,
                "intent_id": intent_id,
                "handler_started": True,
                "handler_finished": False,
                "handler_terminated": False,
                "handler_error": None,
                "status": "running",
            }
        received = _utc_now()
        started_ns = time.monotonic_ns()
        handler_error: Optional[str] = None
        result: Any = None
        try:
            result = handler(permit)
        except Exception as error:  # noqa: BLE001 - fail closed, record cause
            handler_error = f"{type(error).__name__}: {error}"
        finished_ns = time.monotonic_ns()
        with self._lock:
            self._active_request_id = None
            record = self._execution_records.get(request.request_id)
            if record is not None:
                record["handler_terminated"] = True
                record["handler_error"] = handler_error
                if handler_error is None:
                    record["handler_finished"] = True
        if handler_error is not None:
            transaction = {
                "index": len(self._transactions) + 1,
                "received_utc": received,
                "request_id": request.request_id,
                "intent_id": intent_id,
                "capability_id": SIMULATION_MOTION_CAPABILITY,
                "session_id": self._session_id,
                "context_revision": revision_before,
                "authorized": True,
                "authorization_verified": False,
                "authorization_path": "simulation_development_explicit_motion_boundary",
                "handler_started": True,
                "handler_finished": False,
                "handler_terminated": True,
                "handler_error": handler_error,
                "status": "rejected",
                "reason": f"simulation_handler_error:{handler_error}",
                "vehicle": None,
                "error": {"type": "SimulationHandlerError", "message": handler_error},
                "simulation_provenance": self.provenance,
                "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
                "evidence_scope": RunMode.SIMULATION_DEVELOPMENT,
                "simulation_development": True,
                "production_evidence_allowed": False,
                **permit_metadata,
            }
            with self._lock:
                self._transactions.append(transaction)
                self._execution_records[request.request_id]["status"] = "rejected"
            return self._reject(
                request.request_id,
                "simulation-handler-error",
                handler_error,
                context_revision=revision_before,
            )
        try:
            if not isinstance(result, Mapping):
                raise SimulationMotionError(
                    "execution handler returned a non-object"
                )
            status = result.get("status")
            if status not in _ALLOWED_STATUSES:
                raise SimulationMotionError(
                    f"invalid execution status {status!r}"
                )
            pre_state = _state(result.get("pre_state"), "pre_state")
            post_state = _state(result.get("post_state"), "post_state")
            stop_reason = result.get("stop_reason")
            if type(stop_reason) is not str or not stop_reason.strip():
                raise SimulationMotionError("stop_reason must be a non-blank str")
            stopped = result.get("stopped")
            if type(stopped) is not bool:
                raise SimulationMotionError("stopped must be a boolean")
            moved = math.hypot(
                float(post_state["x"]) - float(pre_state["x"]),
                float(post_state["y"]) - float(pre_state["y"]),
            )
            if not math.isfinite(moved):
                raise SimulationMotionError("computed displacement is not finite")
            if status == "completed" and not stopped:
                raise SimulationMotionError(
                    "completed execution did not confirm a stopped vehicle"
                )
        except SimulationMotionError as error:
            message = str(error)
            transaction = {
                "index": len(self._transactions) + 1,
                "received_utc": received,
                "request_id": request.request_id,
                "intent_id": intent_id,
                "capability_id": SIMULATION_MOTION_CAPABILITY,
                "session_id": self._session_id,
                "context_revision": revision_before,
                "authorized": True,
                "authorization_verified": False,
                "authorization_path": "simulation_development_explicit_motion_boundary",
                "handler_started": True,
                "handler_finished": True,
                "handler_terminated": True,
                "handler_error": None,
                "status": "rejected",
                "reason": f"simulation_result_invalid:{message}",
                "vehicle": None,
                "error": {"type": "SimulationResultInvalid", "message": message},
                "simulation_provenance": self.provenance,
                "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
                "evidence_scope": RunMode.SIMULATION_DEVELOPMENT,
                "simulation_development": True,
                "production_evidence_allowed": False,
                **permit_metadata,
            }
            with self._lock:
                self._transactions.append(transaction)
                self._execution_records[request.request_id]["status"] = "rejected"
            return self._reject(
                request.request_id,
                "simulation-result-invalid",
                message,
                context_revision=revision_before,
            )
        vehicle = dict(result)
        vehicle["pre_state"] = pre_state
        vehicle["post_state"] = post_state
        vehicle["moved_m"] = moved
        vehicle["stopped"] = stopped
        vehicle["stop_reason"] = stop_reason
        vehicle["simulation_provenance"] = self.provenance
        with self._lock:
            revision_after = self._revision + 1
            self._revision = revision_after
            self._turn += 1
            self._history.append(
                {
                    "request_id": request.request_id,
                    "capability_id": SIMULATION_MOTION_CAPABILITY,
                    "kind": "motion_execution",
                    "turn": self._turn,
                    "context_revision": revision_after,
                    "status": status,
                    "stop_reason": stop_reason,
                    "pre_state": pre_state,
                    "post_state": post_state,
                    "moved_m": moved,
                }
            )
            transaction = {
                "index": len(self._transactions) + 1,
                "received_utc": received,
                "request_id": request.request_id,
                "intent_id": intent_id,
                "capability_id": SIMULATION_MOTION_CAPABILITY,
                "session_id": self._session_id,
                "context_revision": revision_before,
                "context_revision_after": revision_after,
                "authorized": True,
                "authorization_verified": False,
                "authorization_path": "simulation_development_explicit_motion_boundary",
                "handler_started": True,
                "handler_finished": True,
                "handler_terminated": True,
                "handler_error": None,
                "handler_started_monotonic_ns": started_ns,
                "handler_finished_monotonic_ns": finished_ns,
                "stop_verified": True,
                "stop_verification": {
                    "configured": False,
                    "source": "simulation handler result stopped flag",
                    "stopped": stopped,
                },
                "status": status,
                "reason": "simulation_executed",
                "vehicle": vehicle,
                "error": result.get("error"),
                "simulation_provenance": self.provenance,
                "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
                "evidence_scope": RunMode.SIMULATION_DEVELOPMENT,
                "simulation_development": True,
                "production_evidence_allowed": False,
                **permit_metadata,
            }
            self._transactions.append(transaction)
            self._execution_records[request.request_id]["status"] = status
        host_vehicle = {
            "status": status,
            "pre_state": pre_state,
            "post_state": post_state,
            "stopped": stopped,
            "stop_reason": stop_reason,
            "moved_m": moved,
            "stop_verified": True,
            "simulation_provenance": self.provenance,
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
            "phase_success",
        ):
            if key in result:
                host_vehicle[key] = result[key]
        if status != "completed":
            return self._response(
                request.request_id,
                accepted=True,
                submission_status=SubmissionStatus.COMPLETED,
                observation_status=ObservationStatus.SUCCESS,
                execution_status="stopped" if status == "stopped" else "failed",
                output={
                    "output_version": "2",
                    "status": f"carla_{status}",
                    "execution_mode": "carla",
                    "action": SIMULATION_MOTION_CAPABILITY,
                    "intent_id": intent_id,
                    "request_id": request.request_id,
                    "target": authorized_target,
                    "vehicle": host_vehicle,
                    "simulation_provenance": self.provenance,
                },
                session_state=self._session_state,
                context_revision=revision_after,
                turn=self._turn,
                context_updated=True,
            )
        output = {
            "output_version": "2",
            "status": "carla_completed",
            "execution_mode": "carla",
            "action": SIMULATION_MOTION_CAPABILITY,
            "intent_id": intent_id,
            "request_id": request.request_id,
            "target": authorized_target,
            "vehicle": host_vehicle,
            "simulation_provenance": self.provenance,
        }
        return self._response(
            request.request_id,
            accepted=True,
            submission_status=SubmissionStatus.COMPLETED,
            observation_status=ObservationStatus.SUCCESS,
            execution_status="completed",
            output=output,
            session_state=self._session_state,
            context_revision=revision_after,
            turn=self._turn,
            context_updated=True,
        )


class SimulationHostClient:
    """HostClient-like facade backed by :class:`SimulationMotionGateway`."""

    is_simulation_motion_client = True
    is_simulation_motion_gateway = True

    def __init__(self, gateway: SimulationMotionGateway) -> None:
        self._gateway = gateway
        self.stderr_lines: list[str] = []

    @property
    def simulation_provenance(self) -> dict:
        return self._gateway.provenance

    @property
    def simulation(self) -> bool:
        return True

    def send(self, request: Request) -> Response:
        return self._gateway.handle_request(request)

    def close(self) -> None:
        return None


class SimulationExecutionBridge:
    """Bridge-like facade for the existing CARLA stage handlers."""

    is_simulation_motion_gateway = True

    def __init__(self, gateway: SimulationMotionGateway) -> None:
        self._gateway = gateway

    @property
    def endpoint(self) -> str:
        return "simulation://in-process"

    @property
    def token(self) -> str:
        raise SimulationMotionError(
            "simulation motion has no bridge token or HMAC secret"
        )

    def start(self) -> "SimulationExecutionBridge":
        return self

    def close(self) -> None:
        self._gateway.close()

    def set_handler(self, handler: Callable[[SimulationExecutionPermit], Mapping[str, Any]]) -> None:
        self._gateway.set_handler(handler)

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
        expected_authorization: Any = None,
    ) -> SimulationExecutionPermit:
        return self._gateway.register_permit(
            request_id=request_id,
            intent_id=intent_id,
            target=target,
            payload=payload,
            context=context,
            session_id=session_id,
            context_revision=context_revision,
            expected_authorization=expected_authorization,
        )

    def revoke_permit(self, request_id: str) -> None:
        self._gateway.revoke_permit(request_id)

    def get_transaction(self, request_id: str) -> Optional[dict]:
        with self._gateway._lock:
            for transaction in reversed(self._gateway._transactions):
                if transaction["request_id"] == request_id:
                    return json.loads(json.dumps(transaction))
        return None

    @property
    def transactions(self) -> list[dict]:
        with self._gateway._lock:
            return json.loads(json.dumps(self._gateway._transactions))

    def note_host_response(
        self, request_id: str, *, ok: bool, error: Optional[str] = None
    ) -> Optional[dict]:
        with self._gateway._lock:
            record = self._gateway._execution_records.get(request_id)
            return None if record is None else dict(record)

    def get_execution_state(self, request_id: Optional[str] = None) -> Optional[dict]:
        with self._gateway._lock:
            if request_id is None:
                record = (
                    None
                    if self._gateway._active_request_id is None
                    else self._gateway._execution_records.get(
                        self._gateway._active_request_id
                    )
                )
            else:
                record = self._gateway._execution_records.get(request_id)
        if record is None:
            return None
        payload = dict(record)
        payload.setdefault("unresolved", False)
        payload.setdefault("classification", "terminal")
        payload.setdefault("lifecycle_unresolved", False)
        payload.setdefault("host_unresolved", False)
        payload.setdefault("host_failure", None)
        return payload

    def unresolved_execution_reason(self) -> Optional[str]:
        with self._gateway._lock:
            active = self._gateway._active_request_id
        return (
            None
            if active is None
            else f"simulation execution {active!r} handler has not terminated"
        )


class SimulationSessionLink:
    """Session-link stand-in for ``GraphSessionRunner`` in simulation.

    It does not dispatch motion and creates no production session state; it
    only exposes the local simulation gateway's READY state/revision so the
    existing graph runner can order nodes.
    """

    is_simulation_motion_link = True

    def __init__(self, gateway: SimulationMotionGateway, session_id: str) -> None:
        if type(session_id) is not str or not session_id.strip():
            raise ValueError("session_id must be a non-blank string")
        self.gateway = gateway
        self.session_id = session_id
        self._context_revision: Optional[int] = None

    @property
    def context_revision(self) -> Optional[int]:
        return self.gateway.current_revision()

    @context_revision.setter
    def context_revision(self, value: Optional[int]) -> None:
        self._context_revision = value

    def session_get(self, request_id: Optional[str] = None) -> dict:
        record = self.gateway.session_get(self.session_id)
        if not record.get("accepted"):
            raise SimulationMotionError(
                f"simulation session.get failed: {record.get('error')}"
            )
        return record

    def find_execution(self, request_id: str) -> Optional[dict]:
        return self.gateway.find_execution(request_id)


class SimulationMotionDelegate:
    """Callable allowed for motion skills only in a simulation graph runner."""

    simulation_motion = True
    requires_kernel_session = False

    def __init__(
        self,
        stage: Callable[[Mapping[str, Any]], Mapping[str, Any]],
        *,
        stage_name: str,
        link: Optional[SimulationSessionLink] = None,
        kernel_capability: str = SIMULATION_MOTION_CAPABILITY,
    ) -> None:
        if not callable(stage):
            raise TypeError("stage must be callable")
        if type(stage_name) is not str or not stage_name.strip():
            raise ValueError("stage_name must be a non-blank string")
        self.stage = stage
        self.stage_name = stage_name
        self.link = link
        self.kernel_capability = kernel_capability

    def __call__(self, inputs: Mapping[str, Any]) -> Mapping[str, Any]:
        payload = self.stage(dict(inputs))
        if not isinstance(payload, Mapping):
            raise SimulationMotionError(
                f"stage {self.stage_name!r} returned a non-mapping result"
            )
        result = dict(payload)
        result.setdefault("outcome", "EXECUTION_FAILED")
        result["simulation_motion"] = {
            "stage": self.stage_name,
            "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
            "production_evidence_allowed": False,
        }
        return result


class DirectTaichuModelClient:
    """HostPlannerModelClient-compatible client over the real local Taichu server.

    Used only by simulation-development verification: the production path talks
    to Taichu through the Kernel Host planner bridge, which is intentionally
    not created in simulation.
    """

    def __init__(
        self,
        *,
        session_id: Optional[str] = None,
        context_revision: Optional[int] = None,
        request_id_prefix: str = "sim-planner",
        domain: Optional[Mapping[str, Any]] = None,
        base_url: Optional[str] = None,
        timeout: float = 240.0,
        max_new_tokens: int = 4096,
        enable_thinking: bool = True,
        simulation_provenance_data: Optional[Mapping[str, Any]] = None,
    ) -> None:
        from vln.vlm.server_client import ZDTaichuServerBackend

        self.session_id = session_id
        self.context_revision = context_revision
        self.request_id_prefix = request_id_prefix
        self.domain = dict(domain or {})
        self._sequence = 0
        self.last_exchange: Optional[SimpleNamespace] = None
        self._provenance = dict(simulation_provenance_data or simulation_provenance())
        kwargs: dict[str, Any] = {
            "timeout": float(timeout),
            "max_new_tokens": int(max_new_tokens),
            "temperature": 0.0,
            "enable_thinking": bool(enable_thinking),
            "stop": None if enable_thinking else ["</think>"],
        }
        if base_url:
            kwargs["base_url"] = base_url
        self._backend = ZDTaichuServerBackend(**kwargs)

    @property
    def context_revision_after(self) -> Optional[int]:
        if self.last_exchange is None:
            return self.context_revision
        return self.last_exchange.context_revision

    def generate(self, observation: object, instruction: str) -> str:
        if not isinstance(instruction, str) or not instruction.strip():
            raise ValueError("instruction must be a non-blank string")
        image_path = os.fspath(observation)
        self._sequence += 1
        request_id = f"{self.request_id_prefix}-{self._sequence:03d}"
        text, metadata = self._backend.generate_image_with_metadata(
            image_path, instruction
        )
        server = dict(metadata)
        server.setdefault("server_response_id", metadata.get("server_response_id"))
        output = {
            "status": "candidate",
            "raw_output": text,
            "prompt": instruction,
            "prompt_sha256": hashlib.sha256(instruction.encode("utf-8")).hexdigest(),
            "server_response": server,
            "model": (
                {"name": metadata.get("response_model")}
                if metadata.get("response_model")
                else None
            ),
            "bridge_latency_ms": None,
            "simulation_provenance": self._provenance,
            "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
        }
        self.last_exchange = SimpleNamespace(
            request_id=request_id,
            planner_session_id=None,
            planner_request_id=request_id,
            planning_result_id=None,
            planning_artifact_id=None,
            context_revision=self.context_revision,
            turn=None,
            session_id=self.session_id,
            session_state=None,
            model=output.get("model"),
            raw_output=text,
            output=output,
            response={
                "accepted": True,
                "submission_status": "completed",
                "observation_status": "success",
                "execution_status": "completed",
                "simulation_development": True,
            },
            context_before=None,
            context_after=None,
        )
        return text
