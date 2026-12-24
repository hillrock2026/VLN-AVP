"""Bounded steering-experiment runtime, identity binding and authorization gate.

This module is the production-integration half of CAP-16-02-03-02A-03B. It
reuses :class:`~vln.carla.steering_experiment.SteeringExperimentSpec` and
:class:`~vln.carla.steering_experiment.SteeringSchedule` and adds:

* canonical SHA-256 digests for the experiment spec, its schedule and the
  vehicle configuration snapshot;
* an :class:`ExperimentBinding` that ties ``experiment_id + digests + vehicle
  configuration hash + session + intent + request + target`` together;
* :func:`verify_experiment_authorization`, the fail-closed gate. It validates
  every local identity/digest and then requires an authority and binding digest
  produced by the *authorization chain*;
* :class:`SteeringExperimentRuntime`, an open-loop steer cursor. It reads no
  vehicle state and computes no throttle/brake; it only returns the
  pre-declared steer for the current bounded step and its telemetry tags;
* :func:`assess_authorization_contract`, which reports the exact current
  contract limitation.

CAP-16.03.03 contract status:

* AgentIntent v1 is unchanged (four keys, no experiment authorization).
* AgentIntent v2 adds a signed ``experimental_authorization`` envelope
  (experiment_id, schedule_schema_version, schedule_digest, binding_digest).
* ``vln.carla.kernel_bridge`` verifies the Kernel HMAC over the exact
  ``raw_payload`` before any handler runs, and binds the verified envelope to
  the single-use permit, session and context revision.
* :func:`production_experiment_from_permit` only builds a runtime from that
  bridge-owned verified permit plus the trusted driver context. It never
  accepts a caller-supplied ``verified`` flag.

No session, permit, socket or motion is created by this module.
"""

from __future__ import annotations

import hashlib
import json
import math
import threading
from dataclasses import dataclass, field, replace
from typing import Any, Mapping, Optional

from vln.carla.steering_experiment import (
    HARD_LIMITS,
    MAX_TOTAL_DISTANCE_M,
    MAX_TOTAL_SIM_SECONDS,
    ExperimentError,
    SteeringExperimentSpec,
    SteeringSchedule,
    schedule_from_spec,
)
from vln.carla.authorization import (
    AUTHORIZATION_SCHEMA_VERSION,
    SCHEDULE_SCHEMA_VERSION,
    VerifiedAuthorization,
)

__all__ = [
    "RUNTIME_SCHEMA",
    "BINDING_SCHEMA",
    "AUTHORIZATION_SCHEMA",
    "EXPERIMENT_AUTHORIZATION_SCHEMA_VERSION",
    "SCHEDULE_SCHEMA_VERSION",
    "build_experiment_envelope",
    "build_experiment_context",
    "CONTRACT_BLOCKED",
    "CONTRACT_BLOCKED_KERNEL",
    "CONTRACT_READY",
    "CURRENT_AUTHORITY",
    "REQUIRED_AUTHORITY",
    "EXPERIMENT_MODE",
    "ExperimentRuntimeError",
    "ExperimentBinding",
    "StepDecision",
    "SteeringExperimentRuntime",
    "canonical_json",
    "sha256_digest",
    "spec_digest",
    "schedule_digest",
    "configuration_digest",
    "build_binding",
    "verify_experiment_authorization",
    "build_runtime",
    "production_experiment_from_permit",
    "assess_authorization_contract",
]

RUNTIME_SCHEMA = "vln.carla.steering_experiment_runtime.v1"
BINDING_SCHEMA = "vln.carla.steering_experiment_binding.v1"
AUTHORIZATION_SCHEMA = "vln.carla.steering_experiment_authorization.v1"
EXPERIMENT_AUTHORIZATION_SCHEMA_VERSION = AUTHORIZATION_SCHEMA_VERSION

#: Authority phrase carried by the existing production chain. It authorizes a
#: ``parking.move`` target, not experiment parameters.
CURRENT_AUTHORITY = "parking.move.v1"
#: Authority phrase a future contract must emit for experiment parameters.
REQUIRED_AUTHORITY = "kernel.experiment.v2"
EXPERIMENT_MODE = "steering_experiment"

CONTRACT_BLOCKED = "BLOCKED"
CONTRACT_BLOCKED_KERNEL = "BLOCKED_KERNEL_CONTRACT"
CONTRACT_READY = "READY"


class ExperimentRuntimeError(ValueError):
    """The experiment runtime cannot be built or executed."""


# ---------------------------------------------------------------------------
# Canonical digest helpers
# ---------------------------------------------------------------------------


def canonical_json(value: Any) -> str:
    return json.dumps(
        value,
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=False,
        allow_nan=False,
        default=str,
    )


def sha256_digest(value: Any) -> str:
    return hashlib.sha256(canonical_json(value).encode("utf-8")).hexdigest()


def _spec_payload(spec: SteeringExperimentSpec) -> dict:
    spec.validate()
    return {
        "schema": "vln.carla.steering_experiment.v1",
        "spec_id": spec.spec_id,
        "description": spec.description,
        "steps": [step.to_metadata() for step in spec.steps],
        "dt_s": round(float(spec.dt_s), 6),
        "stop_conditions": dict(spec.stop_conditions),
        "hard_limits": dict(HARD_LIMITS),
    }


def _schedule_payload(spec: SteeringExperimentSpec) -> dict:
    return {
        "steps": [step.to_metadata() for step in spec.steps],
        "dt_s": round(float(spec.dt_s), 6),
    }


def spec_digest(spec: SteeringExperimentSpec) -> str:
    return sha256_digest(_spec_payload(spec))


def schedule_digest(spec: SteeringExperimentSpec) -> str:
    return sha256_digest(_schedule_payload(spec))


def configuration_digest(configuration: Mapping[str, Any]) -> str:
    """Digest a vehicle configuration with the A-02 recorder's exact rule."""
    return sha256_digest(dict(configuration))


# ---------------------------------------------------------------------------
# Binding
# ---------------------------------------------------------------------------

_BINDING_FIELDS = (
    "experiment_id",
    "mode",
    "spec_digest",
    "schedule_digest",
    "configuration_digest",
    "vehicle_configuration_hash",
    "session_id",
    "intent_id",
    "request_id",
    "target",
    "authority",
)


@dataclass(frozen=True)
class ExperimentBinding:
    """Identity link between an experiment spec and one authorized execution."""

    experiment_id: str
    mode: str
    spec_digest: str
    schedule_digest: str
    configuration_digest: str
    vehicle_configuration_hash: str
    session_id: str
    intent_id: str
    request_id: str
    target: Mapping[str, float]
    authority: str
    binding_digest: str = ""

    def _payload(self) -> dict:
        return {
            "experiment_id": self.experiment_id,
            "mode": self.mode,
            "spec_digest": self.spec_digest,
            "schedule_digest": self.schedule_digest,
            "configuration_digest": self.configuration_digest,
            "vehicle_configuration_hash": self.vehicle_configuration_hash,
            "session_id": self.session_id,
            "intent_id": self.intent_id,
            "request_id": self.request_id,
            "target": dict(self.target),
            "authority": self.authority,
        }

    def compute_digest(self) -> str:
        return sha256_digest(self._payload())

    def validate(self) -> None:
        for name in _BINDING_FIELDS:
            value = getattr(self, name)
            if name == "target":
                if not isinstance(value, Mapping):
                    raise ExperimentRuntimeError("binding.target must be a mapping")
                for key in ("x", "y", "heading"):
                    if key not in value or not math.isfinite(float(value[key])):
                        raise ExperimentRuntimeError(
                            f"binding.target.{key} must be finite"
                        )
                continue
            if not isinstance(value, str):
                raise ExperimentRuntimeError(f"binding.{name} must be a string")
            if name == "mode":
                if value != EXPERIMENT_MODE:
                    raise ExperimentRuntimeError(
                        f"binding.mode must be {EXPERIMENT_MODE!r}"
                    )
            elif name != "experiment_id" and not value.strip():
                raise ExperimentRuntimeError(f"binding.{name} must be non-blank")
            elif name == "experiment_id" and not value.strip():
                raise ExperimentRuntimeError("binding.experiment_id must be non-blank")
        if self.binding_digest and self.binding_digest != self.compute_digest():
            raise ExperimentRuntimeError("binding_digest does not match the binding")

    def to_metadata(self) -> dict:
        payload = self._payload()
        payload["schema"] = BINDING_SCHEMA
        payload["binding_digest"] = self.compute_digest()
        return payload

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "ExperimentBinding":
        if payload.get("schema") != BINDING_SCHEMA:
            raise ExperimentRuntimeError(
                f"unexpected binding schema {payload.get('schema')!r}"
            )
        binding = cls(
            experiment_id=str(payload.get("experiment_id", "")),
            mode=str(payload.get("mode", "")),
            spec_digest=str(payload.get("spec_digest", "")),
            schedule_digest=str(payload.get("schedule_digest", "")),
            configuration_digest=str(payload.get("configuration_digest", "")),
            vehicle_configuration_hash=str(
                payload.get("vehicle_configuration_hash", "")
            ),
            session_id=str(payload.get("session_id", "")),
            intent_id=str(payload.get("intent_id", "")),
            request_id=str(payload.get("request_id", "")),
            target=payload.get("target") or {},
            authority=str(payload.get("authority", "")),
            binding_digest=str(payload.get("binding_digest", "")),
        )
        binding.validate()
        return binding


def build_binding(
    spec: SteeringExperimentSpec,
    *,
    experiment_id: Optional[str],
    vehicle_configuration: Mapping[str, Any],
    vehicle_configuration_hash: str,
    session_id: str,
    intent_id: str,
    request_id: str,
    target: Mapping[str, float],
    authority: str = CURRENT_AUTHORITY,
) -> ExperimentBinding:
    """Build the local identity binding (it is not authorization by itself)."""

    spec.validate()
    if not isinstance(vehicle_configuration, Mapping):
        raise ExperimentRuntimeError("vehicle_configuration must be a mapping")
    config_sha = configuration_digest(vehicle_configuration)
    if (
        isinstance(vehicle_configuration_hash, str)
        and vehicle_configuration_hash.strip()
        and vehicle_configuration_hash != config_sha
    ):
        raise ExperimentRuntimeError(
            "vehicle_configuration_hash does not match the configuration digest"
        )
    binding = ExperimentBinding(
        experiment_id=experiment_id or spec.spec_id,
        mode=EXPERIMENT_MODE,
        spec_digest=spec_digest(spec),
        schedule_digest=schedule_digest(spec),
        configuration_digest=config_sha,
        vehicle_configuration_hash=vehicle_configuration_hash or config_sha,
        session_id=session_id,
        intent_id=intent_id,
        request_id=request_id,
        target={key: float(target[key]) for key in ("x", "y", "heading")},
        authority=authority,
    )
    binding = replace(binding, binding_digest=binding.compute_digest())
    binding.validate()
    return binding


def build_experiment_envelope(
    spec: SteeringExperimentSpec,
    *,
    experiment_id: Optional[str],
    vehicle_configuration: Mapping[str, Any],
    vehicle_configuration_hash: str,
    session_id: str,
    intent_id: str,
    request_id: str,
    target: Mapping[str, float],
    authority: str = REQUIRED_AUTHORITY,
) -> tuple[dict, ExperimentBinding]:
    """Build the signed ``experimental_authorization`` envelope and its binding.

    The returned dict is the exact object that must be serialized into the
    AgentIntent v2 payload. The Kernel signs that payload; the bridge verifies
    it and compares the four identity fields. The digest algorithms are the
    existing binding/schedule digests, not a new Python re-definition.
    """

    binding = build_binding(
        spec,
        experiment_id=experiment_id,
        vehicle_configuration=vehicle_configuration,
        vehicle_configuration_hash=vehicle_configuration_hash,
        session_id=session_id,
        intent_id=intent_id,
        request_id=request_id,
        target=target,
        authority=authority,
    )
    envelope = {
        "schema_version": EXPERIMENT_AUTHORIZATION_SCHEMA_VERSION,
        "experiment_id": binding.experiment_id,
        "schedule_schema_version": SCHEDULE_SCHEMA_VERSION,
        "schedule_digest": binding.schedule_digest,
        "binding_digest": binding.compute_digest(),
    }
    return envelope, binding


def build_experiment_context(
    spec: SteeringExperimentSpec,
    *,
    vehicle_configuration: Mapping[str, Any],
    binding: ExperimentBinding,
    authority: str = REQUIRED_AUTHORITY,
) -> dict:
    """Return the trusted driver-side context stored with an experiment permit."""

    return {
        "spec": spec,
        "vehicle_configuration": dict(vehicle_configuration),
        "vehicle_configuration_hash": binding.vehicle_configuration_hash,
        "authority": authority,
        "experiment_id": binding.experiment_id,
        "schedule_schema_version": SCHEDULE_SCHEMA_VERSION,
        "schedule_digest": binding.schedule_digest,
        "binding_digest": binding.binding_digest,
    }


# ---------------------------------------------------------------------------
# Authorization gate
# ---------------------------------------------------------------------------


def _target_matches(a: Mapping[str, Any], b: Mapping[str, Any]) -> bool:
    try:
        return all(
            math.isclose(float(a[key]), float(b[key]), abs_tol=1e-9)
            for key in ("x", "y", "heading")
        )
    except (KeyError, TypeError, ValueError):
        return False


def verify_experiment_authorization(
    binding: ExperimentBinding,
    spec: SteeringExperimentSpec,
    *,
    vehicle_configuration: Mapping[str, Any],
    session_id: Optional[str],
    intent_id: Optional[str],
    request_id: Optional[str],
    target: Mapping[str, Any],
    authorization_authority: str,
    authorized_binding_digest: Optional[str] = None,
    authorization_signature_verified: bool = False,
) -> dict:
    """Fail-closed experiment authorization gate.

    All local identity/digest checks must pass *and* the authorization chain
    must supply ``REQUIRED_AUTHORITY``, the binding digest it signed and a
    verified signature. The current ``parking.move`` contract supplies none of
    these, so a locally consistent binding is still **not authorized**.
    """

    reasons: list[str] = []
    checks: dict[str, bool] = {}

    def check(name: str, ok: bool, reason: str) -> None:
        checks[name] = bool(ok)
        if not ok:
            reasons.append(reason)

    spec_error: Optional[str] = None
    try:
        spec.validate()
    except (ExperimentError, ExperimentRuntimeError) as error:
        spec_error = str(error)
    binding_error: Optional[str] = None
    try:
        binding.validate()
    except ExperimentRuntimeError as error:
        binding_error = str(error)
    check("spec_valid", spec_error is None, f"INVALID_SPEC:{spec_error}")
    check(
        "binding_valid",
        binding_error is None,
        f"INVALID_BINDING:{binding_error}",
    )

    if spec_error is not None:
        return {
            "schema": AUTHORIZATION_SCHEMA,
            "authorized": False,
            "verdict": "BLOCKED",
            "blocked_by": "INVALID_SPEC_OR_BINDING",
            "contract_status": CONTRACT_BLOCKED_KERNEL,
            "authority": authorization_authority,
            "required_authority": REQUIRED_AUTHORITY,
            "binding_digest": None,
            "recomputed": {},
            "checks": checks,
            "reasons": sorted(set(reasons)),
            "note": "Invalid experiment spec; fail closed before any execution.",
        }

    recomputed_spec = spec_digest(spec)
    recomputed_schedule = schedule_digest(spec)
    recomputed_config = (
        configuration_digest(vehicle_configuration)
        if isinstance(vehicle_configuration, Mapping)
        else ""
    )
    recomputed_binding = binding.compute_digest()

    check(
        "spec_digest_matches",
        binding.spec_digest == recomputed_spec,
        "SPEC_DIGEST_MISMATCH",
    )
    check(
        "schedule_digest_matches",
        binding.schedule_digest == recomputed_schedule,
        "SCHEDULE_DIGEST_MISMATCH",
    )
    check(
        "configuration_digest_matches",
        bool(recomputed_config)
        and binding.configuration_digest == recomputed_config,
        "CONFIGURATION_DIGEST_MISMATCH",
    )
    check(
        "vehicle_configuration_hash_matches",
        bool(recomputed_config)
        and binding.vehicle_configuration_hash == recomputed_config,
        "VEHICLE_CONFIGURATION_HASH_MISMATCH",
    )
    check(
        "binding_digest_matches",
        binding.binding_digest == recomputed_binding,
        "BINDING_DIGEST_MISMATCH",
    )
    check(
        "experiment_id_present",
        bool(binding.experiment_id.strip()),
        "EXPERIMENT_ID_MISSING",
    )
    check(
        "mode_is_experiment",
        binding.mode == EXPERIMENT_MODE,
        "EXPERIMENT_MODE_MISMATCH",
    )
    check(
        "session_id_matches",
        bool(binding.session_id)
        and isinstance(session_id, str)
        and binding.session_id == session_id,
        "SESSION_ID_MISMATCH",
    )
    check(
        "intent_id_matches",
        bool(binding.intent_id)
        and isinstance(intent_id, str)
        and binding.intent_id == intent_id,
        "INTENT_ID_MISMATCH",
    )
    check(
        "request_id_matches",
        bool(binding.request_id)
        and isinstance(request_id, str)
        and binding.request_id == request_id,
        "REQUEST_ID_MISMATCH",
    )
    check(
        "target_matches",
        isinstance(target, Mapping) and _target_matches(binding.target, target),
        "TARGET_MISMATCH",
    )

    current_contract = authorization_authority != REQUIRED_AUTHORITY
    if current_contract:
        checks["authorization_authority"] = False
        reasons.append("KERNEL_EXPERIMENT_AUTHORIZATION_UNAVAILABLE")
    else:
        checks["authorization_authority"] = True
    check(
        "authorized_binding_digest_matches",
        isinstance(authorized_binding_digest, str)
        and authorized_binding_digest == recomputed_binding,
        "AUTHORIZED_BINDING_DIGEST_MISSING_OR_MISMATCH",
    )
    check(
        "authorization_signature_verified",
        authorization_signature_verified is True,
        "AUTHORIZATION_SIGNATURE_UNVERIFIED",
    )

    authorized = not reasons
    return {
        "schema": AUTHORIZATION_SCHEMA,
        "authorized": authorized,
        "verdict": "AUTHORIZED" if authorized else "BLOCKED",
        "blocked_by": None
        if authorized
        else "KERNEL_EXPERIMENT_AUTHORIZATION_UNAVAILABLE",
        "contract_status": CONTRACT_READY if not current_contract else CONTRACT_BLOCKED_KERNEL,
        "authority": authorization_authority,
        "required_authority": REQUIRED_AUTHORITY,
        "binding_digest": recomputed_binding,
        "recomputed": {
            "spec_digest": recomputed_spec,
            "schedule_digest": recomputed_schedule,
            "configuration_digest": recomputed_config,
            "binding_digest": recomputed_binding,
        },
        "checks": checks,
        "reasons": sorted(set(reasons)),
        "note": (
            "A locally consistent binding is not authorization. The current "
            "parking.move contract has no signed experiment field."
        ),
    }


# ---------------------------------------------------------------------------
# Runtime cursor
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class StepDecision:
    step_index: Optional[int]
    step_id: Optional[str]
    steer_override: Optional[float]
    speed_cap_mps: Optional[float]
    step_elapsed_s: float
    step_travelled_m: float
    done: bool
    done_reason: Optional[str]
    step_max_distance_m: Optional[float] = None
    step_remaining_distance_m: Optional[float] = None

    def to_metadata(self) -> dict:
        return {
            "step_index": self.step_index,
            "step_id": self.step_id,
            "steer_override": self.steer_override,
            "speed_cap_mps": self.speed_cap_mps,
            "step_elapsed_s": round(self.step_elapsed_s, 6),
            "step_travelled_m": round(self.step_travelled_m, 6),
            "step_max_distance_m": (
                None
                if self.step_max_distance_m is None
                else round(self.step_max_distance_m, 6)
            ),
            "step_remaining_distance_m": (
                None
                if self.step_remaining_distance_m is None
                else round(self.step_remaining_distance_m, 6)
            ),
            "done": self.done,
            "done_reason": self.done_reason,
        }


@dataclass
class SteeringExperimentRuntime:
    """Open-loop steer cursor for one authorized experiment execution.

    The runtime never reads the ego pose or velocity and never emits throttle,
    brake or reverse. The production loop keeps its own speed law and all
    existing gates; only the steer value is replaced for the current step.
    """

    spec: SteeringExperimentSpec
    binding: ExperimentBinding
    authorization: Mapping[str, Any]
    schedule: SteeringSchedule
    abort_event: threading.Event = field(default_factory=threading.Event)
    _step_index: int = 0
    _started: bool = False
    _start_elapsed_s: float = 0.0
    _start_travelled_m: float = 0.0
    _step_start_elapsed_s: float = 0.0
    _step_start_travelled_m: float = 0.0

    @property
    def executable(self) -> bool:
        return bool(
            self.authorization.get("authorized") is True
            and self.authorization.get("verdict") == "AUTHORIZED"
            and self.authorization.get("contract_status") == CONTRACT_READY
            and self.authorization.get("authority") == REQUIRED_AUTHORITY
            and self.authorization.get("binding_digest") == self.binding.compute_digest()
        )

    @property
    def experiment_id(self) -> str:
        return self.binding.experiment_id

    def preflight(self) -> None:
        if not self.executable:
            raise ExperimentRuntimeError(
                "experiment runtime is not authorized; fail closed"
            )
        if (
            not self.binding.binding_digest
            or self.binding.binding_digest != self.binding.compute_digest()
        ):
            raise ExperimentRuntimeError("experiment binding digest mismatch")
        if self.binding.spec_digest != spec_digest(self.spec):
            raise ExperimentRuntimeError("experiment spec digest mismatch")
        if self.binding.schedule_digest != schedule_digest(self.spec):
            raise ExperimentRuntimeError("experiment schedule digest mismatch")

    def request_abort(self) -> None:
        self.abort_event.set()

    def observe(self, elapsed_s: float, travelled_m: float) -> StepDecision:
        self.preflight()
        elapsed = float(elapsed_s)
        travelled = float(travelled_m)
        if not math.isfinite(elapsed) or not math.isfinite(travelled):
            raise ExperimentRuntimeError("elapsed/travelled must be finite")
        if elapsed < 0.0 or travelled < 0.0:
            raise ExperimentRuntimeError("elapsed/travelled must be non-negative")

        if self.abort_event.is_set():
            return StepDecision(
                None, None, None, None, 0.0, 0.0, True, "experiment_operator_abort"
            )

        if not self._started:
            self._started = True
            self._start_elapsed_s = elapsed
            self._start_travelled_m = travelled
            self._step_start_elapsed_s = elapsed
            self._step_start_travelled_m = travelled
            self._step_index = 0

        if elapsed - self._start_elapsed_s > MAX_TOTAL_SIM_SECONDS + 1e-9:
            return StepDecision(
                self._step_index,
                self._current_step_id(),
                None,
                None,
                0.0,
                0.0,
                True,
                "experiment_total_time_limit",
            )
        if travelled - self._start_travelled_m > MAX_TOTAL_DISTANCE_M + 1e-9:
            return StepDecision(
                self._step_index,
                self._current_step_id(),
                None,
                None,
                0.0,
                0.0,
                True,
                "experiment_total_distance_limit",
            )

        steps = self.spec.steps
        while self._step_index < len(steps):
            step = steps[self._step_index]
            step_elapsed = elapsed - self._step_start_elapsed_s
            step_travelled = travelled - self._step_start_travelled_m
            if (
                step_elapsed < float(step.max_sim_seconds)
                and step_travelled < float(step.max_distance_m)
            ):
                step_max_distance = float(step.max_distance_m)
                return StepDecision(
                    self._step_index,
                    step.step_id,
                    float(step.steer),
                    float(step.speed_cap_mps),
                    step_elapsed,
                    step_travelled,
                    False,
                    None,
                    step_max_distance_m=step_max_distance,
                    step_remaining_distance_m=max(
                        0.0, step_max_distance - step_travelled
                    ),
                )
            self._step_index += 1
            self._step_start_elapsed_s = elapsed
            self._step_start_travelled_m = travelled
        return StepDecision(
            None, None, None, None, 0.0, 0.0, True, "experiment_complete"
        )

    def _current_step_id(self) -> Optional[str]:
        if 0 <= self._step_index < len(self.spec.steps):
            return self.spec.steps[self._step_index].step_id
        return None

    def telemetry_tags(
        self,
        decision: Optional[StepDecision] = None,
        *,
        step_index: Optional[int] = None,
        step_id: Optional[str] = None,
    ) -> dict:
        index = step_index if step_index is not None else (
            decision.step_index if decision is not None else self._step_index
        )
        if step_id is not None:
            resolved_step_id = step_id
        elif decision is not None:
            resolved_step_id = decision.step_id
        elif 0 <= index < len(self.spec.steps):
            resolved_step_id = self.spec.steps[index].step_id
        else:
            resolved_step_id = None
        step_speed_cap = None
        if isinstance(index, int) and 0 <= index < len(self.spec.steps):
            step_speed_cap = float(self.spec.steps[index].speed_cap_mps)
        tags = {
            "mode": EXPERIMENT_MODE,
            "experiment_id": self.binding.experiment_id,
            "step_id": resolved_step_id,
            "step_index": index,
            "step_speed_cap_mps": step_speed_cap,
            "effective_speed_cap_mps": None,
            "schedule_digest": self.binding.schedule_digest,
            "experiment_spec_digest": self.binding.spec_digest,
            "vehicle_configuration_hash": self.binding.vehicle_configuration_hash,
            "session_id": self.binding.session_id,
            "intent_id": self.binding.intent_id,
            "request_id": self.binding.request_id,
            "binding_digest": self.binding.compute_digest(),
            "authority": self.binding.authority,
        }
        required = (
            "experiment_id",
            "step_id",
            "schedule_digest",
            "experiment_spec_digest",
            "vehicle_configuration_hash",
            "session_id",
        )
        tags["tag_status"] = (
            "COMPLETE"
            if all(isinstance(tags[key], str) and tags[key] for key in required)
            else "INCOMPLETE"
        )
        return tags

    def configuration_tags(self) -> dict:
        tags = {
            "mode": EXPERIMENT_MODE,
            "experiment_id": self.binding.experiment_id,
            "step_id": None,
            "schedule_digest": self.binding.schedule_digest,
            "experiment_spec_digest": self.binding.spec_digest,
            "vehicle_configuration_hash": self.binding.vehicle_configuration_hash,
            "session_id": self.binding.session_id,
            "intent_id": self.binding.intent_id,
            "request_id": self.binding.request_id,
            "binding_digest": self.binding.compute_digest(),
            "authority": self.binding.authority,
            "configuration_digest": self.binding.configuration_digest,
            "binding": self.binding.to_metadata(),
        }
        required = (
            "experiment_id",
            "schedule_digest",
            "experiment_spec_digest",
            "vehicle_configuration_hash",
            "session_id",
            "configuration_digest",
        )
        tags["tag_status"] = (
            "COMPLETE"
            if all(isinstance(tags[key], str) and tags[key] for key in required)
            else "INCOMPLETE"
        )
        return tags


def build_runtime(
    spec: SteeringExperimentSpec,
    binding: ExperimentBinding,
    authorization: Mapping[str, Any],
) -> SteeringExperimentRuntime:
    runtime = SteeringExperimentRuntime(
        spec=spec,
        binding=binding,
        authorization=dict(authorization),
        schedule=schedule_from_spec(spec),
        abort_event=threading.Event(),
    )
    runtime.preflight()
    return runtime


def production_experiment_from_permit(
    permit: Any,
) -> Optional[SteeringExperimentRuntime]:
    """Return an authorized experiment runtime built from a verified permit.

    This is the production entry point used by the Entry and Alignment bridge
    handlers. It returns ``None`` for an ordinary v1 permit (no experiment),
    and it never accepts a caller-supplied ``verified`` flag or dictionary.

    For an experiment permit, the Kernel-verified authorization, the trusted
    driver context (spec + vehicle configuration), the permit identity
    (session/intent/request/target/context revision) and the existing
    ``verify_experiment_authorization`` gate must all agree. Any mismatch
    raises; the bridge then rejects the request before the handler loop runs.
    """

    authorization = getattr(permit, "authorization", None)
    if not isinstance(authorization, VerifiedAuthorization):
        return None
    context = getattr(permit, "context", None)
    if not isinstance(context, Mapping):
        raise ExperimentRuntimeError(
            "verified experiment permit has no trusted context"
        )
    experiment_context = context.get("experiment")
    if not isinstance(experiment_context, Mapping):
        raise ExperimentRuntimeError(
            "verified experiment permit has no experiment context"
        )
    spec = experiment_context.get("spec")
    vehicle_configuration = experiment_context.get("vehicle_configuration")
    if not isinstance(spec, SteeringExperimentSpec):
        raise ExperimentRuntimeError(
            "experiment context has no SteeringExperimentSpec"
        )
    if not isinstance(vehicle_configuration, Mapping):
        raise ExperimentRuntimeError(
            "experiment context has no vehicle configuration"
        )
    authority = experiment_context.get("authority", REQUIRED_AUTHORITY)
    if authority != REQUIRED_AUTHORITY:
        raise ExperimentRuntimeError(
            "experiment context authority is not the required experiment authority"
        )
    if authorization.schedule_schema_version != SCHEDULE_SCHEMA_VERSION:
        raise ExperimentRuntimeError(
            "signed schedule_schema_version is not supported"
        )
    if authorization.capability_id != "parking.move":
        raise ExperimentRuntimeError(
            "verified authorization is not for parking.move"
        )

    if authorization.intent_id != getattr(permit, "intent_id", None):
        raise ExperimentRuntimeError("permit intent_id does not match authorization")
    if authorization.request_id != getattr(permit, "request_id", None):
        raise ExperimentRuntimeError(
            "permit request_id does not match authorization"
        )
    permit_target = getattr(permit, "target", None)
    if not isinstance(permit_target, Mapping) or not _target_matches(
        authorization.target, permit_target
    ):
        raise ExperimentRuntimeError("permit target does not match authorization")
    if authorization.session_id != getattr(permit, "session_id", None):
        raise ExperimentRuntimeError(
            "permit session_id does not match authorization"
        )
    if authorization.context_revision != getattr(
        permit, "context_revision", None
    ):
        raise ExperimentRuntimeError(
            "permit context_revision does not match authorization"
        )

    configuration_hash = experiment_context.get("vehicle_configuration_hash")
    if not isinstance(configuration_hash, str) or not configuration_hash:
        configuration_hash = configuration_digest(vehicle_configuration)
    binding = build_binding(
        spec,
        experiment_id=authorization.experiment_id,
        vehicle_configuration=vehicle_configuration,
        vehicle_configuration_hash=configuration_hash,
        session_id=authorization.session_id,
        intent_id=authorization.intent_id,
        request_id=authorization.request_id,
        target=authorization.target,
        authority=REQUIRED_AUTHORITY,
    )
    if binding.schedule_digest != authorization.schedule_digest:
        raise ExperimentRuntimeError(
            "signed schedule_digest does not match the production schedule"
        )
    if binding.binding_digest != authorization.binding_digest:
        raise ExperimentRuntimeError(
            "signed binding_digest does not match the production binding"
        )

    gate = verify_experiment_authorization(
        binding,
        spec,
        vehicle_configuration=vehicle_configuration,
        session_id=authorization.session_id,
        intent_id=authorization.intent_id,
        request_id=authorization.request_id,
        target=authorization.target,
        authorization_authority=REQUIRED_AUTHORITY,
        authorized_binding_digest=authorization.binding_digest,
        authorization_signature_verified=True,
    )
    if gate.get("authorized") is not True:
        raise ExperimentRuntimeError(
            "experiment authorization gate rejected the verified permit: "
            + ", ".join(gate.get("reasons", []))
        )

    runtime = SteeringExperimentRuntime(
        spec=spec,
        binding=binding,
        authorization=gate,
        schedule=schedule_from_spec(spec),
        abort_event=threading.Event(),
    )
    runtime.preflight()
    return runtime


# ---------------------------------------------------------------------------
# Contract assessment
# ---------------------------------------------------------------------------


def assess_authorization_contract() -> dict:
    """Report the current experiment-authorization contract."""

    return {
        "schema": "vln.carla.steering_experiment_contract.v1",
        "status": CONTRACT_READY,
        "contract_status": CONTRACT_READY,
        "can_bind_experiment_to_authorization": True,
        "reason": (
            "AgentIntent v2 carries a Kernel-signed experimental_authorization "
            "envelope; the CARLA bridge verifies the HMAC over the exact "
            "raw_payload and binds experiment_id, schedule_schema_version, "
            "schedule_digest and binding_digest to the single-use permit."
        ),
        "evidence": [
            {
                "file": "runtime_host/agent_intent_version.hpp",
                "fact": "Strict AgentIntent v2 envelope recognition and field validation.",
            },
            {
                "file": "src/vln/carla/authorization.py",
                "fact": "Exact Kernel framing, constant-time HMAC verification and bridge-owned VerifiedAuthorization.",
            },
            {
                "file": "src/vln/carla/kernel_bridge.py",
                "fact": "Verification occurs before the handler; the permit binds session, context revision and the four experiment fields.",
            },
            {
                "file": "src/vln/carla/steering_experiment_runtime.py",
                "lines": "383-405",
                "fact": "The bridge requires the exact intent field set and payload equality with the permit.",
            },
        ],
        "implemented_contract": [
            "AgentIntent v2 carries an explicit experimental_authorization envelope.",
            "The Kernel signs the exact payload bytes, including the envelope.",
            "The CARLA bridge verifies the HMAC before the handler and binds the four experiment fields, session and context revision to the single-use permit.",
            "production_experiment_from_permit builds the runtime only from the verified permit and the trusted driver context, then applies the existing authorization gate.",
        ],
        "not_implemented_here": [
            "No sibling Agent-Kernel change.",
            "No real CARLA/Taichu connection or vehicle motion.",
            "No production key, real production Session or ExecutionPermit creation in tests.",
            "No bypass that treats a self-asserted binding as authorization.",
        ],
    }
