"""Explicit run modes and capability boundaries for VLN-AVP.

The repository supports three deliberately separate execution environments:

* ``development_planning`` -- develop and validate task understanding, CARLA
  perception/grounding, occupancy/geometry, feasibility planning and the
  dynamic SkillGraph.  It never loads deployment authorization and never
  creates a Kernel Session/Permit or dispatches ``parking.move``.
* ``simulation_development`` -- local simulation development, explicitly marked
  as simulation.  No production evidence may be produced and no production
  vehicle/executor is connected.  Motion stays disabled unless a separate
  explicit simulation-motion configuration is supplied.
* ``production_execution`` -- the full production authorization chain
  (strict authorization loader, signer-capable Kernel Host, AgentIntent v2,
  Bridge HMAC, Session/Context Revision/Permit and ``parking.move``).

A missing deployment key can never downgrade Production Execution into a
development mode, and a development mode can never claim production motion or
production calibration evidence.
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Optional

from vln.carla.authorization import (
    AuthorizationConfigError,
    resolve_local_authorization_config,
)

__all__ = [
    "RunMode",
    "RunModeError",
    "DeploymentAuthorizationRequired",
    "MotionNotAuthorized",
    "RuntimePolicy",
    "resolve_run_mode",
    "runtime_policy_for_mode",
    "require_production_authorization",
    "verify_signer_capable_host",
    "motion_capability",
    "production_dispatch_decision",
    "non_production_evidence_reason",
    "tagged_evidence_scope",
]


class RunMode:
    DEVELOPMENT_PLANNING = "development_planning"
    SIMULATION_DEVELOPMENT = "simulation_development"
    PRODUCTION_EXECUTION = "production_execution"
    ALL = frozenset(
        {
            DEVELOPMENT_PLANNING,
            SIMULATION_DEVELOPMENT,
            PRODUCTION_EXECUTION,
        }
    )
    DEFAULT = PRODUCTION_EXECUTION


class RunModeError(ValueError):
    """An explicit run mode is missing or unknown."""


class DeploymentAuthorizationRequired(RuntimeError):
    """Production Execution needs a valid deployment authorization config."""


class MotionNotAuthorized(RuntimeError):
    """This runtime mode may not dispatch vehicle motion."""


_SIGNER_MARKERS: tuple[bytes, ...] = (
    b"Kernel authorization signer configured",
    b"no Kernel authorization signer is configured",
)

_EVIDENCE_SCOPE_KEYS = frozenset(
    {
        "runtime_mode",
        "run_mode",
        "environment",
        "execution_environment",
        "evidence_scope",
        "data_scope",
        "population_scope",
    }
)
_NON_PRODUCTION_BOOL_KEYS = frozenset(
    {
        "simulation_development",
        "development_only",
        "simulation_only",
        "is_simulation",
    }
)
_NON_PRODUCTION_TOKENS = (
    "simulation_development",
    "development_planning",
    "simulation",
    "development",
    "dev_only",
)


def resolve_run_mode(value: Optional[str] = None, *, env: Optional[Mapping[str, str]] = None) -> str:
    """Validate an explicit mode; never infer a downgrade from missing keys.

    If ``value`` is omitted, ``VLN_RUN_MODE`` may name the mode explicitly;
    otherwise the safe default remains ``production_execution``.
    """

    source = os.environ if env is None else env
    text = value
    if text is None:
        text = source.get("VLN_RUN_MODE")
    if text is None or (isinstance(text, str) and not text.strip()):
        return RunMode.DEFAULT
    if type(text) is not str:
        raise RunModeError("run_mode must be a string")
    mode = text.strip()
    if mode not in RunMode.ALL:
        raise RunModeError(
            f"unknown run_mode {mode!r}; expected one of "
            + ", ".join(sorted(RunMode.ALL))
        )
    return mode


@dataclass(frozen=True)
class RuntimePolicy:
    """The non-secret capability boundary of one explicit run mode."""

    mode: str

    def __post_init__(self) -> None:
        if self.mode not in RunMode.ALL:
            raise RunModeError(f"unknown run_mode {self.mode!r}")

    @property
    def production_execution(self) -> bool:
        return self.mode == RunMode.PRODUCTION_EXECUTION

    @property
    def development_planning(self) -> bool:
        return self.mode == RunMode.DEVELOPMENT_PLANNING

    @property
    def simulation_development(self) -> bool:
        return self.mode == RunMode.SIMULATION_DEVELOPMENT

    @property
    def is_development_or_simulation(self) -> bool:
        return not self.production_execution

    @property
    def requires_deployment_authorization(self) -> bool:
        return self.production_execution

    @property
    def allows_carla_scene_access(self) -> bool:
        return True

    @property
    def allows_taichu_inference(self) -> bool:
        return True

    @property
    def allows_kernel_session(self) -> bool:
        return self.production_execution

    @property
    def allows_parking_move(self) -> bool:
        return self.production_execution

    @property
    def allows_production_motion(self) -> bool:
        return self.production_execution

    @property
    def evidence_scope(self) -> str:
        return self.mode

    @property
    def production_evidence_allowed(self) -> bool:
        return self.production_execution

    @property
    def is_simulation(self) -> bool:
        return self.simulation_development

    def to_metadata(self) -> dict:
        return {
            "run_mode": self.mode,
            "production_execution": self.production_execution,
            "development_planning": self.development_planning,
            "simulation_development": self.simulation_development,
            "requires_deployment_authorization": (
                self.requires_deployment_authorization
            ),
            "allows_carla_scene_access": self.allows_carla_scene_access,
            "allows_taichu_inference": self.allows_taichu_inference,
            "allows_kernel_session": self.allows_kernel_session,
            "allows_parking_move": self.allows_parking_move,
            "evidence_scope": self.evidence_scope,
            "production_evidence_allowed": self.production_evidence_allowed,
        }


def runtime_policy_for_mode(mode: Optional[str], *, env: Optional[Mapping[str, str]] = None) -> RuntimePolicy:
    return RuntimePolicy(resolve_run_mode(mode, env=env))


def require_production_authorization(
    mode_or_policy: Any,
    *,
    env: Optional[Mapping[str, str]] = None,
) -> Optional[tuple[bytes, str]]:
    """Resolve deployment authorization for Production Execution.

    Development/Planning and Simulation Development never touch the deployment
    signer configuration and return ``None``.  Production Execution uses the
    explicit environment pair when supplied (strictly validated), otherwise a
    process-local random signer configuration shared with its Kernel Host.
    No key is disclosed or written to the repository.
    """

    policy = (
        mode_or_policy
        if isinstance(mode_or_policy, RuntimePolicy)
        else runtime_policy_for_mode(mode_or_policy, env=env)
    )
    if not policy.production_execution:
        return None
    try:
        key, key_id = resolve_local_authorization_config(env)
    except AuthorizationConfigError as error:
        raise DeploymentAuthorizationRequired(
            "DEPLOYMENT_AUTHORIZATION_CONFIG_INVALID: "
            "production_execution requires a valid paired "
            "VLN_KERNEL_AUTHORIZATION_KEY / VLN_KERNEL_AUTHORIZATION_KEY_ID"
        ) from error
    return key, key_id


def verify_signer_capable_host(host: Any) -> bool:
    """Return whether ``host`` is an executable with the signer markers."""

    if host is None:
        return False
    path = Path(str(host)).expanduser()
    try:
        if not path.is_file() or not os.access(path, os.X_OK):
            return False
        payload = path.read_bytes()
    except OSError:
        return False
    return all(marker in payload for marker in _SIGNER_MARKERS)


def motion_capability(
    mode_or_policy: Any,
    *,
    production_authorization_configured: bool = False,
    simulation_motion_enabled: bool = False,
) -> dict:
    """Return the fail-closed motion capability decision for a runtime mode."""

    policy = (
        mode_or_policy
        if isinstance(mode_or_policy, RuntimePolicy)
        else runtime_policy_for_mode(mode_or_policy)
    )
    if policy.production_execution:
        if production_authorization_configured is not True:
            return {
                "allowed": False,
                "mode": policy.mode,
                "reason": "production_authorization_required",
                "simulation_motion": False,
            }
        return {
            "allowed": True,
            "mode": policy.mode,
            "reason": "production_authorization_configured",
            "simulation_motion": False,
        }
    if policy.simulation_development:
        if simulation_motion_enabled is True:
            return {
                "allowed": True,
                "mode": policy.mode,
                "reason": "explicit_simulation_motion_boundary",
                "simulation_motion": True,
                "production_vehicle_connected": False,
            }
        return {
            "allowed": False,
            "mode": policy.mode,
            "reason": "simulation_development_motion_disabled_by_default",
            "simulation_motion": False,
        }
    return {
        "allowed": False,
        "mode": policy.mode,
        "reason": "development_planning_motion_forbidden",
        "simulation_motion": False,
    }


_PRODUCTION_DISPATCH_FORBIDDEN_FLAGS = (
    "motion_allowed",
    "allows_parking_move",
    "production_execution",
)
_SIMULATION_PROVENANCE_FLAGS = (
    "simulation_development",
    "simulation_motion",
    "simulation_only",
    "is_simulation",
)


def _dispatch_mode_markers(context: Mapping[str, Any]) -> tuple[tuple[str, str], ...]:
    """Collect every explicit runtime-mode marker present in ``context``."""

    markers: list[tuple[str, str]] = []
    for key in ("runtime_mode", "run_mode"):
        value = context.get(key)
        if isinstance(value, str) and value.strip():
            markers.append((key, value.strip()))
    policy = context.get("runtime_policy")
    if isinstance(policy, RuntimePolicy):
        markers.append(("runtime_policy", policy.mode))
    elif isinstance(policy, Mapping):
        for key in ("run_mode", "runtime_mode", "mode"):
            value = policy.get(key)
            if isinstance(value, str) and value.strip():
                markers.append((f"runtime_policy.{key}", value.strip()))
                break
    else:
        mode_value = getattr(policy, "mode", None)
        if isinstance(mode_value, str) and mode_value.strip():
            markers.append(("runtime_policy.mode", mode_value.strip()))
    run = context.get("run")
    if isinstance(run, Mapping):
        for key in ("runtime_mode", "run_mode"):
            value = run.get(key)
            if isinstance(value, str) and value.strip():
                markers.append((f"run.{key}", value.strip()))
    return tuple(markers)


def production_dispatch_decision(context: Mapping[str, Any]) -> Optional[str]:
    """Return a refusal reason if context may not use production dispatch.

    Fail-closed rules added after the independent review:

    * a context without any explicit runtime-mode marker is refused;
    * conflicting mode markers are refused;
    * any simulation/development provenance flag is refused;
    * a non-production mode is refused before any hand-off.
    """

    if not isinstance(context, Mapping):
        return "motion_dispatch_forbidden:runtime_mode_missing"
    markers = _dispatch_mode_markers(context)
    modes = {mode for _, mode in markers}
    if len(modes) > 1:
        return "motion_dispatch_forbidden:runtime_mode_conflict"
    if modes:
        mode = next(iter(modes))
        if mode not in RunMode.ALL:
            return f"motion_dispatch_forbidden:unknown_runtime_mode:{mode}"
        if mode != RunMode.PRODUCTION_EXECUTION:
            return f"motion_dispatch_forbidden_in_{mode}"
    for key in _SIMULATION_PROVENANCE_FLAGS:
        if context.get(key) is True:
            return f"motion_dispatch_forbidden:simulation_provenance:{key}"
    for key in _PRODUCTION_DISPATCH_FORBIDDEN_FLAGS:
        if key in context and context.get(key) is False:
            return f"motion_dispatch_flag_false:{key}"
    if not modes:
        return "motion_dispatch_forbidden:runtime_mode_missing"
    return None


def non_production_evidence_reason(value: Any, *, prefix: str = "") -> Optional[str]:
    """Detect explicit simulation/development provenance on a record.

    Only explicit scope/environment markers are inspected; the absence of a
    marker does not manufacture a production claim.  A marker naming
    simulation/development (or a simulation boolean set true) is a hard
    reason to exclude the record from the production calibration pool.
    """

    if isinstance(value, Mapping):
        for key, item in value.items():
            key_text = str(key)
            location = f"{prefix}.{key_text}" if prefix else key_text
            lowered_key = key_text.lower()
            if lowered_key in _NON_PRODUCTION_BOOL_KEYS and item is True:
                return f"non_production_evidence:{location}"
            if lowered_key in _EVIDENCE_SCOPE_KEYS and isinstance(item, str):
                text = item.strip().lower()
                if text and any(token in text for token in _NON_PRODUCTION_TOKENS):
                    return f"non_production_evidence:{location}={text}"
            nested = non_production_evidence_reason(item, prefix=location)
            if nested is not None:
                return nested
    elif isinstance(value, (list, tuple)):
        for index, item in enumerate(value):
            nested = non_production_evidence_reason(
                item, prefix=f"{prefix}[{index}]"
            )
            if nested is not None:
                return nested
    return None


def tagged_evidence_scope(mode: Optional[str]) -> dict:
    """Non-secret metadata tags to stamp on development/simulation artifacts."""

    policy = runtime_policy_for_mode(mode)
    return {
        "run_mode": policy.mode,
        "evidence_scope": policy.evidence_scope,
        "production_evidence_allowed": policy.production_evidence_allowed,
        "simulation_development": policy.simulation_development,
    }
