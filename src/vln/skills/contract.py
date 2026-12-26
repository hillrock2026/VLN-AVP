"""Skill contracts for the automatic skill framework.

A contract is the machine-readable interface of a *reusable* capability: its
typed ports, its pre/postconditions, the failure vocabulary it may return, its
execution mode and the real production implementation behind it.

The contract deliberately separates three things that are easy to conflate:

* ``execution_mode`` says *what kind of thing* the skill does
  (computation, observation, vehicle motion, verification);
* ``status`` says *whether this repository can execute it right now*
  (implemented in-process, delegated to Agent-Kernel, declared only, or
  unavailable);
* ``kernel_capability`` names the Agent-Kernel capability a motion skill will be
  dispatched through. A motion skill never carries an in-process callable.

Nothing in this module imports CARLA, starts a session or moves a vehicle.
"""

from __future__ import annotations

import importlib
import math
import re
from dataclasses import dataclass, field
from typing import Any, Callable, Mapping, Optional

__all__ = [
    "BranchAction",
    "FailureState",
    "Requirement",
    "SkillContract",
    "SkillContractError",
    "SkillMode",
    "SkillStatus",
    "TerminalRole",
    "UnknownSkillError",
    "VersionMismatchError",
    "literal_type_ok",
    "normalize_outcome",
    "summarize",
    "types_compatible",
    "validate_version",
]

_SKILL_ID_RE = re.compile(r"^[a-z][a-z0-9_.-]+$")
_VERSION_RE = re.compile(r"^(\d+)\.(\d+)\.(\d+)$")


class SkillContractError(ValueError):
    """A contract violates the framework's interface rules."""


class UnknownSkillError(LookupError):
    """The registry has no skill with the requested id."""


class VersionMismatchError(ValueError):
    """A requested skill version is not the registered version."""


class SkillMode:
    """What kind of effect a skill has."""

    COMPUTE = "compute"
    OBSERVE = "observe"
    MOTION = "motion"
    VERIFY = "verify"

    ALL = frozenset({COMPUTE, OBSERVE, MOTION, VERIFY})


class SkillStatus:
    """Whether the repository can execute a skill right now."""

    #: A real in-process callable is registered and can run.
    IMPLEMENTED = "implemented"
    #: Executed by the existing Agent-Kernel path (motion); never called here.
    DELEGATED = "delegated"
    #: Contract only. The algorithm exists but is not wired as a callable skill.
    DECLARED = "declared"
    #: Neither implemented nor safely delegable.
    UNAVAILABLE = "unavailable"

    ALL = frozenset({IMPLEMENTED, DELEGATED, DECLARED, UNAVAILABLE})
    EXECUTABLE = frozenset({IMPLEMENTED, DELEGATED})


class FailureState:
    """The closed failure vocabulary a skill may report.

    ``OK`` is the only success value. Every other value is a failure or an
    explicitly-unfinished state and must never be coerced to ``OK``.
    """

    OK = "OK"
    UNKNOWN = "UNKNOWN"
    INFEASIBLE = "INFEASIBLE"
    NO_PATH = "NO_PATH"
    SEARCH_LIMIT_REACHED = "SEARCH_LIMIT_REACHED"
    BLOCKED = "BLOCKED"
    SAFE_STOP = "SAFE_STOP"
    INVALID_INPUT = "INVALID_INPUT"
    EXECUTION_FAILED = "EXECUTION_FAILED"
    PENDING_EVIDENCE = "PENDING_EVIDENCE"
    AWAITING_KERNEL_AUTHORIZATION = "AWAITING_KERNEL_AUTHORIZATION"

    ALL = frozenset(
        {
            OK,
            UNKNOWN,
            INFEASIBLE,
            NO_PATH,
            SEARCH_LIMIT_REACHED,
            BLOCKED,
            SAFE_STOP,
            INVALID_INPUT,
            EXECUTION_FAILED,
            PENDING_EVIDENCE,
            AWAITING_KERNEL_AUTHORIZATION,
        }
    )
    FAILURES = frozenset(ALL - {OK})


class TerminalRole:
    """How a node participates in task completion."""

    NONE = "none"
    VERIFICATION = "verification"
    COMPLETION_GATE = "completion_gate"

    ALL = frozenset({NONE, VERIFICATION, COMPLETION_GATE})


class BranchAction:
    """What a conditional failure branch does."""

    REOBSERVE = "reobserve"
    ALT_PLAN = "alt_plan"
    RETRY = "retry"
    SAFE_STOP = "safe_stop"
    ABORT = "abort"

    ALL = frozenset({REOBSERVE, ALT_PLAN, RETRY, SAFE_STOP, ABORT})


def validate_version(version: str) -> tuple[int, int, int]:
    """Parse ``MAJOR.MINOR.PATCH`` and return the tuple."""

    if type(version) is not str:
        raise SkillContractError("version must be a string")
    match = _VERSION_RE.match(version)
    if match is None:
        raise SkillContractError(f"version must be MAJOR.MINOR.PATCH: {version!r}")
    return tuple(int(part) for part in match.groups())  # type: ignore[return-value]


def types_compatible(produced: str, required: str) -> bool:
    """Whether an output port type can feed an input port type.

    The type language is intentionally small: exact names, ``any`` and the
    numeric widening ``integer -> number``. Unknown names are never treated as
    compatible, so a typo fails closed instead of silently binding.
    """

    if produced == required:
        return True
    if required == "any" or produced == "any":
        return True
    if required == "number" and produced == "integer":
        return True
    return False


def normalize_outcome(value: Any) -> str:
    """Return a valid outcome string or ``EXECUTION_FAILED``.

    An adapter that forgets to report an outcome, or reports one outside the
    closed vocabulary, is an execution failure. It is never a success.
    """

    if isinstance(value, str) and value in FailureState.ALL:
        return value
    return FailureState.EXECUTION_FAILED


def _json_type(value: Any) -> str:
    if value is None:
        return "null"
    if type(value) is bool:
        return "boolean"
    if type(value) is int:
        return "integer"
    if type(value) is float:
        return "number"
    if isinstance(value, str):
        return "string"
    if isinstance(value, Mapping):
        return "object"
    if isinstance(value, (list, tuple)):
        return "array"
    return "object"


def literal_type_ok(value: Any, port_type: str) -> bool:
    """Whether a bound literal satisfies a declared port type."""

    if port_type == "any":
        return True
    actual = _json_type(value)
    if port_type == "number":
        return actual in ("number", "integer")
    return actual == port_type


def summarize(value: Any, *, max_depth: int = 4, max_items: int = 20, max_string: int = 240) -> Any:
    """Bound an arbitrary production object for episode/audit records."""

    if max_depth <= 0:
        return f"<{type(value).__name__}>"
    if value is None or type(value) in (bool, int, float):
        return value
    if isinstance(value, str):
        return value if len(value) <= max_string else value[:max_string] + "..."
    if isinstance(value, Mapping):
        items = list(value.items())[:max_items]
        return {
            str(key): summarize(item, max_depth=max_depth - 1, max_items=max_items, max_string=max_string)
            for key, item in items
        }
    if isinstance(value, (list, tuple)):
        return [
            summarize(item, max_depth=max_depth - 1, max_items=max_items, max_string=max_string)
            for item in list(value)[:max_items]
        ]
    for method_name in ("to_metadata", "to_summary", "to_dict"):
        method = getattr(value, method_name, None)
        if callable(method):
            try:
                return summarize(
                    method(),
                    max_depth=max_depth - 1,
                    max_items=max_items,
                    max_string=max_string,
                )
            except Exception:  # pragma: no cover - defensive only
                break
    return f"<{type(value).__name__}>"


@dataclass(frozen=True)
class PortSpec:
    """One typed input or output port."""

    name: str
    type: str
    required: bool = True
    description: str = ""

    def __post_init__(self) -> None:
        if type(self.name) is not str or not self.name.strip():
            raise SkillContractError("port name must be a non-blank string")
        if type(self.type) is not str or not self.type.strip():
            raise SkillContractError(f"port {self.name!r} type must be non-blank")
        if type(self.required) is not bool:
            raise SkillContractError("port required must be a bool")

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "type": self.type,
            "required": self.required,
            "description": self.description,
        }


@dataclass(frozen=True)
class Requirement:
    """A named pre/postcondition checked by code, not prose."""

    code: str
    description: str = ""

    def __post_init__(self) -> None:
        if type(self.code) is not str or not self.code.strip():
            raise SkillContractError("requirement code must be non-blank")

    def to_dict(self) -> dict:
        return {"code": self.code, "description": self.description}


@dataclass(frozen=True)
class SkillContract:
    """The reusable interface of one capability."""

    skill_id: str
    name: str
    version: str
    description: str
    input_schema: tuple[PortSpec, ...]
    output_schema: tuple[PortSpec, ...]
    preconditions: tuple[Requirement, ...] = ()
    postconditions: tuple[Requirement, ...] = ()
    failure_states: frozenset[str] = field(
        default_factory=lambda: frozenset(
            {
                FailureState.OK,
                FailureState.UNKNOWN,
                FailureState.INVALID_INPUT,
                FailureState.EXECUTION_FAILED,
            }
        )
    )
    required_capabilities: tuple[str, ...] = ()
    execution_mode: str = SkillMode.COMPUTE
    implementation_reference: str = ""
    implementation: Optional[Callable[[Mapping[str, Any]], Mapping[str, Any]]] = field(
        default=None, compare=False, repr=False
    )
    status: str = SkillStatus.IMPLEMENTED
    existing_stage: Optional[str] = None
    terminal_role: str = TerminalRole.NONE
    kernel_capability: Optional[str] = None
    metadata: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if type(self.skill_id) is not str or _SKILL_ID_RE.match(self.skill_id) is None:
            raise SkillContractError(f"invalid skill_id {self.skill_id!r}")
        if type(self.name) is not str or not self.name.strip():
            raise SkillContractError("name must be non-blank")
        if type(self.description) is not str or not self.description.strip():
            raise SkillContractError("description must be non-blank")
        validate_version(self.version)
        if self.execution_mode not in SkillMode.ALL:
            raise SkillContractError(f"unknown execution_mode {self.execution_mode!r}")
        if self.status not in SkillStatus.ALL:
            raise SkillContractError(f"unknown status {self.status!r}")
        if self.terminal_role not in TerminalRole.ALL:
            raise SkillContractError(f"unknown terminal_role {self.terminal_role!r}")
        if not self.input_schema and self.execution_mode != SkillMode.OBSERVE:
            raise SkillContractError("a skill must declare at least one input port")
        if not self.output_schema:
            raise SkillContractError("a skill must declare at least one output port")
        for label, ports in (("input", self.input_schema), ("output", self.output_schema)):
            names = [port.name for port in ports]
            if len(set(names)) != len(names):
                raise SkillContractError(f"duplicate {label} port name")
        if not self.failure_states:
            raise SkillContractError("failure_states must not be empty")
        bad_states = set(self.failure_states) - FailureState.ALL
        if bad_states:
            raise SkillContractError(
                f"unknown failure states: {sorted(bad_states)}"
            )
        for required in (FailureState.OK, FailureState.INVALID_INPUT, FailureState.EXECUTION_FAILED):
            if required not in self.failure_states:
                raise SkillContractError(
                    f"failure_states must contain {required!r}"
                )
        if any(type(item) is not str or not item.strip() for item in self.required_capabilities):
            raise SkillContractError("required_capabilities must be non-blank strings")

        if self.execution_mode == SkillMode.MOTION:
            if type(self.kernel_capability) is not str or not self.kernel_capability.strip():
                raise SkillContractError(
                    "a motion skill must declare the Agent-Kernel capability it "
                    "will be dispatched through"
                )
            if self.status == SkillStatus.IMPLEMENTED:
                raise SkillContractError(
                    "a motion skill must be delegated to Agent-Kernel, never "
                    "executed as an in-process implementation"
                )
            if self.status == SkillStatus.DECLARED:
                raise SkillContractError(
                    "a motion skill must be DELEGATED or UNAVAILABLE; a declared "
                    "motion skill has no dispatch contract"
                )
            if self.implementation is not None:
                # The only callables a motion skill may carry are the Kernel
                # motion delegate (production) or the explicit simulation
                # motion delegate (simulation-development only). A plain
                # function (for example a direct CARLA control callable) is
                # rejected.
                requires_kernel = (
                    getattr(
                        self.implementation, "requires_kernel_session", False
                    )
                    is True
                )
                simulation_delegate = (
                    getattr(self.implementation, "simulation_motion", False)
                    is True
                )
                if not (requires_kernel or simulation_delegate):
                    raise SkillContractError(
                        "a motion skill may only carry a Kernel motion delegate "
                        "(requires_kernel_session=True) or an explicit "
                        "simulation motion delegate, never a plain callable"
                    )
                if not requires_kernel and self.kernel_capability != (
                    getattr(self.implementation, "kernel_capability", None)
                ):
                    raise SkillContractError(
                        "the simulation motion delegate dispatches "
                        f"{getattr(self.implementation, 'kernel_capability', None)!r}, "
                        f"not {self.kernel_capability!r}"
                    )
                delegate_capability = getattr(self.implementation, "kernel_capability", None)
                if requires_kernel and delegate_capability != self.kernel_capability:
                    raise SkillContractError(
                        "the motion delegate dispatches "
                        f"{delegate_capability!r}, not {self.kernel_capability!r}"
                    )
        else:
            if self.kernel_capability is not None:
                raise SkillContractError(
                    "only motion skills may declare a kernel_capability"
                )
            if self.execution_mode == SkillMode.OBSERVE and self.terminal_role != TerminalRole.NONE:
                raise SkillContractError("an observation skill cannot be terminal")
            if self.status == SkillStatus.IMPLEMENTED and self.implementation is None:
                raise SkillContractError(
                    "an implemented skill must carry a callable implementation"
                )
            if self.status == SkillStatus.DECLARED and self.implementation is not None:
                raise SkillContractError(
                    "a declared skill must not carry a callable implementation"
                )

        if self.terminal_role == TerminalRole.COMPLETION_GATE:
            if self.execution_mode != SkillMode.VERIFY:
                raise SkillContractError("a completion gate must be a verify skill")
            if not any(item.code == "parking_completed" for item in self.postconditions):
                raise SkillContractError(
                    "a completion gate must declare the 'parking_completed' "
                    "postcondition"
                )
            if "completion_authority" not in self.required_capabilities:
                raise SkillContractError(
                    "a completion gate must require the completion_authority "
                    "capability"
                )
        elif self.terminal_role == TerminalRole.VERIFICATION:
            if self.execution_mode != SkillMode.VERIFY:
                raise SkillContractError("a verification terminal must be a verify skill")

        if self.status == SkillStatus.IMPLEMENTED and not self.implementation_reference.strip():
            raise SkillContractError(
                "an implemented skill must declare implementation_reference"
            )
        if self.implementation_reference and ":" not in self.implementation_reference:
            raise SkillContractError(
                "implementation_reference must be 'module:callable'"
            )

    # -- queries -------------------------------------------------------

    def input_port(self, name: str) -> Optional[PortSpec]:
        for port in self.input_schema:
            if port.name == name:
                return port
        return None

    def output_port(self, name: str) -> Optional[PortSpec]:
        for port in self.output_schema:
            if port.name == name:
                return port
        return None

    @property
    def required_inputs(self) -> tuple[PortSpec, ...]:
        return tuple(port for port in self.input_schema if port.required)

    @property
    def requires_kernel_authorization(self) -> bool:
        return self.execution_mode == SkillMode.MOTION

    def resolve_implementation(self) -> Callable[[Mapping[str, Any]], Mapping[str, Any]]:
        """Import and return the callable named by ``implementation_reference``."""

        if ":" not in self.implementation_reference:
            raise SkillContractError("implementation_reference is not resolvable")
        module_name, attribute = self.implementation_reference.split(":", 1)
        module = importlib.import_module(module_name)
        target = getattr(module, attribute, None)
        if not callable(target):
            raise SkillContractError(
                f"implementation_reference {self.implementation_reference!r} "
                "does not resolve to a callable"
            )
        return target

    def to_manifest(self) -> dict:
        return {
            "skill_id": self.skill_id,
            "name": self.name,
            "version": self.version,
            "description": self.description,
            "execution_mode": self.execution_mode,
            "status": self.status,
            "input_schema": [port.to_dict() for port in self.input_schema],
            "output_schema": [port.to_dict() for port in self.output_schema],
            "preconditions": [item.to_dict() for item in self.preconditions],
            "postconditions": [item.to_dict() for item in self.postconditions],
            "failure_states": sorted(self.failure_states),
            "required_capabilities": list(self.required_capabilities),
            "existing_stage": self.existing_stage,
            "terminal_role": self.terminal_role,
            "kernel_capability": self.kernel_capability,
            "implementation_reference": self.implementation_reference,
            "metadata": summarize(self.metadata, max_depth=2),
        }
