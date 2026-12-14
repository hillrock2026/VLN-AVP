"""Production guardrails for the bounded steering experiment.

This module connects the existing pieces; it does not create a session, a
permit, an authorization system or a controller:

* :func:`select_experiment_host` makes the signer-capable Host an explicit,
  fail-closed choice. It refuses a missing host, missing authorization
  configuration and a binary without the signer markers, so experiment mode
  can never silently fall back to an older unsigned Host.
* :func:`effective_speed_cap` implements the single production rule
  ``min(production_cap, experiment_cap)`` for the actual command boundary.
* :func:`validate_experiment_schedule` rejects a schedule that cannot fit the
  actual Entry segment time/distance budget. It never relaxes the production
  limit.

No CARLA connection, process start, session, permit or vehicle command is
performed here.
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Optional

from vln.carla.authorization import (
    AuthorizationConfigError,
    load_authorization_config_from_env,
)
from vln.carla.steering_experiment import (
    ExperimentError,
    SteeringExperimentSpec,
)

__all__ = [
    "EXPERIMENT_STEP_COUNT",
    "EXPERIMENT_MAX_SEGMENTS",
    "SIGNER_MARKERS",
    "ExperimentIntegrationError",
    "SignerHostSelection",
    "select_experiment_host",
    "validate_experiment_lifecycle",
    "validate_experiment_budget",
    "effective_speed_cap",
    "validate_experiment_schedule",
    "validate_schedule_for_segment",
]

#: This CAP authorizes one minimal three-step schedule. The Entry runtime
#: itself stays generic; the live Session Owner pins the experiment shape.
EXPERIMENT_STEP_COUNT = 3

#: One segment per experiment permit. The route may still be planned in full;
#: this is an execution limit only and must never truncate planning.
EXPERIMENT_MAX_SEGMENTS = 1

#: Both markers are compiled into the signer-aware Host. A Host that predates
#: the signer carries neither, so the probe cannot mistake an old binary for a
#: signer-capable one.
SIGNER_MARKERS: tuple[bytes, ...] = (
    b"Kernel authorization signer configured",
    b"no Kernel authorization signer is configured",
)


class ExperimentIntegrationError(ValueError):
    """Experiment mode cannot be selected safely; fail closed."""


@dataclass(frozen=True)
class SignerHostSelection:
    """Non-secret evidence for the explicitly selected experiment Host."""

    experiment_id: str
    step_count: int
    selected_host: str
    signer_capability_verified: bool
    authorization_key_id: str
    authorization_configured: bool

    def to_metadata(self) -> dict:
        return {
            "mode": "steering_experiment",
            "experiment_id": self.experiment_id,
            "step_count": self.step_count,
            "selected_host": self.selected_host,
            "signer_capability_verified": self.signer_capability_verified,
            "authorization_key_id": self.authorization_key_id,
            "authorization_configured": self.authorization_configured,
            "legacy_host_fallback": False,
        }


def _non_blank(value: Any, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise ExperimentIntegrationError(f"{name} must be a non-blank string")
    return value


def _finite_positive(value: Any, name: str) -> float:
    if isinstance(value, bool):
        raise ExperimentIntegrationError(f"{name} must be a finite number")
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ExperimentIntegrationError(
            f"{name} must be a finite number"
        ) from None
    if not math.isfinite(number) or number <= 0.0:
        raise ExperimentIntegrationError(f"{name} must be positive and finite")
    return number


def _probe_signer_binary(path: Path) -> bool:
    try:
        payload = path.read_bytes()
    except OSError as error:
        raise ExperimentIntegrationError(
            f"EXPERIMENT_HOST_UNREADABLE: {path}: {error}"
        ) from error
    return all(marker in payload for marker in SIGNER_MARKERS)


def select_experiment_host(
    experiment_spec: SteeringExperimentSpec,
    *,
    explicit_host: Any,
    env: Optional[Mapping[str, str]] = None,
) -> SignerHostSelection:
    """Select the signer-capable Host explicitly and fail closed otherwise.

    ``explicit_host`` must come from a dedicated experiment CLI argument. There
    is no default path: a missing value is an error, and an executable without
    the signer markers is rejected instead of silently using the ordinary Host.
    """

    if not isinstance(experiment_spec, SteeringExperimentSpec):
        raise ExperimentIntegrationError(
            "experiment_spec must be a SteeringExperimentSpec"
        )
    experiment_spec.validate()
    host_text = _non_blank(explicit_host, "experiment host path")
    host = Path(host_text).expanduser().resolve()
    if not host.is_file():
        raise ExperimentIntegrationError(
            f"EXPERIMENT_HOST_MISSING: {host}"
        )
    if not os.access(host, os.X_OK):
        raise ExperimentIntegrationError(
            f"EXPERIMENT_HOST_NOT_EXECUTABLE: {host}"
        )
    try:
        key, key_id = load_authorization_config_from_env(env)
    except AuthorizationConfigError as error:
        raise ExperimentIntegrationError(
            f"EXPERIMENT_AUTHORIZATION_CONFIG_INVALID: {error}"
        ) from error
    if key is None or key_id is None:
        raise ExperimentIntegrationError(
            "EXPERIMENT_AUTHORIZATION_CONFIG_REQUIRED: "
            "VLN_KERNEL_AUTHORIZATION_KEY and "
            "VLN_KERNEL_AUTHORIZATION_KEY_ID must both be set"
        )
    if not _probe_signer_binary(host):
        raise ExperimentIntegrationError(
            f"EXPERIMENT_HOST_NOT_SIGNER_CAPABLE: {host} does not carry the "
            "Kernel authorization signer markers; refusing the legacy Host"
        )
    return SignerHostSelection(
        experiment_id=experiment_spec.spec_id,
        step_count=len(experiment_spec.steps),
        selected_host=str(host),
        signer_capability_verified=True,
        authorization_key_id=key_id,
        authorization_configured=True,
    )


def validate_experiment_lifecycle(
    experiment_spec: SteeringExperimentSpec,
    *,
    require_step_count: Optional[int] = EXPERIMENT_STEP_COUNT,
) -> dict:
    """Pin the one-segment, one-runtime, one-permit experiment shape.

    This is a declaration check only. The actual time/distance fit is checked
    against the selected production segment by
    :func:`validate_experiment_schedule`.
    """

    if not isinstance(experiment_spec, SteeringExperimentSpec):
        raise ExperimentIntegrationError(
            "experiment_spec must be a SteeringExperimentSpec"
        )
    experiment_spec.validate()
    step_count = len(experiment_spec.steps)
    if require_step_count is not None and step_count != int(require_step_count):
        raise ExperimentIntegrationError(
            f"EXPERIMENT_STEP_COUNT_MISMATCH: expected "
            f"{require_step_count}, got {step_count}"
        )
    return {
        "schema": "vln.carla.steering_experiment_lifecycle.v1",
        "step_count": step_count,
        "required_step_count": require_step_count,
        "one_entry_segment": True,
        "experiment_max_segments": EXPERIMENT_MAX_SEGMENTS,
        "route_planning_truncated": False,
        "one_runtime_instance": True,
        "one_experiment_permit": True,
        "runtime_reset_between_steps": False,
        "cross_permit_persistence": False,
    }


def validate_experiment_budget(budget: Any) -> dict:
    """Require an explicit, separated experiment execution budget.

    Experiment mode must declare ``experiment_max_segments``; silently falling
    back to the legacy production ``max_segments`` would let an experiment
    execute several Entry segments. The route budget is reported separately
    and is never truncated to the execution limit.
    """

    experiment = getattr(budget, "experiment_max_segments", None)
    if type(experiment) is not int or experiment != EXPERIMENT_MAX_SEGMENTS:
        raise ExperimentIntegrationError(
            "EXPERIMENT_MAX_SEGMENTS_REQUIRED: expected "
            f"{EXPERIMENT_MAX_SEGMENTS}, got {experiment!r}"
        )
    route = getattr(budget, "effective_route_max_segments", None)
    if type(route) is not int or route < experiment:
        raise ExperimentIntegrationError(
            "EXPERIMENT_ROUTE_BUDGET_INVALID: route budget "
            f"{route!r} cannot be smaller than the execution budget {experiment}"
        )
    return {
        "schema": "vln.carla.steering_experiment_segment_limits.v1",
        "route_max_segments": route,
        "experiment_max_segments": experiment,
        "execution_max_segments": getattr(
            budget, "effective_execution_max_segments", experiment
        ),
        "route_planning_truncated": False,
    }


def effective_speed_cap(
    production_speed_cap_mps: Any, experiment_speed_cap_mps: Any
) -> float:
    """Return ``min(production cap, experiment cap)`` or fail closed.

    The experiment can only lower the existing production Entry cap. Both
    values must be present, finite and positive; a missing or invalid
    experiment cap is an error, not an implicit zero or fallback.
    """

    production = _finite_positive(
        production_speed_cap_mps, "production_speed_cap_mps"
    )
    experiment = _finite_positive(
        experiment_speed_cap_mps, "experiment_speed_cap_mps"
    )
    return min(production, experiment)


def validate_experiment_schedule(
    experiment_spec: SteeringExperimentSpec,
    *,
    segment_length_m: Any,
    max_segment_sim_seconds: Any,
    max_segment_distance_m: Optional[Any] = None,
    production_speed_cap_mps: Any,
    require_step_count: Optional[int] = None,
) -> dict:
    """Reject a schedule that exceeds the actual production segment budget.

    Production Entry limits are never relaxed. ``segment_length_m`` is the
    selected segment's measured length; an optional ``max_segment_distance_m``
    tightens it to the production budget when the caller passes one.
    """

    try:
        experiment_spec.validate()
    except ExperimentError as error:
        raise ExperimentIntegrationError(f"INVALID_EXPERIMENT_SPEC: {error}") from error
    step_count = len(experiment_spec.steps)
    if require_step_count is not None and step_count != int(require_step_count):
        raise ExperimentIntegrationError(
            f"EXPERIMENT_STEP_COUNT_MISMATCH: expected "
            f"{require_step_count}, got {step_count}"
        )
    segment_length = _finite_positive(segment_length_m, "segment_length_m")
    time_budget = _finite_positive(
        max_segment_sim_seconds, "max_segment_sim_seconds"
    )
    distance_budget = segment_length
    if max_segment_distance_m is not None:
        distance_budget = min(
            segment_length,
            _finite_positive(
                max_segment_distance_m, "max_segment_distance_m"
            ),
        )
    production_cap = _finite_positive(
        production_speed_cap_mps, "production_speed_cap_mps"
    )

    total_sim = sum(float(step.max_sim_seconds) for step in experiment_spec.steps)
    total_distance = sum(float(step.max_distance_m) for step in experiment_spec.steps)
    if total_sim > time_budget + 1e-9:
        raise ExperimentIntegrationError(
            f"SEGMENT_TIME_BUDGET_EXCEEDED: schedule needs {total_sim:.6f} s "
            f"but the segment budget is {time_budget:.6f} s"
        )
    if total_distance > distance_budget + 1e-9:
        raise ExperimentIntegrationError(
            f"SEGMENT_DISTANCE_BUDGET_EXCEEDED: schedule needs "
            f"{total_distance:.6f} m but the segment budget is "
            f"{distance_budget:.6f} m"
        )

    effective_caps = []
    for step in experiment_spec.steps:
        experiment_cap = _finite_positive(
            step.speed_cap_mps, f"{step.step_id}.speed_cap_mps"
        )
        effective_caps.append(
            {
                "step_id": step.step_id,
                "steer": round(float(step.steer), 6),
                "experiment_speed_cap_mps": round(experiment_cap, 6),
                "production_speed_cap_mps": round(production_cap, 6),
                "effective_speed_cap_mps": round(
                    effective_speed_cap(production_cap, experiment_cap), 6
                ),
            }
        )
    return {
        "schema": "vln.carla.steering_experiment_segment_budget.v1",
        "step_count": step_count,
        "require_step_count": require_step_count,
        "total_sim_seconds": round(total_sim, 6),
        "time_budget_s": round(time_budget, 6),
        "time_headroom_s": round(time_budget - total_sim, 6),
        "total_distance_m": round(total_distance, 6),
        "distance_budget_m": round(distance_budget, 6),
        "distance_headroom_m": round(distance_budget - total_distance, 6),
        "steps": effective_caps,
        "one_segment": True,
        "production_limits_relaxed": False,
    }


def validate_schedule_for_segment(
    experiment_spec: SteeringExperimentSpec,
    *,
    segment: Any,
    budget: Any,
    require_step_count: Optional[int] = None,
) -> dict:
    """Adapter for the production ``EntryRouteSegment`` / ``EntryBudget``."""

    return validate_experiment_schedule(
        experiment_spec,
        segment_length_m=getattr(segment, "length_m", None),
        max_segment_sim_seconds=getattr(
            budget, "max_segment_sim_seconds", None
        ),
        max_segment_distance_m=getattr(
            budget, "max_segment_distance_m", None
        ),
        production_speed_cap_mps=getattr(budget, "speed_cap_mps", None),
        require_step_count=require_step_count,
    )