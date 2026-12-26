"""Minimal experiment-spec wiring shared by the Entry/Alignment drivers.

This module only connects existing pieces; it does not define a new protocol:

* :mod:`vln.carla.steering_experiment` validates the on-disk experiment spec;
* :mod:`vln.carla.steering_telemetry` captures the vehicle configuration and
  its canonical hash from the current session/ego;
* :func:`vln.carla.steering_experiment_runtime.build_experiment_envelope` and
  :func:`vln.carla.steering_experiment_runtime.build_experiment_context` build
  the signed envelope and the trusted driver context;
* :func:`vln.client.build_experimental_request` builds the AgentIntent v2 IPC
  request that the real Kernel host signs.

The driver never signs, verifies or fabricates authorization. It registers a
trusted expectation and the experiment context with the production bridge,
then sends the unsigned v2 request to the real host. The host signs it and
forwards the exact payload/proof to the bridge, which verifies before the
production handler runs.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Any, Mapping, Optional

from vln.carla import steering_telemetry
from vln.carla import steering_experiment_runtime as runtime
from vln.carla.authorization import ExperimentAuthorizationExpectation
from vln.carla.steering_experiment import SteeringExperimentSpec, load_spec
from vln.client import build_experimental_request
from vln.intent import AgentIntent

__all__ = [
    "ExperimentDriverError",
    "DriverExperiment",
    "DriverExperimentRequest",
    "load_driver_experiment",
    "capture_driver_configuration",
    "build_driver_request",
    "register_driver_permit",
]


class ExperimentDriverError(ValueError):
    """The driver cannot build a valid, bound experiment request."""


@dataclass(frozen=True)
class DriverExperiment:
    spec: SteeringExperimentSpec
    experiment_id: str
    vehicle_configuration: Optional[Mapping[str, Any]] = None
    vehicle_configuration_hash: str = ""

    def __post_init__(self) -> None:
        if not isinstance(self.spec, SteeringExperimentSpec):
            raise ExperimentDriverError("spec must be a SteeringExperimentSpec")
        if type(self.experiment_id) is not str or not self.experiment_id.strip():
            raise ExperimentDriverError("experiment_id must be non-blank")

    @property
    def configured(self) -> bool:
        return (
            isinstance(self.vehicle_configuration, Mapping)
            and bool(self.vehicle_configuration)
            and type(self.vehicle_configuration_hash) is str
            and bool(self.vehicle_configuration_hash)
        )


@dataclass(frozen=True)
class DriverExperimentRequest:
    experiment: DriverExperiment
    binding: runtime.ExperimentBinding
    intent: AgentIntent
    request: Any
    expectation: ExperimentAuthorizationExpectation
    context: dict


def load_driver_experiment(
    spec_path: Any, *, experiment_id: Optional[str] = None
) -> DriverExperiment:
    """Load and validate one experiment spec before any vehicle command."""

    if spec_path is None or str(spec_path).strip() == "":
        raise ExperimentDriverError("experiment spec path must be non-blank")
    spec = load_spec(spec_path)
    resolved_id = experiment_id or spec.spec_id
    if type(resolved_id) is not str or not resolved_id.strip():
        raise ExperimentDriverError(
            "experiment_id must be supplied when the spec has no spec_id"
        )
    return DriverExperiment(spec=spec, experiment_id=resolved_id)


def capture_driver_configuration(
    experiment: DriverExperiment,
    *,
    session: Any,
    ego: Any,
    carla_module: Any = None,
    fixed_dt: Optional[float] = None,
    controller_parameters: Optional[Mapping[str, Any]] = None,
    run_id: Optional[str] = None,
) -> DriverExperiment:
    """Bind the experiment to the real vehicle configuration of this run."""

    payload = steering_telemetry.capture_vehicle_configuration(
        session=session,
        ego=ego,
        carla_module=carla_module,
        fixed_dt=fixed_dt,
        controller_parameters=controller_parameters,
        run_id=run_id,
    )
    configuration = payload.get("configuration")
    configuration_hash = payload.get("configuration_hash")
    if not isinstance(configuration, Mapping) or not configuration:
        raise ExperimentDriverError(
            "vehicle configuration is unavailable; fail closed"
        )
    if type(configuration_hash) is not str or not configuration_hash:
        raise ExperimentDriverError(
            "vehicle configuration hash is unavailable; fail closed"
        )
    return replace(
        experiment,
        vehicle_configuration=dict(configuration),
        vehicle_configuration_hash=configuration_hash,
    )


def build_driver_request(
    experiment: DriverExperiment,
    *,
    intent: AgentIntent,
    request_id: str,
    session_id: str,
    context_revision: int,
) -> DriverExperimentRequest:
    """Build the envelope/context/v2 request with the three existing builders."""

    if not experiment.configured:
        raise ExperimentDriverError(
            "vehicle configuration is not bound; capture it before building"
        )
    if not isinstance(intent, AgentIntent):
        raise ExperimentDriverError("intent must be an AgentIntent")
    if type(request_id) is not str or not request_id.strip():
        raise ExperimentDriverError("request_id must be non-blank")
    if type(session_id) is not str or not session_id.strip():
        raise ExperimentDriverError(
            "experiment mode requires the current parking session id"
        )
    if type(context_revision) is not int or context_revision < 0:
        raise ExperimentDriverError(
            "experiment mode requires the current non-negative context revision"
        )

    target = intent.target.to_object()
    envelope, binding = runtime.build_experiment_envelope(
        experiment.spec,
        experiment_id=experiment.experiment_id,
        vehicle_configuration=experiment.vehicle_configuration,
        vehicle_configuration_hash=experiment.vehicle_configuration_hash,
        session_id=session_id,
        intent_id=intent.intent_id,
        request_id=request_id,
        target=target,
        authority=runtime.REQUIRED_AUTHORITY,
    )
    request = build_experimental_request(
        intent,
        request_id=request_id,
        experimental_authorization=envelope,
        session_id=session_id,
        expected_context_revision=context_revision,
    )
    expectation = ExperimentAuthorizationExpectation(
        experiment_id=envelope["experiment_id"],
        schedule_schema_version=envelope["schedule_schema_version"],
        schedule_digest=envelope["schedule_digest"],
        binding_digest=envelope["binding_digest"],
        session_id=session_id,
        context_revision=context_revision,
    )
    context = runtime.build_experiment_context(
        experiment.spec,
        vehicle_configuration=experiment.vehicle_configuration,
        binding=binding,
        authority=runtime.REQUIRED_AUTHORITY,
    )
    return DriverExperimentRequest(
        experiment=experiment,
        binding=binding,
        intent=intent,
        request=request,
        expectation=expectation,
        context=context,
    )


def register_driver_permit(
    bridge: Any,
    materials: DriverExperimentRequest,
    *,
    base_context: Mapping[str, Any],
) -> dict:
    """Register the single-use permit and experiment context on the bridge."""

    if not isinstance(base_context, Mapping):
        raise ExperimentDriverError("base_context must be a mapping")
    context = dict(base_context)
    context["experiment"] = dict(materials.context)
    request = materials.request
    bridge.register_permit(
        request_id=request.request_id,
        intent_id=materials.intent.intent_id,
        target=materials.intent.target.to_object(),
        payload=request.payload,
        session_id=request.session_id,
        context_revision=request.expected_context_revision,
        expected_authorization=materials.expectation,
        context=context,
    )
    return context