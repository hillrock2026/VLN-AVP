"""CAP-16.03.03 Host -> Bridge -> Permit -> production runtime (loopback).

This test uses the REAL compiled ``kernel_host`` and the REAL production
``CarlaExecutionBridge`` over loopback TCP. The bridge handler is a fake
execution backend (no CARLA), but it calls the production
``production_experiment_from_permit`` and confirms the runtime is executable.

It proves:

* the C++ Host and the Python bridge use the same HMAC framing;
* the Host forwards the exact signed raw payload, session id and context
  revision;
* the bridge verifies before the handler;
* the verified permit builds the production experiment runtime.

Set ``VLN_KERNEL_HOST_EXE`` to the compiled host. Without it the test skips.
"""

from __future__ import annotations

import hashlib
import hmac
import json
import os
from pathlib import Path

import pytest

from vln.carla import steering_experiment as experiment
from vln.carla import steering_experiment_runtime as runtime
from vln.carla.authorization import (
    ExperimentAuthorizationExpectation,
    encode_authorization_bytes,
)
from vln.carla.kernel_bridge import CarlaExecutionBridge
from vln.client import HostClient, build_experimental_request
from vln.intent import AgentIntent, Target

pytestmark = pytest.mark.integration

_EXE_ENV = "VLN_KERNEL_HOST_EXE"
_TEST_KEY = "cap16-03-03-host-bridge-test-key-0123456789"
_TEST_KEY_ID = "cap16-03-03-host-bridge-kid"
_SESSION_ID = "sess-host-1"
_REQUEST_ID = "host-bridge-v2-1"
_EXPERIMENT_ID = "test-exp"
_TARGET = {"x": -4.0, "y": -20.0, "heading": 0.0}
_CONFIG = {"map_name": "Carla/Maps/Test", "note": "offline-host-bridge"}


def _host_exe() -> str:
    exe = os.environ.get(_EXE_ENV)
    if not exe:
        pytest.skip(f"{_EXE_ENV} is not set; build kernel_host first")
    path = Path(exe)
    if not path.is_file():
        pytest.skip(f"{_EXE_ENV} points to a missing file: {exe}")
    return str(path)


def _spec() -> experiment.SteeringExperimentSpec:
    steps = (
        experiment.ExperimentStep("s0", 0.4, 0.15, 0.5, 0.1),
        experiment.ExperimentStep("s1", -0.4, 0.15, 0.5, 0.1),
    )
    spec = experiment.SteeringExperimentSpec(
        spec_id=_EXPERIMENT_ID,
        description="offline host-bridge schedule",
        steps=steps,
        dt_s=0.05,
        stop_conditions={
            "collision": True,
            "boundary_clearance": True,
            "obstacle_clearance": True,
            "safety_stop": True,
            "operator_abort": True,
            "time_limit": True,
            "distance_limit": True,
        },
        provenance={"source": "test"},
    )
    spec.validate()
    return spec


def _result() -> dict:
    return {
        "status": "completed",
        "stop_reason": "success",
        "pre_state": {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0, "speed": 0.0},
        "post_state": {"x": 1.5, "y": 0.0, "z": 0.0, "yaw": 0.0, "speed": 0.0},
        "stopped": True,
        "segment_success": True,
        "steps": 4,
        "records": [],
    }


def test_host_signed_v2_reaches_production_permit_and_runtime() -> None:
    spec = _spec()
    intent = AgentIntent(intent_id="intent-host-1", target=Target(**_TARGET))
    envelope, binding = runtime.build_experiment_envelope(
        spec,
        experiment_id=_EXPERIMENT_ID,
        vehicle_configuration=_CONFIG,
        vehicle_configuration_hash=runtime.configuration_digest(_CONFIG),
        session_id=_SESSION_ID,
        intent_id=intent.intent_id,
        request_id=_REQUEST_ID,
        target=intent.target.to_object(),
        authority=runtime.REQUIRED_AUTHORITY,
    )
    request = build_experimental_request(
        intent,
        request_id=_REQUEST_ID,
        experimental_authorization=envelope,
        session_id=_SESSION_ID,
        expected_context_revision=0,
    )
    payload = request.payload

    captured = []

    def handler(permit):
        experiment_runtime = runtime.production_experiment_from_permit(permit)
        assert experiment_runtime is not None
        assert experiment_runtime.executable is True
        captured.append((permit, experiment_runtime))
        return _result()

    bridge = CarlaExecutionBridge(
        handler,
        token="host-bridge-token",
        authorization_key=_TEST_KEY.encode("utf-8"),
        authorization_key_id=_TEST_KEY_ID,
    )
    bridge.start()
    try:
        bridge.register_permit(
            request_id=_REQUEST_ID,
            intent_id=intent.intent_id,
            target=intent.target.to_object(),
            payload=payload,
            session_id=_SESSION_ID,
            context_revision=0,
            expected_authorization=ExperimentAuthorizationExpectation(
                experiment_id=envelope["experiment_id"],
                schedule_schema_version=envelope["schedule_schema_version"],
                schedule_digest=envelope["schedule_digest"],
                binding_digest=envelope["binding_digest"],
                session_id=_SESSION_ID,
                context_revision=0,
            ),
            context={
                "kind": "segment",
                "experiment": runtime.build_experiment_context(
                    spec,
                    vehicle_configuration=_CONFIG,
                    binding=binding,
                    authority=runtime.REQUIRED_AUTHORITY,
                ),
            },
        )

        env = os.environ.copy()
        env.update(
            {
                "VLN_CARLA_EXEC_BRIDGE": bridge.endpoint,
                "VLN_CARLA_EXEC_TOKEN": bridge.token,
                "VLN_CARLA_EXEC_TIMEOUT_MS": "10000",
                "VLN_KERNEL_AUTHORIZATION_KEY": _TEST_KEY,
                "VLN_KERNEL_AUTHORIZATION_KEY_ID": _TEST_KEY_ID,
            }
        )
        client = HostClient([_host_exe()], env=env)
        client.start()
        try:
            response = client.send(request)
        finally:
            client.close()
    finally:
        bridge.close()

    assert response.ok is True
    assert response.execution_status == "completed"
    output = json.loads(response.output)
    assert output["status"] == "carla_completed"
    assert output["execution_mode"] == "carla"
    assert output["intent_id"] == intent.intent_id

    # The Host returns the Kernel proof; it must match the bridge framing.
    framed = encode_authorization_bytes(
        _REQUEST_ID, "parking.move", payload
    )
    assert response.authorization is not None
    assert response.authorization["algorithm"] == "HMAC-SHA256"
    assert response.authorization["key_id"] == _TEST_KEY_ID
    assert response.authorization["digest"] == hashlib.sha256(framed).hexdigest()
    assert response.authorization["signature"] == hmac.new(
        _TEST_KEY.encode("utf-8"), framed, hashlib.sha256
    ).hexdigest()

    assert len(captured) == 1
    permit, experiment_runtime = captured[0]
    assert permit.authorization is not None
    assert permit.authorization.raw_payload == payload
    assert experiment_runtime.experiment_id == _EXPERIMENT_ID
    assert experiment_runtime.binding.session_id == _SESSION_ID
