"""CAP-16.03.03 offline bridge / permit / handler authorization tests.

No CARLA, Taichu, production Kernel session or vehicle motion is involved.
The bridge uses a loopback socket and a fake execution handler. Experiment
requests are signed with an explicit TEST key and verified by the production
``CarlaExecutionBridge`` path before the handler is called.
"""

from __future__ import annotations

import hashlib
import hmac
import importlib.util
import json
import socket
import sys
from pathlib import Path

import pytest

from vln.carla import authorization as auth
from vln.carla import steering_experiment_runtime as runtime
from vln.carla.kernel_bridge import (
    CarlaExecutionBridge,
    ExecutionPermit,
    KernelBridgeError,
)
from vln.carla.authorization import (
    ExperimentAuthorizationExpectation,
    VerifiedAuthorization,
)
from vln.client import build_experimental_request
from vln.intent import AgentIntent, Target

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"

TEST_KEY = b"cap16-03-03-test-key-0123456789abcdef"
TEST_KEY_ID = "cap16-03-03-test-kid"
SESSION_ID = "sess-1"
CONTEXT_REVISION = 0
REQUEST_ID = "req-1"
INTENT_ID = "intent-1"


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


CAP16 = _load_module(
    "cap16_03_03_fixtures",
    Path(__file__).with_name(
        "test_cap16_02_03_02a03b_steering_experiment_integration.py"
    ),
)


# ---------------------------------------------------------------------------
# Request / binding helpers
# ---------------------------------------------------------------------------


def _spec():
    return CAP16._two_step_spec()


def _config():
    return dict(CAP16._TEST_CONFIG)


def _intent() -> AgentIntent:
    return AgentIntent(
        intent_id=INTENT_ID,
        target=Target(**CAP16._TEST_TARGET),
    )


def _build_envelope(spec=None, *, experiment_id="test-exp", session_id=SESSION_ID,
                    request_id=REQUEST_ID, intent_id=INTENT_ID,
                    target=None, config=None):
    spec = spec or _spec()
    config = config or _config()
    target = target or CAP16._TEST_TARGET
    envelope, binding = runtime.build_experiment_envelope(
        spec,
        experiment_id=experiment_id,
        vehicle_configuration=config,
        vehicle_configuration_hash=runtime.configuration_digest(config),
        session_id=session_id,
        intent_id=intent_id,
        request_id=request_id,
        target=target,
        authority=runtime.REQUIRED_AUTHORITY,
    )
    return envelope, binding


def _payload(envelope=None, *, intent=None, spec=None, config=None,
             experiment_id="test-exp", session_id=SESSION_ID,
             request_id=REQUEST_ID, intent_id=INTENT_ID, target=None):
    envelope = envelope or _build_envelope(
        spec,
        experiment_id=experiment_id,
        session_id=session_id,
        request_id=request_id,
        intent_id=intent_id,
        target=target,
        config=config,
    )[0]
    request = build_experimental_request(
        intent or _intent(),
        request_id=request_id,
        experimental_authorization=envelope,
        session_id=session_id,
        expected_context_revision=CONTEXT_REVISION,
    )
    return request.payload


def _sign(request_id: str, payload: str, *, key=TEST_KEY, key_id=TEST_KEY_ID,
          algorithm="HMAC-SHA256", capability_id="parking.move"):
    framed = auth.encode_authorization_bytes(request_id, capability_id, payload)
    return {
        "algorithm": algorithm,
        "key_id": key_id,
        "digest": hashlib.sha256(framed).hexdigest(),
        "signature": hmac.new(key, framed, hashlib.sha256).hexdigest(),
    }


def _expectation(envelope=None, *, binding=None, session_id=SESSION_ID,
                 context_revision=CONTEXT_REVISION):
    envelope = envelope or _build_envelope()[0]
    return ExperimentAuthorizationExpectation(
        experiment_id=envelope["experiment_id"],
        schedule_schema_version=envelope["schedule_schema_version"],
        schedule_digest=envelope["schedule_digest"],
        binding_digest=envelope["binding_digest"],
        session_id=session_id,
        context_revision=context_revision,
    )


def _experiment_context(spec=None, binding=None, config=None):
    spec = spec or _spec()
    config = config or _config()
    binding = binding or _build_envelope(spec, config=config)[1]
    return runtime.build_experiment_context(
        spec,
        vehicle_configuration=config,
        binding=binding,
        authority=runtime.REQUIRED_AUTHORITY,
    )


def _bridge_request(payload: str, proof: dict, *, request_id=REQUEST_ID,
                    intent_id=INTENT_ID, session_id=SESSION_ID,
                    context_revision=CONTEXT_REVISION, token="t"):
    return {
        "protocol_version": "1",
        "request_id": request_id,
        "intent_id": intent_id,
        "capability_id": "parking.move",
        "token": token,
        "payload": json.loads(payload),
        "raw_payload": payload,
        "session_id": session_id,
        "expected_context_revision": context_revision,
        "authorization": proof,
    }


def _send(bridge: CarlaExecutionBridge, request: dict) -> dict:
    with socket.create_connection(tuple(bridge.endpoint.split(":"))) as sock:
        sock.sendall(json.dumps(request, ensure_ascii=False).encode("utf-8") + b"\n")
        received = b""
        while b"\n" not in received:
            chunk = sock.recv(65536)
            if not chunk:
                break
            received += chunk
    return json.loads(received.split(b"\n", 1)[0])


def _result(status: str = "completed", **overrides) -> dict:
    result = {
        "status": status,
        "stop_reason": "success",
        "pre_state": {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0, "speed": 0.0},
        "post_state": {"x": 1.5, "y": 0.0, "z": 0.0, "yaw": 0.0, "speed": 0.0},
        "stopped": True,
        "segment_success": status == "completed",
        "steps": 4,
        "records": [],
    }
    result.update(overrides)
    return result


def _register(bridge, payload, *, envelope=None, binding=None, session_id=SESSION_ID,
              context_revision=CONTEXT_REVISION, expectation=None,
              context=None, intent_id=INTENT_ID, target=None,
              request_id=REQUEST_ID):
    envelope = envelope or _build_envelope(
        session_id=session_id, request_id=request_id, intent_id=intent_id,
    )[0]
    expectation = expectation or _expectation(
        envelope, session_id=session_id, context_revision=context_revision,
    )
    context = context or {
        "kind": "segment",
        "experiment": _experiment_context(),
    }
    return bridge.register_permit(
        request_id=request_id,
        intent_id=intent_id,
        target=target or CAP16._TEST_TARGET,
        payload=payload,
        session_id=session_id,
        context_revision=context_revision,
        expected_authorization=expectation,
        context=context,
    )


def test_authorization_config_loader_is_fail_closed() -> None:
    assert auth.load_authorization_config_from_env({}) == (None, None)
    with pytest.raises(auth.AuthorizationConfigError):
        auth.load_authorization_config_from_env(
            {"VLN_KERNEL_AUTHORIZATION_KEY": "x" * 32}
        )
    with pytest.raises(auth.AuthorizationConfigError):
        auth.load_authorization_config_from_env(
            {
                "VLN_KERNEL_AUTHORIZATION_KEY": "short",
                "VLN_KERNEL_AUTHORIZATION_KEY_ID": TEST_KEY_ID,
            }
        )
    key, key_id = auth.load_authorization_config_from_env(
        {
            "VLN_KERNEL_AUTHORIZATION_KEY": "hex:" + ("ab" * 32),
            "VLN_KERNEL_AUTHORIZATION_KEY_ID": TEST_KEY_ID,
        }
    )
    assert key == bytes.fromhex("ab" * 32)
    assert key_id == TEST_KEY_ID


# ---------------------------------------------------------------------------
# Positive path
# ---------------------------------------------------------------------------


def test_valid_signed_v2_request_is_verified_before_handler() -> None:
    captured = []

    def handler(permit):
        captured.append(permit)
        return _result()

    envelope, binding = _build_envelope()
    payload = _payload(envelope)
    proof = _sign(REQUEST_ID, payload)
    request = _bridge_request(payload, proof)

    with CarlaExecutionBridge(
        handler,
        token="t",
        authorization_key=TEST_KEY,
        authorization_key_id=TEST_KEY_ID,
    ) as bridge:
        _register(bridge, payload, envelope=envelope, binding=binding)
        response = _send(bridge, request)
        transaction = bridge.get_transaction(REQUEST_ID)

    assert response["status"] == "completed"
    assert len(captured) == 1
    permit = captured[0]
    assert isinstance(permit.authorization, VerifiedAuthorization)
    assert permit.authorization.experiment_id == envelope["experiment_id"]
    assert permit.authorization.schedule_digest == envelope["schedule_digest"]
    assert permit.authorization.binding_digest == envelope["binding_digest"]
    assert permit.authorization.session_id == SESSION_ID
    assert permit.authorization.context_revision == CONTEXT_REVISION
    assert permit.authorization.raw_payload == payload
    assert transaction["authorization_verified"] is True
    assert transaction["experiment_id"] == envelope["experiment_id"]
    assert transaction["binding_digest"] == envelope["binding_digest"]


def test_v1_request_remains_compatible_without_proof() -> None:
    calls = []

    def handler(permit):
        calls.append(permit)
        return _result()

    intent = {
        "contract_version": "1",
        "intent_id": INTENT_ID,
        "action": "parking.move",
        "target": {"x": 1.0, "y": 2.0, "heading": 0.0},
    }
    payload = json.dumps(intent, separators=(",", ":"))
    request = {
        "protocol_version": "1",
        "request_id": REQUEST_ID,
        "intent_id": INTENT_ID,
        "capability_id": "parking.move",
        "token": "t",
        "payload": intent,
        "raw_payload": payload,
    }

    with CarlaExecutionBridge(
        handler,
        token="t",
        authorization_key=TEST_KEY,
        authorization_key_id=TEST_KEY_ID,
    ) as bridge:
        bridge.register_permit(
            request_id=REQUEST_ID,
            intent_id=INTENT_ID,
            target=intent["target"],
            payload=payload,
            context={"kind": "segment"},
        )
        response = _send(bridge, request)
        transaction = bridge.get_transaction(REQUEST_ID)

    assert response["status"] == "completed"
    assert len(calls) == 1
    assert calls[0].authorization is None
    assert transaction["authorization_verified"] is False


# ---------------------------------------------------------------------------
# Proof verification negatives
# ---------------------------------------------------------------------------


def _rejecting_bridge(key=TEST_KEY, key_id=TEST_KEY_ID):
    calls = []

    def handler(permit):  # pragma: no cover - must never run
        calls.append(permit)
        raise AssertionError("handler must not run")

    bridge = CarlaExecutionBridge(
        handler, token="t", authorization_key=key, authorization_key_id=key_id
    )
    return bridge, calls


def test_missing_proof_is_rejected_before_handler() -> None:
    envelope, binding = _build_envelope()
    payload = _payload(envelope)
    request = _bridge_request(payload, {})
    request.pop("authorization")
    bridge, calls = _rejecting_bridge()
    with bridge:
        _register(bridge, payload, envelope=envelope, binding=binding)
        response = _send(bridge, request)
    assert response["status"] == "rejected"
    assert calls == []


@pytest.mark.parametrize(
    "field,value",
    [
        ("algorithm", "SHA256"),
        ("key_id", "unknown-kid"),
        ("digest", "0" * 64),
        ("signature", "f" * 64),
    ],
)
def test_invalid_proof_field_is_rejected(field: str, value: str) -> None:
    envelope, binding = _build_envelope()
    payload = _payload(envelope)
    proof = _sign(REQUEST_ID, payload)
    proof[field] = value
    request = _bridge_request(payload, proof)
    bridge, calls = _rejecting_bridge()
    with bridge:
        _register(bridge, payload, envelope=envelope, binding=binding)
        response = _send(bridge, request)
    assert response["status"] == "rejected"
    assert calls == []


def test_modified_raw_payload_invalidates_signature() -> None:
    envelope, binding = _build_envelope()
    payload = _payload(envelope)
    proof = _sign(REQUEST_ID, payload)
    tampered = payload.replace('"y":-20.0', '"y":-20.5')
    assert tampered != payload
    request = _bridge_request(tampered, proof)
    request["payload"] = json.loads(tampered)
    bridge, calls = _rejecting_bridge()
    with bridge:
        # The permit is registered for the original bytes.
        _register(bridge, payload, envelope=envelope, binding=binding)
        response = _send(bridge, request)
    assert response["status"] == "rejected"
    assert calls == []


def test_semantically_equal_but_byte_different_payload_cannot_reuse_signature() -> None:
    envelope, binding = _build_envelope()
    compact = _payload(envelope)
    proof = _sign(REQUEST_ID, compact)
    pretty = json.dumps(json.loads(compact), indent=2)
    assert json.loads(pretty) == json.loads(compact)
    assert pretty.encode() != compact.encode()
    request = _bridge_request(pretty, proof)
    bridge, calls = _rejecting_bridge()
    with bridge:
        _register(bridge, compact, envelope=envelope, binding=binding)
        response = _send(bridge, request)
    assert response["status"] == "rejected"
    assert calls == []


def test_missing_key_configuration_rejects_v2() -> None:
    envelope, binding = _build_envelope()
    payload = _payload(envelope)
    proof = _sign(REQUEST_ID, payload)
    request = _bridge_request(payload, proof)
    calls = []

    def handler(permit):  # pragma: no cover
        calls.append(permit)
        return _result()

    with CarlaExecutionBridge(handler, token="t") as bridge:
        _register(bridge, payload, envelope=envelope, binding=binding)
        response = _send(bridge, request)
    assert response["status"] == "rejected"
    assert "not configured" in response["reason"]
    assert calls == []


def test_verified_state_forgery_is_rejected() -> None:
    with pytest.raises(TypeError):
        VerifiedAuthorization(  # type: ignore[call-arg]
            request_id=REQUEST_ID,
            capability_id="parking.move",
            intent_id=INTENT_ID,
            target=CAP16._TEST_TARGET,
            raw_payload="{}",
            experiment_id="test-exp",
            schedule_schema_version="1",
            schedule_digest="a" * 64,
            binding_digest="b" * 64,
            session_id=SESSION_ID,
            context_revision=CONTEXT_REVISION,
            key_id=TEST_KEY_ID,
            digest="c" * 64,
            signature="d" * 64,
        )

    forged = type("Permit", (), {})()
    forged.authorization = {"verified": True, "authorized": True}
    forged.context = {"experiment": {}}
    assert runtime.production_experiment_from_permit(forged) is None


# ---------------------------------------------------------------------------
# Experiment identity / session binding negatives
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "field,value",
    [
        ("experiment_id", "other-exp"),
        ("schedule_schema_version", "2"),
        ("schedule_digest", "0" * 64),
        ("binding_digest", "0" * 64),
    ],
)
def test_expected_experiment_field_mismatch_is_rejected(field: str, value: str) -> None:
    envelope, binding = _build_envelope()
    payload = _payload(envelope)
    proof = _sign(REQUEST_ID, payload)
    request = _bridge_request(payload, proof)
    expectation = _expectation(envelope)
    object.__setattr__(expectation, field, value)
    bridge, calls = _rejecting_bridge()
    with bridge:
        bridge.register_permit(
            request_id=REQUEST_ID,
            intent_id=INTENT_ID,
            target=CAP16._TEST_TARGET,
            payload=payload,
            session_id=SESSION_ID,
            context_revision=CONTEXT_REVISION,
            expected_authorization=expectation,
            context={"kind": "segment", "experiment": _experiment_context()},
        )
        response = _send(bridge, request)
    assert response["status"] == "rejected"
    assert calls == []


def test_proof_from_another_experiment_is_rejected() -> None:
    signed_envelope, signed_binding = _build_envelope(experiment_id="signed-exp")
    payload = _payload(signed_envelope)
    proof = _sign(REQUEST_ID, payload)
    request = _bridge_request(payload, proof)
    expected_envelope, _ = _build_envelope(experiment_id="expected-exp")
    bridge, calls = _rejecting_bridge()
    with bridge:
        _register(
            bridge,
            payload,
            envelope=expected_envelope,
            expectation=_expectation(expected_envelope),
        )
        response = _send(bridge, request)
    assert response["status"] == "rejected"
    assert calls == []


def test_proof_from_another_schedule_is_rejected() -> None:
    signed_envelope, _ = _build_envelope(spec=CAP16._two_step_spec(first_steer=0.4))
    payload = _payload(signed_envelope)
    proof = _sign(REQUEST_ID, payload)
    request = _bridge_request(payload, proof)
    other_spec = CAP16._two_step_spec(first_steer=-0.4)
    other_envelope, _ = _build_envelope(spec=other_spec)
    bridge, calls = _rejecting_bridge()
    with bridge:
        _register(
            bridge,
            payload,
            envelope=other_envelope,
            expectation=_expectation(other_envelope),
        )
        response = _send(bridge, request)
    assert response["status"] == "rejected"
    assert calls == []


def test_session_mismatch_is_rejected() -> None:
    envelope, binding = _build_envelope(session_id=SESSION_ID)
    payload = _payload(envelope)
    proof = _sign(REQUEST_ID, payload)
    request = _bridge_request(payload, proof, session_id="other-session")
    bridge, calls = _rejecting_bridge()
    with bridge:
        _register(bridge, payload, envelope=envelope, binding=binding)
        response = _send(bridge, request)
    assert response["status"] == "rejected"
    assert calls == []


@pytest.mark.parametrize("field", ["session_id", "expected_context_revision"])
def test_missing_session_binding_is_rejected(field: str) -> None:
    envelope, binding = _build_envelope()
    payload = _payload(envelope)
    proof = _sign(REQUEST_ID, payload)
    request = _bridge_request(payload, proof)
    request.pop(field)
    bridge, calls = _rejecting_bridge()
    with bridge:
        _register(bridge, payload, envelope=envelope, binding=binding)
        response = _send(bridge, request)
    assert response["status"] == "rejected"
    assert calls == []


def test_context_revision_mismatch_is_rejected() -> None:
    envelope, binding = _build_envelope()
    payload = _payload(envelope)
    proof = _sign(REQUEST_ID, payload)
    request = _bridge_request(payload, proof, context_revision=7)
    bridge, calls = _rejecting_bridge()
    with bridge:
        _register(bridge, payload, envelope=envelope, binding=binding)
        response = _send(bridge, request)
    assert response["status"] == "rejected"
    assert calls == []


def test_stale_permit_cannot_be_reused() -> None:
    calls = []

    def handler(permit):
        calls.append(permit)
        return _result()

    envelope, binding = _build_envelope()
    payload = _payload(envelope)
    proof = _sign(REQUEST_ID, payload)
    request = _bridge_request(payload, proof)
    with CarlaExecutionBridge(
        handler,
        token="t",
        authorization_key=TEST_KEY,
        authorization_key_id=TEST_KEY_ID,
    ) as bridge:
        _register(bridge, payload, envelope=envelope, binding=binding)
        first = _send(bridge, request)
        second = _send(bridge, request)
    assert first["status"] == "completed"
    assert second["status"] == "rejected"
    assert len(calls) == 1


# ---------------------------------------------------------------------------
# production_experiment_from_permit and production handlers
# ---------------------------------------------------------------------------


def _capture_verified_permit():
    captured = []

    def handler(permit):
        captured.append(permit)
        return _result()

    envelope, binding = _build_envelope()
    payload = _payload(envelope)
    proof = _sign(REQUEST_ID, payload)
    request = _bridge_request(payload, proof)
    with CarlaExecutionBridge(
        handler,
        token="t",
        authorization_key=TEST_KEY,
        authorization_key_id=TEST_KEY_ID,
    ) as bridge:
        _register(bridge, payload, envelope=envelope, binding=binding)
        response = _send(bridge, request)
    assert response["status"] == "completed"
    assert len(captured) == 1
    return captured[0]


def test_production_experiment_from_verified_permit_builds_runtime() -> None:
    permit = _capture_verified_permit()
    experiment_runtime = runtime.production_experiment_from_permit(permit)
    assert isinstance(experiment_runtime, runtime.SteeringExperimentRuntime)
    assert experiment_runtime.executable is True
    assert experiment_runtime.experiment_id == "test-exp"
    assert experiment_runtime.binding.session_id == SESSION_ID
    assert experiment_runtime.binding.binding_digest == (
        permit.authorization.binding_digest
    )


def test_schedule_replacement_after_signing_is_rejected() -> None:
    executed = []

    def handler(permit):
        experiment_runtime = runtime.production_experiment_from_permit(permit)
        # This line must never be reached for a mismatched schedule.
        executed.append(experiment_runtime)
        return _result()

    signed_spec = CAP16._two_step_spec(first_steer=0.4)
    envelope, binding = _build_envelope(spec=signed_spec)
    payload = _payload(envelope)
    proof = _sign(REQUEST_ID, payload)
    request = _bridge_request(payload, proof)
    replaced_spec = CAP16._two_step_spec(first_steer=-0.4)
    replaced_context = _experiment_context(spec=replaced_spec)

    with CarlaExecutionBridge(
        handler,
        token="t",
        authorization_key=TEST_KEY,
        authorization_key_id=TEST_KEY_ID,
    ) as bridge:
        _register(
            bridge,
            payload,
            envelope=envelope,
            binding=binding,
            context={"kind": "segment", "experiment": replaced_context},
        )
        response = _send(bridge, request)

    assert response["status"] == "rejected"
    assert executed == []


def test_production_entry_handler_consumes_verified_schedule() -> None:
    permit = _capture_verified_permit()
    experiment_runtime = runtime.production_experiment_from_permit(permit)
    assert experiment_runtime is not None

    with CAP16.A02._load_script(
        "cap16_0303_entry",
        SCRIPTS / "carla_cap07b04_entry.py",
    ) as entry04:
        entry04.entry_segment_command = lambda *args, **kwargs: (
            CAP16._FixedEntryCommand()
        )
        result, ego = CAP16._run_entry(entry04, experiment_runtime)

    assert result["status"] == "completed"
    command_records = [r for r in result["records"] if "command" in r]
    assert command_records
    assert {r["command"]["steer"] for r in command_records} == {0.4, -0.4}
    for record in command_records:
        assert record["command"]["steer_source"] == "experiment_schedule"
        assert record["experiment"]["experiment_id"] == "test-exp"


def test_production_alignment_handler_consumes_verified_schedule() -> None:
    permit = _capture_verified_permit()
    experiment_runtime = runtime.production_experiment_from_permit(permit)
    assert experiment_runtime is not None

    with CAP16.A02._load_script(
        "cap16_0303_align",
        SCRIPTS / "carla_cap07b03_align.py",
        nav_constants=True,
    ) as align03:
        result, ego = CAP16._run_alignment(align03, experiment_runtime)

    assert result["records"]
    assert {r["command"]["steer"] for r in result["records"]} == {0.4, -0.4}
    for record in result["records"]:
        assert record["command"]["steer_source"] == "experiment_schedule"
        assert record["experiment"]["experiment_id"] == "test-exp"


def test_handler_without_verified_permit_gets_no_experiment() -> None:
    forged = type("Permit", (), {})()
    forged.authorization = None
    forged.context = {
        "kind": "segment",
        "experiment": {
            "spec": _spec(),
            "vehicle_configuration": _config(),
            "authority": runtime.REQUIRED_AUTHORITY,
        },
    }
    assert runtime.production_experiment_from_permit(forged) is None
