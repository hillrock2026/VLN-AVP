"""CAP-16-02-03-02A-03C-02: Host-level experimental authorization tests.

These tests drive the REAL compiled ``kernel_host`` over the IPC v1 envelope.
They cover:

* v1 compatibility (no signer required, no experimental proof);
* strict AgentIntent v2 ``experimental_authorization`` validation;
* the host signer configuration (valid / missing / invalid key);
* raw payload byte preservation (the proof is over the exact payload text);
* proof propagation on success and on execution failure.

The key used here is an explicit TEST key. Nothing in this module is evidence
of a real production experiment authorization, a Kernel Session/Permit, or any
vehicle motion. The host is a machine-specific artifact; when
``VLN_KERNEL_HOST_EXE`` is unset the tests skip.
"""

from __future__ import annotations

import hashlib
import hmac
import json
import os
from pathlib import Path
from typing import Iterator, Mapping, Optional

import pytest

from vln.client import HostClient
from vln.ipc import envelope
from vln.ipc.envelope import ErrorCode, Request, SubmissionStatus

pytestmark = pytest.mark.integration

_EXE_ENV = "VLN_KERNEL_HOST_EXE"
_TEST_KEY = "cap-16-test-key-0123456789abcdef-32b"
_TEST_KEY_ID = "cap-16-test-kid"
_ZERO_ENV = (
    "VLN_KERNEL_AUTHORIZATION_KEY",
    "VLN_KERNEL_AUTHORIZATION_KEY_ID",
    "VLN_CARLA_EXEC_BRIDGE",
    "VLN_CARLA_EXEC_TOKEN",
    "VLN_CARLA_EXEC_TIMEOUT_MS",
)


def _host_exe() -> str:
    exe = os.environ.get(_EXE_ENV)
    if not exe:
        pytest.skip(f"{_EXE_ENV} is not set; build kernel_host first")
    path = Path(exe)
    if not path.is_file():
        pytest.skip(f"{_EXE_ENV} points to a missing file: {exe}")
    return str(path)


@pytest.fixture()
def host_factory():
    clients: list[HostClient] = []

    def make(env_extra: Optional[Mapping[str, str]] = None) -> HostClient:
        env = os.environ.copy()
        for name in _ZERO_ENV:
            env.pop(name, None)
        if env_extra:
            env.update(env_extra)
        client = HostClient([_host_exe()], env=env)
        client.start()
        clients.append(client)
        return client

    try:
        yield make
    finally:
        for client in clients:
            client.close()


def _auth_env() -> dict:
    return {
        "VLN_KERNEL_AUTHORIZATION_KEY": _TEST_KEY,
        "VLN_KERNEL_AUTHORIZATION_KEY_ID": _TEST_KEY_ID,
    }


# ---------------------------------------------------------------------------
# Payload builders
# ---------------------------------------------------------------------------


def _v1_payload(intent_id: str = "intent-v1") -> str:
    return json.dumps(
        {
            "contract_version": "1",
            "intent_id": intent_id,
            "action": "parking.move",
            "target": {"x": 1.5, "y": -2.25, "heading": 0.5},
        },
        separators=(",", ":"),
    )


def _envelope(**overrides) -> dict:
    envelope_obj = {
        "schema_version": "1",
        "experiment_id": "exp-1",
        "schedule_schema_version": "1",
        "schedule_digest": "a" * 64,
        "binding_digest": "b" * 64,
    }
    envelope_obj.update(overrides)
    return envelope_obj


def _v2_object(
    *,
    intent_id: str = "intent-v2",
    target: Optional[dict] = None,
    envelope_obj: Optional[dict] = None,
    **top_overrides,
) -> dict:
    obj = {
        "contract_version": "2",
        "intent_id": intent_id,
        "action": "parking.move",
        "target": target or {"x": 1.5, "y": -2.25, "heading": 0.5},
        "experimental_authorization": envelope_obj or _envelope(),
    }
    obj.update(top_overrides)
    return obj


def _v2_payload(**kwargs) -> str:
    return json.dumps(_v2_object(**kwargs), separators=(",", ":"))


# ---------------------------------------------------------------------------
# Proof computation (independent Python implementation of the framing)
# ---------------------------------------------------------------------------


def _frame(request_id: str, capability_id: str, payload: str) -> bytes:
    def field(value: str) -> bytes:
        raw = value.encode("utf-8")
        return len(raw).to_bytes(8, "big") + raw

    return b"ak-exp-auth-v1\n" + field(request_id) + field(capability_id) + field(
        payload
    )


def _expected_proof(
    *, request_id: str, capability_id: str, payload: str
) -> tuple[str, str]:
    data = _frame(request_id, capability_id, payload)
    digest = hashlib.sha256(data).hexdigest()
    signature = hmac.new(_TEST_KEY.encode("utf-8"), data, hashlib.sha256).hexdigest()
    return digest, signature


def _assert_proof(response, request_id: str, capability_id: str, payload: str) -> None:
    proof = response.authorization
    assert isinstance(proof, Mapping)
    assert proof["algorithm"] == "HMAC-SHA256"
    assert proof["key_id"] == _TEST_KEY_ID
    digest, signature = _expected_proof(
        request_id=request_id, capability_id=capability_id, payload=payload
    )
    assert proof["digest"] == digest
    assert proof["signature"] == signature
    # The proof never carries key material.
    assert _TEST_KEY not in json.dumps(dict(proof))


def _raw_request_line(request_id: str, payload: str) -> str:
    return json.dumps(
        {
            "protocol_version": "1",
            "request_id": request_id,
            "type": "submit",
            "capability_id": "parking.move",
            "payload": payload,
        }
    )


# ---------------------------------------------------------------------------
# v1 compatibility
# ---------------------------------------------------------------------------


def test_v1_request_is_unchanged_with_signer_configured(host_factory) -> None:
    client = host_factory(_auth_env())
    payload = _v1_payload()
    response = client.send(
        Request(request_id="v1-signed-host", capability_id="parking.move", payload=payload)
    )
    assert response.ok is True
    assert response.execution_status == "completed"
    # v1 never produces an experimental proof.
    assert response.authorization is None
    output = json.loads(response.output)
    assert output["status"] == "stub_completed"


# ---------------------------------------------------------------------------
# v2 validation and signer integration
# ---------------------------------------------------------------------------


def test_v2_valid_request_is_signed_before_execution(host_factory) -> None:
    client = host_factory(_auth_env())
    payload = _v2_payload()
    response = client.send(
        Request(request_id="v2-ok-1", capability_id="parking.move", payload=payload)
    )
    assert response.ok is True
    assert response.execution_status == "completed"
    _assert_proof(response, "v2-ok-1", "parking.move", payload)
    output = json.loads(response.output)
    assert output["intent_id"] == "intent-v2"


def test_v2_without_signer_is_rejected_before_execution(host_factory) -> None:
    client = host_factory()
    response = client.send(
        Request(
            request_id="v2-no-key",
            capability_id="parking.move",
            payload=_v2_payload(),
        )
    )
    assert response.accepted is False
    assert response.submission_status is None
    assert response.observation_status is None
    assert response.execution_status is None
    assert response.output is None
    assert response.authorization is None
    assert response.error is not None
    assert response.error["code"] == ErrorCode.AUTHORIZATION_UNAVAILABLE


def test_v2_invalid_short_key_is_rejected(host_factory) -> None:
    client = host_factory(
        {
            "VLN_KERNEL_AUTHORIZATION_KEY": "short",
            "VLN_KERNEL_AUTHORIZATION_KEY_ID": _TEST_KEY_ID,
        }
    )
    response = client.send(
        Request(
            request_id="v2-short-key",
            capability_id="parking.move",
            payload=_v2_payload(),
        )
    )
    assert response.accepted is False
    assert response.execution_status is None
    assert response.authorization is None
    assert response.error is not None
    assert response.error["code"] == ErrorCode.AUTHORIZATION_CONFIG_INVALID


def test_v2_partial_key_configuration_is_rejected(host_factory) -> None:
    client = host_factory({"VLN_KERNEL_AUTHORIZATION_KEY": _TEST_KEY})
    response = client.send(
        Request(
            request_id="v2-partial-key",
            capability_id="parking.move",
            payload=_v2_payload(),
        )
    )
    assert response.accepted is False
    assert response.error is not None
    assert response.error["code"] == ErrorCode.AUTHORIZATION_CONFIG_INVALID


def test_v2_blank_key_id_is_rejected(host_factory) -> None:
    client = host_factory(
        {
            "VLN_KERNEL_AUTHORIZATION_KEY": _TEST_KEY,
            "VLN_KERNEL_AUTHORIZATION_KEY_ID": "   ",
        }
    )
    response = client.send(
        Request(
            request_id="v2-blank-kid",
            capability_id="parking.move",
            payload=_v2_payload(),
        )
    )
    assert response.accepted is False
    assert response.error is not None
    assert response.error["code"] == ErrorCode.AUTHORIZATION_CONFIG_INVALID


# ---------------------------------------------------------------------------
# v2 structural validation
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("payload", "label"),
    [
        (
            json.dumps(
                {
                    "contract_version": "2",
                    "intent_id": "i",
                    "action": "parking.move",
                    "target": {"x": 1.0, "y": 2.0, "heading": 0.5},
                },
                separators=(",", ":"),
            ),
            "missing-envelope",
        ),
        (
            _v2_payload(envelope_obj={k: v for k, v in _envelope().items() if k != "experiment_id"}),
            "missing-experiment-id",
        ),
        (
            _v2_payload(envelope_obj={k: v for k, v in _envelope().items() if k != "schedule_digest"}),
            "missing-schedule-digest",
        ),
        (
            _v2_payload(envelope_obj={k: v for k, v in _envelope().items() if k != "binding_digest"}),
            "missing-binding-digest",
        ),
        (
            _v2_payload(envelope_obj=_envelope(schema_version="2")),
            "unsupported-schema-version",
        ),
        (
            _v2_payload(envelope_obj=_envelope(extra="x")),
            "unknown-envelope-field",
        ),
        (
            _v2_payload(target={"x": 1.0, "y": 2.0, "heading": 0.5, "experiment_id": "x"}),
            "experiment-field-in-target",
        ),
        (
            _v2_payload(envelope_obj=_envelope(experiment_id="   ")),
            "blank-experiment-id",
        ),
        (
            _v2_payload(envelope_obj=_envelope(schedule_digest="abc")),
            "short-schedule-digest",
        ),
    ],
)
def test_v2_structural_rejections(host_factory, payload: str, label: str) -> None:
    client = host_factory(_auth_env())
    response = client.send(
        Request(
            request_id=f"v2-bad-{label}",
            capability_id="parking.move",
            payload=payload,
        )
    )
    assert response.accepted is False
    assert response.execution_status is None
    assert response.output is None
    assert response.authorization is None
    assert response.error is not None
    assert response.error["code"] == ErrorCode.INVALID_FIELD


def test_v2_cannot_downgrade_to_v1(host_factory) -> None:
    client = host_factory(_auth_env())
    obj = _v2_object()
    obj["contract_version"] = "1"
    response = client.send(
        Request(
            request_id="v2-downgrade",
            capability_id="parking.move",
            payload=json.dumps(obj, separators=(",", ":")),
        )
    )
    assert response.accepted is False
    assert response.execution_status is None
    assert response.error is not None
    assert response.error["code"] == ErrorCode.INVALID_FIELD


def test_v2_duplicate_envelope_field_is_rejected(host_factory) -> None:
    client = host_factory(_auth_env())
    payload = (
        '{"contract_version":"2","intent_id":"i","action":"parking.move",'
        '"target":{"x":1.0,"y":2.0,"heading":0.5},'
        '"experimental_authorization":{'
        '"schema_version":"1","schema_version":"1","experiment_id":"e",'
        '"schedule_schema_version":"1",'
        '"schedule_digest":"' + "a" * 64 + '",'
        '"binding_digest":"' + "b" * 64 + '"'
        "}}"
    )
    response = client.request_line(_raw_request_line("v2-duplicate", payload))
    assert response.accepted is False
    assert response.execution_status is None
    assert response.error is not None
    assert response.error["code"] == ErrorCode.INVALID_FIELD


# ---------------------------------------------------------------------------
# Raw payload preservation
# ---------------------------------------------------------------------------


def test_proof_is_over_the_exact_raw_payload_bytes(host_factory) -> None:
    client = host_factory(_auth_env())
    compact = _v2_payload()
    pretty = json.dumps(_v2_object(), indent=2)
    reordered = json.dumps(
        {
            "experimental_authorization": _envelope(),
            "target": {"heading": 0.5, "y": -2.25, "x": 1.5},
            "action": "parking.move",
            "intent_id": "intent-v2",
            "contract_version": "2",
        },
        separators=(",", ":"),
    )
    unicode_payload = json.dumps(
        _v2_object(intent_id="意图-\u4e2d\u6587"),
        separators=(",", ":"),
        ensure_ascii=False,
    )

    # All four are semantically the same intent (except the unicode id) but
    # have different raw bytes.
    for index, payload in enumerate((compact, pretty, reordered)):
        response = client.send(
            Request(
                request_id=f"v2-raw-{index}",
                capability_id="parking.move",
                payload=payload,
            )
        )
        assert response.ok is True
        _assert_proof(response, f"v2-raw-{index}", "parking.move", payload)

    # The three byte forms must not share a digest.
    digests = set()
    for index, payload in enumerate((compact, pretty, reordered)):
        digest, _ = _expected_proof(
            request_id=f"v2-raw-{index}",
            capability_id="parking.move",
            payload=payload,
        )
        digests.add(digest)
    assert len(digests) == 3

    response = client.send(
        Request(
            request_id="v2-raw-unicode",
            capability_id="parking.move",
            payload=unicode_payload,
        )
    )
    assert response.ok is True
    _assert_proof(response, "v2-raw-unicode", "parking.move", unicode_payload)


def test_escaped_characters_are_signed_verbatim(host_factory) -> None:
    client = host_factory(_auth_env())
    # The intent_id contains a JSON escape sequence in the payload text.
    payload = (
        '{"contract_version":"2","intent_id":"intent-\\u4e2d\\u6587",'
        '"action":"parking.move","target":{"x":1.0,"y":2.0,"heading":0.5},'
        '"experimental_authorization":{'
        '"schema_version":"1","experiment_id":"exp-1",'
        '"schedule_schema_version":"1",'
        '"schedule_digest":"' + "a" * 64 + '",'
        '"binding_digest":"' + "b" * 64 + '"'
        "}}"
    )
    response = client.request_line(_raw_request_line("v2-escaped", payload))
    assert response.ok is True
    _assert_proof(response, "v2-escaped", "parking.move", payload)


def test_caller_cannot_inject_a_proof(host_factory) -> None:
    client = host_factory(_auth_env())
    payload = _v2_payload()
    forged = {
        "algorithm": "HMAC-SHA256",
        "key_id": "forged-kid",
        "digest": "0" * 64,
        "signature": "f" * 64,
    }
    line = json.dumps(
        {
            "protocol_version": "1",
            "request_id": "v2-forged-proof",
            "type": "submit",
            "capability_id": "parking.move",
            "payload": payload,
            "authorization": forged,
        }
    )
    response = client.request_line(line)
    assert response.ok is True
    # The host ignores the caller-supplied proof and returns the Kernel's.
    _assert_proof(response, "v2-forged-proof", "parking.move", payload)
    assert response.authorization["key_id"] == _TEST_KEY_ID
    assert response.authorization["signature"] != forged["signature"]


# ---------------------------------------------------------------------------
# Proof on execution failure
# ---------------------------------------------------------------------------


def test_proof_is_preserved_when_execution_fails(host_factory) -> None:
    env = _auth_env()
    # A valid but unreachable bridge makes the signed invocation fail after
    # Runtime execution starts. No real CARLA is contacted.
    env["VLN_CARLA_EXEC_BRIDGE"] = "127.0.0.1:1"
    env["VLN_CARLA_EXEC_TOKEN"] = "offline-test-token"
    env["VLN_CARLA_EXEC_TIMEOUT_MS"] = "500"
    client = host_factory(env)

    payload = _v2_payload()
    response = client.send(
        Request(
            request_id="v2-exec-fail",
            capability_id="parking.move",
            payload=payload,
        )
    )
    assert response.accepted is True
    assert response.submission_status == SubmissionStatus.FAILED
    assert response.observation_status == envelope.ObservationStatus.FAILURE
    assert response.output is None
    assert response.error is not None
    assert response.error["code"] == ErrorCode.CAPABILITY_INVOCATION_FAILED
    # The signed proof survives the execution failure.
    _assert_proof(response, "v2-exec-fail", "parking.move", payload)
