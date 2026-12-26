"""Integration tests for the Autoware follow-trajectory capability.

Every test here goes through the real C++ Kernel Host binary selected by
``VLN_KERNEL_HOST_EXE``: IPC envelope -> Agent-Kernel Runtime registration ->
IssueRuntimeExecutionAuthority -> Submit/Observe -> registered invoker ->
Autoware adapter -> mock backend -> structured output.

The backend is a mock. No ROS 2, Autoware, CARLA, vehicle, or real trajectory
tracking is involved. ``execution_status="completed"`` in the Host response is
the Kernel invocation status; the Autoware outcome is ``output["state"]``.
"""

from __future__ import annotations

import copy
import json
import os
from pathlib import Path

import pytest

from vln.client import HostClient
from vln.ipc.envelope import (
    ErrorCode,
    HostKind,
    ObservationStatus,
    Request,
    SubmissionStatus,
)

pytestmark = pytest.mark.integration

_EXE_ENV = "VLN_KERNEL_HOST_EXE"
_CAPABILITY = "autoware.follow_trajectory"


def _kernel_host_command() -> list[str]:
    exe = os.environ.get(_EXE_ENV)
    if not exe:
        pytest.skip(
            f"{_EXE_ENV} is not set; build runtime_host (see runtime_host/README.md)"
        )
    path = Path(exe)
    if not path.is_file():
        pytest.skip(f"{_EXE_ENV} points to a missing file: {exe}")
    return [str(path)]


@pytest.fixture()
def client():
    host = HostClient(_kernel_host_command())
    host.start()
    try:
        yield host
    finally:
        host.close()


def _point(
    x: float = 0.0,
    y: float = 0.0,
    heading_rad: float = 0.0,
    speed_mps: float = 0.5,
    timestamp_s: float = 0.0,
) -> dict:
    return {
        "x": x,
        "y": y,
        "heading_rad": heading_rad,
        "speed_mps": speed_mps,
        "timestamp_s": timestamp_s,
    }


def _valid_payload() -> dict:
    return {
        "contract_version": "1",
        "task_id": "task-aw-1",
        "operation": "execute",
        "trajectory": {
            "frame_id": "map",
            "points": [
                _point(0.0, 0.0, 0.0, 0.5, 0.0),
                _point(1.0, 0.0, 0.0, 0.5, 1.0),
            ],
        },
        "vehicle_state": {
            "frame_id": "map",
            "x": 0.0,
            "y": 0.0,
            "heading_rad": 0.0,
            "speed_mps": 0.0,
        },
        "timeout_s": 5.0,
    }


def _payload(**overrides) -> str:
    data = copy.deepcopy(_valid_payload())
    data.update(overrides)
    return json.dumps(data, separators=(",", ":"))


def _mutated(mutator) -> str:
    data = copy.deepcopy(_valid_payload())
    mutator(data)
    return json.dumps(data, separators=(",", ":"))


def _send(client: HostClient, payload: str, *, request_id: str = "aw-1"):
    return client.send(
        Request(
            request_id=request_id,
            capability_id=_CAPABILITY,
            payload=payload,
        )
    )


def _output(response) -> dict:
    assert response.output is not None
    return json.loads(response.output)


# -- Normal path: real Host registration and authorization ------------------


def test_valid_trajectory_runs_through_real_kernel_and_mock(
    client: HostClient,
) -> None:
    response = _send(client, _payload(), request_id="aw-valid-1")
    assert response.host_kind == HostKind.KERNEL
    assert response.accepted is True
    assert response.submission_status == SubmissionStatus.COMPLETED
    assert response.observation_status == ObservationStatus.SUCCESS
    # This is the Kernel invocation status. The Autoware/mock state is below.
    assert response.execution_status == "completed"
    assert response.error is None

    output = _output(response)
    assert output["output_version"] == "1"
    assert output["state"] == "completed"
    assert output["accepted"] is True
    assert output["task_id"] == "task-aw-1"
    assert output["request_id"] == "aw-valid-1"
    assert output["reason_code"] == "mock_completed"
    assert output["state_history"] == ["accepted", "running", "completed"]
    assert output["backend_called"] is True
    assert output["execution_mode"] == "mock"
    assert output["mock"] is True
    assert output["execution"]["points_executed"] == 2
    assert output["execution"]["trajectory_duration_s"] == pytest.approx(1.0)
    assert output["execution"]["tracking_error_m"] == pytest.approx(0.0)
    assert "no real Autoware" in output["diagnostics"]


# -- Input contract rejection ------------------------------------------------


@pytest.mark.parametrize(
    "name, payload, reason",
    [
        ("wrong-contract", _payload(contract_version="2"), "invalid_contract_version"),
        ("blank-task", _payload(task_id="   "), "invalid_task_id"),
        (
            "empty-trajectory",
            _mutated(lambda d: d["trajectory"].update({"points": []})),
            "empty_trajectory",
        ),
        (
            "one-point",
            _mutated(lambda d: d["trajectory"].update({"points": [_point()]})),
            "empty_trajectory",
        ),
        (
            "too-many-points",
            _mutated(
                lambda d: d["trajectory"].update(
                    {
                        "points": [
                            _point(x=float(i), timestamp_s=float(i))
                            for i in range(257)
                        ]
                    }
                )
            ),
            "too_many_points",
        ),
        (
            "non-monotonic-time",
            _mutated(
                lambda d: d["trajectory"].update(
                    {
                        "points": [
                            _point(0.0, 0.0, 0.0, 0.5, 1.0),
                            _point(1.0, 0.0, 0.0, 0.5, 1.0),
                        ]
                    }
                )
            ),
            "non_monotonic_time",
        ),
        (
            "negative-speed",
            _mutated(
                lambda d: d["trajectory"]["points"][0].update({"speed_mps": -0.1})
            ),
            "invalid_speed",
        ),
        (
            "overspeed",
            _mutated(
                lambda d: d["trajectory"]["points"][0].update({"speed_mps": 31.0})
            ),
            "invalid_speed",
        ),
        (
            "heading-outside",
            _mutated(
                lambda d: d["trajectory"]["points"][0].update(
                    {"heading_rad": 3.2}
                )
            ),
            "invalid_heading",
        ),
        (
            "non-finite-value",
            _mutated(
                lambda d: d["trajectory"]["points"][0].update({"x": "NaN"})
            ),
            "non_finite_value",
        ),
        (
            "frame-mismatch",
            _mutated(
                lambda d: d["vehicle_state"].update({"frame_id": "odom"})
            ),
            "frame_mismatch",
        ),
        ("timeout-zero", _payload(timeout_s=0.0), "invalid_timeout"),
        ("timeout-too-large", _payload(timeout_s=31.0), "invalid_timeout"),
        (
            "duration-exceeds-timeout",
            _payload(timeout_s=0.5),
            "trajectory_duration_exceeds_timeout",
        ),
        (
            "unknown-field",
            _mutated(lambda d: d.update({"authorized": True})),
            "unknown_field",
        ),
        ("invalid-mock-mode", _payload(mock_mode="explode"), "invalid_mock_mode"),
    ],
)
def test_invalid_input_is_rejected_without_backend(
    client: HostClient, name: str, payload: str, reason: str
) -> None:
    response = _send(client, payload, request_id=f"aw-invalid-{name}")
    # The Kernel invocation itself completed; the adapter rejected the request.
    assert response.host_kind == HostKind.KERNEL
    assert response.accepted is True
    assert response.execution_status == "completed"
    output = _output(response)
    assert output["state"] == "rejected"
    assert output["accepted"] is False
    assert output["reason_code"] == reason
    assert output["backend_called"] is False
    assert output["state_history"] == ["rejected"]
    assert output["mock"] is True


def test_malformed_payload_json_is_structured_rejected(client: HostClient) -> None:
    response = _send(client, "{not json", request_id="aw-malformed")
    output = _output(response)
    assert output["state"] == "rejected"
    assert output["reason_code"] == "invalid_json"
    assert output["backend_called"] is False
    assert output["state_history"] == ["rejected"]


def test_missing_top_level_field_is_rejected(client: HostClient) -> None:
    data = _valid_payload()
    del data["vehicle_state"]
    response = _send(client, json.dumps(data, separators=(",", ":")), request_id="aw-missing")
    output = _output(response)
    assert output["state"] == "rejected"
    assert output["reason_code"] == "missing_field"
    assert output["backend_called"] is False


# -- Backend failure / timeout / exception ----------------------------------


@pytest.mark.parametrize(
    "mode, reason",
    [
        ("fail", "mock_backend_failed"),
        ("timeout", "timeout"),
        ("exception", "backend_exception"),
    ],
)
def test_backend_non_success_is_not_reported_as_autoware_completed(
    client: HostClient, mode: str, reason: str
) -> None:
    response = _send(client, _payload(mock_mode=mode), request_id=f"aw-{mode}")
    # The Kernel invocation completed; the mock/backend state is failed.
    assert response.execution_status == "completed"
    output = _output(response)
    assert output["state"] == "failed"
    assert output["reason_code"] == reason
    assert output["accepted"] is True
    assert output["backend_called"] is True
    assert output["state_history"] == ["accepted", "running", "failed"]
    assert output["state"] != "completed"
    assert output["mock"] is True


def test_timeout_exposes_deadline_metadata(client: HostClient) -> None:
    output = _output(_send(client, _payload(mock_mode="timeout"), request_id="aw-timeout"))
    assert output["execution"]["timeout_s"] == pytest.approx(5.0)
    assert output["execution"]["mock"] is True


# -- Stop / cancel: explicitly unsupported, no fake success -----------------


@pytest.mark.parametrize("operation", ["stop", "cancel"])
def test_stop_and_cancel_are_explicitly_unsupported(
    client: HostClient, operation: str
) -> None:
    response = _send(
        client, _payload(operation=operation), request_id=f"aw-{operation}"
    )
    output = _output(response)
    assert output["state"] == "rejected"
    assert output["accepted"] is False
    assert output["reason_code"] == "unsupported_operation"
    assert output["backend_called"] is False
    assert "not supported" in output["diagnostics"]
    assert output["state"] != "completed"


# -- Existing capability boundary / authorization entry ---------------------


def test_unknown_capability_does_not_reach_the_adapter(client: HostClient) -> None:
    response = client.send(
        Request(
            request_id="aw-unknown-cap",
            capability_id="autoware.not_registered",
            payload=_payload(),
        )
    )
    assert response.accepted is True
    assert response.submission_status == SubmissionStatus.FAILED
    assert response.execution_status is None
    assert response.output is None
    assert response.error is not None
    assert response.error["code"] == ErrorCode.CAPABILITY_NOT_FOUND


def test_blank_payload_is_rejected_before_adapter(client: HostClient) -> None:
    response = client.request_line(
        '{"protocol_version":"1","request_id":"aw-blank",'
        '"type":"submit","capability_id":"autoware.follow_trajectory",'
        '"payload":""}'
    )
    assert response.accepted is False
    assert response.execution_status is None
    assert response.output is None
    assert response.error is not None
    assert response.error["code"] == ErrorCode.INVALID_FIELD


# -- Replay / idempotency boundary -----------------------------------------


def test_duplicate_request_id_is_not_deduplicated(client: HostClient) -> None:
    """The current Host has no idempotency store; record the actual boundary."""

    payload = _payload()
    first = _send(client, payload, request_id="aw-duplicate")
    second = _send(client, payload, request_id="aw-duplicate")
    assert first.ok is True
    assert second.ok is True
    first_output = _output(first)
    second_output = _output(second)
    assert first_output["state"] == "completed"
    assert second_output["state"] == "completed"
    assert first_output["backend_called"] is True
    assert second_output["backend_called"] is True
    # No claim of exactly-once or deduplication is made by this capability.
