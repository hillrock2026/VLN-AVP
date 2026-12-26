"""CAP-16.03.06-03-02A three-step experiment through the real Host + Bridge.

This is the offline integration test for one production Entry segment, one
experiment runtime and one single-use experiment permit. It reuses the
CAP-16.03.04/03.05 fake vehicle boundary; only vehicle IO is doubled. The
compiled signer-capable ``kernel_host`` is required and the test skips when
``VLN_KERNEL_HOST_EXE`` is absent.
"""

from __future__ import annotations

import importlib.util
import json
import os
import sys
from pathlib import Path

import pytest

from vln.carla import steering_experiment_runtime as runtime
from vln.carla.steering_experiment import load_spec
from vln.parking.entry import EntryBudget

pytestmark = pytest.mark.integration

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG = (
    REPO_ROOT
    / "configs"
    / "cap16_03_06_03_02a_three_step_steering_experiment.json"
)
_HOST_ENV = "VLN_KERNEL_HOST_EXE"


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


E2E = _load_module(
    "cap16_0306_host_e2e",
    Path(__file__).with_name("test_cap16_03_04_offline_e2e.py"),
)


def _host_exe() -> str:
    exe = os.environ.get(_HOST_ENV)
    if not exe:
        pytest.skip(f"{_HOST_ENV} is not set; build kernel_host first")
    path = Path(exe)
    if not path.is_file():
        pytest.skip(f"{_HOST_ENV} points to a missing file: {exe}")
    return str(path)


@pytest.fixture()
def host():
    client = E2E.HostClient([_host_exe()], env=E2E._host_env())
    client.start()
    try:
        yield client
    finally:
        client.close()


def test_three_steps_run_in_one_runtime_and_one_permit(host) -> None:
    spec = load_spec(CONFIG)
    session_id = "cap16-0306-three-step"
    with E2E._entry_scene() as (entry04, route, ego, session, boundary):
        signed = E2E._sign_with_host(
            host,
            spec=spec,
            session_id=session_id,
            request_id="cap16-0306-req",
            intent_id="cap16-0306-intent",
        )
        captured: list = []
        handler = E2E._entry_handler(entry04, session, ego, captured)
        context = E2E._entry_context(signed, route)
        context["budget"] = EntryBudget(max_segments=1)
        with E2E._bridge(handler) as bridge:
            E2E._register_experiment_permit(bridge, signed, context=context)
            request = E2E._bridge_request(
                signed.raw_payload,
                signed.proof,
                request_id=signed.request.request_id,
                intent_id=signed.intent.intent_id,
                session_id=signed.request.session_id,
            )
            response = E2E._send(bridge, request)
            transaction = bridge.get_transaction(signed.request.request_id)

    # One permit, one handler call, one experiment runtime instance.
    assert response["status"] == "completed"
    assert len(captured) == 1
    result, experiment = captured[0]
    assert experiment is not None
    assert result["status"] == "completed"
    assert result["experiment_budget"]["step_count"] == 3
    assert result["experiment_budget"]["one_segment"] is True
    assert result["experiment_budget"]["production_limits_relaxed"] is False

    # The permit identity is bound to the signed spec, session and revision.
    assert transaction["authorization_verified"] is True
    assert transaction["experiment_id"] == signed.envelope["experiment_id"]
    assert transaction["schedule_digest"] == signed.envelope["schedule_digest"]
    assert transaction["binding_digest"] == signed.envelope["binding_digest"]
    assert transaction["session_id"] == session_id
    assert transaction["context_revision"] == 0
    assert transaction["authorization_key_id"] == E2E._TEST_KEY_ID
    assert runtime.schedule_digest(spec) == signed.envelope["schedule_digest"]

    records = [
        record
        for record in result["records"]
        if record.get("command", {}).get("steer_source")
        == "experiment_schedule"
    ]
    assert records
    step_indices = []
    for record in records:
        assert record["experiment"]["step_index"] in (0, 1, 2)
        if record["experiment"]["step_index"] not in step_indices:
            step_indices.append(record["experiment"]["step_index"])
        command = record["command"]
        assert command["production_speed_cap_mps"] == pytest.approx(0.35)
        assert command["experiment_speed_cap_mps"] == pytest.approx(0.15)
        assert command["effective_speed_cap_mps"] == pytest.approx(0.15)
        assert command["speed_cap_mps"] <= 0.15 + 1e-9
        assert record["experiment"]["effective_speed_cap_mps"] == pytest.approx(
            0.15
        )
        assert record["experiment"]["experiment_id"] == signed.envelope[
            "experiment_id"
        ]
    assert step_indices == [0, 1, 2]

    applied = [command["steer"] for command in boundary.commands]
    assert set(applied) == {-0.3, 0.0, 0.3}
    assert boundary.commands[-1]["brake"] == 1.0
    assert boundary.commands[-1]["throttle"] == 0.0