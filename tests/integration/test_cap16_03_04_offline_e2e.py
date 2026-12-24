"""CAP-16.03.04 offline end-to-end experiment-authorization tests.

The chain exercised here is the real one:

    Experiment Request
      -> compiled Kernel host HMAC signing (real ``kernel_host`` binary)
      -> production ``CarlaExecutionBridge`` HMAC verification
      -> single-use ``ExecutionPermit`` binding (session / revision / digests)
      -> production Entry / Alignment handler
      -> production ``production_experiment_from_permit`` schedule gate
      -> fake vehicle command boundary

The only test double is the vehicle IO itself: a recorder that receives the
``VehicleControl`` objects the production handler calls ``apply_control`` with.
It does not sign, verify, consume permits, generate authorization or fabricate
a parking verdict. No CARLA server is contacted and no vehicle moves.

The compiled host is machine-specific and is located through
``VLN_KERNEL_HOST_EXE``; the module skips when it is absent, matching the other
real-host integration tests.
"""

from __future__ import annotations

import importlib.util
import json
import math
import os
import socket
import sys
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import steering_experiment_runtime as runtime
from vln.carla.authorization import ExperimentAuthorizationExpectation
from vln.carla.kernel_bridge import CarlaExecutionBridge
from vln.carla.parking_geometry import Footprint
from vln.client import HostClient, build_experimental_request, build_request
from vln.intent import AgentIntent, Target
from vln.parking.alignment import AlignmentTarget
from vln.parking.entry import EntryBudget

pytestmark = pytest.mark.integration

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"

_HOST_ENV = "VLN_KERNEL_HOST_EXE"
_TEST_KEY = b"cap16-03-04-e2e-test-key-0123456789abcdef"
_TEST_KEY_ID = "cap16-03-04-e2e-test-kid"
_TOKEN = "cap16-03-04-bridge-token"
_CONTEXT_REVISION = 0

_STRIPPED_ENV = (
    "VLN_KERNEL_AUTHORIZATION_KEY",
    "VLN_KERNEL_AUTHORIZATION_KEY_ID",
    "VLN_CARLA_EXEC_BRIDGE",
    "VLN_CARLA_EXEC_TOKEN",
    "VLN_CARLA_EXEC_TIMEOUT_MS",
)


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


# Reuse the established fake-CARLA harness and production handler fixtures.
CAP16 = _load_module(
    "cap16_03_04_fixtures",
    (
        Path(__file__).resolve().parent.parent
        / "vln"
        / "test_cap16_02_03_02a03b_steering_experiment_integration.py"
    ),
)
A02 = CAP16.A02


# ---------------------------------------------------------------------------
# Real Kernel host (signer side)
# ---------------------------------------------------------------------------


def _host_exe() -> str:
    exe = os.environ.get(_HOST_ENV)
    if not exe:
        pytest.skip(f"{_HOST_ENV} is not set; build kernel_host first")
    path = Path(exe)
    if not path.is_file():
        pytest.skip(f"{_HOST_ENV} points to a missing file: {exe}")
    return str(path)


def _host_env() -> dict:
    env = os.environ.copy()
    for name in _STRIPPED_ENV:
        env.pop(name, None)
    env["VLN_KERNEL_AUTHORIZATION_KEY"] = _TEST_KEY.decode("utf-8")
    env["VLN_KERNEL_AUTHORIZATION_KEY_ID"] = _TEST_KEY_ID
    return env


@pytest.fixture()
def host():
    client = HostClient([_host_exe()], env=_host_env())
    client.start()
    try:
        yield client
    finally:
        client.close()


# ---------------------------------------------------------------------------
# Experiment request / signed host output
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class SignedExperiment:
    spec: object
    config: dict
    target: dict
    binding: object
    envelope: dict
    intent: AgentIntent
    request: object
    response: object
    raw_payload: str
    proof: dict


def _experiment_context(spec, config, binding) -> dict:
    return runtime.build_experiment_context(
        spec,
        vehicle_configuration=config,
        binding=binding,
        authority=runtime.REQUIRED_AUTHORITY,
    )


def _sign_with_host(
    host: HostClient,
    *,
    spec,
    config=None,
    target=None,
    session_id: str,
    request_id: str,
    intent_id: str,
    experiment_id: str = "cap16-03-04-exp",
) -> SignedExperiment:
    config = dict(config or CAP16._TEST_CONFIG)
    target = dict(target or CAP16._TEST_TARGET)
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
    intent = AgentIntent(intent_id=intent_id, target=Target(**target))
    request = build_experimental_request(
        intent,
        request_id=request_id,
        experimental_authorization=envelope,
        session_id=session_id,
        expected_context_revision=_CONTEXT_REVISION,
    )
    response = host.send(request)
    assert response.ok is True, response.error
    assert response.execution_status == "completed"
    assert response.authorization is not None
    proof = dict(response.authorization)
    assert proof["key_id"] == _TEST_KEY_ID
    assert proof["algorithm"] == "HMAC-SHA256"
    return SignedExperiment(
        spec=spec,
        config=config,
        target=target,
        binding=binding,
        envelope=envelope,
        intent=intent,
        request=request,
        response=response,
        raw_payload=request.payload,
        proof=proof,
    )


def _expectation(
    envelope: dict, *, session_id: str, context_revision: int = _CONTEXT_REVISION
) -> ExperimentAuthorizationExpectation:
    return ExperimentAuthorizationExpectation(
        experiment_id=envelope["experiment_id"],
        schedule_schema_version=envelope["schedule_schema_version"],
        schedule_digest=envelope["schedule_digest"],
        binding_digest=envelope["binding_digest"],
        session_id=session_id,
        context_revision=context_revision,
    )


# ---------------------------------------------------------------------------
# Production bridge transport (verification side)
# ---------------------------------------------------------------------------


@contextmanager
def _bridge(handler):
    with CarlaExecutionBridge(
        handler,
        token=_TOKEN,
        authorization_key=_TEST_KEY,
        authorization_key_id=_TEST_KEY_ID,
    ) as bridge:
        yield bridge


def _bridge_request(
    raw_payload: str,
    proof,
    *,
    request_id: str,
    intent_id: str,
    session_id: str,
    context_revision: int = _CONTEXT_REVISION,
) -> dict:
    request = {
        "protocol_version": "1",
        "request_id": request_id,
        "intent_id": intent_id,
        "capability_id": "parking.move",
        "token": _TOKEN,
        "payload": json.loads(raw_payload),
        "raw_payload": raw_payload,
        "session_id": session_id,
        "expected_context_revision": context_revision,
    }
    if proof is not None:
        request["authorization"] = dict(proof)
    return request


def _send(bridge: CarlaExecutionBridge, request: dict) -> dict:
    host, port = bridge.endpoint.split(":")
    with socket.create_connection((host, int(port))) as sock:
        sock.sendall(json.dumps(request, ensure_ascii=False).encode("utf-8") + b"\n")
        received = b""
        while b"\n" not in received:
            chunk = sock.recv(65536)
            if not chunk:
                break
            received += chunk
    return json.loads(received.split(b"\n", 1)[0])


def _register_experiment_permit(
    bridge: CarlaExecutionBridge,
    signed: SignedExperiment,
    *,
    context: dict,
    session_id: str | None = None,
    context_revision: int = _CONTEXT_REVISION,
    expectation: ExperimentAuthorizationExpectation | None = None,
) -> None:
    session_id = session_id or signed.request.session_id
    bridge.register_permit(
        request_id=signed.request.request_id,
        intent_id=signed.intent.intent_id,
        target=signed.target,
        payload=signed.raw_payload,
        session_id=session_id,
        context_revision=context_revision,
        expected_authorization=expectation
        or _expectation(
            signed.envelope,
            session_id=session_id,
            context_revision=context_revision,
        ),
        context=context,
    )


# ---------------------------------------------------------------------------
# Fake vehicle command boundary
# ---------------------------------------------------------------------------


class FakeVehicleCommandBoundary:
    """Records the commands the production handler pushes to vehicle IO.

    This is the only fake in the chain. It receives ``VehicleControl`` values
    from the unmodified production loop, records them and applies them to a
    simple kinematic fake that stops when the production loop commands full
    brake. It never signs, verifies, or synthesizes a schedule.
    """

    def __init__(self, ego):
        self.ego = ego
        self.commands: list[dict] = []
        self._original_apply = ego.apply_control

    def install(self) -> None:
        self.ego.apply_control = self._apply

    def _apply(self, control) -> None:
        self.commands.append(
            {
                "throttle": float(control.throttle),
                "steer": float(control.steer),
                "brake": float(control.brake),
                "reverse": bool(getattr(control, "reverse", False)),
            }
        )
        if float(control.brake) >= 1.0 and float(control.throttle) == 0.0:
            self.ego.dx = 0.0
            self.ego.dy = 0.0
        self._original_apply(control)


# ---------------------------------------------------------------------------
# Production Entry scene
# ---------------------------------------------------------------------------


@contextmanager
def _entry_scene():
    with A02._load_script(
        "cap16_0304_entry", SCRIPTS / "carla_cap07b04_entry.py"
    ) as entry04:
        route = CAP16._test_entry_route()
        ego = A02._TickEgo(None, x=-4.0, y=-20.0, yaw_deg=180.0, dx=-0.05, dy=0.0)
        world = A02._TickWorld(ego)
        ego.world = world
        session = A02._TickSession(ego)
        boundary = FakeVehicleCommandBoundary(ego)
        boundary.install()
        yield entry04, route, ego, session, boundary


def _entry_context(signed: SignedExperiment, route) -> dict:
    return {
        "kind": "segment",
        "route": route,
        "segment": route.segments[0],
        "start_s": 0.0,
        "budget": EntryBudget(),
        "baseline_collisions": 0,
        "collision_events": [],
        "experiment": _experiment_context(signed.spec, signed.config, signed.binding),
    }


def _entry_handler(entry04, session, ego, captured: list):
    def handler(permit):
        context = permit.context
        experiment = entry04._experiment_from_permit(permit)
        result = entry04._drive_entry_segment(
            session,
            ego,
            context["route"],
            context["segment"],
            start_s=context["start_s"],
            budget=context["budget"],
            baseline_collisions=context["baseline_collisions"],
            collision_events=context["collision_events"],
            experiment=experiment,
        )
        captured.append((result, experiment))
        return result

    return handler


# ---------------------------------------------------------------------------
# Production Alignment scene
# ---------------------------------------------------------------------------


def _alignment_target() -> AlignmentTarget:
    return AlignmentTarget(
        task_id="cap16-03-04",
        target_id="cap16-03-04-target",
        bay_id="bay03",
        slot_node_id="slot",
        approach_node_id="approach",
        entry_node_id="entry",
        entry_xy=(-3.0, -16.5),
        reference_xy=(-3.0, -17.0),
        reference_heading_rad=math.radians(-90.0),
        standoff_m=0.55,
        bay_polygon=(
            (-100.0, -100.0),
            (-98.0, -100.0),
            (-98.0, -98.0),
            (-100.0, -98.0),
        ),
        bay_center=(-99.0, -99.0),
        footprint=Footprint(2.503, 0.94),
        region_x_min=-10.0,
        region_x_max=10.0,
        region_y_min=-30.0,
        region_y_max=10.0,
    )


@contextmanager
def _alignment_scene():
    with A02._load_script(
        "cap16_0304_align",
        SCRIPTS / "carla_cap07b03_align.py",
        nav_constants=True,
    ) as align03:
        target = _alignment_target()
        plan = SimpleNamespace(
            phase="FORWARD_TO_STAGING",
            max_sim_seconds=2.0,
            max_distance_m=2.0,
        )
        ego = A02._TickEgo(None, x=-3.0, y=-15.5, yaw_deg=-90.0, dx=0.0, dy=-0.05)
        world = A02._TickWorld(ego)
        ego.world = world
        session = A02._TickSession(ego)
        boundary = FakeVehicleCommandBoundary(ego)
        boundary.install()
        yield align03, target, plan, ego, session, boundary


def _alignment_context(signed: SignedExperiment, target, plan) -> dict:
    return {
        "kind": "alignment",
        "target": target,
        "plan": plan,
        "baseline_collisions": 0,
        "collision_events": [],
        "experiment": _experiment_context(signed.spec, signed.config, signed.binding),
    }


def _alignment_handler(align03, session, ego, captured: list):
    def handler(permit):
        context = permit.context
        experiment = align03._experiment_from_permit(permit)
        result = align03._drive_alignment_phase(
            session,
            ego,
            context["target"],
            context["plan"],
            baseline_collisions=context["baseline_collisions"],
            collision_events=context["collision_events"],
            experiment=experiment,
        )
        captured.append((result, experiment))
        return result

    return handler


# ---------------------------------------------------------------------------
# Assertions shared by the positive cases
# ---------------------------------------------------------------------------


def _distinct_schedule_steers(applied: list[float], schedule: list[float]) -> list[float]:
    distinct: list[float] = []
    for steer in applied:
        if steer in schedule and steer not in distinct:
            distinct.append(steer)
    return distinct


def _assert_positive_evidence(
    *, response: dict, transaction: dict, signed: SignedExperiment,
    boundary: FakeVehicleCommandBoundary, captured: list, schedule: list[float],
) -> list[dict]:
    assert response["status"] == "completed"
    assert transaction["authorization_verified"] is True
    assert transaction["experiment_id"] == signed.envelope["experiment_id"]
    assert transaction["schedule_digest"] == signed.envelope["schedule_digest"]
    assert transaction["binding_digest"] == signed.envelope["binding_digest"]
    assert transaction["session_id"] == signed.request.session_id
    assert transaction["context_revision"] == _CONTEXT_REVISION
    assert transaction["authorization_key_id"] == _TEST_KEY_ID

    assert captured, "production handler must have run"
    result, experiment = captured[0]
    assert experiment is not None
    assert result["status"] == "completed"

    # The signed schedule digest really covers the spec the handler consumed.
    assert runtime.schedule_digest(signed.spec) == signed.envelope["schedule_digest"]
    assert runtime.spec_digest(signed.spec) == signed.binding.spec_digest
    assert signed.binding.binding_digest == signed.envelope["binding_digest"]

    applied = [command["steer"] for command in boundary.commands]
    assert applied, "the production handler must reach vehicle IO"
    assert _distinct_schedule_steers(applied, schedule) == schedule
    nonzero = [steer for steer in applied if abs(steer) > 1e-6]
    assert set(nonzero).issubset(set(schedule))

    experiment_commands = [
        record["command"]
        for record in result["records"]
        if record.get("command", {}).get("steer_source") == "experiment_schedule"
    ]
    assert experiment_commands
    assert _distinct_schedule_steers(
        [command["steer"] for command in experiment_commands], schedule
    ) == schedule
    for command in experiment_commands:
        assert command["steer"] in schedule
        assert command["steer_source"] == "experiment_schedule"

    # Every scheduled command reached vehicle IO, followed by exactly one
    # production full-brake stop command.
    assert len(boundary.commands) == len(experiment_commands) + 1
    assert boundary.commands[-1]["brake"] == 1.0
    assert boundary.commands[-1]["throttle"] == 0.0
    return experiment_commands


# ---------------------------------------------------------------------------
# E2E-01 / E2E-02: valid Entry and Alignment authorizations
# ---------------------------------------------------------------------------


def _signed_spec():
    return CAP16._two_step_spec(first_steer=0.37, second_steer=-0.29)


def test_e2e_01_entry_signed_schedule_reaches_fake_vehicle_boundary(host):
    spec = _signed_spec()
    with _entry_scene() as (entry04, route, ego, session, boundary):
        signed = _sign_with_host(
            host,
            spec=spec,
            session_id="cap16-0304-entry",
            request_id="req-entry-01",
            intent_id="intent-entry-01",
        )
        captured: list = []
        handler = _entry_handler(entry04, session, ego, captured)
        with _bridge(handler) as bridge:
            _register_experiment_permit(
                bridge, signed, context=_entry_context(signed, route)
            )
            request = _bridge_request(
                signed.raw_payload,
                signed.proof,
                request_id=signed.request.request_id,
                intent_id=signed.intent.intent_id,
                session_id=signed.request.session_id,
            )
            # The host output is forwarded verbatim as the bridge input.
            assert request["authorization"] == signed.response.authorization
            assert request["raw_payload"] == signed.request.payload
            response = _send(bridge, request)
            transaction = bridge.get_transaction(signed.request.request_id)

    commands = _assert_positive_evidence(
        response=response,
        transaction=transaction,
        signed=signed,
        boundary=boundary,
        captured=captured,
        schedule=[0.37, -0.29],
    )
    assert commands[0]["steer"] == 0.37
    assert commands[0]["experiment_step_id"] == "s0"
    assert commands[-1]["steer"] == -0.29
    assert commands[-1]["experiment_step_id"] == "s1"


def test_e2e_02_alignment_signed_schedule_reaches_fake_vehicle_boundary(host):
    spec = _signed_spec()
    with _alignment_scene() as (align03, target, plan, ego, session, boundary):
        signed = _sign_with_host(
            host,
            spec=spec,
            session_id="cap16-0304-align",
            request_id="req-align-02",
            intent_id="intent-align-02",
        )
        captured: list = []
        handler = _alignment_handler(align03, session, ego, captured)
        with _bridge(handler) as bridge:
            _register_experiment_permit(
                bridge,
                signed,
                context=_alignment_context(signed, target, plan),
            )
            request = _bridge_request(
                signed.raw_payload,
                signed.proof,
                request_id=signed.request.request_id,
                intent_id=signed.intent.intent_id,
                session_id=signed.request.session_id,
            )
            assert request["authorization"] == signed.response.authorization
            assert request["raw_payload"] == signed.request.payload
            response = _send(bridge, request)
            transaction = bridge.get_transaction(signed.request.request_id)

    commands = _assert_positive_evidence(
        response=response,
        transaction=transaction,
        signed=signed,
        boundary=boundary,
        captured=captured,
        schedule=[0.37, -0.29],
    )
    assert commands[0]["steer"] == 0.37
    assert commands[-1]["steer"] == -0.29


# ---------------------------------------------------------------------------
# E2E-03: HMAC tampering
# ---------------------------------------------------------------------------


def test_e2e_03_tampered_payload_is_rejected_before_vehicle_commands(host):
    spec = _signed_spec()
    with _entry_scene() as (entry04, route, ego, session, boundary):
        signed = _sign_with_host(
            host,
            spec=spec,
            session_id="cap16-0304-tamper",
            request_id="req-tamper-03",
            intent_id="intent-tamper-03",
        )
        tampered = signed.raw_payload.replace('"y":-20.0', '"y":-20.5')
        assert tampered != signed.raw_payload
        captured: list = []
        handler = _entry_handler(entry04, session, ego, captured)
        with _bridge(handler) as bridge:
            _register_experiment_permit(
                bridge, signed, context=_entry_context(signed, route)
            )
            request = _bridge_request(
                tampered,
                signed.proof,
                request_id=signed.request.request_id,
                intent_id=signed.intent.intent_id,
                session_id=signed.request.session_id,
            )
            request["payload"] = json.loads(tampered)
            response = _send(bridge, request)
            transaction = bridge.get_transaction(signed.request.request_id)

    assert response["status"] == "rejected"
    assert "authorization" in response["reason"]
    assert transaction["authorized"] is False
    assert transaction["authorization_verified"] is False
    assert transaction["handler_started"] is False
    assert boundary.commands == []
    assert captured == []


def test_e2e_03_tamper_does_not_consume_the_permit(host):
    spec = _signed_spec()
    with _entry_scene() as (entry04, route, ego, session, boundary):
        signed = _sign_with_host(
            host,
            spec=spec,
            session_id="cap16-0304-tamper-recover",
            request_id="req-tamper-recover",
            intent_id="intent-tamper-recover",
        )
        tampered = signed.raw_payload.replace('"y":-20.0', '"y":-20.5')
        captured: list = []
        handler = _entry_handler(entry04, session, ego, captured)
        with _bridge(handler) as bridge:
            _register_experiment_permit(
                bridge, signed, context=_entry_context(signed, route)
            )
            bad = _bridge_request(
                tampered,
                signed.proof,
                request_id=signed.request.request_id,
                intent_id=signed.intent.intent_id,
                session_id=signed.request.session_id,
            )
            bad["payload"] = json.loads(tampered)
            rejected = _send(bridge, bad)
            assert rejected["status"] == "rejected"
            assert boundary.commands == []

            good = _send(
                bridge,
                _bridge_request(
                    signed.raw_payload,
                    signed.proof,
                    request_id=signed.request.request_id,
                    intent_id=signed.intent.intent_id,
                    session_id=signed.request.session_id,
                ),
            )

    assert good["status"] == "completed"
    assert boundary.commands
    assert captured and captured[0][1] is not None


# ---------------------------------------------------------------------------
# E2E-04: schedule replacement after signing
# ---------------------------------------------------------------------------


def test_e2e_04_replaced_schedule_digest_is_rejected_before_vehicle_commands(host):
    signed_spec = _signed_spec()
    replaced_spec = CAP16._two_step_spec(first_steer=-0.37, second_steer=0.29)
    with _entry_scene() as (entry04, route, ego, session, boundary):
        signed = _sign_with_host(
            host,
            spec=signed_spec,
            session_id="cap16-0304-schedule",
            request_id="req-schedule-04",
            intent_id="intent-schedule-04",
        )
        replaced_binding = runtime.build_binding(
            replaced_spec,
            experiment_id=signed.envelope["experiment_id"],
            vehicle_configuration=signed.config,
            vehicle_configuration_hash=runtime.configuration_digest(signed.config),
            session_id=signed.request.session_id,
            intent_id=signed.intent.intent_id,
            request_id=signed.request.request_id,
            target=signed.target,
            authority=runtime.REQUIRED_AUTHORITY,
        )
        assert replaced_binding.schedule_digest != signed.envelope["schedule_digest"]
        context = _entry_context(signed, route)
        context["experiment"] = _experiment_context(
            replaced_spec, signed.config, replaced_binding
        )

        captured: list = []
        handler = _entry_handler(entry04, session, ego, captured)
        with _bridge(handler) as bridge:
            _register_experiment_permit(bridge, signed, context=context)
            response = _send(
                bridge,
                _bridge_request(
                    signed.raw_payload,
                    signed.proof,
                    request_id=signed.request.request_id,
                    intent_id=signed.intent.intent_id,
                    session_id=signed.request.session_id,
                ),
            )
            transaction = bridge.get_transaction(signed.request.request_id)

    assert response["status"] == "rejected"
    assert "schedule_digest" in response["reason"]
    assert transaction["handler_started"] is True
    assert transaction["handler_finished"] is False
    assert boundary.commands == []
    assert captured == []


# ---------------------------------------------------------------------------
# E2E-05: session mismatch
# ---------------------------------------------------------------------------


def test_e2e_05_session_mismatch_is_rejected_before_vehicle_commands(host):
    spec = _signed_spec()
    with _entry_scene() as (entry04, route, ego, session, boundary):
        signed = _sign_with_host(
            host,
            spec=spec,
            session_id="cap16-0304-session-a",
            request_id="req-session-05",
            intent_id="intent-session-05",
        )
        captured: list = []
        handler = _entry_handler(entry04, session, ego, captured)
        with _bridge(handler) as bridge:
            _register_experiment_permit(
                bridge, signed, context=_entry_context(signed, route)
            )
            response = _send(
                bridge,
                _bridge_request(
                    signed.raw_payload,
                    signed.proof,
                    request_id=signed.request.request_id,
                    intent_id=signed.intent.intent_id,
                    session_id="cap16-0304-session-b",
                ),
            )
            transaction = bridge.get_transaction(signed.request.request_id)

    assert response["status"] == "rejected"
    assert "session_id_mismatch" in response["reason"]
    assert transaction["handler_started"] is False
    assert boundary.commands == []
    assert captured == []


# ---------------------------------------------------------------------------
# E2E-06: context revision mismatch
# ---------------------------------------------------------------------------


def test_e2e_06_context_revision_mismatch_is_rejected_before_vehicle_commands(host):
    spec = _signed_spec()
    with _entry_scene() as (entry04, route, ego, session, boundary):
        signed = _sign_with_host(
            host,
            spec=spec,
            session_id="cap16-0304-revision",
            request_id="req-revision-06",
            intent_id="intent-revision-06",
        )
        captured: list = []
        handler = _entry_handler(entry04, session, ego, captured)
        with _bridge(handler) as bridge:
            _register_experiment_permit(
                bridge, signed, context=_entry_context(signed, route)
            )
            response = _send(
                bridge,
                _bridge_request(
                    signed.raw_payload,
                    signed.proof,
                    request_id=signed.request.request_id,
                    intent_id=signed.intent.intent_id,
                    session_id=signed.request.session_id,
                    context_revision=7,
                ),
            )
            transaction = bridge.get_transaction(signed.request.request_id)

    assert response["status"] == "rejected"
    assert "context_revision_mismatch" in response["reason"]
    assert transaction["handler_started"] is False
    assert boundary.commands == []
    assert captured == []


# ---------------------------------------------------------------------------
# E2E-07: binding digest mismatch (changed vehicle configuration)
# ---------------------------------------------------------------------------


def test_e2e_07_changed_vehicle_configuration_is_rejected_before_commands(host):
    spec = _signed_spec()
    with _entry_scene() as (entry04, route, ego, session, boundary):
        signed = _sign_with_host(
            host,
            spec=spec,
            session_id="cap16-0304-binding",
            request_id="req-binding-07",
            intent_id="intent-binding-07",
        )
        changed_config = {"map_name": "Carla/Maps/Other", "note": "changed"}
        changed_binding = runtime.build_binding(
            spec,
            experiment_id=signed.envelope["experiment_id"],
            vehicle_configuration=changed_config,
            vehicle_configuration_hash=runtime.configuration_digest(changed_config),
            session_id=signed.request.session_id,
            intent_id=signed.intent.intent_id,
            request_id=signed.request.request_id,
            target=signed.target,
            authority=runtime.REQUIRED_AUTHORITY,
        )
        assert changed_binding.binding_digest != signed.envelope["binding_digest"]
        context = _entry_context(signed, route)
        context["experiment"] = _experiment_context(
            spec, changed_config, changed_binding
        )

        captured: list = []
        handler = _entry_handler(entry04, session, ego, captured)
        with _bridge(handler) as bridge:
            _register_experiment_permit(bridge, signed, context=context)
            response = _send(
                bridge,
                _bridge_request(
                    signed.raw_payload,
                    signed.proof,
                    request_id=signed.request.request_id,
                    intent_id=signed.intent.intent_id,
                    session_id=signed.request.session_id,
                ),
            )
            transaction = bridge.get_transaction(signed.request.request_id)

    assert response["status"] == "rejected"
    assert "binding_digest" in response["reason"]
    assert transaction["handler_started"] is True
    assert transaction["handler_finished"] is False
    assert boundary.commands == []
    assert captured == []


# ---------------------------------------------------------------------------
# E2E-08: permit cannot be consumed twice
# ---------------------------------------------------------------------------


def test_e2e_08_consumed_permit_cannot_produce_a_second_command_stream(host):
    spec = _signed_spec()
    with _entry_scene() as (entry04, route, ego, session, boundary):
        signed = _sign_with_host(
            host,
            spec=spec,
            session_id="cap16-0304-reuse",
            request_id="req-reuse-08",
            intent_id="intent-reuse-08",
        )
        captured: list = []
        handler = _entry_handler(entry04, session, ego, captured)
        with _bridge(handler) as bridge:
            _register_experiment_permit(
                bridge, signed, context=_entry_context(signed, route)
            )
            request = _bridge_request(
                signed.raw_payload,
                signed.proof,
                request_id=signed.request.request_id,
                intent_id=signed.intent.intent_id,
                session_id=signed.request.session_id,
            )
            first = _send(bridge, request)
            first_commands = len(boundary.commands)
            second = _send(bridge, request)

    assert first["status"] == "completed"
    assert first_commands > 0
    assert second["status"] == "rejected"
    assert "no_execution_permit" in second["reason"]
    assert len(boundary.commands) == first_commands
    assert len(captured) == 1


# ---------------------------------------------------------------------------
# E2E-09: v1 compatibility
# ---------------------------------------------------------------------------


def test_e2e_09_v1_request_remains_compatible(host):
    with _entry_scene() as (entry04, route, ego, session, boundary):
        intent_id = "intent-v1-09"
        request_id = "req-v1-09"
        session_id = "cap16-0304-v1"
        intent = AgentIntent(
            intent_id=intent_id, target=Target(**CAP16._TEST_TARGET)
        )
        v1_request = build_request(
            intent,
            request_id=request_id,
            session_id=session_id,
            expected_context_revision=_CONTEXT_REVISION,
        )
        response = host.send(v1_request)
        assert response.ok is True
        assert response.execution_status == "completed"
        assert response.authorization is None

        raw_payload = v1_request.payload
        assert set(json.loads(raw_payload)) == {
            "contract_version",
            "intent_id",
            "action",
            "target",
        }

        captured: list = []
        handler = _entry_handler(entry04, session, ego, captured)
        with _bridge(handler) as bridge:
            bridge.register_permit(
                request_id=request_id,
                intent_id=intent_id,
                target=CAP16._TEST_TARGET,
                payload=raw_payload,
                context={
                    "kind": "segment",
                    "route": route,
                    "segment": route.segments[0],
                    "start_s": 0.0,
                    "budget": EntryBudget(),
                    "baseline_collisions": 0,
                    "collision_events": [],
                },
            )
            bridge_response = _send(
                bridge,
                _bridge_request(
                    raw_payload,
                    None,
                    request_id=request_id,
                    intent_id=intent_id,
                    session_id=session_id,
                ),
            )
            transaction = bridge.get_transaction(request_id)

    assert bridge_response["status"] == "completed"
    assert transaction["authorization_verified"] is False
    assert captured and captured[0][1] is None
    assert boundary.commands
    # The v1 path never consumes an experiment schedule.
    for command in boundary.commands:
        assert command["steer"] not in (0.37, -0.29)
