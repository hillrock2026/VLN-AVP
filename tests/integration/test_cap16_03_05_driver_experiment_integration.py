"""CAP-16.03.05 Entry/Alignment driver experiment-spec integration.

The tests drive the production driver functions with the real compiled
``kernel_host``, the real ``CarlaExecutionBridge`` and the real Entry/Alignment
handlers. The Host is configured with the bridge endpoint, so the signed v2
request travels the production path:

    driver register_driver_permit -> host.sign -> host POST /parking.move
      -> bridge verify -> production handler -> fake vehicle command boundary

The only test doubles are the vehicle/world IO and a local correlation check
for the fake ``carla_vln_navigate`` module (the fake module has no real
validator). No CARLA server is contacted and no vehicle moves.

Set ``VLN_KERNEL_HOST_EXE`` to a signer-capable host; host tests skip otherwise.
"""

from __future__ import annotations

import importlib.util
import json
import os
import sys
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import steering_experiment_runtime as runtime
from vln.carla.steering_experiment import (
    ExperimentStep,
    SteeringExperimentSpec,
    write_spec,
)
from vln.client import HostClient, build_request
from vln.intent import AgentIntent, Target
from vln.parking.entry import EntryBudget

pytestmark = pytest.mark.integration

_HOST_ENV = "VLN_KERNEL_HOST_EXE"


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


E2E = _load_module(
    "cap16_03_05_e2e_fixtures",
    Path(__file__).with_name("test_cap16_03_04_offline_e2e.py"),
)
A02 = E2E.A02


def _host_exe() -> str:
    exe = os.environ.get(_HOST_ENV)
    if not exe:
        pytest.skip(f"{_HOST_ENV} is not set; build kernel_host first")
    path = Path(exe)
    if not path.is_file():
        pytest.skip(f"{_HOST_ENV} points to a missing file: {exe}")
    return str(path)


def _clean_env() -> dict:
    env = os.environ.copy()
    for name in (
        "VLN_KERNEL_AUTHORIZATION_KEY",
        "VLN_KERNEL_AUTHORIZATION_KEY_ID",
        "VLN_CARLA_EXEC_BRIDGE",
        "VLN_CARLA_EXEC_TOKEN",
        "VLN_CARLA_EXEC_TIMEOUT_MS",
    ):
        env.pop(name, None)
    return env


@contextmanager
def _host_with_bridge(bridge, *, signer: bool = True):
    env = _clean_env()
    if signer:
        env["VLN_KERNEL_AUTHORIZATION_KEY"] = E2E._TEST_KEY.decode("utf-8")
        env["VLN_KERNEL_AUTHORIZATION_KEY_ID"] = E2E._TEST_KEY_ID
    env["VLN_CARLA_EXEC_BRIDGE"] = bridge.endpoint
    env["VLN_CARLA_EXEC_TOKEN"] = bridge.token
    env["VLN_CARLA_EXEC_TIMEOUT_MS"] = "30000"
    client = HostClient([_host_exe()], env=env)
    client.start()
    try:
        yield client
    finally:
        client.close()


def _validator(response, request, intent, transaction):
    """Local stand-in for the fake module's missing correlation helper."""

    if response.request_id != request.request_id:
        return f"request_id mismatch {response.request_id!r}", None
    if not response.ok:
        return f"Kernel response is not ok: {response.error}", None
    if response.execution_status != "completed":
        return f"execution_status {response.execution_status!r}", None
    if response.output is None:
        return "Kernel output is missing", None
    output = json.loads(response.output)
    if output.get("request_id") != request.request_id:
        return "output request_id mismatch", None
    if output.get("intent_id") != intent.intent_id:
        return "output intent_id mismatch", None
    if output.get("target") != intent.target.to_object():
        return "output target mismatch", None
    if transaction is None:
        return "bridge transaction is missing", None
    if transaction.get("authorized") is not True:
        return "bridge did not authorize", None
    if transaction.get("handler_started") is not True:
        return "handler did not start", None
    if transaction.get("handler_finished") is not True:
        return "handler did not finish", None
    if transaction.get("status") != "completed":
        return f"transaction status {transaction.get('status')!r}", None
    vehicle = transaction.get("vehicle") or {}
    if vehicle.get("stopped") is not True:
        return "vehicle was not confirmed stopped", None
    return None, output


def _install_validator(module) -> None:
    module.nav01e._validate_kernel_correlation = _validator


def _spec(
    *, spec_id: str = "cap16-0305-exp", first_steer: float = 0.37,
    second_steer: float = -0.29,
) -> SteeringExperimentSpec:
    spec = SteeringExperimentSpec(
        spec_id=spec_id,
        description="CAP-16.03.05 driver integration",
        steps=(
            ExperimentStep("s0", first_steer, 0.15, 0.5, 0.1),
            ExperimentStep("s1", second_steer, 0.15, 0.5, 0.1),
        ),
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
        provenance={"source": "cap16-03-05-test"},
    )
    spec.validate()
    return spec


def _spec_path(tmp_path: Path, **kwargs) -> tuple[SteeringExperimentSpec, Path]:
    spec = _spec(**kwargs)
    path = tmp_path / f"{spec.spec_id}.json"
    write_spec(spec, path)
    return spec, path


def _configure_entry(entry04, session, ego, spec_path: Path):
    experiment = entry04.load_driver_experiment(str(spec_path))
    return entry04.capture_driver_configuration(
        experiment,
        session=session,
        ego=ego,
        carla_module=entry04.carla,
        fixed_dt=entry04.FIXED_DT,
        controller_parameters=entry04.ENTRY_CONTROLLER_PARAMETERS,
        run_id="cap16-0305-entry",
    )


def _configure_alignment(align03, session, ego, spec_path: Path):
    experiment = align03.load_driver_experiment(str(spec_path))
    return align03.capture_driver_configuration(
        experiment,
        session=session,
        ego=ego,
        carla_module=align03.carla,
        fixed_dt=align03.FIXED_DT,
        controller_parameters=align03.ALIGNMENT_CONTROLLER_PARAMETERS,
        run_id="cap16-0305-align",
    )


def _alignment_plan(target) -> SimpleNamespace:
    return SimpleNamespace(
        phase="FORWARD_TO_STAGING",
        max_sim_seconds=2.0,
        max_distance_m=2.0,
        end_pose=(
            target.reference_xy[0],
            target.reference_xy[1],
            target.reference_heading_rad,
        ),
        heading_target_rad=target.reference_heading_rad,
    )


def _schedule_steers(spec) -> list[float]:
    return [float(step.steer) for step in spec.steps]


def _distinct_step_ids(consumed) -> list[str]:
    ordered: list[str] = []
    for step_id, _steer in consumed:
        if step_id not in ordered:
            ordered.append(step_id)
    return ordered


def _assert_transaction_binding(transaction, experiment, session_id: str) -> None:
    assert transaction["authorization_verified"] is True
    assert transaction["experiment_id"] == experiment.experiment_id
    assert transaction["session_id"] == session_id
    assert transaction["context_revision"] == 0
    assert (
        transaction["schedule_digest"]
        == runtime.schedule_digest(experiment.spec)
    )


# ---------------------------------------------------------------------------
# Builder / binding unit checks (no host required)
# ---------------------------------------------------------------------------


def test_driver_builders_bind_spec_session_revision_and_vehicle_configuration(
    tmp_path,
) -> None:
    spec, spec_path = _spec_path(tmp_path, spec_id="cap16-0305-builder")
    with E2E._entry_scene() as (entry04, route, ego, session, boundary):
        entry04.SESSION_ID = "cap16-0305-builder-session"
        entry04.CONTEXT_REVISION = 0
        experiment = _configure_entry(entry04, session, ego, spec_path)
        assert experiment.configured is True

        intent = AgentIntent(
            intent_id="cap16-0305-builder-intent",
            target=Target(
                x=route.segments[0].target_x,
                y=route.segments[0].target_y,
                heading=route.segments[0].target_heading_rad,
            ),
        )
        materials = entry04.build_driver_request(
            experiment,
            intent=intent,
            request_id="cap16-0305-builder-request",
            session_id=entry04.SESSION_ID,
            context_revision=entry04.CONTEXT_REVISION,
        )

    payload = json.loads(materials.request.payload)
    assert payload["contract_version"] == "2"
    assert payload["intent_id"] == intent.intent_id
    assert payload["action"] == "parking.move"
    assert payload["target"] == intent.target.to_object()
    envelope = payload["experimental_authorization"]
    assert set(envelope) == {
        "schema_version",
        "experiment_id",
        "schedule_schema_version",
        "schedule_digest",
        "binding_digest",
    }
    assert envelope["experiment_id"] == experiment.experiment_id
    assert envelope["schedule_digest"] == runtime.schedule_digest(experiment.spec)
    assert envelope["binding_digest"] == materials.binding.compute_digest()

    assert materials.request.session_id == entry04.SESSION_ID
    assert materials.request.expected_context_revision == 0
    assert materials.expectation.session_id == entry04.SESSION_ID
    assert materials.expectation.context_revision == 0
    assert materials.expectation.schedule_digest == envelope["schedule_digest"]
    assert materials.expectation.binding_digest == envelope["binding_digest"]

    context = materials.context
    assert context["spec"] is experiment.spec
    assert context["vehicle_configuration"] == experiment.vehicle_configuration
    assert (
        runtime.configuration_digest(experiment.vehicle_configuration)
        == experiment.vehicle_configuration_hash
    )
    assert context["vehicle_configuration_hash"] == experiment.vehicle_configuration_hash
    assert context["binding_digest"] == envelope["binding_digest"]

    with pytest.raises(Exception):
        entry04.build_driver_request(
            experiment,
            intent=intent,
            request_id="cap16-0305-builder-request",
            session_id="",
            context_revision=0,
        )
    with pytest.raises(Exception):
        entry04.build_driver_request(
            experiment,
            intent=intent,
            request_id="cap16-0305-builder-request",
            session_id=entry04.SESSION_ID,
            context_revision=-1,
        )


def test_driver_calls_the_existing_envelope_context_and_request_builders(
    tmp_path, monkeypatch
) -> None:
    import vln.carla.experiment_driver as experiment_driver

    spec, spec_path = _spec_path(tmp_path, spec_id="cap16-0305-builders")
    with E2E._entry_scene() as (entry04, route, ego, session, boundary):
        entry04.SESSION_ID = "cap16-0305-builders-session"
        entry04.CONTEXT_REVISION = 0
        experiment = _configure_entry(entry04, session, ego, spec_path)
        intent = AgentIntent(
            intent_id="cap16-0305-builders-intent",
            target=Target(
                x=route.segments[0].target_x,
                y=route.segments[0].target_y,
                heading=route.segments[0].target_heading_rad,
            ),
        )

        calls: list[str] = []
        real_envelope = experiment_driver.runtime.build_experiment_envelope
        real_context = experiment_driver.runtime.build_experiment_context
        real_request = experiment_driver.build_experimental_request

        def wrapped_envelope(*args, **kwargs):
            calls.append("build_experiment_envelope")
            return real_envelope(*args, **kwargs)

        def wrapped_context(*args, **kwargs):
            calls.append("build_experiment_context")
            return real_context(*args, **kwargs)

        def wrapped_request(*args, **kwargs):
            calls.append("build_experimental_request")
            return real_request(*args, **kwargs)

        monkeypatch.setattr(
            experiment_driver.runtime,
            "build_experiment_envelope",
            wrapped_envelope,
        )
        monkeypatch.setattr(
            experiment_driver.runtime,
            "build_experiment_context",
            wrapped_context,
        )
        monkeypatch.setattr(
            experiment_driver, "build_experimental_request", wrapped_request
        )

        experiment_driver.build_driver_request(
            experiment,
            intent=intent,
            request_id="cap16-0305-builders-request",
            session_id=entry04.SESSION_ID,
            context_revision=0,
        )

    assert calls == [
        "build_experiment_envelope",
        "build_experimental_request",
        "build_experiment_context",
    ]


def test_register_driver_permit_registers_expectation_and_experiment_context(
    tmp_path,
) -> None:
    spec, spec_path = _spec_path(tmp_path, spec_id="cap16-0305-register")
    with E2E._entry_scene() as (entry04, route, ego, session, boundary):
        entry04.SESSION_ID = "cap16-0305-register-session"
        entry04.CONTEXT_REVISION = 0
        experiment = _configure_entry(entry04, session, ego, spec_path)
        intent = AgentIntent(
            intent_id="cap16-0305-register-intent",
            target=Target(
                x=route.segments[0].target_x,
                y=route.segments[0].target_y,
                heading=route.segments[0].target_heading_rad,
            ),
        )
        materials = entry04.build_driver_request(
            experiment,
            intent=intent,
            request_id="cap16-0305-register-request",
            session_id=entry04.SESSION_ID,
            context_revision=entry04.CONTEXT_REVISION,
        )
        captured: list = []
        handler = E2E._entry_handler(entry04, session, ego, captured)
        with E2E._bridge(handler) as bridge:
            context = entry04.register_driver_permit(
                bridge,
                materials,
                base_context={"kind": "segment"},
            )
            permit = bridge._permits[materials.request.request_id]

    assert permit.expected_authorization == materials.expectation
    assert permit.session_id == materials.expectation.session_id
    assert permit.context_revision == materials.expectation.context_revision
    assert permit.payload == materials.request.payload
    assert context["kind"] == "segment"
    assert context["experiment"]["spec"] is experiment.spec
    assert context["experiment"]["vehicle_configuration"] == (
        experiment.vehicle_configuration
    )


# ---------------------------------------------------------------------------
# Full Entry / Alignment driver paths through the real Host and Bridge
# ---------------------------------------------------------------------------


def test_entry_driver_accepts_spec_and_consumes_signed_schedule(tmp_path) -> None:
    spec, spec_path = _spec_path(tmp_path, spec_id="cap16-0305-entry")
    session_id = "cap16-0305-entry-session"
    with E2E._entry_scene() as (entry04, route, ego, session, boundary):
        entry04.SESSION_ID = session_id
        entry04.CONTEXT_REVISION = 0
        _install_validator(entry04)
        experiment = _configure_entry(entry04, session, ego, spec_path)
        captured: list = []
        handler = E2E._entry_handler(entry04, session, ego, captured)
        with E2E._bridge(handler) as bridge:
            with _host_with_bridge(bridge) as host:
                result = entry04._run_segment_via_kernel(
                    session=session,
                    ego=ego,
                    route=route,
                    segment=route.segments[0],
                    start_s=0.0,
                    budget=EntryBudget(),
                    host_client=host,
                    bridge=bridge,
                    round_index=1,
                    baseline_collisions=0,
                    collision_events=[],
                    experiment=experiment,
                )

    assert result["ok"] is True, result.get("error")
    assert captured and captured[0][1] is not None
    transaction = result["kernel"]["transaction"]
    _assert_transaction_binding(transaction, experiment, session_id)
    assert result["kernel"]["experimental_authorization"]["schedule_digest"] == (
        runtime.schedule_digest(spec)
    )

    applied = [command["steer"] for command in boundary.commands]
    assert _schedule_steers(spec) == [0.37, -0.29]
    assert 0.37 in applied and -0.29 in applied
    records = transaction["vehicle"]["records"]
    consumed = [
        (record["command"]["experiment_step_id"], record["command"]["steer"])
        for record in records
        if record.get("command", {}).get("steer_source") == "experiment_schedule"
    ]
    assert consumed
    assert _distinct_step_ids(consumed) == ["s0", "s1"]
    assert {steer for _, steer in consumed} == {0.37, -0.29}
    assert entry04.CONTEXT_REVISION == 1


def test_alignment_driver_accepts_spec_and_consumes_signed_schedule(
    tmp_path,
) -> None:
    spec, spec_path = _spec_path(tmp_path, spec_id="cap16-0305-align")
    session_id = "cap16-0305-align-session"
    with E2E._alignment_scene() as (
        align03, target, _plan, ego, session, boundary
    ):
        align03.SESSION_ID = session_id
        align03.CONTEXT_REVISION = 0
        _install_validator(align03)
        plan = _alignment_plan(target)
        experiment = _configure_alignment(align03, session, ego, spec_path)
        captured: list = []
        handler = E2E._alignment_handler(align03, session, ego, captured)
        with E2E._bridge(handler) as bridge:
            with _host_with_bridge(bridge) as host:
                result = align03._run_round_via_kernel(
                    session=session,
                    ego=ego,
                    target=target,
                    plan=plan,
                    host_client=host,
                    bridge=bridge,
                    round_index=1,
                    baseline_collisions=0,
                    collision_events=[],
                    experiment=experiment,
                )

    assert result["ok"] is True, result.get("error")
    assert captured and captured[0][1] is not None
    transaction = result["kernel"]["transaction"]
    _assert_transaction_binding(transaction, experiment, session_id)
    applied = [command["steer"] for command in boundary.commands]
    assert 0.37 in applied and -0.29 in applied
    records = transaction["vehicle"]["records"]
    consumed = [
        (record["command"]["experiment_step_id"], record["command"]["steer"])
        for record in records
        if record.get("command", {}).get("steer_source") == "experiment_schedule"
    ]
    assert consumed
    assert _distinct_step_ids(consumed) == ["s0", "s1"]
    assert {steer for _, steer in consumed} == {0.37, -0.29}
    assert align03.CONTEXT_REVISION == 1


# ---------------------------------------------------------------------------
# Rejections before vehicle commands
# ---------------------------------------------------------------------------


def test_missing_host_signer_is_rejected_before_vehicle_commands(tmp_path) -> None:
    spec, spec_path = _spec_path(tmp_path, spec_id="cap16-0305-no-signer")
    with E2E._entry_scene() as (entry04, route, ego, session, boundary):
        entry04.SESSION_ID = "cap16-0305-no-signer-session"
        entry04.CONTEXT_REVISION = 0
        _install_validator(entry04)
        experiment = _configure_entry(entry04, session, ego, spec_path)
        captured: list = []
        handler = E2E._entry_handler(entry04, session, ego, captured)
        with E2E._bridge(handler) as bridge:
            with _host_with_bridge(bridge, signer=False) as host:
                result = entry04._run_segment_via_kernel(
                    session=session,
                    ego=ego,
                    route=route,
                    segment=route.segments[0],
                    start_s=0.0,
                    budget=EntryBudget(),
                    host_client=host,
                    bridge=bridge,
                    round_index=1,
                    baseline_collisions=0,
                    collision_events=[],
                    experiment=experiment,
                )

    assert result["ok"] is False
    assert "not ok" in result["error"] or "authorization" in result["error"]
    assert boundary.commands == []
    assert captured == []


def test_unavailable_host_is_rejected_before_vehicle_commands(tmp_path) -> None:
    spec, spec_path = _spec_path(tmp_path, spec_id="cap16-0305-no-host")
    with E2E._entry_scene() as (entry04, route, ego, session, boundary):
        entry04.SESSION_ID = "cap16-0305-no-host-session"
        entry04.CONTEXT_REVISION = 0
        _install_validator(entry04)
        experiment = _configure_entry(entry04, session, ego, spec_path)
        captured: list = []
        handler = E2E._entry_handler(entry04, session, ego, captured)
        with E2E._bridge(handler) as bridge:
            host = HostClient([str(tmp_path / "missing-kernel-host")])
            try:
                result = entry04._run_segment_via_kernel(
                    session=session,
                    ego=ego,
                    route=route,
                    segment=route.segments[0],
                    start_s=0.0,
                    budget=EntryBudget(),
                    host_client=host,
                    bridge=bridge,
                    round_index=1,
                    baseline_collisions=0,
                    collision_events=[],
                    experiment=experiment,
                )
            finally:
                host.close()

    assert result["ok"] is False
    assert boundary.commands == []
    assert captured == []


def test_invalid_spec_is_rejected_before_vehicle_commands(tmp_path) -> None:
    bad_spec = tmp_path / "bad-spec.json"
    bad_spec.write_text("{not json", encoding="utf-8")
    with E2E._entry_scene() as (entry04, route, ego, session, boundary):
        entry04.SESSION_ID = "cap16-0305-invalid-spec"
        entry04.CONTEXT_REVISION = 0
        with pytest.raises(Exception):
            entry04.load_driver_experiment(str(bad_spec))
        assert boundary.commands == []

    with E2E._alignment_scene() as (
        align03, target, _plan, ego, session, boundary
    ):
        align03.SESSION_ID = "cap16-0305-invalid-spec-align"
        align03.CONTEXT_REVISION = 0
        with pytest.raises(Exception):
            align03.load_driver_experiment(str(bad_spec))
        assert boundary.commands == []


def test_entry_cli_rejects_invalid_spec_before_carla(tmp_path) -> None:
    bad_spec = tmp_path / "bad-cli-spec.json"
    bad_spec.write_text("{}", encoding="utf-8")
    out_dir = tmp_path / "out"
    with A02._load_script(
        "cap16_0305_entry_cli", E2E.SCRIPTS / "carla_cap07b04_entry.py"
    ) as entry04:
        entry04.SESSION_ID = "cap16-0305-cli"
        entry04.CONTEXT_REVISION = 0
        code = entry04.main(
            [
                "--experiment-spec",
                str(bad_spec),
                "--output-dir",
                str(out_dir),
            ],
            runtime={},
        )
    assert code == 4
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["status"] == "ENTRY_REJECTED"
    assert "experiment" in result["error"].lower() or "step" in result["error"].lower()


def test_entry_cli_accepts_valid_spec_before_missing_artifacts(
    tmp_path, monkeypatch
) -> None:
    monkeypatch.setenv(
        "VLN_KERNEL_AUTHORIZATION_KEY", E2E._TEST_KEY.decode("utf-8")
    )
    monkeypatch.setenv("VLN_KERNEL_AUTHORIZATION_KEY_ID", E2E._TEST_KEY_ID)
    spec, spec_path = _spec_path(tmp_path, spec_id="cap16-0305-cli-valid")
    out_dir = tmp_path / "out-valid"
    with A02._load_script(
        "cap16_0305_entry_cli_valid", E2E.SCRIPTS / "carla_cap07b04_entry.py"
    ) as entry04:
        entry04.SESSION_ID = "cap16-0305-cli-valid"
        entry04.CONTEXT_REVISION = 0
        code = entry04.main(
            [
                "--experiment-spec",
                str(spec_path),
                "--binding-json",
                str(tmp_path / "missing-binding.json"),
                "--output-dir",
                str(out_dir),
            ],
            runtime={},
        )
    assert code == 4
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["experiment"]["experiment_id"] == spec.spec_id
    assert result["experiment"]["session_id"] == "cap16-0305-cli-valid"
    assert result["experiment"]["context_revision"] == 0
    assert result["experiment"]["schedule_digest"] == runtime.schedule_digest(spec)


def test_alignment_cli_accepts_valid_spec_before_missing_artifacts(
    tmp_path, monkeypatch
) -> None:
    monkeypatch.setenv(
        "VLN_KERNEL_AUTHORIZATION_KEY", E2E._TEST_KEY.decode("utf-8")
    )
    monkeypatch.setenv("VLN_KERNEL_AUTHORIZATION_KEY_ID", E2E._TEST_KEY_ID)
    spec, spec_path = _spec_path(tmp_path, spec_id="cap16-0305-cli-align-valid")
    out_dir = tmp_path / "out-align-valid"
    with A02._load_script(
        "cap16_0305_align_cli_valid",
        E2E.SCRIPTS / "carla_cap07b03_align.py",
        nav_constants=True,
    ) as align03:
        align03.SESSION_ID = "cap16-0305-cli-align-valid"
        align03.CONTEXT_REVISION = 0
        code = align03.main(
            [
                "--experiment-spec",
                str(spec_path),
                "--approach-result",
                str(tmp_path / "missing-approach.json"),
                "--output-dir",
                str(out_dir),
            ],
            runtime={},
        )
    assert code == 4
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["experiment"]["experiment_id"] == spec.spec_id
    assert result["experiment"]["session_id"] == "cap16-0305-cli-align-valid"
    assert result["experiment"]["context_revision"] == 0


def test_alignment_cli_rejects_invalid_spec_before_carla(tmp_path) -> None:
    bad_spec = tmp_path / "bad-cli-spec-align.json"
    bad_spec.write_text("{}", encoding="utf-8")
    out_dir = tmp_path / "out-align"
    with A02._load_script(
        "cap16_0305_align_cli",
        E2E.SCRIPTS / "carla_cap07b03_align.py",
        nav_constants=True,
    ) as align03:
        align03.SESSION_ID = "cap16-0305-cli-align"
        align03.CONTEXT_REVISION = 0
        code = align03.main(
            [
                "--experiment-spec",
                str(bad_spec),
                "--output-dir",
                str(out_dir),
            ],
            runtime={},
        )
    assert code == 4
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["status"] == "ALIGNMENT_REJECTED"


# ---------------------------------------------------------------------------
# v1 compatibility and no-bypass
# ---------------------------------------------------------------------------


def test_v1_driver_path_does_not_consume_experiment_schedule(tmp_path) -> None:
    with E2E._entry_scene() as (entry04, route, ego, session, boundary):
        entry04.SESSION_ID = "cap16-0305-v1-session"
        entry04.CONTEXT_REVISION = 0
        _install_validator(entry04)
        captured: list = []
        handler = E2E._entry_handler(entry04, session, ego, captured)
        with E2E._bridge(handler) as bridge:
            with _host_with_bridge(bridge) as host:
                result = entry04._run_segment_via_kernel(
                    session=session,
                    ego=ego,
                    route=route,
                    segment=route.segments[0],
                    start_s=0.0,
                    budget=EntryBudget(),
                    host_client=host,
                    bridge=bridge,
                    round_index=1,
                    baseline_collisions=0,
                    collision_events=[],
                    experiment=None,
                )

    assert result["ok"] is True, result.get("error")
    assert captured and captured[0][1] is None
    assert result["kernel"]["experimental_authorization"] is None
    transaction = result["kernel"]["transaction"]
    assert transaction["authorization_verified"] is False
    assert boundary.commands
    applied = {command["steer"] for command in boundary.commands}
    assert 0.37 not in applied and -0.29 not in applied


def test_experimental_permit_cannot_be_satisfied_by_v1_request(tmp_path) -> None:
    spec, spec_path = _spec_path(tmp_path, spec_id="cap16-0305-no-bypass")
    with E2E._entry_scene() as (entry04, route, ego, session, boundary):
        entry04.SESSION_ID = "cap16-0305-no-bypass-session"
        entry04.CONTEXT_REVISION = 0
        experiment = _configure_entry(entry04, session, ego, spec_path)
        intent = AgentIntent(
            intent_id="cap16-0305-no-bypass-intent",
            target=Target(
                x=route.segments[0].target_x,
                y=route.segments[0].target_y,
                heading=route.segments[0].target_heading_rad,
            ),
        )
        materials = entry04.build_driver_request(
            experiment,
            intent=intent,
            request_id="cap16-0305-no-bypass-request",
            session_id=entry04.SESSION_ID,
            context_revision=entry04.CONTEXT_REVISION,
        )
        captured: list = []
        handler = E2E._entry_handler(entry04, session, ego, captured)
        with E2E._bridge(handler) as bridge:
            entry04.register_driver_permit(
                bridge, materials, base_context={"kind": "segment"}
            )
            v1_request = build_request(
                intent,
                request_id=materials.request.request_id,
                session_id=entry04.SESSION_ID,
                expected_context_revision=0,
            )
            response = E2E._send(
                bridge,
                E2E._bridge_request(
                    v1_request.payload,
                    None,
                    request_id=materials.request.request_id,
                    intent_id=intent.intent_id,
                    session_id=entry04.SESSION_ID,
                ),
            )

    assert response["status"] == "rejected"
    assert "experimental_authorization_missing" in response["reason"]
    assert boundary.commands == []
    assert captured == []


def test_driver_replaced_schedule_context_is_rejected_before_commands(
    tmp_path,
) -> None:
    spec, spec_path = _spec_path(tmp_path, spec_id="cap16-0305-schedule")
    replaced_spec = _spec(
        spec_id="cap16-0305-schedule", first_steer=-0.37, second_steer=0.29
    )
    with E2E._entry_scene() as (entry04, route, ego, session, boundary):
        entry04.SESSION_ID = "cap16-0305-schedule-session"
        entry04.CONTEXT_REVISION = 0
        experiment = _configure_entry(entry04, session, ego, spec_path)
        intent = AgentIntent(
            intent_id="cap16-0305-schedule-intent",
            target=Target(
                x=route.segments[0].target_x,
                y=route.segments[0].target_y,
                heading=route.segments[0].target_heading_rad,
            ),
        )
        materials = entry04.build_driver_request(
            experiment,
            intent=intent,
            request_id="cap16-0305-schedule-request",
            session_id=entry04.SESSION_ID,
            context_revision=0,
        )
        assert replaced_spec.spec_id == experiment.spec.spec_id
        materials.context["spec"] = replaced_spec
        captured: list = []
        handler = E2E._entry_handler(entry04, session, ego, captured)
        with E2E._bridge(handler) as bridge:
            entry04.register_driver_permit(
                bridge,
                materials,
                base_context={
                    "kind": "segment",
                    "route": route,
                    "segment": route.segments[0],
                    "start_s": 0.0,
                    "budget": EntryBudget(),
                    "baseline_collisions": 0,
                    "collision_events": [],
                },
            )
            with _host_with_bridge(bridge) as host:
                response = host.send(materials.request)
            transaction = bridge.get_transaction(materials.request.request_id)

    assert response.ok is False
    assert transaction["status"] == "rejected"
    assert "schedule_digest" in transaction["reason"]
    assert boundary.commands == []
    assert captured == []


def test_driver_changed_vehicle_configuration_is_rejected_before_commands(
    tmp_path,
) -> None:
    spec, spec_path = _spec_path(tmp_path, spec_id="cap16-0305-config")
    with E2E._entry_scene() as (entry04, route, ego, session, boundary):
        entry04.SESSION_ID = "cap16-0305-config-session"
        entry04.CONTEXT_REVISION = 0
        experiment = _configure_entry(entry04, session, ego, spec_path)
        intent = AgentIntent(
            intent_id="cap16-0305-config-intent",
            target=Target(
                x=route.segments[0].target_x,
                y=route.segments[0].target_y,
                heading=route.segments[0].target_heading_rad,
            ),
        )
        materials = entry04.build_driver_request(
            experiment,
            intent=intent,
            request_id="cap16-0305-config-request",
            session_id=entry04.SESSION_ID,
            context_revision=0,
        )
        changed_config = {"map_name": "Carla/Maps/Other", "note": "changed"}
        materials.context["vehicle_configuration"] = changed_config
        materials.context["vehicle_configuration_hash"] = (
            runtime.configuration_digest(changed_config)
        )
        captured: list = []
        handler = E2E._entry_handler(entry04, session, ego, captured)
        with E2E._bridge(handler) as bridge:
            entry04.register_driver_permit(
                bridge,
                materials,
                base_context={
                    "kind": "segment",
                    "route": route,
                    "segment": route.segments[0],
                    "start_s": 0.0,
                    "budget": EntryBudget(),
                    "baseline_collisions": 0,
                    "collision_events": [],
                },
            )
            with _host_with_bridge(bridge) as host:
                response = host.send(materials.request)
            transaction = bridge.get_transaction(materials.request.request_id)

    assert response.ok is False
    assert transaction["status"] == "rejected"
    assert "binding_digest" in transaction["reason"]
    assert boundary.commands == []
    assert captured == []


def test_entry_terminal_phase_refuses_experiment_mode(tmp_path) -> None:
    spec, spec_path = _spec_path(tmp_path, spec_id="cap16-0305-terminal")
    with E2E._entry_scene() as (entry04, route, ego, session, boundary):
        entry04.SESSION_ID = "cap16-0305-terminal-session"
        entry04.CONTEXT_REVISION = 0
        experiment = _configure_entry(entry04, session, ego, spec_path)
        result = entry04._run_terminal_phase_via_kernel(
            session=session,
            ego=ego,
            route=route,
            plan=SimpleNamespace(),
            config=SimpleNamespace(),
            budget=EntryBudget(),
            host_client=None,
            bridge=None,
            round_index=1,
            baseline_collisions=0,
            collision_events=[],
            experiment=experiment,
        )

    assert result["ok"] is False
    assert result["kernel"]["called"] is False
    assert result["kernel"]["reason"] == "experiment_terminal_phase_unsupported"
    assert boundary.commands == []