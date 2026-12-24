"""CAP-16.03.06-03-02A offline production-integration tests.

Everything here is offline: no CARLA server, Kernel session, permit, HMAC token
or host process is created. The production Entry loop is exercised with the
established fake-CARLA harness; the command boundary is the real
``entry_segment_command`` call the handler makes.
"""

from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import experiment_integration as integration
from vln.carla import steering_experiment as experiment
from vln.carla import steering_experiment_runtime as runtime
from vln.parking.entry import EntryBudget

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"
CONFIG = (
    REPO_ROOT
    / "configs"
    / "cap16_03_06_03_02a_three_step_steering_experiment.json"
)

_TEST_CONFIG = {"map_name": "Carla/Maps/Test", "note": "offline-config"}
_TEST_TARGET = {"x": -4.0, "y": -20.0, "heading": 0.0}
_TEST_ENV = {
    "VLN_KERNEL_AUTHORIZATION_KEY": "k" * 32,
    "VLN_KERNEL_AUTHORIZATION_KEY_ID": "cap16-0306-test-kid",
}


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


A02 = _load_module(
    "cap16_0306_fake_carla",
    REPO_ROOT / "tests" / "vln" / "test_cap16_02_03_02a02_steering_telemetry.py",
)


def _stop_conditions() -> dict[str, bool]:
    return {
        "collision": True,
        "boundary_clearance": True,
        "obstacle_clearance": True,
        "safety_stop": True,
        "operator_abort": True,
        "time_limit": True,
        "distance_limit": True,
    }


def _spec(
    count: int = 3,
    *,
    speed_cap_mps: float = 0.15,
    duration_s: float = 1.0,
    distance_m: float = 0.15,
) -> experiment.SteeringExperimentSpec:
    steps = tuple(
        experiment.ExperimentStep(
            f"s{index}",
            steer=(-0.3, 0.0, 0.3)[index % 3],
            speed_cap_mps=speed_cap_mps,
            max_sim_seconds=duration_s,
            max_distance_m=distance_m,
        )
        for index in range(count)
    )
    spec = experiment.SteeringExperimentSpec(
        spec_id=f"cap16-0306-{count}step",
        description="offline three-step integration",
        steps=steps,
        dt_s=0.05,
        stop_conditions=_stop_conditions(),
        provenance={"source": "cap16-0306-test"},
    )
    spec.validate()
    return spec


def _authorized_runtime(spec=None) -> runtime.SteeringExperimentRuntime:
    spec = spec or _spec()
    binding = runtime.build_binding(
        spec,
        experiment_id=spec.spec_id,
        vehicle_configuration=_TEST_CONFIG,
        vehicle_configuration_hash=runtime.configuration_digest(_TEST_CONFIG),
        session_id="cap16-0306-session",
        intent_id="cap16-0306-intent",
        request_id="cap16-0306-request",
        target=_TEST_TARGET,
        authority=runtime.REQUIRED_AUTHORITY,
    )
    authorization = runtime.verify_experiment_authorization(
        binding,
        spec,
        vehicle_configuration=_TEST_CONFIG,
        session_id="cap16-0306-session",
        intent_id="cap16-0306-intent",
        request_id="cap16-0306-request",
        target=_TEST_TARGET,
        authorization_authority=runtime.REQUIRED_AUTHORITY,
        authorized_binding_digest=binding.compute_digest(),
        authorization_signature_verified=True,
    )
    assert authorization["authorized"] is True
    return runtime.build_runtime(spec, binding, authorization)


def _signer_host(tmp_path: Path, *, signer: bool = True) -> Path:
    host = tmp_path / "kernel_host"
    markers = b""
    if signer:
        markers = (
            b"Kernel authorization signer configured\n"
            b"no Kernel authorization signer is configured\n"
        )
    host.write_bytes(b"#!/bin/false\n" + markers)
    host.chmod(0o755)
    return host


# ---------------------------------------------------------------------------
# Signer-capable Host selection
# ---------------------------------------------------------------------------


def test_explicit_signer_host_is_selected_without_fallback(tmp_path) -> None:
    host = _signer_host(tmp_path)
    selection = integration.select_experiment_host(
        _spec(), explicit_host=str(host), env=_TEST_ENV
    )
    metadata = selection.to_metadata()
    assert selection.selected_host == str(host.resolve())
    assert selection.signer_capability_verified is True
    assert metadata["legacy_host_fallback"] is False
    assert metadata["authorization_key_id"] == _TEST_ENV[
        "VLN_KERNEL_AUTHORIZATION_KEY_ID"
    ]
    assert "k" * 32 not in str(metadata)


def test_missing_explicit_experiment_host_is_rejected(tmp_path) -> None:
    with pytest.raises(integration.ExperimentIntegrationError):
        integration.select_experiment_host(
            _spec(), explicit_host=None, env=_TEST_ENV
        )


def test_missing_authorization_configuration_uses_local_signer(tmp_path) -> None:
    host = _signer_host(tmp_path)
    selection = integration.select_experiment_host(
        _spec(), explicit_host=str(host), env={}
    )
    assert selection.authorization_configured is True
    assert selection.authorization_key_id.startswith("vln-local-")
    assert selection.signer_capability_verified is True


def test_invalid_authorization_configuration_is_rejected(tmp_path) -> None:
    host = _signer_host(tmp_path)
    with pytest.raises(
        integration.ExperimentIntegrationError,
        match="EXPERIMENT_AUTHORIZATION_CONFIG_INVALID",
    ):
        integration.select_experiment_host(
            _spec(),
            explicit_host=str(host),
            env={"VLN_KERNEL_AUTHORIZATION_KEY": "k" * 32},
        )


def test_legacy_unsigned_host_is_rejected(tmp_path) -> None:
    host = _signer_host(tmp_path, signer=False)
    with pytest.raises(
        integration.ExperimentIntegrationError,
        match="EXPERIMENT_HOST_NOT_SIGNER_CAPABLE",
    ):
        integration.select_experiment_host(
            _spec(), explicit_host=str(host), env=_TEST_ENV
        )


def test_non_executable_host_is_rejected(tmp_path) -> None:
    host = _signer_host(tmp_path)
    host.chmod(0o644)
    with pytest.raises(
        integration.ExperimentIntegrationError,
        match="EXPERIMENT_HOST_NOT_EXECUTABLE",
    ):
        integration.select_experiment_host(
            _spec(), explicit_host=str(host), env=_TEST_ENV
        )


# ---------------------------------------------------------------------------
# Effective speed cap
# ---------------------------------------------------------------------------


def test_effective_cap_is_the_minimum_of_production_and_experiment() -> None:
    assert integration.effective_speed_cap(0.35, 0.15) == pytest.approx(0.15)
    assert integration.effective_speed_cap(0.15, 0.15) == pytest.approx(0.15)
    assert integration.effective_speed_cap(0.10, 0.35) == pytest.approx(0.10)


@pytest.mark.parametrize("bad", [None, 0.0, -0.1, math.nan, math.inf, True, "x"])
def test_missing_or_invalid_experiment_cap_fails_closed(bad) -> None:
    with pytest.raises(integration.ExperimentIntegrationError):
        integration.effective_speed_cap(0.35, bad)


# ---------------------------------------------------------------------------
# Three-step configuration and segment budget
# ---------------------------------------------------------------------------


def test_three_step_config_is_valid_and_fits_the_production_segment() -> None:
    spec = experiment.load_spec(CONFIG)
    lifecycle = integration.validate_experiment_lifecycle(spec)
    assert lifecycle["step_count"] == 3
    assert lifecycle["one_entry_segment"] is True
    assert lifecycle["one_runtime_instance"] is True
    assert lifecycle["runtime_reset_between_steps"] is False

    budget = integration.validate_experiment_schedule(
        spec,
        segment_length_m=1.0,
        max_segment_sim_seconds=40.0,
        max_segment_distance_m=4.2,
        production_speed_cap_mps=0.35,
        require_step_count=integration.EXPERIMENT_STEP_COUNT,
    )
    assert budget["one_segment"] is True
    assert budget["production_limits_relaxed"] is False
    assert budget["time_headroom_s"] > 0
    assert budget["distance_headroom_m"] > 0
    assert {
        step["effective_speed_cap_mps"] for step in budget["steps"]
    } == {0.15}


def test_lifecycle_rejects_a_non_three_step_schedule() -> None:
    with pytest.raises(
        integration.ExperimentIntegrationError,
        match="EXPERIMENT_STEP_COUNT_MISMATCH",
    ):
        integration.validate_experiment_lifecycle(_spec(4))


def test_segment_time_budget_exceeded_is_rejected() -> None:
    with pytest.raises(
        integration.ExperimentIntegrationError,
        match="SEGMENT_TIME_BUDGET_EXCEEDED",
    ):
        integration.validate_experiment_schedule(
            _spec(),
            segment_length_m=1.0,
            max_segment_sim_seconds=2.0,
            production_speed_cap_mps=0.35,
        )


def test_segment_distance_budget_exceeded_is_rejected() -> None:
    with pytest.raises(
        integration.ExperimentIntegrationError,
        match="SEGMENT_DISTANCE_BUDGET_EXCEEDED",
    ):
        integration.validate_experiment_schedule(
            _spec(),
            segment_length_m=0.30,
            max_segment_sim_seconds=40.0,
            production_speed_cap_mps=0.35,
        )


# ---------------------------------------------------------------------------
# Runtime lifecycle: one instance, step index 0 -> 1 -> 2
# ---------------------------------------------------------------------------


def test_one_runtime_progresses_zero_one_two_without_reset() -> None:
    instance = _authorized_runtime()
    seen: list[tuple[int, str, float]] = []
    for elapsed in (0.0, 0.5, 1.0, 1.5, 2.0, 2.5):
        decision = instance.observe(elapsed, 0.0)
        assert decision.done is False
        assert decision.speed_cap_mps == pytest.approx(0.15)
        seen.append(
            (decision.step_index, decision.step_id, decision.speed_cap_mps)
        )
    assert [item[0] for item in seen] == [0, 0, 1, 1, 2, 2]
    assert [item[1] for item in seen] == [
        "s0",
        "s0",
        "s1",
        "s1",
        "s2",
        "s2",
    ]
    done = instance.observe(3.0, 0.0)
    assert done.done is True
    assert done.done_reason == "experiment_complete"
    assert done.speed_cap_mps is None


# ---------------------------------------------------------------------------
# Actual command-generation boundary
# ---------------------------------------------------------------------------


def _run_entry(entry04, *, production_cap: float):
    route = A02._entry_route()
    ego = A02._TickEgo(None, x=-4.0, y=-20.0, yaw_deg=180.0, dx=-0.05, dy=0.0)
    world = A02._TickWorld(ego)
    ego.world = world
    session = A02._TickSession(ego)
    instance = _authorized_runtime()
    captured_caps: list[float] = []
    real_command = entry04.entry_segment_command

    def wrapped(route, segment, **kwargs):
        captured_caps.append(float(kwargs["speed_cap_mps"]))
        return real_command(route, segment, **kwargs)

    entry04.entry_segment_command = wrapped
    try:
        result = entry04._drive_entry_segment(
            session,
            ego,
            route,
            route.segments[0],
            start_s=0.0,
            budget=EntryBudget(max_segments=1, speed_cap_mps=production_cap),
            baseline_collisions=0,
            collision_events=[],
            experiment=instance,
        )
    finally:
        entry04.entry_segment_command = real_command
    return result, captured_caps


@pytest.mark.parametrize(
    "production_cap, expected",
    [(0.35, 0.15), (0.15, 0.15), (0.10, 0.10)],
)
def test_command_generation_uses_the_effective_cap(
    production_cap, expected
) -> None:
    with A02._load_script(
        "cap16_0306_entry", SCRIPTS / "carla_cap07b04_entry.py"
    ) as entry04:
        result, caps = _run_entry(entry04, production_cap=production_cap)

    assert result["status"] == "completed"
    assert caps, "the production command generator must run"
    assert all(cap <= expected + 1e-9 for cap in caps)
    commands = [
        record["command"]
        for record in result["records"]
        if record.get("command", {}).get("steer_source")
        == "experiment_schedule"
    ]
    assert commands
    for command in commands:
        assert command["production_speed_cap_mps"] == pytest.approx(
            production_cap
        )
        assert command["experiment_speed_cap_mps"] == pytest.approx(0.15)
        assert command["effective_speed_cap_mps"] == pytest.approx(expected)
        assert command["speed_cap_mps"] <= expected + 1e-9


def test_missing_experiment_cap_brakes_before_any_experiment_command() -> None:
    spec = _spec()

    class _MissingCapExperiment:
        executable = True
        spec = None
        experiment_id = "cap16-0306-missing-cap"
        binding = SimpleNamespace(
            request_id="cap16-0306-request",
            session_id="cap16-0306-session",
            vehicle_configuration_hash="config-hash",
        )

        def observe(self, elapsed_s, travelled_m):
            return runtime.StepDecision(
                0, "s0", 0.0, None, 0.0, 0.0, False, None
            )

        def telemetry_tags(self, decision=None):
            return {"tag_status": "COMPLETE"}

        def request_abort(self):
            pass

    missing_cap_experiment = _MissingCapExperiment()
    missing_cap_experiment.spec = spec

    with A02._load_script(
        "cap16_0306_entry_missing_cap",
        SCRIPTS / "carla_cap07b04_entry.py",
    ) as entry04:
        route = A02._entry_route()
        ego = A02._TickEgo(
            None, x=-4.0, y=-20.0, yaw_deg=180.0, dx=-0.05, dy=0.0
        )
        world = A02._TickWorld(ego)
        ego.world = world
        session = A02._TickSession(ego)
        result = entry04._drive_entry_segment(
            session,
            ego,
            route,
            route.segments[0],
            start_s=0.0,
            budget=EntryBudget(max_segments=1),
            baseline_collisions=0,
            collision_events=[],
            experiment=missing_cap_experiment,
        )

    assert result["status"] == "failed"
    assert result["stop_reason"] == "controller_exception"
    assert result["safety_stop"] is True
    assert not [
        record
        for record in result["records"]
        if record.get("command", {}).get("steer_source")
        == "experiment_schedule"
    ]
    assert ego.controls
    assert ego.controls[-1].brake == 1.0
    assert ego.controls[-1].throttle == 0.0


# ---------------------------------------------------------------------------
# Live Session Owner: opt-in experiment mode, no legacy fallback
# ---------------------------------------------------------------------------


def test_live_session_owner_requires_a_dedicated_experiment_host() -> None:
    with A02._load_script(
        "cap16_0306_live_no_host",
        SCRIPTS / "carla_cap08c02_live_parking.py",
    ) as live:
        with pytest.raises(SystemExit, match="experiment mode rejected"):
            live.main(["--experiment-spec", str(CONFIG)])


def test_live_session_owner_rejects_an_unsigned_experiment_host(
    tmp_path, monkeypatch
) -> None:
    monkeypatch.setenv(
        "VLN_KERNEL_AUTHORIZATION_KEY",
        _TEST_ENV["VLN_KERNEL_AUTHORIZATION_KEY"],
    )
    monkeypatch.setenv(
        "VLN_KERNEL_AUTHORIZATION_KEY_ID",
        _TEST_ENV["VLN_KERNEL_AUTHORIZATION_KEY_ID"],
    )
    host = _signer_host(tmp_path, signer=False)
    with A02._load_script(
        "cap16_0306_live_unsigned",
        SCRIPTS / "carla_cap08c02_live_parking.py",
    ) as live:
        with pytest.raises(SystemExit, match="NOT_SIGNER_CAPABLE"):
            live.main(
                [
                    "--experiment-spec",
                    str(CONFIG),
                    "--experiment-kernel-host",
                    str(host),
                ]
            )


def test_live_session_owner_rejects_invalid_authorization_configuration(
    tmp_path, monkeypatch
) -> None:
    monkeypatch.setenv(
        "VLN_KERNEL_AUTHORIZATION_KEY",
        _TEST_ENV["VLN_KERNEL_AUTHORIZATION_KEY"],
    )
    monkeypatch.delenv("VLN_KERNEL_AUTHORIZATION_KEY_ID", raising=False)
    host = _signer_host(tmp_path)
    with A02._load_script(
        "cap16_0306_live_invalid_keys",
        SCRIPTS / "carla_cap08c02_live_parking.py",
    ) as live:
        with pytest.raises(SystemExit, match="CONFIG_INVALID"):
            live.main(
                [
                    "--experiment-spec",
                    str(CONFIG),
                    "--experiment-kernel-host",
                    str(host),
                ]
            )


def test_experiment_arguments_without_spec_are_rejected() -> None:
    with A02._load_script(
        "cap16_0306_live_half_mode",
        SCRIPTS / "carla_cap08c02_live_parking.py",
    ) as live:
        with pytest.raises(SystemExit, match="require.*--experiment-spec"):
            live.main(["--experiment-id", "cap16-0306-half"])