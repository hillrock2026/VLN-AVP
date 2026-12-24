"""Development/Planning, Simulation Development and Production Execution boundaries.

Offline tests only: no CARLA server, Kernel Host, Session, Permit, HMAC or
vehicle motion is created.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla.authorization import (
    authorization_config_environment,
    load_authorization_config_from_env,
    resolve_local_authorization_config,
)
from vln.runtime_mode import (
    DeploymentAuthorizationRequired,
    RunMode,
    RunModeError,
    motion_capability,
    non_production_evidence_reason,
    production_dispatch_decision,
    require_production_authorization,
    resolve_run_mode,
    runtime_policy_for_mode,
    tagged_evidence_scope,
    verify_signer_capable_host,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"
VALID_KEY = "hex:" + "ab" * 32


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def test_development_and_simulation_do_not_require_deployment_authorization():
    for mode in (
        RunMode.DEVELOPMENT_PLANNING,
        RunMode.SIMULATION_DEVELOPMENT,
    ):
        policy = runtime_policy_for_mode(mode, env={})
        assert policy.is_development_or_simulation is True
        assert policy.requires_deployment_authorization is False
        assert policy.allows_kernel_session is False
        assert policy.allows_parking_move is False
        assert policy.production_evidence_allowed is False
        assert require_production_authorization(mode, env={}) is None
        metadata = policy.to_metadata()
        assert metadata["run_mode"] == mode
        assert metadata["allows_parking_move"] is False
        assert metadata["production_evidence_allowed"] is False


def test_default_mode_stays_production_and_never_auto_downgrades():
    assert resolve_run_mode(None, env={}) == RunMode.PRODUCTION_EXECUTION
    assert resolve_run_mode("", env={}) == RunMode.PRODUCTION_EXECUTION
    with pytest.raises(RunModeError):
        resolve_run_mode("development", env={})
    with pytest.raises(RunModeError):
        resolve_run_mode("production", env={})
    policy = runtime_policy_for_mode(RunMode.PRODUCTION_EXECUTION, env={})
    assert policy.requires_deployment_authorization is True
    assert policy.allows_parking_move is True


def test_production_execution_requires_valid_deployment_authorization():
    local_key, local_key_id = require_production_authorization(
        RunMode.PRODUCTION_EXECUTION, env={}
    )
    assert len(local_key) >= 32
    assert local_key_id.startswith("vln-local-")
    with pytest.raises(DeploymentAuthorizationRequired):
        require_production_authorization(
            RunMode.PRODUCTION_EXECUTION,
            env={"VLN_KERNEL_AUTHORIZATION_KEY": VALID_KEY},
        )
    with pytest.raises(DeploymentAuthorizationRequired):
        require_production_authorization(
            RunMode.PRODUCTION_EXECUTION,
            env={
                "VLN_KERNEL_AUTHORIZATION_KEY": "short",
                "VLN_KERNEL_AUTHORIZATION_KEY_ID": "test-key",
            },
        )
    key, key_id = require_production_authorization(
        RunMode.PRODUCTION_EXECUTION,
        env={
            "VLN_KERNEL_AUTHORIZATION_KEY": VALID_KEY,
            "VLN_KERNEL_AUTHORIZATION_KEY_ID": "test-key",
        },
    )
    assert key == bytes([0xAB]) * 32
    assert key_id == "test-key"


def test_local_signer_configuration_is_shared_and_roundtrips_for_host():
    key, key_id = resolve_local_authorization_config(env={})
    assert len(key) >= 32
    assert key_id.startswith("vln-local-")
    assert resolve_local_authorization_config(env={}) == (key, key_id)
    host_env = authorization_config_environment(key, key_id)
    assert set(host_env) == {
        "VLN_KERNEL_AUTHORIZATION_KEY",
        "VLN_KERNEL_AUTHORIZATION_KEY_ID",
    }
    assert host_env["VLN_KERNEL_AUTHORIZATION_KEY"].startswith("hex:")
    assert load_authorization_config_from_env(host_env) == (key, key_id)


def test_motion_capability_is_development_safe_and_production_strict():
    dev = motion_capability(RunMode.DEVELOPMENT_PLANNING)
    assert dev["allowed"] is False
    assert "development_planning_motion_forbidden" == dev["reason"]
    sim_default = motion_capability(RunMode.SIMULATION_DEVELOPMENT)
    assert sim_default["allowed"] is False
    assert sim_default["reason"] == (
        "simulation_development_motion_disabled_by_default"
    )
    sim_explicit = motion_capability(
        RunMode.SIMULATION_DEVELOPMENT,
        simulation_motion_enabled=True,
    )
    assert sim_explicit["allowed"] is True
    assert sim_explicit["simulation_motion"] is True
    assert sim_explicit["production_vehicle_connected"] is False
    prod_blocked = motion_capability(
        RunMode.PRODUCTION_EXECUTION,
        production_authorization_configured=False,
    )
    assert prod_blocked["allowed"] is False
    assert prod_blocked["reason"] == "production_authorization_required"
    prod_ok = motion_capability(
        RunMode.PRODUCTION_EXECUTION,
        production_authorization_configured=True,
    )
    assert prod_ok["allowed"] is True


def test_development_context_cannot_dispatch_production_motion():
    assert (
        production_dispatch_decision(
            {"runtime_mode": RunMode.DEVELOPMENT_PLANNING}
        )
        == "motion_dispatch_forbidden_in_development_planning"
    )
    assert (
        production_dispatch_decision(
            {"run_mode": RunMode.SIMULATION_DEVELOPMENT}
        )
        == "motion_dispatch_forbidden_in_simulation_development"
    )
    assert (
        production_dispatch_decision(
            {"runtime_mode": RunMode.PRODUCTION_EXECUTION}
        )
        is None
    )
    assert production_dispatch_decision(
        {"motion_allowed": False}
    ) == "motion_dispatch_flag_false:motion_allowed"


def test_production_dispatch_has_mode_check_before_handoff():
    # The production dispatcher rejects a development-tagged context before
    # touching composition/instantiation or any runtime handoff.
    from vln.skills.parameter_instantiation import (
        InstantiationStatus,
        ParameterInstantiation,
    )
    from vln.skills.production_dispatch import dispatch_instantiated_graph
    from vln.skills.requirement_composition import (
        RequirementComposition,
        RequirementCompositionStatus,
    )
    from vln.skills.registry import SkillRegistry

    composition = RequirementComposition(
        status=RequirementCompositionStatus.VALIDATED,
        graph=None,
        selections=(),
        validation=None,
    )
    instantiation = ParameterInstantiation(
        status=InstantiationStatus.READY_FOR_EXECUTION,
        graph=None,
        nodes=(),
        validation=None,
        structurally_validated=True,
        parameters_instantiated=True,
        provenance_validated=True,
        preconditions_satisfied=True,
        ready_for_execution=True,
    )
    decision = dispatch_instantiated_graph(
        composition,
        instantiation,
        SkillRegistry(),
        runtime=SimpleNamespace(),
        link=SimpleNamespace(),
        context={"runtime_mode": RunMode.DEVELOPMENT_PLANNING},
        expected_identity={},
        expected_digest="",
        expected_session_id="",
        observation_revision=None,
    )
    assert decision.accepted is False
    assert decision.reasons == (
        "motion_dispatch_forbidden_in_development_planning",
    )
    assert decision.check("runtime_mode").ok is False


def test_simulation_development_provenance_is_detected():
    assert (
        non_production_evidence_reason(
            {"provenance": {"runtime_mode": "simulation_development"}}
        )
        == "non_production_evidence:provenance.runtime_mode="
        "simulation_development"
    )
    assert (
        non_production_evidence_reason(
            {"transaction": {"environment": "development_planning"}}
        )
        == "non_production_evidence:transaction.environment="
        "development_planning"
    )
    assert (
        non_production_evidence_reason(
            {"simulation_development": True}
        )
        == "non_production_evidence:simulation_development"
    )
    assert non_production_evidence_reason(
        {"runtime_mode": "production_execution"}
    ) is None
    tags = tagged_evidence_scope(RunMode.SIMULATION_DEVELOPMENT)
    assert tags["simulation_development"] is True
    assert tags["production_evidence_allowed"] is False


def test_signer_capable_host_probe_rejects_legacy_binary(tmp_path):
    legacy = tmp_path / "legacy_host"
    legacy.write_bytes(b"legacy host without signer")
    legacy.chmod(0o755)
    assert verify_signer_capable_host(legacy) is False
    signer = tmp_path / "signer_host"
    signer.write_bytes(
        b"Kernel authorization signer configured\n"
        b"no Kernel authorization signer is configured\n"
    )
    signer.chmod(0o755)
    assert verify_signer_capable_host(signer) is True
    assert verify_signer_capable_host(tmp_path / "missing") is False


def test_development_modes_expose_no_production_evidence_tags():
    for mode in (
        RunMode.DEVELOPMENT_PLANNING,
        RunMode.SIMULATION_DEVELOPMENT,
    ):
        tags = tagged_evidence_scope(mode)
        assert tags["run_mode"] == mode
        assert tags["production_evidence_allowed"] is False
        assert tags["evidence_scope"] == mode


def test_live_parking_development_mode_delegates_without_kernel_init(
    monkeypatch, tmp_path
):
    # Load the production live_parking module with its CARLA dependencies
    # stubbed (same harness as the existing live_parking integration tests).
    from test_cap18_03_08_40a_r1_authorization_boundary import (
        _load_live_parking,
    )

    captured = {}

    with _load_live_parking() as live:
        def fake_delegate(**kwargs):
            captured.update(kwargs)
            return 0

        monkeypatch.setattr(
            live, "_run_development_planning_delegate", fake_delegate
        )
        monkeypatch.delenv("VLN_KERNEL_AUTHORIZATION_KEY", raising=False)
        monkeypatch.delenv("VLN_KERNEL_AUTHORIZATION_KEY_ID", raising=False)
        code = live.main(
            [
                "--run-mode",
                "development_planning",
                "--output-dir",
                str(tmp_path / "dev-planning"),
                "--session-id",
                "dev-planning-test",
                "--instruction",
                "请将车辆停入左侧靠近出口的空闲车位",
            ]
        )
    assert code == 0
    assert captured["runtime_policy"].mode == RunMode.DEVELOPMENT_PLANNING
    assert captured["runtime_policy"].production_execution is False
    assert captured["runtime_policy"].evidence_scope == "development_planning"


class _FakeCarla:
    pass


def _load_graph_parking_module():
    import types

    fake_carla = types.ModuleType("carla")
    for name in ("Location", "Rotation", "Transform", "VehicleControl"):
        setattr(
            fake_carla,
            name,
            type(name, (), {"__init__": lambda self, *args, **kwargs: None}),
        )
    original = sys.modules.get("carla")
    sys.modules["carla"] = fake_carla
    try:
        spec = importlib.util.spec_from_file_location(
            "cap46a4_graph_parking_under_test",
            SCRIPTS / "cap130102_graph_parking.py",
        )
        module = importlib.util.module_from_spec(spec)
        sys.modules["cap46a4_graph_parking_under_test"] = module
        spec.loader.exec_module(module)
        return module
    finally:
        if original is None:
            sys.modules.pop("carla", None)
        else:
            sys.modules["carla"] = original


def test_graph_parking_development_mode_forbids_live_pipeline_execution(
    monkeypatch, capsys
):
    module = _load_graph_parking_module()
    monkeypatch.delenv("VLN_KERNEL_AUTHORIZATION_KEY", raising=False)
    monkeypatch.delenv("VLN_KERNEL_AUTHORIZATION_KEY_ID", raising=False)
    with pytest.raises(SystemExit) as excinfo:
        module.main(
            [
                "--run-mode",
                "development_planning",
                "--live-planning",
                "--live-pipeline",
                "--scenario-config",
                str(REPO_ROOT / "configs" / "cap12_w7_yaw90_scenario.json"),
                "--output-dir",
                "/tmp/cap46a4-dev-pipeline-reject",
            ]
        )
    assert excinfo.value.code == 2
    captured = capsys.readouterr()
    assert "--live-pipeline requires --run-mode production_execution" in (
        captured.err + captured.out
    )


def test_graph_parking_development_compose_only_runs_without_deployment_key(
    monkeypatch, tmp_path
):
    module = _load_graph_parking_module()
    monkeypatch.delenv("VLN_KERNEL_AUTHORIZATION_KEY", raising=False)
    monkeypatch.delenv("VLN_KERNEL_AUTHORIZATION_KEY_ID", raising=False)
    out_dir = tmp_path / "dev-compose"
    code = module.main(
        [
            "--run-mode",
            "development_planning",
            "--compose-only",
            "--scenario-config",
            str(REPO_ROOT / "configs" / "cap12_w7_yaw90_scenario.json"),
            "--output-dir",
            str(out_dir),
        ]
    )
    assert code in (0, 2)
    result_path = out_dir / "result.json"
    assert result_path.is_file()
    import json

    payload = json.loads(result_path.read_text(encoding="utf-8"))
    assert payload["run_mode"] == "development_planning"
    assert payload["runtime_mode"]["production_execution"] is False
    assert payload["runtime_mode"]["allows_parking_move"] is False
    assert payload["parking_completed"] is False
    assert payload["session"] == {}
    if code == 0:
        assert payload["status"] == "COMPOSED_ONLY"
        assert payload["graph"]["nodes"]
        assert (out_dir / "graph" / "graph.json").is_file()
        assert (out_dir / "graph" / "validation_declared_only.json").is_file()
        assert (out_dir / "graph" / "validation.json").is_file()


def test_live_parking_production_mode_uses_local_signer_and_host_gate(
    monkeypatch, tmp_path
):
    from test_cap18_03_08_40a_r1_authorization_boundary import (
        _load_live_parking,
    )

    legacy_host = tmp_path / "legacy_kernel_host"
    legacy_host.write_bytes(b"#!/bin/false\n")
    legacy_host.chmod(0o755)
    with _load_live_parking() as live:
        monkeypatch.delenv("VLN_KERNEL_AUTHORIZATION_KEY", raising=False)
        monkeypatch.delenv("VLN_KERNEL_AUTHORIZATION_KEY_ID", raising=False)
        with pytest.raises(SystemExit) as excinfo:
            live.main(
                [
                    "--output-dir",
                    str(tmp_path / "prod-blocked"),
                    "--session-id",
                    "prod-blocked-test",
                    "--kernel-host",
                    str(legacy_host),
                ]
            )
    assert "PRODUCTION_HOST_NOT_SIGNER_CAPABLE" in str(excinfo.value)
    assert "DEPLOYMENT_AUTHORIZATION" not in str(excinfo.value)


def test_live_parking_production_mode_rejects_invalid_authorization(
    monkeypatch, tmp_path
):
    from test_cap18_03_08_40a_r1_authorization_boundary import (
        _load_live_parking,
    )

    with _load_live_parking() as live:
        monkeypatch.setenv("VLN_KERNEL_AUTHORIZATION_KEY", "short")
        monkeypatch.delenv("VLN_KERNEL_AUTHORIZATION_KEY_ID", raising=False)
        with pytest.raises(SystemExit) as excinfo:
            live.main(
                [
                    "--output-dir",
                    str(tmp_path / "prod-invalid"),
                    "--session-id",
                    "prod-invalid-test",
                ]
            )
    assert "DEPLOYMENT_AUTHORIZATION_CONFIG_INVALID" in str(excinfo.value)
