"""CAP-LEARN-02-02: production_mode selection for the experiment runner.

The runner launches the existing production entry. ``live_planning`` (default)
adds ``--live-planning``; ``declared`` omits it and runs the canonical
CAP-13-01-02 declared graph. These tests assert only the argv shape; no CARLA
session or motion is created.
"""

from __future__ import annotations

import stat
import sys

import pytest

from vln.experiment import ExperimentConfig, ExperimentConfigError, ExperimentPaths
from vln.experiment.config import REPO_ROOT
from vln.experiment.runner import build_production_command

SCENARIO = REPO_ROOT / "configs" / "cap15_05_06_01a_w7_bay03_intent_consistent.json"


def _kernel_host(tmp_path):
    path = tmp_path / "kernel_host"
    path.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
    path.chmod(path.stat().st_mode | stat.S_IXUSR)
    return path


def _config(tmp_path, **extra):
    payload = {
        "schema": "vln.experiment.config.v1",
        "scenario_config": str(SCENARIO),
        "python_executable": sys.executable,
        "kernel_host": str(_kernel_host(tmp_path)),
        "timeout_s": 60.0,
    }
    payload.update(extra)
    return ExperimentConfig.from_dict(payload, repo_root=tmp_path)


def _argv(config):
    paths = ExperimentPaths(experiment_id="exp-x", root=(config.output_root / "exp-x"))
    return list(build_production_command(config, paths, "session-x").argv)


def test_default_mode_is_live_planning(tmp_path):
    config = _config(tmp_path)
    assert config.production_mode == "live_planning"
    assert "--live-planning" in _argv(config)


def test_declared_mode_omits_live_planning(tmp_path):
    config = _config(tmp_path, production_mode="declared")
    argv = _argv(config)
    assert config.production_mode == "declared"
    assert "--live-planning" not in argv
    assert "--scenario-config" in argv


def test_invalid_mode_rejected(tmp_path):
    with pytest.raises(ExperimentConfigError):
        _config(tmp_path, production_mode="bogus")