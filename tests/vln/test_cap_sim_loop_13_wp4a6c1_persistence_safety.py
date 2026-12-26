"""CAP-SIM-LOOP-13-WP4-A6-C1: P3-1 JSON-safe persistence regression.

Offline only: verifies non-finite post-state/post-measurement evidence is
preserved as traceable strings (never zero), and aggregate persistence
failures are recorded instead of silently swallowed.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


C0 = _load_module(
    "wp4a6c1_c0_fixtures",
    REPO_ROOT
    / "tests"
    / "vln"
    / "test_cap_sim_loop_13_wp4a6c0_reposition_readiness.py",
)
WP4A6B = C0.WP4A6B
CAP08 = C0.CAP08


@pytest.fixture
def align03():
    with CAP08._load_align("wp4a6c1_align") as module:
        yield module


def test_json_safe_state_record_keeps_finite_values_unchanged(align03) -> None:
    payload = {
        "x": 1.25,
        "y": -0.5,
        "yaw_rad": -1.5707963,
        "speed": 0.0,
        "frame": 42,
        "nested": {"speed_mps": 0.01, "samples": [0.1, 0.2, 0.3]},
        "flag": True,
        "none": None,
    }
    safe = align03._json_safe_state_record(payload)
    assert safe == payload
    json.dumps(safe, allow_nan=False)


def test_json_safe_state_record_preserves_nonfinite_values_as_strings(
    align03,
) -> None:
    payload = {
        "x": math.nan,
        "y": math.inf,
        "nested": {
            "speed": -math.inf,
            "deeper": [{"v": math.nan}, math.inf, -math.inf],
        },
    }
    safe = align03._json_safe_state_record(payload)
    assert safe["x"] == "nan"
    assert safe["y"] == "inf"
    assert safe["nested"]["speed"] == "-inf"
    assert safe["nested"]["deeper"][0]["v"] == "nan"
    assert safe["nested"]["deeper"][1] == "inf"
    assert safe["nested"]["deeper"][2] == "-inf"
    assert safe["x"] != 0.0 and safe["y"] != 0.0
    json.dumps(safe, allow_nan=False)


def test_stage_persists_nonfinite_post_state_and_measurement_as_strings(
    align03, monkeypatch, tmp_path
) -> None:
    ctx, _execution = C0._successful_measurement_state(align03, monkeypatch)
    ctx.final_state.update(
        {
            "x": math.nan,
            "y": math.inf,
            "yaw_rad": -math.pi / 2.0,
            "speed": 0.0,
            "frame": 110,
        }
    )
    calls = {"count": 0}

    def fake_measure(session, ego, target_arg, ticks=5):
        calls["count"] += 1
        if calls["count"] == 1:
            return WP4A6B._measurement(), dict(ctx.start_state), []
        measurement = SimpleNamespace(
            stability=SimpleNamespace(stable=True),
            to_metadata=lambda: {
                "x": math.nan,
                "nested": {
                    "speed_edge": math.inf,
                    "negative_edge": -math.inf,
                },
                "stopped": True,
            },
        )
        return measurement, dict(ctx.final_state), []

    monkeypatch.setattr(align03, "_measure", fake_measure)
    result = C0._invoke_stage(align03, ctx, tmp_path)
    assert result["persistence_error"] is None
    record = result["record"]
    assert record["post_state"]["x"] == "nan"
    assert record["post_state"]["y"] == "inf"
    assert record["post_measurement"]["x"] == "nan"
    assert record["post_measurement"]["nested"]["speed_edge"] == "inf"
    assert record["post_measurement"]["nested"]["negative_edge"] == "-inf"

    for name in (
        "production_reposition.json",
        "alignment_handoff.json",
        "production_reposition_post_occupancy.json",
    ):
        payload = json.loads((tmp_path / name).read_text(encoding="utf-8"))
        assert payload is not None
    aggregate = json.loads(
        (tmp_path / "production_reposition.json").read_text(encoding="utf-8")
    )
    assert aggregate["post_state"]["x"] == "nan"
    assert aggregate["post_state"]["y"] == "inf"
    assert aggregate["post_measurement"]["nested"]["negative_edge"] == "-inf"
    handoff = json.loads(
        (tmp_path / "alignment_handoff.json").read_text(encoding="utf-8")
    )
    assert handoff["state"]["x"] == "nan"
    assert handoff["state"]["y"] == "inf"


def test_aggregate_persistence_failure_is_recorded_not_swallowed(
    align03, monkeypatch, tmp_path, capsys
) -> None:
    ctx, _execution = C0._successful_measurement_state(align03, monkeypatch)

    def fake_measure(session, ego, target_arg, ticks=5):
        return (
            WP4A6B._measurement(),
            {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "frame": 10},
            [],
        )

    monkeypatch.setattr(align03, "_measure", fake_measure)
    real_write = align03._write_json

    def failing_write(path, payload):
        if Path(path).name == "production_reposition.json":
            raise OSError("simulated disk full")
        return real_write(path, payload)

    monkeypatch.setattr(align03, "_write_json", failing_write)
    result = C0._invoke_stage(align03, ctx, tmp_path)
    assert result["ok"] is False
    assert "START_SPEED_MISSING" in result["reason"]
    assert "simulated disk full" in result["persistence_error"]
    assert "simulated disk full" in (
        result["record"]["production_reposition_persistence_error"]
    )
    error_payload = json.loads(
        (
            tmp_path / "production_reposition_persistence_error.json"
        ).read_text(encoding="utf-8")
    )
    assert error_payload["ok"] is False
    assert error_payload["artifact"] == "production_reposition.json"
    assert "simulated disk full" in error_payload["error"]
    assert error_payload["stage_reason"] == result["reason"]
    assert "aggregate persistence failed" in capsys.readouterr().err
    assert not (tmp_path / "production_reposition.json").exists()


def test_unserializable_value_records_persistence_error(
    align03, monkeypatch, tmp_path
) -> None:
    ctx, _execution = C0._successful_measurement_state(align03, monkeypatch)
    calls = {"count": 0}

    def fake_measure(session, ego, target_arg, ticks=5):
        calls["count"] += 1
        if calls["count"] == 1:
            return WP4A6B._measurement(), dict(ctx.start_state), []
        measurement = SimpleNamespace(
            stability=SimpleNamespace(stable=True),
            to_metadata=lambda: {
                "x": ctx.final_state["x"],
                "nested": {"unserializable": object()},
            },
        )
        return measurement, dict(ctx.final_state), []

    monkeypatch.setattr(align03, "_measure", fake_measure)
    result = C0._invoke_stage(align03, ctx, tmp_path)
    assert result["persistence_error"] is not None
    assert "serializable" in result["persistence_error"] or (
        "TypeError" in result["persistence_error"]
    )
    error_payload = json.loads(
        (
            tmp_path / "production_reposition_persistence_error.json"
        ).read_text(encoding="utf-8")
    )
    assert error_payload["ok"] is False
    assert error_payload["artifact"] == "production_reposition.json"
    assert error_payload["error"] == result["persistence_error"]
    assert not (tmp_path / "production_reposition.json").exists()


def test_orchestrator_has_alignment_only_stop_gate() -> None:
    path = REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py"
    source = path.read_text(encoding="utf-8")
    assert '"--stop-after-alignment"' in source
    assert "class _StopAfterAlignment" in source
    assert "isinstance(error, _StopAfterAlignment)" in source
    assert "stop_after_alignment" in source
    handoff = source.index("cal_start.verify_calibration_pose_handoff(")
    gate = source.index("if args.stop_after_alignment:", handoff)
    reobservation = source.index(
        '"POST_ALIGNMENT_OBSERVATION"', gate
    )
    assert handoff < gate < reobservation
    segment = source[gate:reobservation]
    assert "raise _StopAfterAlignment()" in segment
    assert 'result["alignment_completed"] = True' in segment
    assert 'result["entry_executed"] = False' in segment
    assert 'result["parking_completed"] = False' in segment
    assert "verify_alignment(" not in segment

