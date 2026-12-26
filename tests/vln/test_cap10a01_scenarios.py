"""CAP-10A-01 scenario manifest validation."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from vln.carla.parking_scenarios import (
    SCENARIO_SCHEMA,
    ParkingScenario,
    load_scenario_manifest,
    scenario_config_hash,
)
from vln.carla.waypoints import UNDERGROUND_CARPARK_NODES

MANIFEST = Path(__file__).parents[2] / "configs" / "cap10a01_scenarios.json"


def test_manifest_has_four_to_six_supported_scenarios() -> None:
    scenarios = load_scenario_manifest(MANIFEST)
    assert 4 <= len(scenarios) <= 6
    assert len({scenario.scenario_id for scenario in scenarios}) == len(scenarios)
    for scenario in scenarios:
        assert scenario.target_bay == "bay03"
        assert scenario.target_slot_node == "park_slot"
        assert scenario.start_node in UNDERGROUND_CARPARK_NODES
        assert scenario.start_previous_node in UNDERGROUND_CARPARK_NODES
        assert scenario.start_node != scenario.start_previous_node
        assert scenario.parked_obstacle_bay == "bay11"
        assert scenario.spawn["yaw_deg"] == scenario.start_yaw_deg
        assert scenario.expected_navigable_approach
        assert scenario.success_conditions


def test_scenario_hash_is_stable_and_changes_with_configuration() -> None:
    scenarios = load_scenario_manifest(MANIFEST)
    first = scenarios[0]
    assert first.config_hash == first.config_hash
    assert first.config_hash == scenario_config_hash(first.to_dict())
    changed = dict(first.to_dict())
    changed["start_yaw_deg"] = first.start_yaw_deg + 1.0
    assert scenario_config_hash(changed) != first.config_hash


def test_scenario_accepts_no_parked_obstacle() -> None:
    scenarios = load_scenario_manifest(MANIFEST)
    payload = scenarios[0].to_dict()
    payload["parked_obstacle_bay"] = None
    scenario = ParkingScenario.from_dict(payload)
    assert scenario.parked_obstacle_bay is None
    assert scenario.to_dict()["parked_obstacle_bay"] is None
    payload["parked_obstacle_bay"] = ""
    assert ParkingScenario.from_dict(payload).parked_obstacle_bay is None


def test_manifest_rejects_unknown_parked_obstacle_bay() -> None:
    scenarios = load_scenario_manifest(MANIFEST)
    payload = scenarios[0].to_dict()
    payload["parked_obstacle_bay"] = "bay03"
    with pytest.raises(ValueError):
        ParkingScenario.from_dict(payload)


def test_manifest_rejects_unsupported_target_bay(tmp_path) -> None:
    payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
    payload["scenarios"][0]["target_bay"] = "bay11"
    path = tmp_path / "bad.json"
    path.write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(ValueError):
        load_scenario_manifest(path)


def test_manifest_rejects_too_few_scenarios(tmp_path) -> None:
    payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
    payload["scenarios"] = payload["scenarios"][:3]
    path = tmp_path / "three.json"
    path.write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(ValueError):
        load_scenario_manifest(path)


def test_manifest_rejects_duplicate_ids(tmp_path) -> None:
    payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
    payload["scenarios"][1]["scenario_id"] = payload["scenarios"][0]["scenario_id"]
    path = tmp_path / "duplicate.json"
    path.write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(ValueError):
        load_scenario_manifest(path)


def test_scenario_rejects_unknown_field() -> None:
    payload = json.loads(MANIFEST.read_text(encoding="utf-8"))["scenarios"][0]
    payload["unexpected"] = True
    with pytest.raises(ValueError):
        ParkingScenario.from_dict(payload)


def test_manifest_schema_is_declared() -> None:
    payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
    assert payload["schema"] == SCENARIO_SCHEMA
