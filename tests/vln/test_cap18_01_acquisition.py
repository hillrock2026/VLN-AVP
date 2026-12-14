"""CAP-18.01A tests: multi-scene inventory + acquisition + learning ingest.

The inventory is verified against the real measured geometry sources, the
kernel campaign is validated by the existing ``ExperimentCampaign`` parser, and
the learning seam is exercised by running the real LEARN-04 ingest on a real
archived executable episode. Nothing here fabricates a trajectory or launches
CARLA.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import pytest

from vln.acquisition.campaign import (
    AcquisitionPlanError,
    build_acquisition_plan,
    build_kernel_campaign,
    derive_repeat_subset,
    resolve_kernel_commands,
)
from vln.acquisition.scene_inventory import (
    load_scene_inventory,
    validate_scene_inventory,
)
from vln.experiment.config import ExperimentCampaign
from vln.learning.trajectory_skills.behavior_discovery import (
    run_behavior_discovery,
)
from vln.learning.trajectory_skills.candidate_generation import (
    generate_contract_candidates,
)
from vln.learning.trajectory_skills.ingest import ingest_canonical

REPO_ROOT = Path(__file__).resolve().parents[2]
INVENTORY_PATH = REPO_ROOT / "configs/cap18_01_scene_inventory.json"
SOURCE_CAMPAIGN_PATH = REPO_ROOT / "artifacts/cap-18-01/plan/executable_campaign.json"
REAL_EPISODE_ROOT = (
    REPO_ROOT
    / "docs/evidence/cap-16-01-03-02/carla/run-05-live-pipeline"
)


@pytest.fixture(scope="module")
def inventory():
    return load_scene_inventory(INVENTORY_PATH, repo_root=REPO_ROOT)


@pytest.fixture(scope="module")
def validation(inventory):
    return validate_scene_inventory(inventory, repo_root=REPO_ROOT)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


# ---------------------------------------------------------------------------
# Inventory verification
# ---------------------------------------------------------------------------


def test_inventory_has_three_genuinely_different_scenes(
    inventory, validation
) -> None:
    assert validation["ok"] is True, validation["issues"]
    assert validation["usable_count"] >= 3
    assert validation["distinct_geometry_count"] >= 3
    assert validation["acquisition_ready_count"] >= 3

    pairs = {
        (row["a"], row["b"]): row
        for row in validation["pairwise_differences"]
    }
    bay03_bay11 = pairs[("bay03_w7", "bay11_w4")]
    assert bay03_bay11["same_geometry_class"] is False
    assert set(bay03_bay11["differing_fields"]) >= {
        "entry_kind",
        "entry_arc_radius_m",
    }
    bay03_east11 = pairs[("bay03_w7", "east11_east_module")]
    assert bay03_east11["same_geometry_class"] is False
    assert set(bay03_east11["differing_fields"]) >= {
        "slot_polygon_wh_m",
        "heading_deg",
        "mouth_side",
    }
    bay03_north = pairs[("bay03_w7", "bay_w7_north_strip")]
    assert set(bay03_north["differing_fields"]) >= {
        "slot_polygon_wh_m",
        "boundary_kinds",
        "wheel_stop_count",
    }


def test_inventory_runtime_paths_are_the_real_tools(inventory) -> None:
    runtime = inventory.runtime
    for key in ("python_executable", "kernel_host", "carla_evidence_python"):
        path = Path(runtime[key])
        assert path.is_file(), f"{key} is missing: {path}"
        assert path.stat().st_mode & 0o111, f"{key} is not executable: {path}"
    assert runtime["carla_host"] == "127.0.0.1"
    assert int(runtime["carla_port"]) == 2000
    assert runtime["model_url"].startswith("http://127.0.0.1:8100")


def test_inventory_geometry_matches_real_sources(inventory) -> None:
    for scene in inventory.scenes:
        assert scene.geometry.source_files, scene.scene_key
        for relative, expected in scene.geometry.source_files.items():
            path = REPO_ROOT / relative
            assert path.is_file(), relative
            assert _sha256(path) == expected, relative
    # Spot-check the resolved geometry classes.
    bay03 = inventory.scene("bay03_w7")
    assert bay03.geometry.entry_kind == "straight"
    assert bay03.geometry.slot_polygon_wh_m == (10.4, 2.5)
    bay11 = inventory.scene("bay11_w4")
    assert bay11.geometry.entry_kind == "arc"
    assert bay11.geometry.entry_arc_radius_m == 3.5
    east11 = inventory.scene("east11_east_module")
    assert east11.geometry.heading_deg == 0.0
    assert east11.geometry.mouth_side == "-x"
    assert east11.geometry.entry_heading_deg == 0.0
    north = inventory.scene("bay_w7_north_strip")
    assert north.geometry.wheel_stop_count == 1
    assert "collision" in north.geometry.boundary_kinds
    bay17 = inventory.scene("bay17_east_module")
    assert bay17.usable is False
    assert bay17.geometry.entry_kind == "unresolved"


# ---------------------------------------------------------------------------
# Kernel campaign generation
# ---------------------------------------------------------------------------


def test_kernel_campaign_validates_with_existing_parser(inventory) -> None:
    payload = build_kernel_campaign(
        inventory,
        campaign_id="cap18-01-unit-campaign",
        output_root="artifacts/cap-18-01/unit-acquisition",
        max_runs=50,
        repo_root=REPO_ROOT,
    )
    assert payload["schema"] == "vln.experiment.campaign.v1"
    campaign = ExperimentCampaign.from_dict(payload, repo_root=REPO_ROOT)
    assert len(campaign.tasks) == 9
    assert sum(task.config.repeat for task in campaign.tasks) == 30
    assert {
        task.config.scenario.target_bay for task in campaign.tasks
    } == {"bay03", "bay11"}
    # Every task still owns its registered scenario config.
    for task in campaign.tasks:
        assert task.config.scenario_config.is_file()


def test_kernel_campaign_rejects_over_budget(inventory) -> None:
    with pytest.raises(AcquisitionPlanError):
        build_kernel_campaign(
            inventory,
            campaign_id="cap18-01-unit-too-many",
            output_root="artifacts/cap-18-01/unit-acquisition",
            max_runs=10,
            repo_root=REPO_ROOT,
        )


# ---------------------------------------------------------------------------
# Full plan: kernel + evidence-only, no motion
# ---------------------------------------------------------------------------


def _source_campaign() -> dict:
    return json.loads(SOURCE_CAMPAIGN_PATH.read_text(encoding="utf-8"))


def _repeat_selections(source, phase: str) -> dict:
    wanted = {
        "pilot": {"bay03": (1,), "bay11": (1, 2)},
        "remaining": {"bay03": (2, 3), "bay11": (3, 4)},
    }[phase]
    return {
        task.task_id: list(wanted[task.config.scenario.target_bay])
        for task in source.tasks
    }


def test_derive_pilot_and_remaining_repeat_subsets(tmp_path) -> None:
    payload = _source_campaign()
    source = ExperimentCampaign.from_dict(payload, repo_root=REPO_ROOT)
    source_scenarios = {
        task.task_id: str(task.config.scenario_config) for task in source.tasks
    }

    pilot = derive_repeat_subset(
        payload,
        _repeat_selections(source, "pilot"),
        campaign_id="cap18-01b-pilot",
        output_root=tmp_path / "pilot",
        phase_tag="pilot",
        repo_root=REPO_ROOT,
    )
    remaining = derive_repeat_subset(
        payload,
        _repeat_selections(source, "remaining"),
        campaign_id="cap18-01b-remaining",
        output_root=tmp_path / "remaining",
        phase_tag="remaining",
        repo_root=REPO_ROOT,
    )
    parsed_pilot = ExperimentCampaign.from_dict(pilot, repo_root=REPO_ROOT)
    parsed_remaining = ExperimentCampaign.from_dict(
        remaining, repo_root=REPO_ROOT
    )
    assert len(parsed_pilot.tasks) == 12
    assert len(parsed_remaining.tasks) == 18
    assert sum(task.config.repeat for task in parsed_pilot.tasks) == 12
    assert sum(task.config.repeat for task in parsed_remaining.tasks) == 18

    def _bays(campaign):
        return {
            bay: sum(
                1
                for task in campaign.tasks
                if task.config.scenario.target_bay == bay
            )
            for bay in ("bay03", "bay11")
        }

    assert _bays(parsed_pilot) == {"bay03": 6, "bay11": 6}
    assert _bays(parsed_remaining) == {"bay03": 12, "bay11": 6}
    for task in (*parsed_pilot.tasks, *parsed_remaining.tasks):
        assert task.config.repeat == 1
        source_task = task.task_id.rsplit("-", 2)[0]
        assert str(task.config.scenario_config) == source_scenarios[source_task]
        assert task.config.production_mode == "declared"
    pilot_ids = {task.config.experiment_id for task in parsed_pilot.tasks}
    remaining_ids = {
        task.config.experiment_id for task in parsed_remaining.tasks
    }
    assert len(pilot_ids) == 12
    assert len(remaining_ids) == 18
    assert pilot_ids.isdisjoint(remaining_ids)

    commands = resolve_kernel_commands(pilot, repo_root=REPO_ROOT)
    assert len(commands) == 12
    for row in commands:
        assert "--live-planning" not in row["argv"]
        assert row["kernel_session"] == "ONE_PER_RUN"
        assert row["production_mode"] == "declared"


def test_derive_repeat_subset_rejects_out_of_range_index() -> None:
    payload = _source_campaign()
    source = ExperimentCampaign.from_dict(payload, repo_root=REPO_ROOT)
    selections = {task.task_id: [99] for task in source.tasks}
    with pytest.raises(AcquisitionPlanError):
        derive_repeat_subset(
            payload,
            selections,
            campaign_id="cap18-01b-invalid",
            output_root="artifacts/cap-18-01/invalid",
            phase_tag="invalid",
            repo_root=REPO_ROOT,
        )


def test_plan_is_dry_and_covers_30_to_50_episodes(inventory, tmp_path) -> None:
    plan = build_acquisition_plan(
        inventory,
        plan_root=tmp_path / "plan",
        repo_root=REPO_ROOT,
    )
    summary = plan["summary"]
    assert 30 <= summary["total_episode_count"] <= 50
    assert summary["kernel_episode_count"] == 30
    assert summary["evidence_episode_count"] == 6
    assert summary["motion_in_this_task"] == "NONE"
    assert summary["kernel_session_in_this_task"] == "ABSENT_BY_DESIGN"
    assert summary["kernel_scenes"] == ["bay03", "bay11"]
    assert summary["evidence_scenes"] == ["east11_east_module"]

    for row in plan["kernel_commands"]:
        assert "cap130102_graph_parking.py" in row["argv"][1]
        assert "--scenario-config" in row["argv"]
        assert "--kernel-host" in row["argv"]
        # Declared production mode runs the canonical graph; live-planning is
        # a different existing mode and is not silently mixed in.
        assert "--live-planning" not in row["argv"]
        assert row["kernel_session"] == "ONE_PER_RUN"

    for task in plan["evidence_tasks"]:
        assert task["argv"][1].endswith("cap17_02_03_02f_evidence_task.py")
        assert "--generate-live" in task["argv"]
        assert task["motion"] == "NONE"
        assert task["kernel_session"] == "ABSENT_BY_DESIGN"


# ---------------------------------------------------------------------------
# Learning ingest: real archived executable episode
# ---------------------------------------------------------------------------


@pytest.fixture(scope="module")
def ingested_episode(tmp_path_factory):
    if not (REAL_EPISODE_ROOT / "episode.json").is_file():
        pytest.skip("real archived executable episode is absent")
    output = tmp_path_factory.mktemp("cap18-ingest") / "canonical"
    result = ingest_canonical(
        REAL_EPISODE_ROOT, output, repo_root=REPO_ROOT
    )
    index = json.loads((output / "index.json").read_text(encoding="utf-8"))
    row = index["episodes"][0]
    record = json.loads(
        (output / row["episode_ref"]).read_text(encoding="utf-8")
    )
    return {
        "root": output,
        "result": result,
        "index": index,
        "row": row,
        "record": record,
    }


def test_ingest_preserves_scene_episode_and_outcome_provenance(
    ingested_episode,
) -> None:
    row = ingested_episode["row"]
    record = ingested_episode["record"]
    assert ingested_episode["index"]["episode_count"] == 1
    assert row["episode_outcome"] == "SAFE_STOP"
    assert row["target_identity"] == "bay03"
    assert row["scene_id"]
    assert row["motion_transaction_count"] > 0

    identity = record["identity"]
    assert identity["target_bay"] == "bay03"
    assert identity["scene_id"] == row["scene_id"]
    assert identity["task_id"]
    assert identity["scenario_id"]
    assert identity["slot_node_id"] == "park_slot"

    outcomes = record["outcomes"]
    assert outcomes["episode"]["run_status"] == "SAFE_STOP"
    assert outcomes["episode"]["parking_completed"] is False
    assert outcomes["entry"]["status"] == "PARTIAL"

    # Failed / incomplete behaviors are preserved, never dropped.
    behavior_types = {item["behavior_type"] for item in record["behaviors"]}
    assert {"APPROACH", "ALIGNMENT", "ENTRY"} <= behavior_types
    assert len(record["behaviors"]) == ingested_episode["index"][
        "behavior_segment_count"
    ]
    for behavior in record["behaviors"]:
        assert behavior["source_record_refs"]
        assert behavior["provenance"]


def test_discovery_and_contract_candidates_keep_provenance(
    ingested_episode, tmp_path
) -> None:
    discovery_root = tmp_path / "discovery"
    contracts_root = tmp_path / "contracts"
    run_behavior_discovery(
        str(ingested_episode["root"]), str(discovery_root)
    )
    candidates = json.loads(
        (discovery_root / "candidates.json").read_text(encoding="utf-8")
    )["candidates"]
    assert candidates
    episode_id = ingested_episode["row"]["episode_id"]
    member_episode_ids = {
        member["episode_id"]
        for candidate in candidates
        for member in candidate["member_feature_refs"]
    }
    assert episode_id in member_episode_ids

    generate_contract_candidates(
        str(discovery_root), str(contracts_root)
    )
    contract_candidates = json.loads(
        (contracts_root / "contract_candidates.json").read_text(
            encoding="utf-8"
        )
    )["candidates"]
    assert contract_candidates
    for candidate in contract_candidates:
        assert candidate["source_candidate_id"]
        assert candidate["source_artifact_root"]
        assert candidate["kernel_authorization_granted"] is False