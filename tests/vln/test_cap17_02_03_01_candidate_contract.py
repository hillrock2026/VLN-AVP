"""CAP-17.02-03-01 tests: final candidate <-> SkillContract consistency.

The positive path builds the real production contract from the bay03 joint plan
(a fully verified profile) and composes the real SkillGraph. Negative tests
tamper exactly one component (node geometry, contract parameter, provenance,
round, source) and prove the production SkillGraphValidator detects it.

No CARLA, Taichu or Kernel call is made.
"""

from __future__ import annotations

import copy
import math
from dataclasses import replace
from pathlib import Path

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.approach_feasibility import generate_approach_endpoints
from vln.carla.north_w6_connector_search import CellGrid
from vln.carla.rejection_regeneration import plan_rejection_driven_regeneration
from vln.carla.runtime_occupancy import ObservationView
from vln.carla.scene_adaptive_planning import (
    EgoObservation,
    OccupancyEvidence,
    build_candidate_contract,
    integrate_pose_conditioned_skills,
)
from vln.carla.scene_understanding import (
    ImageEvidence,
    SceneEvidenceBundle,
    parse_scene_understanding,
)
from vln.skills.candidate_contract import (
    CANDIDATE_CONTRACT_SCHEMA,
    EntryRouteGeometry,
)
from vln.skills.production_stages import build_production_registry
from vln.skills.validator import SkillGraphValidator

TS = "2026-12-05T00:00:00+00:00"
ANSWER = """SceneSummary: Verified production bay with a measured Entry arc.
EgoGrounding: AVAILABLE
TargetBayId: bay03
TargetGrounding: GROUNDED
Occupancy: UNKNOWN
NavigableSpace: CLEAR
ParkingTask: REQUEST_OBSERVATION
Requirements: APPROACH;ALIGNMENT;ENTRY;POSE_REFINEMENT
Confidence: 0.8
Uncertainties: Occupancy unknown
MissingEvidence: Occupancy
Conflicts: NONE
Replan: NONE"""


def _ego() -> EgoObservation:
    return EgoObservation(
        actor_id=9001,
        type_id="vehicle.test",
        role_name="vln_test_ego",
        map_name="Carla/Maps/UndergroundCarPark",
        x=-4.0,
        y=-15.0,
        z=5.785,
        yaw_deg=-90.0,
        pitch_deg=0.0,
        roll_deg=0.0,
        linear_velocity_mps={"x": 0.0, "y": 0.0, "z": 0.0},
        angular_velocity_deg_s={"x": 0.0, "y": 0.0, "z": 0.0},
        acceleration_mps2={"x": 0.0, "y": 0.0, "z": 0.0},
        speed_mps=0.0,
        bounding_box={"extent_m": {"x": 2.5, "y": 0.94, "z": 0.75}},
        frame=100,
        captured_at_utc=TS,
    )


def _occupancy() -> OccupancyEvidence:
    ox, oy, step, nx, ny = -13.0, -25.0, 0.2, 65, 75
    grid = CellGrid(
        ox, oy, step, nx, ny,
        tuple(["KNOWN_CLEAR_AT_TESTED_QUERY"] * (nx * ny)),
    )
    view = ObservationView(
        observation_id="contract-test",
        source="test_fixture",
        timestamp_utc=TS,
        coverage_bounds_m=tuple(grid.coverage_bounds),
        cell_count=len(grid.statuses),
        viewpoint_xy_m=(-4.0, -15.0),
        viewpoint_yaw_deg=-90.0,
    )
    return OccupancyEvidence.from_cell_grid(
        grid,
        scene_id="contract-test",
        captured_at_utc=TS,
        source_run_id="contract-run",
        frame_before=100,
        frame_after=100,
        source="test_fixture",
        views=(view,),
        evidence_refs=("occupancy:contract",),
    )


@pytest.fixture(scope="module")
def production_case():
    target = bay03_alignment_target(task_id="cap17-02-03-01-test")
    endpoints = generate_approach_endpoints(target)
    bad = tuple(e for e in endpoints if abs(e.lateral_m) > 0.14)
    result = plan_rejection_driven_regeneration(
        target,
        _ego(),
        _occupancy(),
        scene_id="contract-test",
        task_id="CAP-17.02-03-01",
        max_rounds=2,
        round1_max_endpoints=len(bad),
        max_candidates=24,
        round1_endpoints=bad,
    )
    plan = result.final_plan
    contract = build_candidate_contract(plan)
    assert contract is not None
    image = ImageEvidence(
        image_id="front",
        path="/fake/front.png",
        sha256="a" * 64,
        width=960,
        height=540,
        frame_id=99,
        sim_frame=100,
        timestamp_s=100.0,
        camera_transform={"world": {"location_m": {"x": -4.0, "y": -15.0}}},
        role="ego_front",
    )
    bundle = SceneEvidenceBundle(
        scene_id="contract-test",
        captured_at_utc=TS,
        map_name="Carla/Maps/UndergroundCarPark",
        carla_endpoint="127.0.0.1:2000",
        snapshot_id="snapshot-contract",
        snapshot_frame=100,
        snapshot_frame_end=100,
        snapshot_status="COMPLETE",
        images=(image,),
        ego={
            "status": "AVAILABLE",
            "pose": {"x": -4.0, "y": -15.0, "z": 5.785, "yaw_deg": -90.0},
        },
        scene_geometry={},
        target={
            "bay_id": "bay03",
            "slot_node_id": "park_slot",
            "approach_node_id": "park_entry",
        },
        obstacles={"static_count": 0},
        occupancy={
            "status": "UNKNOWN",
            "grid_available": True,
            "unknown_cell_count": 0,
        },
        limitations=(),
    )
    understanding = parse_scene_understanding(ANSWER)
    integration = integrate_pose_conditioned_skills(
        plan,
        bundle,
        understanding,
        instruction="请停到 B03 车位",
    )
    composition = integration.scene_graph_result.composition
    graph = composition.graph
    assert graph is not None
    return {
        "result": result,
        "plan": plan,
        "contract": contract,
        "integration": integration,
        "planning": integration.planning_evidence,
        "graph": graph,
        "composition": composition,
    }


def _validate(case, *, planning=None, graph=None):
    validator = SkillGraphValidator(
        build_production_registry(),
        context_types=case["composition"].context_types,
        facts=case["composition"].facts,
        planning=planning or case["planning"],
        require_executable=True,
    )
    return validator.validate(graph or case["graph"])


def _candidate_errors(result):
    return tuple(
        code for code in result.error_codes() if code.startswith("CANDIDATE_")
    )


def _tampered_node_graph(graph, node_id, mutate):
    nodes = []
    for node in graph.nodes:
        if node.node_id == node_id:
            metadata = copy.deepcopy(dict(node.metadata))
            mutate(metadata)
            nodes.append(replace(node, metadata=metadata))
        else:
            nodes.append(node)
    return replace(graph, nodes=tuple(nodes))


# ---------------------------------------------------------------------------
# Positive
# ---------------------------------------------------------------------------


def test_contract_schema_and_identity(production_case) -> None:
    contract = production_case["contract"]
    assert contract.schema == CANDIDATE_CONTRACT_SCHEMA
    assert contract.candidate_id == production_case["plan"].selected.candidate_id
    assert contract.generation_round == 2
    assert contract.feasible is True
    assert contract.parameter_complete is True
    assert contract.validate() == ()
    assert contract.geometry_sha256 == contract.entry.geometry.canonical_sha256
    assert contract.geometry_sha256 is not None
    assert len(contract.geometry_sha256) == 64


def test_round1_and_round2_contracts(production_case) -> None:
    result = production_case["result"]
    round1 = build_candidate_contract(result.rounds[0].plan)
    round2 = build_candidate_contract(result.rounds[1].plan)
    assert round1 is not None and round2 is not None
    assert round1.generation_round == 1
    assert round2.generation_round == 2
    assert round1.candidate_id != round2.candidate_id
    assert round1.feasible is False
    assert round2.feasible is True
    assert round2.provenance.parent_candidate_ids
    assert round2.provenance.source_rejection_ids
    assert round2.provenance.regeneration_strategy is not None


def test_entry_route_waypoints_family_radius_staging_match_plan(
    production_case,
) -> None:
    plan = production_case["plan"]
    contract = production_case["contract"]
    route = plan.entry_route
    geometry = contract.entry.geometry
    assert geometry is not None
    assert geometry.points == tuple(
        (float(point[0]), float(point[1])) for point in route.points
    )
    assert len(geometry.waypoints) == len(route.points)
    assert geometry.production_route_hash == route.route_hash
    assert geometry.connector_family == plan.selected.connector.get("family_id")
    assert contract.entry.staging_endpoint_id == plan.selected.staging_pose.get(
        "endpoint_id"
    )
    assert contract.entry.connector_family == plan.selected.connector.get(
        "family_id"
    )
    assert contract.approach.connector_family == contract.entry.connector_family
    audit_turn = (plan.entry_audit or {}).get("turn") or {}
    assert contract.entry.turn_radius_m == pytest.approx(
        float(audit_turn["min_radius_m"])
    )
    assert contract.entry.entry_direction_deg == pytest.approx(
        math.degrees(plan.target.alignment_target.reference_heading_rad)
    )


def test_contract_and_node_provenance(production_case) -> None:
    contract = production_case["contract"]
    graph = production_case["graph"]
    assert graph.metadata["candidate_contract_id"] == contract.contract_id
    assert graph.metadata["candidate_id"] == contract.candidate_id
    assert graph.metadata["candidate_generation_round"] == 2
    assert graph.metadata["candidate_geometry_sha256"] == contract.geometry_sha256
    for node in graph.nodes:
        assert node.metadata["candidate_contract_id"] == contract.contract_id
        assert node.metadata["candidate_id"] == contract.candidate_id
        assert node.metadata["candidate_generation_round"] == 2
        assert node.metadata["candidate_geometry_sha256"] == contract.geometry_sha256
    approach = graph.node("plan_approach")
    parameters = approach.metadata["candidate_parameters"]
    assert set(parameters) == {"approach", "alignment", "entry"}
    assert parameters["approach"] == contract.approach.to_metadata()
    assert parameters["alignment"] == contract.alignment.to_metadata()
    assert parameters["entry"] == contract.entry.to_metadata()
    assert approach.metadata["candidate_entry_geometry"] == (
        contract.entry.geometry.to_metadata()
    )


def test_normal_contract_passes_consistency_validation(production_case) -> None:
    result = _validate(production_case)
    assert result.checks["candidate_contract"] is True
    assert result.checks["candidate_parameter_consistency"] is True
    assert result.checks["candidate_geometry_consistency"] is True
    assert result.checks["candidate_provenance"] is True
    assert result.checks["candidate_round_consistency"] is True
    assert not _candidate_errors(result)


# ---------------------------------------------------------------------------
# Negative: geometry
# ---------------------------------------------------------------------------


def test_modified_waypoint_is_rejected(production_case) -> None:
    graph = _tampered_node_graph(
        production_case["graph"],
        "plan_approach",
        lambda meta: meta["candidate_entry_geometry"]["waypoints"][1].__setitem__(
            0,
            meta["candidate_entry_geometry"]["waypoints"][1][0] + 0.25,
        ),
    )
    result = _validate(production_case, graph=graph)
    assert result.ok is False
    assert "CANDIDATE_WAYPOINT_MISMATCH" in result.error_codes()


def test_swapped_waypoint_order_is_rejected(production_case) -> None:
    def mutate(meta):
        waypoints = meta["candidate_entry_geometry"]["waypoints"]
        waypoints[1], waypoints[2] = waypoints[2], waypoints[1]

    graph = _tampered_node_graph(
        production_case["graph"], "plan_approach", mutate
    )
    result = _validate(production_case, graph=graph)
    assert result.ok is False
    assert "CANDIDATE_WAYPOINT_MISMATCH" in result.error_codes()


def test_modified_heading_is_rejected(production_case) -> None:
    graph = _tampered_node_graph(
        production_case["graph"],
        "plan_approach",
        lambda meta: meta["candidate_entry_geometry"]["waypoints"][1].__setitem__(
            2,
            meta["candidate_entry_geometry"]["waypoints"][1][2] + 0.20,
        ),
    )
    result = _validate(production_case, graph=graph)
    assert result.ok is False
    assert "CANDIDATE_HEADING_MISMATCH" in result.error_codes()


def test_modified_turn_radius_is_rejected(production_case) -> None:
    contract = production_case["contract"]
    tampered = replace(
        contract,
        entry=replace(contract.entry, turn_radius_m=4.0),
    )
    planning = replace(
        production_case["planning"], candidate_contract=tampered
    )
    result = _validate(production_case, planning=planning)
    assert result.ok is False
    assert (
        "CANDIDATE_CONTRACT_INVALID" in result.error_codes()
        or "CANDIDATE_PARAMETER_MISMATCH" in result.error_codes()
    )


def test_modified_connector_family_is_rejected(production_case) -> None:
    contract = production_case["contract"]
    tampered = replace(
        contract,
        entry=replace(contract.entry, connector_family="OTHER_FAMILY"),
    )
    planning = replace(
        production_case["planning"], candidate_contract=tampered
    )
    result = _validate(production_case, planning=planning)
    assert result.ok is False
    assert (
        "CANDIDATE_CONTRACT_INVALID" in result.error_codes()
        or "CANDIDATE_PARAMETER_MISMATCH" in result.error_codes()
    )


def test_modified_staging_endpoint_is_rejected(production_case) -> None:
    contract = production_case["contract"]
    tampered = replace(
        contract,
        entry=replace(contract.entry, staging_endpoint_id="staging_other"),
    )
    planning = replace(
        production_case["planning"], candidate_contract=tampered
    )
    result = _validate(production_case, planning=planning)
    assert result.ok is False
    assert (
        "CANDIDATE_CONTRACT_INVALID" in result.error_codes()
        or "CANDIDATE_PARAMETER_MISMATCH" in result.error_codes()
    )


def test_modified_entry_direction_is_rejected(production_case) -> None:
    contract = production_case["contract"]
    tampered = replace(
        contract,
        entry=replace(
            contract.entry,
            entry_direction_deg=contract.entry.entry_direction_deg + 5.0,
        ),
    )
    planning = replace(
        production_case["planning"], candidate_contract=tampered
    )
    result = _validate(production_case, planning=planning)
    assert result.ok is False
    assert (
        "CANDIDATE_CONTRACT_INVALID" in result.error_codes()
        or "CANDIDATE_PARAMETER_MISMATCH" in result.error_codes()
    )


def test_stale_geometry_hash_is_rejected(production_case) -> None:
    contract = production_case["contract"]
    geometry = contract.entry.geometry
    assert geometry is not None
    waypoints = list(geometry.waypoints)
    waypoints[1] = (
        waypoints[1][0] + 0.20,
        waypoints[1][1],
        waypoints[1][2],
    )
    tampered_geometry = replace(geometry, waypoints=tuple(waypoints))
    tampered = replace(
        contract,
        entry=replace(contract.entry, geometry=tampered_geometry),
        geometry_sha256=contract.geometry_sha256,
    )
    planning = replace(
        production_case["planning"], candidate_contract=tampered
    )
    result = _validate(production_case, planning=planning)
    assert result.ok is False
    assert "CANDIDATE_CONTRACT_INVALID" in result.error_codes()


def test_other_candidate_geometry_is_rejected(production_case) -> None:
    contract = production_case["contract"]
    round1 = build_candidate_contract(
        production_case["result"].rounds[0].plan
    )
    assert round1 is not None and round1.entry.geometry is not None
    tampered = replace(
        contract,
        entry=replace(
            contract.entry,
            geometry=round1.entry.geometry,
            turn_radius_m=round1.entry.turn_radius_m,
        ),
        geometry_sha256=round1.geometry_sha256,
    )
    planning = replace(
        production_case["planning"], candidate_contract=tampered
    )
    result = _validate(production_case, planning=planning)
    assert result.ok is False
    assert any(code.startswith("CANDIDATE_") for code in result.error_codes())


# ---------------------------------------------------------------------------
# Negative: identity, round, provenance, defaults
# ---------------------------------------------------------------------------


def test_round_mixing_is_rejected(production_case) -> None:
    contract = production_case["contract"]
    tampered = replace(
        contract,
        generation_round=1,
        provenance=replace(contract.provenance, generation_round=1),
    )
    planning = replace(
        production_case["planning"], candidate_contract=tampered
    )
    result = _validate(production_case, planning=planning)
    assert result.ok is False
    assert "CANDIDATE_ROUND_MIX" in result.error_codes()


def test_missing_candidate_id_is_rejected(production_case) -> None:
    graph = _tampered_node_graph(
        production_case["graph"],
        "plan_approach",
        lambda meta: meta.pop("candidate_id", None),
    )
    result = _validate(production_case, graph=graph)
    assert result.ok is False
    assert (
        "CANDIDATE_IDENTITY_MISMATCH" in result.error_codes()
        or "CANDIDATE_PROVENANCE_MISSING" in result.error_codes()
    )


def test_modified_contract_provenance_is_rejected(production_case) -> None:
    contract = production_case["contract"]
    tampered = replace(
        contract,
        provenance=replace(
            contract.provenance, scene_id="cap17-different-scene"
        ),
    )
    planning = replace(
        production_case["planning"], candidate_contract=tampered
    )
    result = _validate(production_case, planning=planning)
    assert result.ok is False
    assert (
        "CANDIDATE_EVIDENCE_MISMATCH" in result.error_codes()
        or "CANDIDATE_PROVENANCE_MISSING" in result.error_codes()
    )


def test_different_scene_source_evidence_is_rejected(production_case) -> None:
    source = production_case["planning"].candidate_source
    assert source is not None
    evidence = dict(source.evidence)
    evidence["scene_id"] = "cap17-other-scene"
    tampered_source = replace(source, evidence=evidence)
    planning = replace(
        production_case["planning"], candidate_source=tampered_source
    )
    result = _validate(production_case, planning=planning)
    assert result.ok is False
    assert "CANDIDATE_EVIDENCE_MISMATCH" in result.error_codes()


def test_missing_required_parameter_with_default_is_rejected(
    production_case,
) -> None:
    contract = production_case["contract"]
    tampered = replace(
        contract,
        missing_required=("turn_radius_m",),
        entry=replace(contract.entry, turn_radius_m=4.0),
        parameter_complete=False,
    )
    planning = replace(
        production_case["planning"], candidate_contract=tampered
    )
    result = _validate(production_case, planning=planning)
    assert result.ok is False
    assert "CANDIDATE_CONTRACT_INVALID" in result.error_codes()
    assert "CANDIDATE_PARAMETER_MISMATCH" in result.error_codes()


def test_node_parameter_default_is_rejected(production_case) -> None:
    def mutate(meta):
        meta["candidate_parameters"]["approach"]["position_tolerance_m"] = 0.50

    graph = _tampered_node_graph(
        production_case["graph"], "plan_approach", mutate
    )
    result = _validate(production_case, graph=graph)
    assert result.ok is False
    assert "CANDIDATE_PARAMETER_MISMATCH" in result.error_codes()


def test_node_missing_parameter_group_is_rejected(production_case) -> None:
    graph = _tampered_node_graph(
        production_case["graph"],
        "plan_approach",
        lambda meta: meta.pop("candidate_parameters", None),
    )
    result = _validate(production_case, graph=graph)
    assert result.ok is False
    assert "CANDIDATE_PARAMETER_MISSING" in result.error_codes()


def test_graph_without_candidate_identity_is_rejected(production_case) -> None:
    graph = replace(
        production_case["graph"],
        metadata={
            key: value
            for key, value in production_case["graph"].metadata.items()
            if key not in ("candidate_contract_id", "candidate_id")
        },
    )
    result = _validate(production_case, graph=graph)
    assert result.ok is False
    assert "CANDIDATE_PROVENANCE_MISSING" in result.error_codes()