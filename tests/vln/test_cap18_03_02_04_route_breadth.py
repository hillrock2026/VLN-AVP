"""CAP-18.03-02-04: verified-breadth production route search regressions.

The CAP restored the CAP-18.03-02-02 verified search breadth
(``topology_search=True``, ``max_rounds=2``, ``max_candidates=24``,
``max_endpoints=3``) for the three CAP-18.03-02-03 eligible targets. These
tests pin the parameter passthrough, the rejection-driven round-2 behaviour,
the realness of the regenerated geometry, the unchanged occupancy evidence and
the fail-closed gates, using the real run artifacts when present.
"""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import pytest

from vln.carla.approach_feasibility import ApproachEndpoint
from vln.carla.joint_parking import (
    JointPlanningStatus,
    JointParkingCandidate,
    JointParkingPlan,
    VehicleStartPose,
)
from vln.carla.rejection_regeneration import (
    CLASS_INFEASIBLE,
    CLASS_KNOWN_OBSTACLE,
    CLASS_PENDING_BOUNDARY,
    CLASS_UNKNOWN_CLEARANCE,
    TERMINATION_PENDING_EVIDENCE,
    CandidateRejection,
    select_regeneration_strategy,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
RUN = REPO_ROOT / "artifacts/cap-18-03-02-04"
NARROW_RUN = REPO_ROOT / "artifacts/cap-18-03-02-03"
MERGED_OCCUPANCY = REPO_ROOT / "artifacts/cap-18-03-02-02/occupancy_merged.json"
VERIFIED_PARAMETERS = {
    "topology_search": True,
    "max_rounds": 2,
    "max_candidates": 24,
    "max_endpoints": 3,
}
TARGET_IDS = (
    "target:e43d223f7b0c4883f05e8edb",
    "target:1de381dfa4b83c9a74f1d105",
    "target:dd0cd6f4a7b676c5b6a2d783",
)


def _load_runner():
    path = REPO_ROOT / "scripts/cap18_03_02_04_route_breadth.py"
    spec = importlib.util.spec_from_file_location("cap18_03_02_04_runner", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def runner():
    return _load_runner()


@pytest.fixture(scope="module")
def summary():
    path = RUN / "summary.json"
    if not path.is_file():
        pytest.skip("CAP-18.03-02-04 run artifact is absent")
    return json.loads(path.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def results():
    path = RUN / "route_discovery.json"
    if not path.is_file():
        pytest.skip("CAP-18.03-02-04 route artifact is absent")
    payload = json.loads(path.read_text(encoding="utf-8"))
    by_id = {item["target_id"]: item for item in payload["results"]}
    missing = [item for item in TARGET_IDS if item not in by_id]
    if missing:
        pytest.skip(f"route artifact misses targets: {missing}")
    return by_id


# --------------------------------------------------------------------------- #
# Parameter passthrough
# --------------------------------------------------------------------------- #


def test_runner_defaults_are_the_verified_02_02_configuration(runner):
    assert runner.VERIFIED_PARAMETERS == VERIFIED_PARAMETERS
    assert runner.VERIFIED_PARAMETERS["topology_search"] is True
    assert runner.TARGET_IDS == TARGET_IDS


def test_run_artifact_records_effective_parameters(summary):
    assert summary["status"] == "COMPLETE"
    assert summary["search_parameters"] == {
        **VERIFIED_PARAMETERS,
        "source": "CAP-18.03-02-02 verified configuration",
    }
    assert summary["carla"]["map_name"] == "Carla/Maps/UndergroundCarPark"


def test_topology_search_reached_the_strategy_driven_round(results):
    """The strategy metadata proves topology_search flowed to the round-2 planner."""

    for target_id, item in results.items():
        rounds = {int(rd["round"]): rd for rd in item["rounds"]}
        assert 2 in rounds, f"{target_id} has no strategy round"
        strategy = rounds[2].get("strategy") or {}
        assert (
            strategy.get("strategy_id")
            == "OBSTACLE_AWARE_TOPOLOGY_AND_ALTERNATIVE_STAGING"
        )
        assert strategy.get("topology_search") is True
        assert strategy.get("include_short_dubins") is False


def test_max_rounds_gates_the_strategy_round(summary, results):
    """A real max_rounds=1 run (02-03) has no strategy round; max_rounds=2 does."""

    narrow = json.loads((NARROW_RUN / "route_discovery.json").read_text(encoding="utf-8"))
    narrow_by_id = {item["target_id"]: item for item in narrow["results"]}
    for target_id in TARGET_IDS:
        narrow_rounds = [int(rd["round"]) for rd in narrow_by_id[target_id]["rounds"]]
        assert 2 not in narrow_rounds
        assert narrow_by_id[target_id]["termination"] == "REGENERATION_LIMIT_REACHED"
        wide_rounds = [int(rd["round"]) for rd in results[target_id]["rounds"]]
        assert 2 in wide_rounds


def test_round2_candidates_are_driven_by_round1_rejections(results):
    """Every round-2 geometry change cites real round-1 rejection ids as parents."""

    for target_id, item in results.items():
        rounds = {int(rd["round"]): rd for rd in item["rounds"]}
        round1_ids = {
            rejection["rejection_id"]
            for rejection in rounds[1].get("rejections") or ()
        }
        assert round1_ids
        changes = [
            change
            for rd in item["rounds"]
            for change in (rd.get("geometry_changes") or [])
        ]
        assert changes
        for change in changes:
            parents = set(change.get("source_rejection_ids") or ())
            assert parents, change["candidate_id"]
            assert parents & round1_ids, change["candidate_id"]
            assert change["regeneration_strategy"] == (
                "OBSTACLE_AWARE_TOPOLOGY_AND_ALTERNATIVE_STAGING"
            )


# --------------------------------------------------------------------------- #
# Regenerated geometry is real
# --------------------------------------------------------------------------- #


def test_geometry_changes_are_real(results):
    for target_id, item in results.items():
        changes = [
            change
            for rd in item["rounds"]
            for change in (rd.get("geometry_changes") or [])
        ]
        assert changes, target_id
        for change in changes:
            assert change["real_geometry_change"] is True
            assert change["changed_fields"]
            before = change["geometry_before"]
            after = change["geometry_after"]
            assert before.get("staging_endpoint_id") != after.get(
                "staging_endpoint_id"
            ) or before.get("family_id") != after.get("family_id")


def test_round2_explores_lateral_staging_and_multiple_radii(results):
    """Round 2 stagings carry lateral offsets round 1 never searched."""

    for target_id, item in results.items():
        rounds = {int(rd["round"]): rd for rd in item["rounds"]}
        round1_laterals = {
            str(rejection["candidate_id"]).split("_l")[1].split("_")[0]
            for rejection in rounds[1].get("rejections") or ()
        }
        assert round1_laterals == {"+0.000"}, target_id
        round2_laterals = {
            str(rejection["candidate_id"]).split("_l")[1].split("_")[0]
            for rejection in rounds[2].get("rejections") or ()
        }
        assert round2_laterals == {"+0.075", "-0.075"}, target_id
        round2_words = {
            str(rejection["candidate_id"]).split("DUBINS_")[1].split("_r")[0]
            for rejection in rounds[2].get("rejections") or ()
        }
        assert len(round2_words) >= 4, target_id


def test_every_round_records_cell_level_obstacle_rejections(results):
    for target_id, item in results.items():
        rounds = {int(rd["round"]): rd for rd in item["rounds"]}
        for index in (1, 2):
            rejections = rounds[index].get("rejections") or ()
            assert rejections, (target_id, index)
            for rejection in rejections:
                classes = set(rejection.get("classes") or ())
                assert CLASS_KNOWN_OBSTACLE in classes
                assert "INFEASIBLE" in classes
            assert rounds[index]["assessment"]["route_state"] in (
                "CONFIRMED_PHYSICAL_OBSTACLE",
            )


# --------------------------------------------------------------------------- #
# Evidence integrity
# --------------------------------------------------------------------------- #


def test_route_search_does_not_modify_occupancy_evidence(summary):
    """The merged occupancy digest is carried unchanged into the run artifact."""

    archived = json.loads(MERGED_OCCUPANCY.read_text(encoding="utf-8"))
    artifact_occupancy = summary["route_result_summary"]["occupancy"]
    assert (
        artifact_occupancy["status_digest_sha256"]
        == archived["status_digest_sha256"]
    )
    assert artifact_occupancy["status_counts"] == archived["status_counts"]
    assert artifact_occupancy["scene_id"].startswith("discovery:")


def test_unknown_and_outside_coverage_are_never_promoted(summary):
    counts = summary["route_result_summary"]["occupancy"]["status_counts"]
    archived = json.loads(MERGED_OCCUPANCY.read_text(encoding="utf-8"))
    assert counts == archived["status_counts"]
    # All three targets keep the archived CLEAR_AT_TESTED_QUERY identity; no
    # UNKNOWN/OUTSIDE_COVERAGE target entered the route search.
    for target in summary["targets"]:
        assert target["occupancy_status"] == "CLEAR_AT_TESTED_QUERY"
        assert target["target_status"] == "VALID"


# --------------------------------------------------------------------------- #
# Fail-closed gates
# --------------------------------------------------------------------------- #


def test_unverified_boundary_stays_fail_closed(results):
    """Paint-only bays keep UNKNOWN boundaries; PENDING_BOUNDARY never clears."""

    for target_id, item in results.items():
        binding = (item.get("provenance") or {}).get("binding") or {}
        assert binding.get("verified_boundary") is False
        assert binding.get("verified_open_mouth") is False
        semantics = binding.get("boundary_semantics") or []
        unknown = [
            record
            for record in semantics
            if record.get("boundary_type") == "UNKNOWN_BOUNDARY"
        ]
        assert unknown, target_id
        assert any(
            record.get("verification_status") == "EVIDENCE_CONFLICT"
            for record in unknown
        )
        assert "PENDING_BOUNDARY" in set(
            item.get("rejection_reasons") or ()
        ) or any(
            "PENDING_BOUNDARY" in (rejection.get("classes") or ())
            for rd in item["rounds"]
            for rejection in (rd.get("rejections") or ())
        )


def test_infeasible_route_never_reports_route_feasible(results):
    for target_id, item in results.items():
        assert item["route_feasible"] is False
        assert item["selected_candidate_id"] is None
        assert item["composition_status"] == "PENDING_EVIDENCE"
        assert item["assessment"]["route_state"] == "CONFIRMED_PHYSICAL_OBSTACLE"
        assert "NO_FEASIBLE_JOINT_CANDIDATE" in set(
            item.get("rejection_reasons") or ()
        )


# --------------------------------------------------------------------------- #
# Runtime safety
# --------------------------------------------------------------------------- #


def test_no_kernel_session_permit_or_vehicle_control(summary):
    safety = summary["safety"]
    assert safety["kernel_session"] == "ABSENT_BY_DESIGN"
    assert safety["permit"] == "ABSENT_BY_DESIGN"
    assert safety["parking_move"] == "NOT_CALLED"
    assert safety["apply_control"] is False
    assert safety["vehicle_motion"] == "NONE"
    assert safety["ego_transform_modification"] is False
    assert summary["inputs"]["archived_ego"]["kind"] == "archived_real_capture"


# --------------------------------------------------------------------------- #
# Strategy selection unit behaviour
# --------------------------------------------------------------------------- #


def _rejection(
    candidate_id: str,
    endpoint_id: str,
    classes: tuple[str, ...],
) -> CandidateRejection:
    return CandidateRejection(
        rejection_id=f"R1:{candidate_id}",
        candidate_id=candidate_id,
        generation_round=1,
        production_classification="INFEASIBLE_KNOWN_OBSTACLE",
        classes=classes,
        rejection_reasons=("INFEASIBLE_KNOWN_OBSTACLE",),
        evidence={},
        candidate_geometry={"staging_endpoint_id": endpoint_id},
    )


def _plan_with_endpoint(endpoint_id: str) -> JointParkingPlan:
    candidate = JointParkingCandidate(
        candidate_id=f"I_{endpoint_id}_DUBINS_LSL_r3.30",
        connector_planner="joint_scene",
        start_pose={"x": -4.2, "y": -11.7, "yaw_rad": -1.5707963267948966},
        connector={"family_id": "DUBINS_LSL_r3.30"},
        staging_pose={"endpoint_id": endpoint_id, "x": -10.3, "y": -25.0},
        approach={},
        alignment={},
        entry={"status": "ENTRY_INCOMPATIBLE"},
        feasible=False,
        classification="INFEASIBLE_KNOWN_OBSTACLE",
        rejection_reasons=("INFEASIBLE_KNOWN_OBSTACLE",),
    )
    return JointParkingPlan(
        status=JointPlanningStatus.INFEASIBLE,
        scene_id="test-scene",
        target_id="test-target",
        start_pose=VehicleStartPose(
            x=-4.2,
            y=-11.7,
            z=0.0,
            yaw_rad=-1.5707963267948966,
            speed_mps=0.0,
            source="test",
            captured_at_utc="2026-12-08T00:00:00+00:00",
        ),
        selected=None,
        candidates=(candidate,),
    )


def test_confirmed_physical_obstacle_selects_topology_escape_hatch():
    searched = ApproachEndpoint(
        endpoint_id="staging_a", x=-10.3, y=-25.0, yaw_rad=0.0,
        standoff_m=1.38, lateral_m=0.0,
    )
    unsearched = ApproachEndpoint(
        endpoint_id="staging_b", x=-10.3, y=-24.925, yaw_rad=0.0,
        standoff_m=1.38, lateral_m=0.075,
    )
    rejection = _rejection(
        "I_staging_a_DUBINS_LSL_r3.30", "staging_a",
        (CLASS_KNOWN_OBSTACLE, CLASS_INFEASIBLE),
    )
    strategy, termination, required = select_regeneration_strategy(
        _plan_with_endpoint("staging_a"),
        (rejection,),
        all_endpoints=(searched, unsearched),
    )
    assert termination is None
    assert strategy.strategy_id == "OBSTACLE_AWARE_TOPOLOGY_AND_ALTERNATIVE_STAGING"
    assert strategy.topology_search is True
    assert strategy.include_short_dubins is False
    assert strategy.entry_maneuver_search is False
    assert strategy.endpoints == (unsearched,)
    assert "evidence:confirmed_physical_obstacle" in strategy.reasons
    assert required == ()


def test_boundary_pending_only_yields_evidence_request_not_rerun():
    searched = ApproachEndpoint(
        endpoint_id="staging_a", x=-10.3, y=-25.0, yaw_rad=0.0,
        standoff_m=1.38, lateral_m=0.0,
    )
    unsearched = ApproachEndpoint(
        endpoint_id="staging_b", x=-10.3, y=-24.925, yaw_rad=0.0,
        standoff_m=1.38, lateral_m=0.075,
    )
    rejection = CandidateRejection(
        rejection_id="R1:I_staging_a",
        candidate_id="I_staging_a",
        generation_round=1,
        production_classification="PENDING_EVIDENCE",
        classes=(CLASS_PENDING_BOUNDARY, CLASS_UNKNOWN_CLEARANCE),
        rejection_reasons=("PENDING_BOUNDARY",),
        evidence={},
        candidate_geometry={"staging_endpoint_id": "staging_a"},
    )
    strategy, termination, required = select_regeneration_strategy(
        _plan_with_endpoint("staging_a"),
        (rejection,),
        all_endpoints=(searched, unsearched),
    )
    assert strategy is None
    assert termination == TERMINATION_PENDING_EVIDENCE
    assert set(required) == {
        "target_boundary_verification",
        "new_occupancy_observation",
    }
