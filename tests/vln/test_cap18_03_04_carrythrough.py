"""CAP-18.03-04: candidate carry-through and reverse preflight tests."""

from __future__ import annotations

import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.north_w6_connector_search import (  # noqa: E402
    CellGrid,
    Pose2D,
    arc_primitive,
    line_primitive,
)
from vln.carla.reverse_motion import (  # noqa: E402
    REVERSE_ROUTE_INVALID,
    REVERSE_ROUTE_VALID,
    validate_reverse_route,
)
from vln.carla.scene_route_discovery import (  # noqa: E402
    _assessment_candidate,
    _planning_evidence,
)
from vln.skills import JointCandidateEvidence  # noqa: E402
from vln.skills.contract import SkillStatus  # noqa: E402
from vln.skills.production_stages import build_production_registry  # noqa: E402


class _Candidate:
    def __init__(
        self,
        candidate_id,
        *,
        feasible=False,
        classification="PENDING_BOUNDARY_VERIFICATION",
        gear_transitions=0,
        reverse_segments=0,
        hard_failures=(),
        known=0,
        unknown=0,
        outside=0,
    ):
        self.candidate_id = candidate_id
        self.feasible = feasible
        self.classification = classification
        self.start_pose = {"x": 0.0, "y": 0.0, "yaw_deg": 0.0}
        self.staging_pose = {"endpoint_id": "staging", "x": -4.0, "y": -16.5}
        self.approach = {"status": "GEOMETRIC_CONTINUITY_VALID"}
        self.alignment = {"status": "GEOMETRIC_CONTINUITY_VALID"}
        self.entry = {"status": "ENTRY_ROUTE_OK"}
        self.rejection_reasons = (
            () if feasible else ("PENDING_BOUNDARY_VERIFICATION",)
        )
        self.soft_costs = {}
        self.connector_planner = "vln.connector.topology"
        self.connector = {
            "gear_transitions": gear_transitions,
            "reverse_segment_count": reverse_segments,
            "motion_directions": (
                ["FORWARD", "REVERSE", "FORWARD"] if reverse_segments else ["FORWARD"]
            ),
            "hard_failures": list(hard_failures),
            "known_obstacle_pose_count": known,
            "unknown_pose_count": unknown,
            "outside_coverage_pose_count": outside,
        }

    def to_metadata(self):
        return {
            "candidate_id": self.candidate_id,
            "feasible": self.feasible,
            "start_pose": self.start_pose,
            "connector": self.connector,
            "staging_pose": self.staging_pose,
            "approach": self.approach,
            "alignment": self.alignment,
            "entry": self.entry,
            "rejection_reasons": list(self.rejection_reasons),
            "soft_costs": self.soft_costs,
            "connector_planner": self.connector_planner,
        }


def _plan(candidates, selected=None):
    return SimpleNamespace(
        selected=selected,
        candidates=tuple(candidates),
        start_pose={"x": -4.2, "y": -11.7, "yaw_deg": -90.0},
        inputs_metadata={},
        config={},
        search_telemetry={},
    )


def test_pending_search_candidate_is_formally_assessed():
    forward = _Candidate("I_analytic", classification="PENDING_BOUNDARY_VERIFICATION")
    pending = _Candidate("K_staging_HYBRID_ASTAR", gear_transitions=2, reverse_segments=1)
    plan = _plan((forward, pending))
    chosen = _assessment_candidate(plan)
    assert chosen is not None
    assert chosen.candidate_id == "K_staging_HYBRID_ASTAR"

    evidence = _planning_evidence(plan)
    assert evidence.joint is None
    assert isinstance(evidence.candidate_source, JointCandidateEvidence)
    assert evidence.candidate_source.feasible is False
    assert evidence.candidate_source.connector["gear_transitions"] == 2
    assert evidence.candidate_source.connector["reverse_segment_count"] == 1


def test_candidate_with_hard_failure_is_not_an_assessment_candidate():
    failed = _Candidate(
        "K_failed",
        hard_failures=("footprint_intersects_known_obstacle_cell",),
        known=3,
    )
    assert _assessment_candidate(_plan((failed,))) is None


def test_candidate_with_known_obstacle_pose_is_not_an_assessment_candidate():
    failed = _Candidate("K_known", known=2)
    assert _assessment_candidate(_plan((failed,))) is None


def test_feasible_selected_candidate_keeps_existing_planning_evidence():
    selected = _Candidate("I_selected", feasible=True, classification="FEASIBLE")
    plan = _plan((selected,), selected=selected)
    evidence = _planning_evidence(plan)
    assert evidence.joint is not None
    assert evidence.joint.feasible is True
    assert evidence.candidate_source is None


def _inputs():
    grid = CellGrid(
        origin_x=-10.0,
        origin_y=-20.0,
        step_m=0.2,
        nx=50,
        ny=50,
        statuses=("KNOWN_CLEAR_AT_TESTED_QUERY",) * 2500,
    )
    return SimpleNamespace(cells=grid)


def test_reverse_route_preflight_accepts_continuous_cusp():
    start = Pose2D(-4.2, -11.7, -math.pi / 2)
    first = line_primitive(start, 1.0)
    reverse = arc_primitive(
        first.end, 3.0, -math.radians(10.0), gear="REVERSE"
    )
    last = line_primitive(reverse.end, 1.0)
    validation = validate_reverse_route(
        (first, reverse, last),
        footprint=None,
        wheelbase_m=3.0,
        max_steer_deg=45.0,
        min_radius_m=3.0,
        inputs=None,
    )
    assert validation.status == REVERSE_ROUTE_VALID
    assert validation.reverse_segment_count == 1
    assert validation.gear_transitions == 2
    assert len(validation.cusp_poses) == 2


def test_reverse_route_preflight_rejects_no_reverse_and_radius_violation():
    start = Pose2D(-4.2, -11.7, 0.0)
    only_forward = (line_primitive(start, 1.0),)
    no_reverse = validate_reverse_route(
        only_forward,
        footprint=None,
        wheelbase_m=3.0,
        max_steer_deg=45.0,
        min_radius_m=3.0,
        inputs=None,
    )
    assert no_reverse.status == REVERSE_ROUTE_INVALID
    assert "no_reverse_segment" in no_reverse.reasons

    tight = arc_primitive(start, 2.0, math.radians(10.0), gear="REVERSE")
    bad_radius = validate_reverse_route(
        (tight,),
        footprint=None,
        wheelbase_m=3.0,
        max_steer_deg=45.0,
        min_radius_m=3.0,
        inputs=None,
    )
    assert bad_radius.status == REVERSE_ROUTE_INVALID
    assert "radius_below_legal_minimum" in bad_radius.reasons


def test_reverse_route_preflight_fails_closed_on_known_cell():
    start = Pose2D(-5.0, -15.0, 0.0)
    first = line_primitive(start, 0.6)
    reverse = line_primitive(first.end, 0.6, gear="REVERSE")
    last = line_primitive(reverse.end, 0.6)
    grid = CellGrid(
        origin_x=-10.0,
        origin_y=-20.0,
        step_m=0.2,
        nx=50,
        ny=50,
        statuses=("KNOWN_OBSTACLE",) * 2500,
    )
    validation = validate_reverse_route(
        (first, reverse, last),
        footprint=SimpleNamespace(
            corners=lambda x, y, yaw: (
                (x - 0.5, y - 0.4),
                (x + 0.5, y - 0.4),
                (x + 0.5, y + 0.4),
                (x - 0.5, y + 0.4),
            )
        ),
        wheelbase_m=3.0,
        max_steer_deg=45.0,
        min_radius_m=3.0,
        inputs=SimpleNamespace(
            cells=grid,
            w6=SimpleNamespace(
                footprint=SimpleNamespace(
                    corners=lambda x, y, yaw: (
                        (x - 0.5, y - 0.4),
                        (x + 0.5, y - 0.4),
                        (x + 0.5, y + 0.4),
                        (x - 0.5, y + 0.4),
                    )
                )
            ),
        ),
    )
    assert validation.status == REVERSE_ROUTE_INVALID
    assert validation.known_obstacle_pose_count > 0 or validation.unknown_pose_count > 0

def test_reverse_contract_is_registered_but_not_executable():
    contract = build_production_registry().try_get("vln.motion.reverse")
    assert contract is not None
    assert contract.status == SkillStatus.UNAVAILABLE
    assert contract.kernel_capability == "parking.move"
    assert any(item.code == "vehicle_stopped" for item in contract.preconditions)
