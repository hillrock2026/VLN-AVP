"""CAP-18.03-03-01: bidirectional kinodynamic search and gear requirements."""

from __future__ import annotations

import math
import sys
from dataclasses import replace
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
for candidate in (REPO_ROOT / "src", REPO_ROOT / "tests/vln"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

import test_kinodynamic_connector_search as helpers  # noqa: E402

from vln.carla.kinodynamic_connector_search import (  # noqa: E402
    STATUS_PATH_FOUND,
    STATUS_SEARCH_LIMIT,
    ConnectorSearchConfig,
    _gear_summary,
    _primitive_for,
    plan_kinodynamic_connector,
)
from vln.carla.north_w6_connector_search import (  # noqa: E402
    GEAR_FORWARD,
    GEAR_REVERSE,
    Pose2D,
    arc_primitive,
    line_primitive,
    sample_primitives,
)
from vln.skills import TaskConstraints  # noqa: E402
from vln.skills.validator import IssueCode  # noqa: E402

from vln.carla.scene_approach_planning import (  # noqa: E402
    ConnectorCandidate,
    _forward_only_check,
)


def _narrow_corridor_scene():
    walls = []
    for y in [-12.0 + i * 0.2 for i in range(51)]:
        for x in (-7.2, -4.8):
            walls.append(helpers._cell(x, y))
    return helpers._scene(
        known_cells=walls,
        start=(-6.0, -8.0, -90.0),
        nx=400,
        ny=400,
    )


def _reverse_required_result(config=None):
    scene = _narrow_corridor_scene()
    endpoint = helpers._Endpoint(-6.0, -4.0, -90.0)
    return scene, plan_kinodynamic_connector(
        scene,
        endpoint,
        config or ConnectorSearchConfig(allow_reverse=True, max_expansions=2000),
    )


def test_reverse_line_and_arc_geometry_and_sampling():
    start = Pose2D(0.0, 0.0, 0.0)
    line = line_primitive(start, 2.0, gear=GEAR_REVERSE)
    assert (line.end.x, line.end.y) == pytest.approx((-2.0, 0.0))
    sampled = sample_primitives([line], 0.1)
    assert (sampled[-1].x, sampled[-1].y) == pytest.approx((-2.0, 0.0))
    assert sampled[-1].gear == GEAR_REVERSE

    arc = arc_primitive(
        start, 3.0, -math.radians(30.0), gear=GEAR_REVERSE
    )
    sampled = sample_primitives([arc], 0.1)
    assert (sampled[-1].x, sampled[-1].y) == pytest.approx(
        (arc.end.x, arc.end.y)
    )
    assert sampled[-1].yaw_rad == pytest.approx(arc.end.yaw_rad)
    # Left steering while reversing turns the world path clockwise.
    assert arc.steer_direction == "LEFT"
    assert arc.direction == "RIGHT"
    assert arc.gear == GEAR_REVERSE


def test_reverse_successor_steering_signs():
    start = Pose2D(0.0, 0.0, 0.0)
    left = _primitive_for(start, "L", 1.0, 3.0, 0.6, gear=GEAR_REVERSE)
    right = _primitive_for(start, "R", 1.0, 3.0, 0.6, gear=GEAR_REVERSE)
    assert left.delta_psi_rad < 0.0
    assert right.delta_psi_rad > 0.0
    assert left.steer_direction == "LEFT"
    assert right.steer_direction == "RIGHT"


def test_forward_only_baseline_preserves_forward_motion():
    scene = helpers._scene()
    endpoint = helpers._Endpoint(-6.0, -16.0, -90.0)
    result = plan_kinodynamic_connector(
        scene, endpoint, ConnectorSearchConfig(max_expansions=4000)
    )
    assert result.status == STATUS_PATH_FOUND
    assert result.gear_transitions == 0
    assert result.reverse_segment_count == 0
    assert all(direction == GEAR_FORWARD for direction in result.motion_directions)


def test_narrow_corridor_forward_only_fails_bidirectional_finds_cusp_route():
    scene, bidirectional = _reverse_required_result()
    forward_only = plan_kinodynamic_connector(
        scene,
        helpers._Endpoint(-6.0, -4.0, -90.0),
        ConnectorSearchConfig(max_expansions=2000),
    )
    assert forward_only.status == STATUS_SEARCH_LIMIT
    assert forward_only.reverse_segment_count == 0
    assert bidirectional.status == STATUS_PATH_FOUND
    assert bidirectional.reverse_segment_count > 0
    assert bidirectional.gear_transitions >= 1
    assert bidirectional.cusp_poses
    assert bidirectional.closure_successes >= 1
    cusp = bidirectional.cusp_poses[0]
    assert cusp["from_gear"] != cusp["to_gear"]
    # The exact cusp pose is a real primitive boundary and is continuous.
    for previous, current in zip(
        bidirectional.primitives, bidirectional.primitives[1:]
    ):
        assert math.hypot(
            previous.end.x - current.start.x,
            previous.end.y - current.start.y,
        ) <= 1e-9
        assert abs(
            math.remainder(
                previous.end.yaw_rad - current.start.yaw_rad, 2 * math.pi
            )
        ) <= 1e-9


def test_gear_transition_budget_is_enforced():
    scene = _narrow_corridor_scene()
    endpoint = helpers._Endpoint(-6.0, -4.0, -90.0)
    result = plan_kinodynamic_connector(
        scene,
        endpoint,
        ConnectorSearchConfig(
            allow_reverse=True,
            max_expansions=2000,
            max_gear_transitions=0,
        ),
    )
    assert result.status != STATUS_PATH_FOUND
    assert result.reverse_segment_count == 0


def test_gear_transition_cost_and_summary():
    forward = line_primitive(Pose2D(0.0, 0.0, 0.0), 1.0)
    reverse = line_primitive(forward.end, 1.0, gear=GEAR_REVERSE)
    forward_again = line_primitive(reverse.end, 1.0)
    summary = _gear_summary((forward, reverse, forward_again))
    assert summary["gear_transitions"] == 2
    assert summary["reverse_segment_count"] == 1
    assert summary["reverse_length_m"] == pytest.approx(1.0)
    assert summary["motion_directions"] == (
        GEAR_FORWARD,
        GEAR_REVERSE,
        GEAR_FORWARD,
    )
    assert len(summary["cusp_poses"]) == 2


def test_bidirectional_search_is_deterministic():
    _, first = _reverse_required_result()
    _, second = _reverse_required_result()
    assert first.status == second.status
    assert first.expansions == second.expansions
    assert first.gear_transitions == second.gear_transitions
    assert [item.to_metadata() for item in first.primitives] == [
        item.to_metadata() for item in second.primitives
    ]
    assert first.to_metadata() == second.to_metadata()


def test_kinematic_check_accepts_bidirectional_and_counts_cusps():
    scene = helpers._scene()
    start = Pose2D(-6.0, -8.0, -math.pi / 2.0)
    reverse = line_primitive(start, 1.2, gear=GEAR_REVERSE)
    forward = line_primitive(reverse.end, 1.2)
    candidate = ConnectorCandidate(
        candidate_id="synthetic-bidirectional",
        family_id="HYBRID_ASTAR",
        start_pose=start,
        endpoint_id="synthetic",
        target=Pose2D(forward.end.x, forward.end.y, forward.end.yaw_rad),
        primitives=(reverse, forward),
    )
    check = _forward_only_check(scene, candidate)
    assert check["status"] == "BIDIRECTIONAL_VALID"
    assert check["no_reverse_segment"] is False
    assert check["gear_transitions"] == 1
    assert check["motion_directions"] == [GEAR_REVERSE, GEAR_FORWARD]
    assert check["cusp_poses"][0]["from_gear"] == GEAR_REVERSE


def test_kinematic_check_keeps_forward_only_status():
    scene = helpers._scene()
    start = Pose2D(-6.0, -8.0, -math.pi / 2.0)
    first = line_primitive(start, 1.2)
    second = line_primitive(first.end, 1.2)
    candidate = ConnectorCandidate(
        candidate_id="synthetic-forward",
        family_id="HYBRID_ASTAR",
        start_pose=start,
        endpoint_id="synthetic",
        target=Pose2D(second.end.x, second.end.y, second.end.yaw_rad),
        primitives=(first, second),
    )
    check = _forward_only_check(scene, candidate)
    assert check["status"] == "FORWARD_ONLY_VALID"
    assert check["no_reverse_segment"] is True
    assert check["gear_transitions"] == 0


# ---------------------------------------------------------------------------
# Skill composition: a geometric reverse route without a verified reverse
# contract must stay non-executable.
# ---------------------------------------------------------------------------


def _composer_fixtures():
    import test_ab02_joint_parking as ab02

    plan = ab02._plan(
        ab02._start("w7", -4.2, -11.7, -90.0), ab02._clear_grid()
    )
    assert plan.selected is not None
    evidence = ab02._evidence(plan.selected)
    return ab02, evidence


def test_composer_requires_verified_reverse_contract():
    ab02, evidence = _composer_fixtures()
    reversible = replace(
        evidence,
        connector={
            **dict(evidence.connector),
            "gear_transitions": 1,
            "reverse_segment_count": 1,
            "motion_directions": ["REVERSE", "FORWARD"],
        },
    )
    registry = ab02.build_default_registry()
    composition = ab02.SkillComposer().compose(
        ab02.CompositionRequest(
            task=ab02.TASK,
            scene=ab02._wide_scene(),
            constraints=TaskConstraints(allow_reverse=True),
            planning=ab02.PlanningEvidence(joint=reversible),
        ),
        registry,
    )
    assert composition.status == ab02.CompositionStatus.PENDING_EVIDENCE
    assert any(
        "reverse_gear_transition_requires_verified_skill_contract" in item
        for item in composition.unresolved_constraints
    )
    assert (
        composition.graph.metadata["gear_transitions"]["reverse_skill_contract"]
        == "MISSING"
    )
    assert (
        composition.graph.metadata["gear_transitions"]["count"] == 1
    )
    validation = ab02.SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
        planning=ab02.PlanningEvidence(joint=reversible),
    ).validate(composition.graph)
    assert IssueCode.SKILL_NOT_EXECUTABLE in set(validation.issues) or (
        not validation.ok
    )


def test_composer_does_not_require_reverse_contract_without_cusp():
    ab02, evidence = _composer_fixtures()
    composition = ab02.SkillComposer().compose(
        ab02.CompositionRequest(
            task=ab02.TASK,
            scene=ab02._wide_scene(),
            constraints=TaskConstraints(allow_reverse=True),
            planning=ab02.PlanningEvidence(joint=evidence),
        ),
        ab02.build_default_registry(),
    )
    assert not any(
        "reverse_gear_transition_requires" in item
        for item in composition.unresolved_constraints
    )