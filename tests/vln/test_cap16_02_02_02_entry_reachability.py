"""CAP-16-02-02-02: layered Entry actuator reachability tests.

These pin the five independent layers (geometry / physical / command mapping /
closed-loop / overall) and the candidate-pipeline integration. Closed-loop
fixtures are either real production evidence (the CAP-16-01-04 run) or clearly
labelled synthetic; a synthetic fixture never claims real-vehicle support.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import pytest

from vln.carla.entry_reachability import (
    PRODUCTION_CLOSED_LOOP_EVIDENCE,
    STATUS_FEASIBLE_ACTUATOR,
    STATUS_FEASIBLE_CLOSED_LOOP,
    STATUS_INFEASIBLE,
    STATUS_UNKNOWN,
    ClosedLoopEvidence,
    SteeringModel,
    curvature_summary,
    evaluate_entry_reachability,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"


@dataclass(frozen=True)
class _Route:
    points: tuple
    cumulative: tuple
    length_m: float


def _route(points) -> _Route:
    pts = tuple((float(p[0]), float(p[1])) for p in points)
    cumulative = [0.0]
    for a, b in zip(pts, pts[1:]):
        cumulative.append(
            cumulative[-1] + math.hypot(b[0] - a[0], b[1] - a[1])
        )
    return _Route(pts, tuple(cumulative), cumulative[-1])


def _line(length_m: float = 8.0, step_m: float = 0.05) -> _Route:
    count = max(2, int(round(length_m / step_m)) + 1)
    return _route(
        [(index * length_m / (count - 1), 0.0) for index in range(count)]
    )


def _circle(radius_m: float, sweep_deg: float = 120.0, step_m: float = 0.05):
    length = radius_m * math.radians(sweep_deg)
    count = max(4, int(round(length / step_m)) + 1)
    return _route(
        [
            (
                radius_m * math.cos(math.radians(sweep_deg) * index / count),
                radius_m * math.sin(math.radians(sweep_deg) * index / count),
            )
            for index in range(count + 1)
        ]
    )


# --------------------------------------------------------------------------- #
# A. Geometry
# --------------------------------------------------------------------------- #


def test_straight_route_has_zero_demand_and_is_closed_loop_feasible() -> None:
    result = evaluate_entry_reachability(_line())
    assert result.geometric_status == "FEASIBLE"
    assert result.required_steer_deg == pytest.approx(0.0, abs=1e-6)
    assert result.required_command == pytest.approx(0.0, abs=1e-9)
    assert result.physical_steering_status == "FEASIBLE"
    assert result.command_mapping_status == "FEASIBLE"
    assert result.closed_loop_status == "FEASIBLE"
    assert result.overall_reachability == STATUS_FEASIBLE_CLOSED_LOOP
    assert result.execution_ready is True


def test_constant_radius_demand_matches_the_bicycle_model() -> None:
    radius = 3.56
    result = evaluate_entry_reachability(_circle(radius))
    expected = math.degrees(math.atan(3.0 / radius))
    assert result.max_curvature_m1 == pytest.approx(1.0 / radius, abs=2e-3)
    assert result.required_steer_deg == pytest.approx(expected, abs=0.1)
    assert result.min_curvature_radius_m == pytest.approx(radius, abs=0.02)


def test_radius_changes_demand_monotonically() -> None:
    wide = evaluate_entry_reachability(_circle(6.0))
    mid = evaluate_entry_reachability(_circle(3.56))
    tight = evaluate_entry_reachability(_circle(3.0))
    assert wide.required_steer_deg < mid.required_steer_deg < tight.required_steer_deg
    assert wide.required_command < mid.required_command < tight.required_command


def test_local_curvature_peak_is_not_the_declared_radius() -> None:
    # A sharp polyline kink has a larger windowed curvature than the smooth
    # arc it joins; the summary must use the actual local peak.
    points = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]
    for index in range(1, 40):
        angle = math.radians(1.5) * index
        points.append((2.0 + 3.56 * math.sin(angle), 3.56 * (1 - math.cos(angle))))
    result = curvature_summary(_route(points).points, _route(points).cumulative)
    assert result["max_abs_curvature_m1"] > 1.0 / 3.56 - 1e-3


def test_duplicate_sample_is_sampling_inconsistent() -> None:
    route = _route([(0.0, 0.0), (0.0, 0.0), (1.0, 0.0)])
    result = evaluate_entry_reachability(route)
    assert result.sampling_consistent is False
    assert result.geometric_status == "INFEASIBLE"
    assert result.overall_reachability == STATUS_INFEASIBLE


def test_left_and_right_curvature_have_equal_demand() -> None:
    left = _circle(4.0, sweep_deg=90.0)
    right = _route([(x, -y) for x, y in left.points])
    left_result = evaluate_entry_reachability(left)
    right_result = evaluate_entry_reachability(right)
    assert left_result.required_steer_deg == pytest.approx(
        right_result.required_steer_deg, abs=1e-3
    )


# --------------------------------------------------------------------------- #
# B. Physical steering
# --------------------------------------------------------------------------- #


def test_physical_limit_boundary() -> None:
    # A 3.0 m radius is exactly the 45 deg limit; discretised curvature can
    # land a hair over it, so the inside case uses 3.1 m and the outside 2.5 m.
    inside = evaluate_entry_reachability(_circle(3.1))
    assert inside.required_steer_deg < 45.0
    assert inside.physical_steering_status == "FEASIBLE"
    over = evaluate_entry_reachability(_circle(2.5))
    assert over.required_steer_deg > 45.0
    assert over.physical_steering_status == "INFEASIBLE"
    assert over.overall_reachability == STATUS_INFEASIBLE


def test_wheelbase_changes_required_steer() -> None:
    short = evaluate_entry_reachability(
        _circle(4.0), steering_model=SteeringModel(2.5, 45.0, 0.9)
    )
    long = evaluate_entry_reachability(
        _circle(4.0), steering_model=SteeringModel(3.5, 45.0, 0.9)
    )
    assert short.required_steer_deg < long.required_steer_deg


def test_invalid_steering_model_is_rejected() -> None:
    with pytest.raises(ValueError):
        SteeringModel(0.0, 45.0, 0.9)
    with pytest.raises(ValueError):
        SteeringModel(3.0, 0.0, 0.9)
    with pytest.raises(ValueError):
        SteeringModel(3.0, 45.0, 1.5)


# --------------------------------------------------------------------------- #
# C. Command mapping
# --------------------------------------------------------------------------- #


def test_command_mapping_uses_the_production_linear_law() -> None:
    result = evaluate_entry_reachability(_circle(3.56))
    assert result.required_command == pytest.approx(
        result.required_steer_deg / 45.0, abs=1e-4
    )
    assert result.max_commandable_steer_deg == pytest.approx(40.5, abs=1e-6)
    assert result.command_mapping_status == "FEASIBLE"


def test_command_clamp_saturation_is_infeasible() -> None:
    # 3.56 m needs 0.892 (ok); the bay03 local peak needs 0.930 (> 0.9).
    feasible = evaluate_entry_reachability(_circle(3.56))
    assert feasible.required_command <= 0.9 + 1e-9
    saturated = evaluate_entry_reachability(_circle(3.30))
    assert saturated.required_command > 0.9
    assert saturated.command_mapping_status == "INFEASIBLE"
    assert saturated.overall_reachability == STATUS_INFEASIBLE
    assert any(
        reason.startswith("required_command_exceeds_clamp")
        for reason in saturated.reasons
    )


def test_command_limit_is_consumed_from_the_model() -> None:
    tight = evaluate_entry_reachability(
        _circle(3.56), steering_model=SteeringModel(3.0, 45.0, 0.85)
    )
    assert tight.command_mapping_status == "INFEASIBLE"


# --------------------------------------------------------------------------- #
# D. Closed-loop evidence
# --------------------------------------------------------------------------- #


def test_closed_loop_requires_real_evidence() -> None:
    missing = ClosedLoopEvidence(
        source_id="none",
        provenance=(),
        quality="MISSING",
        vehicle="unknown",
        map_name="unknown",
        speed_range_mps=(0.0, 0.0),
        sample_count=0,
        high_command_sample_count=0,
        response_ratio_low=0.8,
        response_ratio_median=0.8,
        response_ratio_high=0.9,
        max_observed_command=0.0,
        notes="",
        scope_notes="",
    )
    result = evaluate_entry_reachability(_line(), closed_loop_evidence=missing)
    assert result.closed_loop_status == STATUS_UNKNOWN
    assert result.overall_reachability == STATUS_FEASIBLE_ACTUATOR
    assert result.execution_ready is False


def test_synthetic_evidence_cannot_claim_closed_loop() -> None:
    synthetic = ClosedLoopEvidence(
        source_id="synthetic-fixture",
        provenance=("tests/vln/test_cap16_02_02_02_entry_reachability.py",),
        quality="SYNTHETIC",
        vehicle="kinematic",
        map_name="none",
        speed_range_mps=(0.0, 0.5),
        sample_count=10,
        high_command_sample_count=5,
        response_ratio_low=0.9,
        response_ratio_median=0.95,
        response_ratio_high=0.99,
        max_observed_command=0.9,
        notes="synthetic",
        scope_notes="not real",
    )
    result = evaluate_entry_reachability(_line(), closed_loop_evidence=synthetic)
    assert result.closed_loop_status == STATUS_UNKNOWN
    assert result.evidence_quality == "SYNTHETIC"
    assert result.execution_ready is False


def test_real_evidence_gap_is_unknown_and_above_is_infeasible() -> None:
    # Production evidence: support ~31.30 deg, upper ~39.55 deg.
    supported = evaluate_entry_reachability(_circle(6.0))
    assert supported.closed_loop_status == "FEASIBLE"
    gap = evaluate_entry_reachability(_circle(4.1))  # ~36.2 deg
    assert gap.closed_loop_status == STATUS_UNKNOWN
    assert gap.overall_reachability == STATUS_FEASIBLE_ACTUATOR
    assert gap.execution_ready is False
    above = evaluate_entry_reachability(_circle(3.6))  # ~39.8 deg
    assert above.command_mapping_status == "FEASIBLE"
    assert above.closed_loop_status == "INFEASIBLE"
    assert above.overall_reachability == STATUS_INFEASIBLE


def test_production_evidence_is_real_and_provenanced() -> None:
    assert PRODUCTION_CLOSED_LOOP_EVIDENCE.is_real
    assert PRODUCTION_CLOSED_LOOP_EVIDENCE.sample_count >= 200
    assert PRODUCTION_CLOSED_LOOP_EVIDENCE.provenance
    assert (
        PRODUCTION_CLOSED_LOOP_EVIDENCE.response_ratio_low
        < PRODUCTION_CLOSED_LOOP_EVIDENCE.response_ratio_high
    )


def test_production_evidence_matches_the_real_records() -> None:
    """Recompute the ratios from the archived CARLA records (no fabrication)."""

    path = (
        REPO_ROOT
        / "docs/evidence/cap-16-01-04/carla/run-01-entry-only/"
        "kernel_bridge_transactions.jsonl"
    )
    if not path.is_file():
        pytest.skip("real CAP-16-01-04 Entry evidence is absent")
    payload = json.loads(path.read_text(encoding="utf-8").splitlines()[0])
    records = (payload.get("vehicle") or {}).get("records") or []
    wheelbase = 3.0
    max_steer = math.radians(45.0)
    ratios = []
    commands = []
    for first, second in zip(records, records[1:]):
        dt = second["t"] - first["t"]
        if dt <= 0.0:
            continue
        speed = 0.5 * (first.get("speed", 0.0) + second.get("speed", 0.0))
        if speed < 0.1:
            continue
        command = first.get("command") or {}
        steer = command.get("steer") if isinstance(command, dict) else None
        if steer is None or abs(steer) < 1e-6:
            continue
        yaw_a = math.radians(first.get("yaw_deg", 0.0))
        yaw_b = math.radians(second.get("yaw_deg", 0.0))
        turn = (yaw_b - yaw_a + math.pi) % (2.0 * math.pi) - math.pi
        delta_eff = math.atan(wheelbase * (turn / dt) / speed)
        ratios.append(abs(delta_eff) / (max_steer * abs(steer)))
        commands.append(abs(steer))
    assert len(ratios) == PRODUCTION_CLOSED_LOOP_EVIDENCE.sample_count
    high = sorted(
        ratio for ratio, command in zip(ratios, commands) if command >= 0.6
    )
    assert len(high) == PRODUCTION_CLOSED_LOOP_EVIDENCE.high_command_sample_count

    def quantile_type7(values, probability):
        """Hyndman-Fan type 7: linear interpolation between order statistics."""

        values = sorted(values)
        h = probability * (len(values) - 1)
        low = int(math.floor(h))
        high = min(low + 1, len(values) - 1)
        return values[low] + (h - low) * (values[high] - values[low])

    assert quantile_type7(high, 0.1) == pytest.approx(
        PRODUCTION_CLOSED_LOOP_EVIDENCE.response_ratio_low, abs=1e-6
    )
    assert quantile_type7(high, 0.5) == pytest.approx(
        PRODUCTION_CLOSED_LOOP_EVIDENCE.response_ratio_median, abs=1e-6
    )
    assert quantile_type7(high, 0.9) == pytest.approx(
        PRODUCTION_CLOSED_LOOP_EVIDENCE.response_ratio_high, abs=1e-6
    )
    assert max(commands) == pytest.approx(
        PRODUCTION_CLOSED_LOOP_EVIDENCE.max_observed_command, abs=0.005
    )


# --------------------------------------------------------------------------- #
# E. Candidate integration (real bay03 scene)
# --------------------------------------------------------------------------- #

pytestmark_scene = pytest.mark.skipif(
    not PROBE.is_file(), reason="geometry probe evidence is absent"
)


@pytest.fixture(scope="module")
def selected_profile():
    from vln.carla.entry_scene import select_profile_entry_route
    from vln.carla.target_profiles import require_target_profile

    probe = json.loads(PROBE.read_text(encoding="utf-8"))
    obstacles = tuple(
        (float(point[0]), float(point[1]))
        for point in probe["obstacle_points"]
    )
    return select_profile_entry_route(
        require_target_profile("bay03", "park_slot"),
        task_id="cap16-02-02-02-test",
        actual_pose=(-4.0633, -17.1743, math.radians(-89.7109)),
        obstacle_points=obstacles,
    )


@pytestmark_scene
def test_every_candidate_carries_reachability(selected_profile) -> None:
    _route_obj, audit = selected_profile
    selection = audit["candidate_selection"]
    assert selection["candidates"], "scene must generate candidates"
    for candidate in selection["candidates"]:
        reachability = candidate.get("reachability")
        assert reachability is not None, candidate["candidate_id"]
        assert reachability["overall_reachability"] in {
            "FEASIBLE_GEOMETRY",
            "FEASIBLE_ACTUATOR",
            "FEASIBLE_CLOSED_LOOP",
            "UNKNOWN",
            "BLOCKED",
            "INFEASIBLE",
        }


@pytestmark_scene
def test_bay03_selected_candidate_is_not_execution_ready(
    selected_profile,
) -> None:
    """CAP-16-02-03-01: the larger-radius arc clears command mapping but not
    the closed-loop evidence band, so selection is still not execution.

    The old 3.56 m production arc / cubic cut-in demanded 41.85 deg (0.930
    command) and failed the command layer outright. The scene-derived solved
    arc (R about 4.10 m) is command-feasible (about 0.80) but lands inside the
    real CARLA response evidence gap, so the honest overall tier is
    FEASIBLE_ACTUATOR (closed-loop UNKNOWN), never execution_ready.
    """

    _route_obj, audit = selected_profile
    selection = audit["candidate_selection"]
    assert selection["status"] == "SELECTED"  # selected for planning
    assert audit["execution_ready"] is False  # not ready for execution
    reachability = audit["reachability"]
    assert reachability["geometric_status"] == "FEASIBLE"
    assert reachability["physical_steering_status"] == "FEASIBLE"
    assert reachability["command_mapping_status"] == "FEASIBLE"
    assert reachability["required_command"] <= 0.9 + 1e-9
    assert reachability["closed_loop_status"] == STATUS_UNKNOWN
    assert reachability["overall_reachability"] == STATUS_FEASIBLE_ACTUATOR
    assert reachability["execution_ready"] is False
    assert any(
        reason.startswith("required_steer_inside_evidence_gap")
        for reason in reachability["reasons"]
    )
    # The geometry audit's boundary/obstacle semantics are untouched.
    assert "terminal_footprint_inside_bay" in audit
    assert "min_obstacle_clearance_m" in audit


@pytestmark_scene
def test_unknown_candidate_is_never_execution_ready(selected_profile) -> None:
    _route_obj, audit = selected_profile
    for candidate in audit["candidate_selection"]["candidates"]:
        reachability = candidate["reachability"]
        if reachability["overall_reachability"] in {"UNKNOWN", "FEASIBLE_ACTUATOR"}:
            assert reachability["execution_ready"] is False
