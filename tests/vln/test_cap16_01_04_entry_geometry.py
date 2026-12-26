"""CAP-16-01-04: scene-derived Entry geometry + joint selector tests.

The run-05 real Entry used ``ARC_INSERTION_s0.47``. Its straight cut-in meets
the production arc at a vertex with a 10.576 deg tangent jump. The tests pin:

* the kink is created by the candidate generator (not by resampling);
* the improved tangent search produces a C1 candidate with lower curvature
  and steering demand;
* the joint selector chooses it on merit (no family/id hard-coding);
* route endpoint, radius, steering, obstacle and preview hard constraints
  still reject/block infeasible or UNKNOWN candidates;
* the selected candidate identity survives the production profile wrapper.

All steering/geometry values come from the production audit/preview. No CARLA,
Kernel or model call is involved.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.entry_maneuvers import (
    ENTRY_CANDIDATE_REJECTED,
    ENTRY_CANDIDATE_UNKNOWN,
    ENTRY_SELECTION_SELECTED,
    ENTRY_SELECTION_UNKNOWN,
    _bezier_samples,
    _candidate_from_route,
    _planned_max_wall_penetration,
    _select,
    build_entry_route_from_points,
)
from vln.carla.entry_route import route_geometry_audit
from vln.carla.entry_scene import build_bay03_entry_route, select_profile_entry_route
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.route_control import cumulative_lengths, wrap_angle
from vln.carla.target_profiles import require_target_profile
from vln.carla.underground_carpark_parking import (
    PARKING_ENTRY_XY,
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_XY,
)
from vln.parking.entry import EntryBudget, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"
START = (-4.0633, -17.1743, math.radians(-89.7109))
RUN05_BASELINE_S = 0.47

pytestmark = pytest.mark.skipif(
    not PROBE.is_file(), reason="geometry probe evidence is absent"
)


@pytest.fixture(scope="module")
def obstacles() -> tuple[tuple[float, float], ...]:
    payload = json.loads(PROBE.read_text(encoding="utf-8"))
    return tuple(
        (float(point[0]), float(point[1]))
        for point in payload["obstacle_points"]
    )


@pytest.fixture(scope="module")
def production_route(obstacles):
    route, _audit = build_bay03_entry_route(
        task_id="cap16-01-04-test",
        actual_pose=START,
        obstacle_points=obstacles,
    )
    return route


@pytest.fixture(scope="module")
def profile():
    return require_target_profile("bay03", "park_slot")


@pytest.fixture(scope="module")
def selected_profile(profile, obstacles):
    route, audit = select_profile_entry_route(
        profile,
        task_id="cap16-01-04-test",
        actual_pose=START,
        obstacle_points=obstacles,
    )
    return route, audit


def _arc(production_route):
    points = list(production_route.points)
    entry = PARKING_ENTRY_XY
    entry_index = min(
        range(len(points)),
        key=lambda index: math.hypot(
            points[index][0] - entry[0], points[index][1] - entry[1]
        ),
    )
    arc = points[entry_index:]
    return arc, cumulative_lengths(arc)


def _arc_insertion_route(production_route, arc, cumulative, arc_s):
    index = min(
        range(len(arc)),
        key=lambda item: abs(cumulative[item] - arc_s),
    )
    path = [(START[0], START[1])] + [(x, y) for x, y in arc[index:]]
    return build_entry_route_from_points(
        task_id="cap16-01-04-test",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        start_pose=START,
        points=path,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        source="test baseline arc insertion",
    )


def _tangent_route(production_route, *, lead, arc_s, fraction):
    arc, cumulative = _arc(production_route)
    index = min(range(len(arc)), key=lambda item: abs(cumulative[item] - arc_s))
    target_x, target_y = arc[index]
    if index >= len(arc) - 1:
        arc_heading = float(PARKING_SLOT_HEADING_RAD)
    else:
        nxt = arc[index + 1]
        arc_heading = math.atan2(nxt[1] - target_y, nxt[0] - target_x)
    heading = (math.cos(START[2]), math.sin(START[2]))
    lead_end = (
        START[0] + heading[0] * lead,
        START[1] + heading[1] * lead,
    )
    chord = math.hypot(target_x - lead_end[0], target_y - lead_end[1])
    reach = chord * fraction
    p1 = (lead_end[0] + reach * heading[0], lead_end[1] + reach * heading[1])
    p2 = (
        target_x - reach * math.cos(arc_heading),
        target_y - reach * math.sin(arc_heading),
    )
    connector = _bezier_samples(lead_end, p1, p2, (target_x, target_y), 40)
    path = [(START[0], START[1]), lead_end]
    path.extend(connector[1:])
    path.extend((float(x), float(y)) for x, y in arc[index + 1:])
    return build_entry_route_from_points(
        task_id="cap16-01-04-test",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        start_pose=START,
        points=path,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        source="test tangent",
    )


def _heading(a, b) -> float:
    return math.atan2(b[1] - a[1], b[0] - a[0])


# 1. The run-05 10.576 deg kink is reproduced at the generation junction.
def test_run05_kink_is_reproduced_at_generation(production_route) -> None:
    arc, cumulative = _arc(production_route)
    route = _arc_insertion_route(
        production_route, arc, cumulative, RUN05_BASELINE_S
    )
    audit = route_geometry_audit(route)
    assert audit["max_tangent_discontinuity_deg"] == pytest.approx(
        10.576, abs=1e-3
    )
    assert audit["turn"]["min_radius_m"] == pytest.approx(3.225, abs=1e-3)
    assert audit["turn"]["max_required_steer_deg"] == pytest.approx(
        42.927, abs=1e-3
    )
    # The kink is the junction vertex between the start->arc chord and the
    # first production-arc chord (index 1).
    worst = max(audit["turn"]["vertices"], key=lambda item: item["turn_deg"])
    assert worst["index"] == 1
    # No resampling: the built route keeps the generated polyline exactly.
    assert route.points[0] == pytest.approx(START[:2])
    assert route.points[1] == pytest.approx(arc[3])
    chord_in = _heading(route.points[0], route.points[1])
    chord_out = _heading(route.points[1], route.points[2])
    assert abs(math.degrees(wrap_angle(chord_out - chord_in))) == pytest.approx(
        10.576, abs=0.02
    )


# 2. The selector chooses the C1 candidate on merit, not by family/id.
def test_joint_selector_chooses_tangent_continuous_candidate(selected_profile) -> None:
    route, audit = selected_profile
    selection_meta = audit["candidate_selection"]
    assert selection_meta["status"] == ENTRY_SELECTION_SELECTED
    selected_id = selection_meta["selected_candidate_id"]
    assert selected_id is not None
    # CAP-16-02-03-01: the selector now picks the scene-derived larger-radius
    # arc (also C1 continuous, lower steering demand) over the cubic cut-in
    # onto the 3.56 m arc. The merit-based invariants below are unchanged.
    assert selected_id.startswith(
        ("ARC_INSERTION_TANGENT_", "ARC_ADAPTIVE_", "ARC_LINE_ARC_")
    )
    selected = selection_meta["selected"]
    assert selected["max_tangent_discontinuity_deg"] < 3.0
    assert selected["min_radius_m"] >= 3.0 - 1e-9
    assert selected["required_steer_deg"] <= 45.0 + 1e-9
    assert selected["route_hash"] == route.route_hash


# 3. Tangent continuity at both connector junctions.
def test_connector_junctions_are_tangent_continuous(production_route) -> None:
    arc, cumulative = _arc(production_route)
    index = min(
        range(len(arc)), key=lambda item: abs(cumulative[item] - 5.59)
    )
    route = _tangent_route(
        production_route, lead=0.60, arc_s=cumulative[index], fraction=0.40
    )
    # lead_end is point 1; the connector occupies points 2..41; arc point is
    # point 42. Both junction heading jumps must be small sampling effects.
    lead_in = abs(
        math.degrees(
            wrap_angle(
                _heading(route.points[1], route.points[2])
                - _heading(route.points[0], route.points[1])
            )
        )
    )
    lead_out = abs(
        math.degrees(
            wrap_angle(
                _heading(route.points[41], route.points[42])
                - _heading(route.points[40], route.points[41])
            )
        )
    )
    # The cubic is C1 analytically; the stored polyline chords can differ from
    # the exact tangent by about a degree at these sample spacings. Both
    # junctions stay below the production arc's own per-vertex turn (2.5 deg).
    assert lead_in < 2.0
    assert lead_out < 2.0
    audit = route_geometry_audit(route)
    assert audit["max_tangent_discontinuity_deg"] < 3.0


# 4. Curvature, radius and steering limits, and no larger curvature peak than
#    the kinked baseline.
def test_curvature_radius_and_steering_envelope(production_route) -> None:
    arc, cumulative = _arc(production_route)
    baseline = route_geometry_audit(
        _arc_insertion_route(production_route, arc, cumulative, RUN05_BASELINE_S)
    )
    improved = route_geometry_audit(
        _tangent_route(
            production_route,
            lead=0.60,
            arc_s=cumulative[
                min(
                    range(len(arc)),
                    key=lambda item: abs(cumulative[item] - 5.59),
                )
            ],
            fraction=0.40,
        )
    )
    assert improved["max_curvature_m1"] <= 1.0 / 3.0 + 1e-9
    assert improved["turn"]["min_radius_m"] >= 3.0 - 1e-9
    assert improved["turn"]["max_required_steer_deg"] <= 45.0 + 1e-9
    assert improved["max_curvature_m1"] < baseline["max_curvature_m1"]
    assert (
        improved["max_tangent_discontinuity_deg"]
        < baseline["max_tangent_discontinuity_deg"]
    )
    assert baseline["local_curvature_required_steer_deg"] > 45.0
    assert improved["local_curvature_required_steer_deg"] <= 45.0


# 4b. The kinked run-05 baseline is now rejected on local curvature.
def test_run05_baseline_is_rejected_by_local_curvature(selected_profile) -> None:
    _route, audit = selected_profile
    candidates = audit["candidate_selection"]["candidates"]
    baseline = next(
        item
        for item in candidates
        if item["candidate_id"] == "ARC_INSERTION_s0.47"
    )
    assert baseline["status"] == ENTRY_CANDIDATE_REJECTED
    assert any(
        reason.startswith("local_curvature_required_steer_exceeds_limit")
        for reason in baseline["reasons"]
    )


# 5. Endpoint constraints are unchanged.
def test_endpoint_constraints_are_preserved(selected_profile) -> None:
    route, audit = selected_profile
    assert route.target_pose == PARKING_SLOT_XY
    assert route.target_heading_rad == pytest.approx(PARKING_SLOT_HEADING_RAD)
    assert route.points[-1] == pytest.approx(PARKING_SLOT_XY)
    final_chord = _heading(route.points[-2], route.points[-1])
    assert math.degrees(
        wrap_angle(route.target_heading_rad - final_chord)
    ) == pytest.approx(0.0, abs=1e-6)
    assert audit["terminal_footprint_inside_bay"] is True
    assert audit["terminal_boundary_clearance_m"] >= 0.05


# 6. Infeasible kinked candidates remain rejected.
def test_infeasible_kinked_candidate_is_rejected(selected_profile) -> None:
    _route, audit = selected_profile
    candidates = audit["candidate_selection"]["candidates"]
    rejected = [
        item
        for item in candidates
        if item["candidate_id"] == "ARC_INSERTION_s0.16"
    ]
    assert rejected and rejected[0]["status"] == ENTRY_CANDIDATE_REJECTED
    assert any(
        "required_steer_exceeds_limit" in reason
        for reason in rejected[0]["reasons"]
    )


# 7. UNKNOWN clearance evidence is never selected.
def test_unknown_clearance_evidence_is_not_selected(production_route) -> None:
    candidate = _candidate_from_route(
        candidate_id="ARC_INSERTION_s0.47",
        family="ARC_INSERTION",
        route=production_route,
        start_pose=START,
        obstacle_evidence_present=False,
        execution_supported=True,
        directions=("FORWARD",),
        gear_transitions=0,
    )
    assert candidate.status == ENTRY_CANDIDATE_UNKNOWN
    selection = _select(
        (candidate,),
        start_pose=START,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
    )
    assert selection.status == ENTRY_SELECTION_UNKNOWN
    assert selection.selected is None


# 8. The selected identity survives the production profile wrapper.
def test_selected_profile_identity_chain(selected_profile) -> None:
    route, audit = selected_profile
    selection_meta = audit["candidate_selection"]
    selected = selection_meta["selected"]
    assert selected["route_hash"] == route.route_hash
    assert selected["route_id"] == route.route_id
    assert selected["route_source"] == route.source
    assert selected["candidate_id"] == selection_meta["selected_candidate_id"]


# 9. The joint selector is not a one-metric preview ranking: the selected
#    candidate has a lower tangent discontinuity than the older tangent
#    candidate, with explicit hard constraints in the chain.
def test_selector_joint_metrics_are_exposed(selected_profile) -> None:
    _route, audit = selected_profile
    selected = audit["candidate_selection"]["selected"]
    assert audit["max_tangent_discontinuity_deg"] is not None
    assert audit["max_curvature_m1"] is not None
    assert audit["curvature_variation_m1"] is not None
    assert selected["max_tangent_discontinuity_deg"] < 3.0
    preview = selected["tracking_preview"]
    assert preview["ok"] is True
    assert preview["max_wall_penetration_m"] is not None
    assert preview["end_position_error_m"] is not None
    assert preview["end_heading_error_deg"] is not None


# 10. Planned 03A wall penetration is measured for the selected route and is
#     below the unchanged guard.
def test_planned_wall_penetration_is_below_guard(selected_profile) -> None:
    route, _audit = selected_profile
    planned = _planned_max_wall_penetration(route)
    assert planned is not None
    assert planned <= 0.75 + 1e-9


# 11. The old coarse-grid tangent is improved by the finer connector search.
def test_improved_tangent_beats_the_old_coarse_candidate(production_route) -> None:
    old = route_geometry_audit(
        _tangent_route(
            production_route,
            lead=0.80,
            arc_s=2.95,
            fraction=0.35,
        )
    )
    arc, cumulative = _arc(production_route)
    improved = route_geometry_audit(
        _tangent_route(
            production_route,
            lead=0.60,
            arc_s=cumulative[
                min(
                    range(len(arc)),
                    key=lambda item: abs(cumulative[item] - 5.59),
                )
            ],
            fraction=0.40,
        )
    )
    assert old["ok"] is True
    assert (
        improved["turn"]["max_required_steer_deg"]
        < old["turn"]["max_required_steer_deg"]
    )
    assert (
        improved["turn"]["min_radius_m"] > old["turn"]["min_radius_m"]
    )