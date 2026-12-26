"""CAP-15-06-03-03: scene candidate / production bay geometry consistency.

The stage-a-r2 run blocked at the Planner Adapter with
``TARGET_GEOMETRY_CENTER_MISMATCH:1.573`` even though grounding was GROUNDED
and the candidate overlapped the declared bay by 65 % (and 88 % of the
candidate lay inside the bay).

Root cause (reproduced from the archived evidence below): the scene candidate
is the *measured parking region* (the painted row span) while the registered
production profile is the *complete declared bay boundary* whose
``bay_center`` is the calibrated parking-pose anchor. Comparing the two raw
centres is an invalid, representation-dependent test. The fix compares the
candidate against the shared measured region (polygon intersection) and adds
an explicit containment / frame guard; the 0.5 m tolerance is unchanged.

No CARLA, model, Kernel call or vehicle motion is involved here.
"""

from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla.automatic_target_grounding import load_automatic_target_grounding
from vln.carla.candidate_bay_consistency import (
    CONSISTENCY_CENTER_TOLERANCE_M,
    REASON_CANDIDATE_CENTROID_OUTSIDE,
    REASON_INVALID_GEOMETRY,
    CandidateBayConsistency,
    assess_candidate_bay_consistency,
    point_on_or_inside_polygon,
)
from vln.carla.joint_parking import VehicleStartPose
from vln.carla.live_planning import derive_live_bay_identities
from vln.carla.north_w6_connector_search import STATUS_UNKNOWN, CellGrid
from vln.carla.parking_verdict import (
    BAY03_CENTER,
    BAY03_POLYGON,
    BAY11_POLYGON,
)
from vln.carla.planner_adapter import (
    GATE_READY_FOR_PLANNER,
    evaluate_planner_readiness,
)
from vln.carla.runtime_scene_state import load_runtime_scene_state
from vln.carla.scene_constraints import (
    CandidateConstraint,
    SceneConstraintSet,
    load_scene_constraints,
)

ROOT = Path(__file__).resolve().parents[2]
STAGE_A_R2_GRAPH = (
    ROOT / "docs" / "evidence" / "cap-15-06-03-02" / "carla" / "stage-a-r2" / "graph"
)
AB0302_CONSTRAINTS = (
    ROOT / "docs" / "evidence" / "ab-03-02-01" / "run-01" / "scene_constraints.json"
)

SELECTED_CANDIDATE_KEY = (
    "scene-candidate:ab03-scene-20261127T063058Z-f170550232:"
    "0bb7028c3779:cand:L5.785:-1107:-2100:h0:l806x238"
)

#: The real measured stage-a-r2 row candidate (8.056 x 2.38 m).
MEASURED_ROW_POLYGON = (
    (-7.038715, -22.193217),
    (-7.038715, -19.813217),
    (-15.094876, -19.813217),
    (-15.094876, -22.193217),
)
MEASURED_ROW_CENTER = (-11.066795, -21.003217)


# --------------------------------------------------------------------------- #
# Pure geometry: the representation-aware consistency assessment
# --------------------------------------------------------------------------- #


def test_real_measured_row_is_consistent_with_the_declared_bay() -> None:
    assessment = assess_candidate_bay_consistency(
        MEASURED_ROW_POLYGON, BAY03_POLYGON
    )
    assert isinstance(assessment, CandidateBayConsistency)
    assert assessment.consistent is True
    assert assessment.center_consistent is True
    assert assessment.centroid_inside_bay is True
    assert assessment.coverage_sufficient is True
    assert assessment.reasons == ()
    assert assessment.centroid_offset_m == pytest.approx(0.349553, abs=1e-5)
    assert assessment.candidate_coverage_ratio == pytest.approx(0.884267, abs=1e-5)
    assert assessment.bay_coverage_ratio == pytest.approx(0.652101, abs=1e-5)


def test_raw_centre_to_parking_pose_anchor_is_the_invalid_comparison() -> None:
    """Document the old failure: the anchor is not the measured-region centroid."""

    raw_distance = math.dist(MEASURED_ROW_CENTER, BAY03_CENTER)
    assert raw_distance == pytest.approx(1.572755, abs=1e-5)
    assert raw_distance > CONSISTENCY_CENTER_TOLERANCE_M
    # The same candidate is geometrically consistent once compared correctly.
    assert assess_candidate_bay_consistency(
        MEASURED_ROW_POLYGON, BAY03_POLYGON
    ).consistent


def test_large_centre_displacement_is_rejected() -> None:
    displaced = tuple((x + 8.0, y) for x, y in MEASURED_ROW_POLYGON)
    assessment = assess_candidate_bay_consistency(displaced, BAY03_POLYGON)
    assert assessment.consistent is False
    assert assessment.centroid_inside_bay is False
    assert assessment.candidate_coverage_ratio < 0.5


def test_adjacent_bay_candidate_is_not_consistent_with_bay03() -> None:
    assessment = assess_candidate_bay_consistency(BAY11_POLYGON, BAY03_POLYGON)
    assert assessment.consistent is False
    assert assessment.centroid_inside_bay is False
    assert assessment.shared_area_m2 == pytest.approx(0.0, abs=1e-9)


def test_invalid_polygon_fails_closed() -> None:
    assessment = assess_candidate_bay_consistency(((0.0, 0.0), (1.0, 1.0)), BAY03_POLYGON)
    assert assessment.consistent is False
    assert assessment.reasons == (REASON_INVALID_GEOMETRY,)


def test_point_on_or_inside_polygon_accepts_boundary() -> None:
    assert point_on_or_inside_polygon(-9.5, -21.14, BAY03_POLYGON) is True
    assert point_on_or_inside_polygon(-14.4, -21.14, BAY03_POLYGON) is True
    assert point_on_or_inside_polygon(-9.5, -16.14, BAY03_POLYGON) is False


# --------------------------------------------------------------------------- #
# Identity association: containment + spatial consistency
# --------------------------------------------------------------------------- #


def _archived_constraints_payload() -> dict:
    path = STAGE_A_R2_GRAPH / "live_scene_constraints.json"
    if not path.is_file():
        pytest.skip("CAP-15-06-03-02 stage-a-r2 constraints are absent")
    return json.loads(path.read_text(encoding="utf-8"))


def _archived_row_candidate() -> CandidateConstraint:
    payload = _archived_constraints_payload()
    for item in payload["candidates"]:
        if item["constraint_candidate_key"] == SELECTED_CANDIDATE_KEY:
            return CandidateConstraint.from_metadata(item)
    pytest.skip("selected stage-a-r2 candidate is absent from the archive")


def _identities(candidate: CandidateConstraint):
    return {
        identity.bay_id: identity
        for identity in derive_live_bay_identities(
            SimpleNamespace(candidates=(candidate,))
        )
    }


def test_real_row_candidate_establishes_bay03_identity() -> None:
    identity = _identities(_archived_row_candidate())["bay03"]
    assert identity.qualified is True
    assert identity.overlap_ratio == pytest.approx(0.652101, abs=1e-5)
    assert identity.center_delta_m == pytest.approx(1.572755, abs=1e-5)


def test_containment_guard_rejects_identity_from_an_adjacent_region() -> None:
    """A candidate centred in the adjacent bay cannot establish bay03 identity."""

    candidate = _archived_row_candidate()
    # A large candidate that overlaps >= 30 % of bay03 but is centred in bay11.
    big_polygon = (
        (-13.2, -22.5),
        (-13.2, -10.5),
        (-5.2, -10.5),
        (-5.2, -22.5),
    )
    widened = replace(
        candidate,
        polygon_xy_m=big_polygon,
        center_world_m=(-9.2, -16.5, candidate.center_world_m[2]),
        length_m=8.0,
        width_m=12.0,
    )
    identities = _identities(widened)
    # It is a legitimate bay11 measurement ...
    assert identities["bay11"].qualified is True
    # ... but it must not be promoted to bay03 by overlap alone.
    bay03 = identities["bay03"]
    assert bay03.qualified is False
    assert "PRODUCTION_IDENTITY_GEOMETRY_INCONSISTENT" in bay03.reasons
    assert "candidate_centroid_outside_bay" in bay03.reasons


@pytest.mark.skipif(
    not AB0302_CONSTRAINTS.is_file(), reason="AB-03-02-01 constraints absent"
)
def test_existing_valid_associations_still_qualify() -> None:
    constraints = load_scene_constraints(AB0302_CONSTRAINTS)
    identities = {
        item.bay_id: item for item in derive_live_bay_identities(constraints)
    }
    assert identities["bay03"].qualified is True
    assert identities["bay11"].qualified is True
    assert identities["bay03"].overlap_ratio >= 0.30
    assert identities["bay11"].overlap_ratio >= 0.30


# --------------------------------------------------------------------------- #
# Offline reproduction of the stage-a-r2 planner gate
# --------------------------------------------------------------------------- #


def _minimal_stage_a_r2_inputs():
    base = STAGE_A_R2_GRAPH
    grounding = load_automatic_target_grounding(
        base / "live_grounding_after_reobserve.json"
    )
    runtime = load_runtime_scene_state(base / "live_runtime_state.json")
    payload = _archived_constraints_payload()
    selected = grounding.selected_candidate_key
    candidate_payload = next(
        item
        for item in payload["candidates"]
        if item["constraint_candidate_key"] == selected
    )
    minimal = {
        key: value
        for key, value in payload.items()
        if key not in ("candidates", "static_obstacles", "dynamic_obstacles")
    }
    minimal["candidates"] = [candidate_payload]
    minimal["static_obstacles"] = []
    minimal["dynamic_obstacles"] = []
    minimal["candidate_status_counts"] = {
        "DISCOVERED": 1 if candidate_payload["candidate_status"] == "DISCOVERED" else 0,
        "PARTIAL": 1 if candidate_payload["candidate_status"] == "PARTIAL" else 0,
        "UNKNOWN": 0,
        "REJECTED": 0,
    }
    minimal["obstacle_status_counts"] = {
        "KNOWN_OBSTACLE": 0,
        "UNKNOWN_OBSTACLE": 0,
    }
    minimal["geometry_complete_obstacle_count"] = 0
    constraints = SceneConstraintSet.from_metadata(minimal)

    coverage = tuple(runtime.occupancy.coverage_bounds_m)
    x0, x1, y0, y1 = coverage
    step = 0.4
    nx = round((x1 - x0) / step)
    ny = round((y1 - y0) / step)
    cells = CellGrid(
        origin_x=x0 + step / 2.0,
        origin_y=y0 + step / 2.0,
        step_m=step,
        nx=nx,
        ny=ny,
        statuses=(STATUS_UNKNOWN,) * (nx * ny),
    )
    x, y, z = runtime.ego.location_xyz_m
    ego_start = VehicleStartPose(
        x=x,
        y=y,
        z=z,
        yaw_rad=math.radians(runtime.ego.yaw_deg),
        speed_mps=0.0,
        source="CAP-15-06-03-03 offline reproduction",
        captured_at_utc=runtime.ego.captured_at_utc,
        frame=runtime.ego.frame,
    )
    task = SimpleNamespace(task_id=grounding.task_id)
    return task, grounding, constraints, runtime, ego_start, cells


def test_stage_a_r2_planner_gate_is_now_ready_offline() -> None:
    if not (STAGE_A_R2_GRAPH / "live_grounding_after_reobserve.json").is_file():
        pytest.skip("stage-a-r2 grounding archive is absent")
    from vln.carla.alignment_scene import bay03_alignment_target

    task, grounding, constraints, runtime, ego_start, cells = (
        _minimal_stage_a_r2_inputs()
    )
    target = bay03_alignment_target(task_id=grounding.task_id)
    gate = evaluate_planner_readiness(
        task,
        grounding,
        constraints,
        runtime,
        target_geometry=target,
        ego_start=ego_start,
        cells=cells,
        now_utc=None,
        max_start_age_s=None,
    )
    assert gate.status == GATE_READY_FOR_PLANNER, gate.reasons
    assert gate.reasons == ()
    assert gate.checks["geometry_frame"] is True
    assert gate.checks["geometry_center"] is True
    assert gate.checks["geometry_centroid_inside"] is True
    assert gate.checks["geometry_polygon"] is True
    assert gate.checks["geometry_link"] is True