"""CAP-15-05-01: vehicle-envelope-aware runtime occupancy.

Replay input: the saved CAP-15-04-03 run-01 phase-1 evidence. The candidate
pose and the production parking pose are both queried with the same vehicle
footprint; only the pose differs. No CARLA, Taichu or Kernel call is involved.

The grid fixture is rebuilt from the measured per-cell evidence: the statuses
of every cell inside the two measured bay polygons come from
``occupancy_cells_bay03_bay11.json`` (hashes recorded in its run summary);
cells outside those polygons are ``UNKNOWN`` because the saved artifact does
not contain them. That is conservative: a cell is never promoted to clear.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.auto_task_understanding import (
    PENDING_OCCUPANCY_EVIDENCE,
    ParkingTaskFilters,
    _effective_runtime_occupancy,
    _ground_candidate,
)
from vln.carla.automatic_target_grounding import (
    IDENTITY_CONFIRMED_PRODUCTION,
    OCCUPANCY_CLEAR_AT_TESTED_QUERY,
    OCCUPANCY_CONFLICT,
    OCCUPANCY_OCCUPIED,
    OCCUPANCY_OUTSIDE,
    OCCUPANCY_UNKNOWN,
    OCCUPANCY_VACANT,
    _merge_occupancy,
    _occupancy_for_candidate,
)
from vln.carla.live_planning import (
    LiveOccupancyCapture,
    build_live_runtime_state,
    derive_live_bay_identities,
)
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.runtime_floor_evidence import (
    FloorCellSample,
    RuntimeFloorMeasurement,
)
from vln.carla.runtime_occupancy import ObservationView, RuntimeOccupancySnapshot
from vln.carla.runtime_scene_state import (
    ENTRY_CLEARANCE_NOT_ASSESSED,
    ENTRY_CLEARANCE_NOT_EVALUATED,
    FLOOR_EVIDENCE_AVAILABLE,
    STATE_CLEAR_AT_TESTED_QUERY,
    STATE_OCCUPIED,
    STATE_UNKNOWN,
    OccupancyCaptureClock,
    RuntimeFloorEvidence,
    associate_runtime_scene_state,
    runtime_scene_state_from_metadata,
    slot_status_to_runtime_status,
)
from vln.carla.scene_constraints import extract_scene_constraints
from vln.carla.scene_geometry import DiscoveryConfig, reconstruct_scene_geometry
from vln.carla.scene_snapshot import load_scene_snapshot

ROOT = Path(__file__).resolve().parents[2]
EVIDENCE = ROOT / "docs/evidence/cap-15-04-03/carla/run-01/phase1-screening"
SNAPSHOT = EVIDENCE / "live_scene_snapshot.json"
CELL_EVIDENCE = EVIDENCE / "occupancy_cells_bay03_bay11.json"
CAPTURE_SUMMARY = EVIDENCE / "live_occupancy.json"

# The captured grid geometry (CellGrid.coverage_bounds reproduces the saved
# coverage [-15.4, -1.0, -24.9, -4.9]).
GRID_ORIGIN = (-15.2, -24.7)
GRID_STEP = 0.4
GRID_NX = 36
GRID_NY = 50
CAPTURE_FRAME = 170548223
SCENE_ID = (
    "Carla/Maps/UndergroundCarPark:ab03-scene-20261126T051810Z-f170548223"
)
BAY03_ENVELOPE = (-9.5, -21.3, math.pi)
BAY11_ENVELOPE = (-9.5, -16.14, math.pi)
WHEEL_STOP_BAY03 = ("x5_y8", "x5_y9", "x5_y10", "x5_y11")
WHEEL_STOP_BAY11 = ("x5_y19", "x5_y20", "x5_y21")
ENVELOPE_INTERIOR_CELL = (13, 9)  # (-10.0, -21.1) inside the bay03 envelope

pytestmark = pytest.mark.skipif(
    not (SNAPSHOT.is_file() and CELL_EVIDENCE.is_file()),
    reason="CAP-15-04-03 phase-1 screening evidence is absent",
)


@pytest.fixture(scope="module")
def snapshot():
    return load_scene_snapshot(SNAPSHOT)


@pytest.fixture(scope="module")
def constraints(snapshot):
    model = reconstruct_scene_geometry(
        snapshot,
        config=DiscoveryConfig(grid_resolution_m=0.5),
        discover_candidates=True,
        source_snapshot_path=str(SNAPSHOT),
    )
    return extract_scene_constraints(
        model, scene_id=SCENE_ID, source_model_path=str(SNAPSHOT)
    )


def _status_map():
    payload = json.loads(CELL_EVIDENCE.read_text(encoding="utf-8"))
    mapping: dict[tuple[int, int], str] = {}
    for bay in payload["bays"].values():
        for cell in bay["cells"]:
            ix_text, iy_text = cell["cell_id"].split("_")
            ix, iy = int(ix_text[1:]), int(iy_text[1:])
            mapping[(ix, iy)] = {
                "KNOWN_OBSTACLE": STATUS_KNOWN,
                "KNOWN_CLEAR_AT_TESTED_QUERY": STATUS_CLEAR,
            }.get(cell["final_status"], STATUS_UNKNOWN)
    return mapping


def _grid(overrides=None):
    mapping = _status_map()
    mapping.update(overrides or {})
    values = [
        mapping.get((ix, iy), STATUS_UNKNOWN)
        for iy in range(GRID_NY)
        for ix in range(GRID_NX)
    ]
    return CellGrid(
        origin_x=GRID_ORIGIN[0],
        origin_y=GRID_ORIGIN[1],
        step_m=GRID_STEP,
        nx=GRID_NX,
        ny=GRID_NY,
        statuses=tuple(values),
    )


def _occupancy(grid):
    return RuntimeOccupancySnapshot(
        scene_id=SCENE_ID,
        cells=grid,
        views=(
            ObservationView(
                observation_id="cap15-04-03-phase1",
                source="test:cap15-04-03-grid-replay",
                timestamp_utc="2026-11-26T05:18:12+00:00",
                coverage_bounds_m=tuple(grid.coverage_bounds),
                cell_count=grid.nx * grid.ny,
            ),
        ),
        captured_at_utc="2026-11-26T05:18:12+00:00",
        source_run_id="cap15-04-03-run-01",
        merge_notes=(),
    )


def _clock():
    return OccupancyCaptureClock(
        frame_before=CAPTURE_FRAME,
        frame_after=CAPTURE_FRAME,
        captured_at_utc="2026-11-26T05:18:12+00:00",
        source="test:saved capture frames",
    )


def _floor_evidence():
    return RuntimeFloorEvidence(
        status=FLOOR_EVIDENCE_AVAILABLE,
        level_id="L5.785",
        z_m=5.785046,
        source="test:independent floor measurement",
        independent_of_candidate_geometry=True,
    )


def _candidate_key(constraints, needle):
    keys = [
        candidate.constraint_candidate_key
        for candidate in constraints.candidates
        if needle in candidate.original_candidate_id
    ]
    assert len(keys) == 1, keys
    return keys[0]


def _floor_measurement(grid, *, ground_z=5.785046):
    """Synthetic per-cell ground ray measurement matching the replay grid."""

    samples = []
    for iy in range(grid.ny):
        for ix in range(grid.nx):
            x, y = grid.center(ix, iy)
            samples.append(
                FloorCellSample(
                    ix=ix,
                    iy=iy,
                    x_m=x,
                    y_m=y,
                    status="VALID",
                    cause=None,
                    ground_z_m=ground_z,
                    query_id=f"test_ground_x{ix}_y{iy}",
                    timestamp_utc="2026-11-26T05:18:12+00:00",
                    hit_count=1,
                    attributed_hit_count=1,
                )
            )
    return RuntimeFloorMeasurement(
        scene_id=SCENE_ID,
        run_id="cap15-05-03-test",
        captured_at_utc="2026-11-26T05:18:12+00:00",
        frame_before=CAPTURE_FRAME,
        frame_after=CAPTURE_FRAME,
        expected_ground_top_m=5.82,
        method="test:world.cast_ray downward ground_probe",
        samples=tuple(samples),
    )


def _associate(
    constraints,
    snapshot,
    grid,
    *,
    key,
    pose,
    floor=None,
    measured=False,
):
    return associate_runtime_scene_state(
        constraints,
        snapshot,
        _occupancy(grid),
        footprint=PARKING_FOOTPRINT,
        capture_clock=_clock(),
        runtime_scene_id=SCENE_ID,
        candidate_keys=(key,),
        runtime_floor_evidence=floor,
        capture_plane_z_m=5.82,
        capture_plane_source="test:measured static floor z=5.820",
        parking_envelope_pose=pose,
        parking_envelope_source="test:target_profiles.slot_pose",
        floor_measurement=(
            _floor_measurement(grid) if measured else None
        ),
    )


def _single(state):
    assert len(state.candidate_associations) == 1
    return state.candidate_associations[0]


def _runtime_occupancy_view(association, constraints, *, bay_id, slot_node_id):
    candidate = constraints.candidate_by_key(
        association.constraint_candidate_key
    )
    return _occupancy_for_candidate(
        candidate,
        _state_holder(association),
        identity_status=IDENTITY_CONFIRMED_PRODUCTION,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        occupancy_evidence=(),
        identity_observations=(),
        current_frame=None,
        min_views=2,
    )


def _state_holder(association):
    from types import SimpleNamespace

    return SimpleNamespace(
        candidate_associations=(association,),
        runtime_scene_id=SCENE_ID,
    )


# --------------------------------------------------------------------------- #
# Case 1: bay03 wheel stop
# --------------------------------------------------------------------------- #


def test_bay03_wheel_stop_is_outside_the_final_parking_envelope(
    constraints, snapshot
):
    key = _candidate_key(constraints, "l806x238")
    state = _associate(constraints, snapshot, _grid(), key=key, pose=BAY03_ENVELOPE)
    association = _single(state)

    # Candidate-pose query: the broad discovery region sees the wheel stop.
    assert association.tested_query_status == STATE_OCCUPIED
    assert association.intersected_cell_count == 84
    assert association.known_obstacle_cell_count == 4
    assert association.unknown_cell_count == 8
    assert association.known_cell_ids == WHEEL_STOP_BAY03

    # Production parking pose: the vehicle body does not touch the wheel stop.
    assert association.parking_envelope_status == "CLEAR"
    assert association.parking_envelope_intersected_cell_count == 84
    assert association.parking_envelope_known_cell_ids == ()
    assert association.parking_envelope_unknown_cell_ids == ()
    assert association.parking_envelope_pose == BAY03_ENVELOPE
    assert association.parking_envelope_source == "test:target_profiles.slot_pose"

    # The wheel stop stays visible as entry-relevant evidence.
    assert association.outside_envelope_known_cell_ids == WHEEL_STOP_BAY03
    assert association.entry_clearance_status == ENTRY_CLEARANCE_NOT_EVALUATED

    # No runtime floor evidence => the clear envelope is not trusted.
    assert association.parking_envelope_trusted_clear is False


def test_bay03_envelope_grounding_status_and_merge(constraints, snapshot):
    key = _candidate_key(constraints, "l806x238")
    state = _associate(constraints, snapshot, _grid(), key=key, pose=BAY03_ENVELOPE)
    association = _single(state)
    status, view = _runtime_occupancy_view(
        association, constraints, bay_id="bay03", slot_node_id="park_slot"
    )
    assert view["runtime"]["status_basis"] == "PARKING_ENVELOPE"
    assert view["runtime"]["status"] == STATE_UNKNOWN  # untrusted clear
    assert view["runtime"]["parking_envelope"]["status"] == "CLEAR"
    assert view["runtime"]["candidate_pose_status"] == STATE_OCCUPIED
    assert view["runtime"]["entry_clearance_status"] == ENTRY_CLEARANCE_NOT_EVALUATED
    # The grounding read never rewrites the association evidence.
    assert association.parking_envelope_status == "CLEAR"
    assert association.occupancy_status == STATE_OCCUPIED

    # With an independent floor association and measured envelope ground the
    # same clear is trusted.
    trusted_state = _associate(
        constraints,
        snapshot,
        _grid(),
        key=key,
        pose=BAY03_ENVELOPE,
        floor=_floor_evidence(),
        measured=True,
    )
    trusted = _single(trusted_state)
    assert trusted.parking_envelope_trusted_clear is True
    status, view = _runtime_occupancy_view(
        trusted, constraints, bay_id="bay03", slot_node_id="park_slot"
    )
    assert status == OCCUPANCY_CLEAR_AT_TESTED_QUERY
    assert view["runtime"]["status"] == STATE_CLEAR_AT_TESTED_QUERY


# --------------------------------------------------------------------------- #
# Case 2: bay11 wheel stop and end curb
# --------------------------------------------------------------------------- #


def test_bay11_wheel_stop_is_outside_the_envelope_but_kept_as_entry_evidence(
    constraints, snapshot
):
    key = _candidate_key(constraints, "l805x238")
    state = _associate(constraints, snapshot, _grid(), key=key, pose=BAY11_ENVELOPE)
    association = _single(state)

    assert association.tested_query_status == STATE_OCCUPIED
    assert set(WHEEL_STOP_BAY11) <= set(association.known_cell_ids)
    assert association.parking_envelope_status == "CLEAR"
    assert association.parking_envelope_intersected_cell_count == 84
    assert association.parking_envelope_known_cell_ids == ()
    assert set(WHEEL_STOP_BAY11) <= set(
        association.outside_envelope_known_cell_ids
    )
    assert association.entry_clearance_status == ENTRY_CLEARANCE_NOT_EVALUATED

    # The end-curb cell is measured KNOWN in the saved bay evidence and is not
    # inside the final envelope either; it stays recorded as scene evidence.
    mapping = _status_map()
    assert mapping[(2, 24)] == STATUS_KNOWN
    assert "x2_y24" not in association.parking_envelope_known_cell_ids


# --------------------------------------------------------------------------- #
# Case 3: a genuine vehicle-envelope obstacle still blocks parking
# --------------------------------------------------------------------------- #


def test_envelope_obstacle_inside_blocks_final_parking(constraints, snapshot):
    ix, iy = ENVELOPE_INTERIOR_CELL
    grid = _grid({(ix, iy): STATUS_KNOWN})
    key = _candidate_key(constraints, "l806x238")
    state = _associate(
        constraints,
        snapshot,
        grid,
        key=key,
        pose=BAY03_ENVELOPE,
        floor=_floor_evidence(),
    )
    association = _single(state)
    assert association.parking_envelope_status == "OCCUPIED"
    assert association.parking_envelope_known_cell_ids == (f"x{ix}_y{iy}",)
    assert association.parking_envelope_trusted_clear is False

    status, view = _runtime_occupancy_view(
        association, constraints, bay_id="bay03", slot_node_id="park_slot"
    )
    assert status == OCCUPANCY_OCCUPIED
    assert view["runtime"]["status_basis"] == "PARKING_ENVELOPE"


# --------------------------------------------------------------------------- #
# Case 4: uncertain footprint geometry stays UNKNOWN
# --------------------------------------------------------------------------- #


def test_envelope_unknown_cell_stays_unknown(constraints, snapshot):
    ix, iy = ENVELOPE_INTERIOR_CELL
    grid = _grid({(ix, iy): STATUS_UNKNOWN})
    key = _candidate_key(constraints, "l806x238")
    state = _associate(
        constraints,
        snapshot,
        grid,
        key=key,
        pose=BAY03_ENVELOPE,
        floor=_floor_evidence(),
    )
    association = _single(state)
    assert association.parking_envelope_status == "UNKNOWN"
    assert association.parking_envelope_unknown_cell_ids == (f"x{ix}_y{iy}",)
    assert association.parking_envelope_trusted_clear is False

    status, _view = _runtime_occupancy_view(
        association, constraints, bay_id="bay03", slot_node_id="park_slot"
    )
    assert status == OCCUPANCY_UNKNOWN


def test_envelope_outside_coverage_is_never_clear(constraints, snapshot):
    key = _candidate_key(constraints, "l806x238")
    state = _associate(
        constraints,
        snapshot,
        _grid(),
        key=key,
        pose=(50.0, 50.0, 0.0),
        floor=_floor_evidence(),
    )
    association = _single(state)
    assert association.parking_envelope_status == "OUTSIDE"
    assert association.parking_envelope_outside_coverage is True
    assert association.parking_envelope_trusted_clear is False

    status, view = _runtime_occupancy_view(
        association, constraints, bay_id="bay03", slot_node_id="park_slot"
    )
    # An envelope outside the captured grid can never be clear or vacant.
    assert status == OCCUPANCY_OUTSIDE
    assert view["runtime"]["parking_envelope"]["status"] == "OUTSIDE"
    assert status not in (
        OCCUPANCY_CLEAR_AT_TESTED_QUERY,
        OCCUPANCY_VACANT,
    )


# --------------------------------------------------------------------------- #
# Case 5: broad candidate overlap without envelope overlap
# --------------------------------------------------------------------------- #


def test_candidate_overlap_without_envelope_overlap_is_not_occupied(
    constraints, snapshot
):
    mapping = _status_map()
    # The wheel-stop cells are inside the bay polygon and therefore KNOWN.
    assert all(mapping[(5, iy)] == STATUS_KNOWN for iy in (8, 9, 10, 11))
    key = _candidate_key(constraints, "l806x238")
    state = _associate(
        constraints,
        snapshot,
        _grid(),
        key=key,
        pose=BAY03_ENVELOPE,
        floor=_floor_evidence(),
        measured=True,
    )
    association = _single(state)
    assert association.occupancy_status == STATE_OCCUPIED
    assert association.parking_envelope_status == "CLEAR"
    status, _view = _runtime_occupancy_view(
        association, constraints, bay_id="bay03", slot_node_id="park_slot"
    )
    assert status == OCCUPANCY_CLEAR_AT_TESTED_QUERY


# --------------------------------------------------------------------------- #
# Case 6: evidence merge is unchanged
# --------------------------------------------------------------------------- #


def test_merge_semantics_are_unchanged():
    assert (
        _merge_occupancy(STATE_OCCUPIED, False, OCCUPANCY_VACANT)
        == OCCUPANCY_CONFLICT
    )
    assert (
        _merge_occupancy(STATE_OCCUPIED, False, OCCUPANCY_UNKNOWN)
        == OCCUPANCY_OCCUPIED
    )
    assert (
        _merge_occupancy(STATE_OCCUPIED, False, None) == OCCUPANCY_OCCUPIED
    )
    assert (
        _merge_occupancy(STATE_UNKNOWN, False, OCCUPANCY_VACANT)
        == OCCUPANCY_VACANT
    )
    assert (
        _merge_occupancy(STATE_CLEAR_AT_TESTED_QUERY, False, OCCUPANCY_VACANT)
        == OCCUPANCY_VACANT
    )
    assert (
        _merge_occupancy(STATE_UNKNOWN, False, None) == OCCUPANCY_UNKNOWN
    )
    assert (
        _merge_occupancy(STATE_UNKNOWN, True, None) == OCCUPANCY_CONFLICT
    )


def test_replay_grounding_merges_untrusted_clear_with_visual_vacant(
    constraints, snapshot
):
    key = _candidate_key(constraints, "l806x238")
    state = _associate(constraints, snapshot, _grid(), key=key, pose=BAY03_ENVELOPE)
    association = _single(state)
    status, view = _runtime_occupancy_view(
        association, constraints, bay_id="bay03", slot_node_id="park_slot"
    )
    # Untrusted envelope clear is UNKNOWN, never CLEAR or VACANT.
    assert status == OCCUPANCY_UNKNOWN
    assert view["runtime"]["trusted_clear"] is False


# --------------------------------------------------------------------------- #
# Case 7: backward compatibility and unchanged discovery/identity
# --------------------------------------------------------------------------- #


def test_without_envelope_the_candidate_pose_semantics_are_preserved(
    constraints, snapshot
):
    key = _candidate_key(constraints, "l806x238")
    state = associate_runtime_scene_state(
        constraints,
        snapshot,
        _occupancy(_grid()),
        footprint=PARKING_FOOTPRINT,
        capture_clock=_clock(),
        runtime_scene_id=SCENE_ID,
        candidate_keys=(key,),
        capture_plane_z_m=5.82,
        capture_plane_source="test:measured static floor z=5.820",
    )
    association = _single(state)
    assert association.parking_envelope_status is None
    assert association.parking_envelope_pose is None
    assert association.entry_clearance_status == ENTRY_CLEARANCE_NOT_ASSESSED
    assert association.occupancy_status == STATE_OCCUPIED

    status, view = _runtime_occupancy_view(
        association, constraints, bay_id="bay03", slot_node_id="park_slot"
    )
    assert view["runtime"]["status_basis"] == "CANDIDATE_POSE"
    assert status == OCCUPANCY_OCCUPIED


def test_identity_mapping_and_candidate_discovery_are_unchanged(constraints):
    assert len(constraints.candidates) == 240
    identities = {
        item.bay_id: item for item in derive_live_bay_identities(constraints)
    }
    assert set(identities) == {"bay03", "bay11", "east11"}
    for bay_id, overlap in (("bay03", 0.652101), ("bay11", 0.424812)):
        identity = identities[bay_id]
        assert identity.qualified is True
        assert identity.candidate_status == "DISCOVERED"
        assert identity.overlap_ratio == pytest.approx(overlap, abs=1e-6)


def test_runtime_state_roundtrip_preserves_the_envelope(constraints, snapshot):
    key = _candidate_key(constraints, "l806x238")
    state = _associate(
        constraints,
        snapshot,
        _grid(),
        key=key,
        pose=BAY03_ENVELOPE,
        floor=_floor_evidence(),
        measured=True,
    )
    reloaded = runtime_scene_state_from_metadata(state.to_metadata())
    association = _single(reloaded)
    original = _single(state)
    assert association.parking_envelope_status == original.parking_envelope_status
    # Serialization rounds to 6 decimals; the pose is report-only.
    assert association.parking_envelope_pose == pytest.approx(
        original.parking_envelope_pose, abs=1e-6
    )
    assert (
        association.parking_envelope_source == original.parking_envelope_source
    )
    assert association.parking_envelope_trusted_clear is True
    assert (
        association.parking_envelope_intersected_cell_count
        == original.parking_envelope_intersected_cell_count
    )
    assert (
        association.outside_envelope_known_cell_ids
        == original.outside_envelope_known_cell_ids
    )


def test_production_builder_uses_the_target_profile_slot_pose(
    constraints, snapshot
):
    grid = _grid()
    capture = LiveOccupancyCapture(
        occupancy=_occupancy(grid),
        grid=grid,
        frame_before=CAPTURE_FRAME,
        frame_after=CAPTURE_FRAME,
        captured_at_utc="2026-11-26T05:18:12+00:00",
        ego_excluded_cell_count=48,
        original_status_counts={
            "KNOWN_CLEAR_AT_TESTED_QUERY": 1345,
            "KNOWN_OBSTACLE": 121,
            "UNKNOWN": 334,
        },
        spec_metadata=json.loads(CAPTURE_SUMMARY.read_text(encoding="utf-8"))[
            "spec"
        ],
    )
    target = type(
        "MeasuredTarget",
        (),
        {
            "bay_id": "bay03",
            "slot_node_id": "park_slot",
            "footprint": PARKING_FOOTPRINT,
        },
    )()
    key = _candidate_key(constraints, "l806x238")
    state = build_live_runtime_state(
        constraints,
        snapshot,
        capture,
        target=target,
        candidate_key=key,
        runtime_scene_id=SCENE_ID,
        source_paths={},
    )
    association = _single(state)
    assert association.parking_envelope_pose == BAY03_ENVELOPE
    assert association.parking_envelope_source == (
        "vln.carla.target_profiles:bay03/park_slot.slot_pose"
    )
    assert association.parking_envelope_status == "CLEAR"


def test_task_grounding_uses_the_envelope_status(constraints, snapshot):
    key = _candidate_key(constraints, "l806x238")
    state = _associate(
        constraints,
        snapshot,
        _grid(),
        key=key,
        pose=BAY03_ENVELOPE,
        floor=_floor_evidence(),
        measured=True,
    )
    association = _single(state)

    status, trusted = _effective_runtime_occupancy(association)
    assert status == STATE_CLEAR_AT_TESTED_QUERY
    assert trusted is True

    filters = ParkingTaskFilters(
        target_selection="constraints",
        target_bay_id=None,
        floor_requirement=None,
        floor_requirement_status="UNKNOWN",
        side_requirement="AHEAD",
        side_requirement_source="deterministic_instruction",
        occupancy_requirement="vacant",
        landmark_requirement="",
        preferred_entry_side="",
        vehicle_length_m=None,
        vehicle_width_m=None,
        ego_heading_deg=None,
    )
    candidate = constraints.candidate_by_key(key)
    grounding = _ground_candidate(candidate, state, filters)
    assert grounding.occupancy_status == STATE_CLEAR_AT_TESTED_QUERY
    assert grounding.tested_query_status == STATE_OCCUPIED

    # Without an independent floor association the same clear stays UNKNOWN.
    untrusted_state = _associate(
        constraints, snapshot, _grid(), key=key, pose=BAY03_ENVELOPE
    )
    untrusted = _ground_candidate(
        candidate, untrusted_state, filters
    )
    assert untrusted.occupancy_status == STATE_UNKNOWN
    assert untrusted.eligibility == PENDING_OCCUPANCY_EVIDENCE


def test_slot_status_mapping_is_explicit():
    assert slot_status_to_runtime_status("CLEAR") == STATE_CLEAR_AT_TESTED_QUERY
    assert slot_status_to_runtime_status("OCCUPIED") == STATE_OCCUPIED
    assert slot_status_to_runtime_status("UNKNOWN") == STATE_UNKNOWN
    assert slot_status_to_runtime_status("OUTSIDE") == "OUTSIDE"
    with pytest.raises(ValueError):
        slot_status_to_runtime_status("VACANT")