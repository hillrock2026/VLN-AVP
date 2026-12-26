"""CAP-15-07-02A: Entry-clearance APPROACH ego-self recognition.

Offline only. Pins ``entry_clearance._resolve_cell`` semantics:

* the vehicle's own measured start-footprint cells are ``CELL_EGO_SELF`` even
  when the merged grid says UNKNOWN (mesh-free collision-box corners) or when an
  ego-exclusion record is accompanied by a residual unknown capture record;
* KNOWN obstacle / conflict / stale / third-party / untrusted evidence is never
  re-read as the ego (partial-overlap fail-closed);
* genuine CLEAR and the original EGO_SELF path are unchanged;
* the real ENTRY obstacle still blocks.
"""

from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path

import pytest

from vln.carla import entry_clearance
from vln.carla.entry_clearance import (
    CELL_BLOCKED,
    CELL_CLEAR,
    CELL_EGO_SELF,
    CELL_UNKNOWN,
    ENTRY_CLEARANCE_BLOCKED,
    ENTRY_CLEARANCE_UNKNOWN,
    ENTRY_STAGE_APPROACH,
    ENTRY_STAGE_ENTRY,
    EntrySweptTrajectory,
    PROVENANCE_CONFLICT,
    PROVENANCE_EGO_SELF,
    PROVENANCE_OBSTACLE,
    PROVENANCE_STALE,
    PROVENANCE_UNTRUSTED_CLEAR,
    PROVENANCE_UNKNOWN,
    TrajectoryStage,
    _ego_start_cells,
    _resolve_cell,
    assess_entry_clearance,
)
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.runtime_occupancy import (
    CellEvidence,
    ObservationView,
    snapshot_from_capture_cells,
)

RUN_ID = "cap13-01-02-live-occupancy-1795784516"
TS = "2026-11-27T13:01:56.356885+00:00"
REPO_ROOT = Path(__file__).resolve().parents[2]
ARCHIVE = (
    REPO_ROOT
    / "docs/evidence/cap-15-07-01/carla/stage-a-readonly"
    / "graph/live_candidate_grounding.json"
)
_EGO_SOURCE = "vln.carla.live_planning:ego_exclusion"
_NO_BODY = "DYNAMIC_HIT_NO_BODY_BAND_HIT"


def _rec(
    ix,
    iy,
    status,
    *,
    capture_status="UNKNOWN",
    cause="UNKNOWN",
    source="capture",
    run_id=RUN_ID,
    processed=True,
    in_template=True,
    prior_status=None,
    prior_cause=None,
    conflict=False,
):
    return CellEvidence(
        ix=ix,
        iy=iy,
        status=status,
        capture_status=capture_status,
        cause=cause,
        processed=processed,
        in_template=in_template,
        run_id=run_id,
        evidence_timestamp_utc=TS,
        observation_id=RUN_ID,
        source=source,
        prior_status=prior_status,
        prior_cause=prior_cause,
        conflict=conflict,
    )


def _ego_record(ix, iy, **kwargs):
    return _rec(
        ix,
        iy,
        STATUS_CLEAR,
        capture_status="EGO_FOOTPRINT_EXCLUDED",
        cause="EGO_FOOTPRINT_EXCLUDED",
        source=_EGO_SOURCE,
        processed=False,
        **kwargs,
    )


def _resolve(ix, iy, grid_status, records, ego_cells):
    return _resolve_cell(
        ix=ix,
        iy=iy,
        grid_status=grid_status,
        records=tuple(records),
        run_id=RUN_ID,
        ego_cells=frozenset(ego_cells),
    )


# --------------------------------------------------------------------------- #
# Unit matrix on _resolve_cell
# --------------------------------------------------------------------------- #


def test_ego_body_cell_cleared_grid_with_residual_unknown_is_ego_self():
    # The 48 ego-body cells: grid CLEAR (ego-excluded) plus a residual unknown
    # capture record -> must resolve EGO_SELF, not UNTRUSTED_CLEAR.
    records = [
        _ego_record(10, 10),
        _rec(10, 10, STATUS_UNKNOWN, cause="HORIZONTAL_EVIDENCE_UNKNOWN:x"),
    ]
    assert _resolve(10, 10, STATUS_CLEAR, records, {(10, 10)}) == (
        CELL_EGO_SELF,
        PROVENANCE_EGO_SELF,
        False,
    )


def test_ego_corner_unknown_grid_signature_is_ego_self():
    # The 4 collision-box corners: grid UNKNOWN, only the ego's own
    # AABB-overlap-without-body-hit signature.
    records = [_rec(25, 26, STATUS_UNKNOWN, cause=_NO_BODY)]
    assert _resolve(25, 26, STATUS_UNKNOWN, records, {(25, 26)}) == (
        CELL_EGO_SELF,
        PROVENANCE_EGO_SELF,
        False,
    )


def test_unknown_outside_ego_footprint_stays_unknown():
    records = [_rec(50, 50, STATUS_UNKNOWN, cause=_NO_BODY)]
    assert _resolve(50, 50, STATUS_UNKNOWN, records, {(10, 10)}) == (
        CELL_UNKNOWN,
        PROVENANCE_UNKNOWN,
        False,
    )


def test_known_obstacle_stays_blocked_even_inside_ego_footprint():
    records = [_rec(10, 10, STATUS_KNOWN, capture_status="KNOWN_OBSTACLE", cause="BODY_HEIGHT_RAY_HIT")]
    assert _resolve(10, 10, STATUS_KNOWN, records, {(10, 10)}) == (
        CELL_BLOCKED,
        PROVENANCE_OBSTACLE,
        False,
    )


def test_conflict_on_unknown_grid_prevents_ego_self():
    records = [_rec(10, 10, STATUS_UNKNOWN, cause=_NO_BODY, conflict=True)]
    status, provenance, conflict = _resolve(10, 10, STATUS_UNKNOWN, records, {(10, 10)})
    assert status == CELL_UNKNOWN
    assert conflict is True


def test_conflict_on_clear_grid_prevents_ego_self():
    records = [_ego_record(10, 10), _rec(10, 10, STATUS_UNKNOWN, conflict=True)]
    status, provenance, _ = _resolve(10, 10, STATUS_CLEAR, records, {(10, 10)})
    assert status == CELL_UNKNOWN
    assert provenance == PROVENANCE_CONFLICT


def test_third_party_non_ego_prevents_ego_self_partial_overlap():
    # A non-ego dynamic actor in a partially overlapping footprint cell must
    # never be re-read as the ego.
    records = [_rec(10, 10, STATUS_UNKNOWN, cause="DYNAMIC_HIT_NON_EGO_HIT_CONFIRMED")]
    assert _resolve(10, 10, STATUS_UNKNOWN, records, {(10, 10)})[0] == CELL_UNKNOWN


def test_unattributed_hit_prevents_ego_self():
    records = [_rec(10, 10, STATUS_UNKNOWN, cause="DYNAMIC_HIT_UNATTRIBUTED_HIT")]
    assert _resolve(10, 10, STATUS_UNKNOWN, records, {(10, 10)})[0] == CELL_UNKNOWN


def test_unverified_dynamic_overlap_prevents_ego_self():
    records = [
        _rec(10, 10, STATUS_UNKNOWN, cause="DYNAMIC_ACTOR_OVERLAP_UNVERIFIED_STATIC_SPACE")
    ]
    assert _resolve(10, 10, STATUS_UNKNOWN, records, {(10, 10)})[0] == CELL_UNKNOWN


def test_stale_environment_record_prevents_ego_self():
    records = [
        _ego_record(10, 10),
        _rec(10, 10, STATUS_UNKNOWN, run_id="other-run"),
    ]
    assert _resolve(10, 10, STATUS_CLEAR, records, {(10, 10)}) == (
        CELL_UNKNOWN,
        PROVENANCE_STALE,
        False,
    )


def test_untrusted_clear_outside_footprint_is_preserved():
    records = [_rec(50, 50, STATUS_UNKNOWN, cause="HORIZONTAL_EVIDENCE_UNKNOWN:x")]
    assert _resolve(50, 50, STATUS_CLEAR, records, {(10, 10)}) == (
        CELL_UNKNOWN,
        PROVENANCE_UNTRUSTED_CLEAR,
        False,
    )


def test_prior_known_blocks_ego_self_even_with_ego_record():
    records = [_ego_record(10, 10, prior_status=STATUS_KNOWN)]
    status, _, _ = _resolve(10, 10, STATUS_CLEAR, records, {(10, 10)})
    assert status == CELL_UNKNOWN


def test_genuine_clear_is_not_converted_to_ego_self():
    records = [
        _rec(
            10,
            10,
            STATUS_CLEAR,
            capture_status="KNOWN_CLEAR_AT_TESTED_QUERY",
            cause=None,
        )
    ]
    assert _resolve(10, 10, STATUS_CLEAR, records, {(10, 10)}) == (
        CELL_CLEAR,
        "TRUSTED_CLEAR",
        False,
    )


def test_original_ego_exclusion_clear_path_is_preserved():
    # No residual record: the pre-existing CLEAR-branch ego-self path.
    records = [_ego_record(10, 10)]
    assert _resolve(10, 10, STATUS_CLEAR, records, {(10, 10)}) == (
        CELL_EGO_SELF,
        PROVENANCE_EGO_SELF,
        False,
    )


def test_rotated_footprint_ego_cells_are_recognised():
    grid = CellGrid(
        origin_x=-6.0, origin_y=-6.0, step_m=0.2, nx=61, ny=61,
        statuses=(STATUS_CLEAR,) * (61 * 61),
    )
    for yaw in (0.0, math.radians(37.0), math.radians(-90.0)):
        ego_cells = _ego_start_cells(PARKING_FOOTPRINT, grid, (0.3, -0.2, yaw))
        assert ego_cells
        cell = sorted(ego_cells)[0]
        # A grid-UNKNOWN corner-signature cell inside the rotated footprint.
        records = [_rec(cell[0], cell[1], STATUS_UNKNOWN, cause=_NO_BODY)]
        assert _resolve(cell[0], cell[1], STATUS_UNKNOWN, records, ego_cells) == (
            CELL_EGO_SELF,
            PROVENANCE_EGO_SELF,
            False,
        )


# --------------------------------------------------------------------------- #
# H-1: mixed / static-body / invalid hits are never re-read as the ego
# --------------------------------------------------------------------------- #

_DENIED_CAUSES = (
    "DYNAMIC_HIT_MIXED_HITS",
    "DYNAMIC_HIT_STATIC_BODY_HIT_PRESENT",
    "DYNAMIC_HIT_INVALID_HIT",
)


@pytest.mark.parametrize("cause", _DENIED_CAUSES)
@pytest.mark.parametrize("grid_status", (STATUS_CLEAR, STATUS_UNKNOWN))
def test_h1_denied_cause_with_ego_record_is_not_ego_self(cause, grid_status):
    # Production shape: an ego-footprint cell whose dynamic attribution was
    # MIXED / STATIC_BODY_HIT_PRESENT / INVALID was excluded as the ego and
    # left with a residual capture record that still names the real hit.
    records = [
        _ego_record(10, 10),
        _rec(10, 10, STATUS_UNKNOWN, cause=cause),
    ]
    status, provenance, conflict = _resolve(10, 10, grid_status, records, {(10, 10)})
    assert status == CELL_UNKNOWN
    assert provenance != PROVENANCE_EGO_SELF
    assert conflict is False


@pytest.mark.parametrize("cause", _DENIED_CAUSES)
def test_h1_denied_prior_cause_on_ego_record_is_not_ego_self(cause):
    # The exclusion record keeps the pre-exclusion classification; even when no
    # residual record is in template the cell still holds a non-ego hit.
    records = [_ego_record(10, 10, prior_status=STATUS_UNKNOWN, prior_cause=cause)]
    assert _resolve(10, 10, STATUS_CLEAR, records, {(10, 10)}) == (
        CELL_UNKNOWN,
        PROVENANCE_UNTRUSTED_CLEAR,
        False,
    )


@pytest.mark.parametrize("cause", _DENIED_CAUSES)
def test_h1_denied_cause_without_ego_record_stays_unknown(cause):
    # Unchanged pre-existing behaviour: no ego record, no ego-self anyway.
    records = [_rec(10, 10, STATUS_UNKNOWN, cause=cause)]
    assert _resolve(10, 10, STATUS_UNKNOWN, records, {(10, 10)}) == (
        CELL_UNKNOWN,
        PROVENANCE_UNKNOWN,
        False,
    )


@pytest.mark.parametrize("cause", _DENIED_CAUSES)
def test_h1_before_fix_simulation_shows_the_gap(monkeypatch, cause):
    # Pins the repaired defect: with the deny set empty (pre-fix behaviour) an
    # ego record plus a residual MIXED / STATIC / INVALID record resolved
    # EGO_SELF; with the guard active it resolves UNKNOWN.
    records = [
        _ego_record(10, 10),
        _rec(10, 10, STATUS_UNKNOWN, cause=cause),
    ]
    monkeypatch.setattr(entry_clearance, "_EGO_SELF_DENIED_CAUSES", frozenset())
    assert _resolve(10, 10, STATUS_CLEAR, records, {(10, 10)})[0] == CELL_EGO_SELF
    monkeypatch.undo()
    assert _resolve(10, 10, STATUS_CLEAR, records, {(10, 10)})[0] == CELL_UNKNOWN


def test_h1_conflict_and_stale_semantics_preserved():
    # The denied-cause gate must not change the existing conflict / stale
    # provenance, which are returned before the identity test runs.
    conflict_records = [
        _ego_record(10, 10),
        _rec(10, 10, STATUS_UNKNOWN, cause=_DENIED_CAUSES[0], conflict=True),
    ]
    assert _resolve(10, 10, STATUS_CLEAR, conflict_records, {(10, 10)}) == (
        CELL_UNKNOWN,
        PROVENANCE_CONFLICT,
        True,
    )
    stale_records = [
        _ego_record(10, 10),
        _rec(10, 10, STATUS_UNKNOWN, cause=_DENIED_CAUSES[0], run_id="other-run"),
    ]
    assert _resolve(10, 10, STATUS_CLEAR, stale_records, {(10, 10)}) == (
        CELL_UNKNOWN,
        PROVENANCE_STALE,
        False,
    )


# --------------------------------------------------------------------------- #
# Integration: APPROACH ego self + ENTRY real obstacle still blocks
# --------------------------------------------------------------------------- #

ORIGIN = (-6.0, -6.0)
STEP = 0.2
NX = NY = 61


def _grid_clear():
    return CellGrid(
        origin_x=ORIGIN[0],
        origin_y=ORIGIN[1],
        step_m=STEP,
        nx=NX,
        ny=NY,
        statuses=(STATUS_CLEAR,) * (NX * NY),
    )


def _cell(x, y):
    return (int(round((x - ORIGIN[0]) / STEP)), int(round((y - ORIGIN[1]) / STEP)))


def _snapshot(grid, *, omit=()):
    view = ObservationView(
        observation_id="obs-cap15-07-02a",
        source="test:cap15-07-02a",
        timestamp_utc=TS,
        coverage_bounds_m=grid.coverage_bounds,
        cell_count=grid.nx * grid.ny,
    )
    capture_status = {
        STATUS_CLEAR: "KNOWN_CLEAR_AT_TESTED_QUERY",
        STATUS_KNOWN: "KNOWN_OBSTACLE",
        STATUS_UNKNOWN: "UNKNOWN",
    }
    records = []
    for iy in range(grid.ny):
        for ix in range(grid.nx):
            if (ix, iy) in omit:
                continue
            x, y = grid.center(ix, iy)
            records.append(
                {
                    "ix": ix,
                    "iy": iy,
                    "x_m": x,
                    "y_m": y,
                    "final_status": capture_status[grid.status(ix, iy)],
                    "run_id": RUN_ID,
                    "evidence_timestamp_utc": TS,
                    "processed": True,
                    "raw_query_ids": [f"q_{ix}_{iy}"],
                }
            )
    snapshot = snapshot_from_capture_cells(
        records,
        scene_id="TestMap:snap-cap15-07-02a",
        template=grid,
        view=view,
        source_run_id=RUN_ID,
        captured_at_utc=TS,
    )
    # Keep the measured grid status (omitted cells still carry their override).
    return replace(snapshot, cells=grid)


def _trajectory(approach, entry):
    return EntrySweptTrajectory(
        candidate_id="cand:cap15-07-02a",
        planner_candidate_id="joint:test",
        constraint_candidate_key=None,
        scene_id="TestMap:snap-cap15-07-02a",
        bay_id="bay03",
        slot_node_id="park_slot",
        observation_revision=TS,
        observation_frame=10,
        source="test:cap15-07-02a",
        stages=(
            TrajectoryStage(
                stage=ENTRY_STAGE_APPROACH,
                poses=tuple(approach),
                source="test approach",
                path_points=tuple((p[0], p[1]) for p in approach),
            ),
            TrajectoryStage(
                stage=ENTRY_STAGE_ENTRY,
                poses=tuple(entry),
                source="test entry",
                path_points=tuple((p[0], p[1]) for p in entry),
            ),
        ),
        evidence_refs=("test:trajectory",),
    )


def test_integration_approach_ego_corner_self_and_entry_obstacle_blocks():
    grid = _grid_clear()
    ego_cells = _ego_start_cells(
        PARKING_FOOTPRINT, grid, (0.0, 0.0, math.radians(-90.0))
    )
    assert ego_cells
    corner = sorted(ego_cells)[0]
    entry_known = _cell(1.6, -0.1) if _cell(1.6, -0.1) not in ego_cells else _cell(2.4, -0.1)

    overrides = {corner: STATUS_UNKNOWN, entry_known: STATUS_KNOWN}
    values = [STATUS_CLEAR] * (NX * NY)
    for (ix, iy), status in overrides.items():
        values[iy * NX + ix] = status
    grid = CellGrid(
        origin_x=ORIGIN[0], origin_y=ORIGIN[1], step_m=STEP, nx=NX, ny=NY,
        statuses=tuple(values),
    )
    snapshot = _snapshot(grid, omit={corner, entry_known})
    extra = (
        _rec(corner[0], corner[1], STATUS_UNKNOWN, cause=_NO_BODY),
        _rec(
            entry_known[0],
            entry_known[1],
            STATUS_KNOWN,
            capture_status="KNOWN_OBSTACLE",
            cause="BODY_HEIGHT_RAY_HIT",
        ),
    )
    snapshot = replace(snapshot, cell_evidence=snapshot.cell_evidence + extra)

    assessment = assess_entry_clearance(
        _trajectory(
            ((0.0, 0.0, math.radians(-90.0)), (1.0, 0.0, math.radians(-90.0))),
            ((1.0, 0.0, math.radians(-90.0)), (2.5, -0.2, math.radians(0.0))),
        ),
        snapshot,
        footprint=PARKING_FOOTPRINT,
    )
    by_xy = {(c.ix, c.iy): c for c in assessment.cells}
    assert by_xy[corner].cell == CELL_EGO_SELF
    assert by_xy[entry_known].cell == CELL_BLOCKED
    assert assessment.status == ENTRY_CLEARANCE_BLOCKED
    assert assessment.ego_self_cell_count >= 1
    assert f"x{entry_known[0]}_y{entry_known[1]}" in assessment.blocked_cell_ids


def test_h1_integration_denied_cell_keeps_aggregate_unknown():
    # Real _resolve_cell path through assess_entry_clearance: an ego-footprint
    # cell with an ego record and a residual MIXED record must stay UNKNOWN, so
    # the APPROACH sweep can never be reported CLEAR because of it.
    grid = _grid_clear()
    ego_cells = _ego_start_cells(
        PARKING_FOOTPRINT, grid, (0.0, 0.0, math.radians(-90.0))
    )
    cell = sorted(ego_cells)[len(ego_cells) // 2]
    snapshot = _snapshot(grid, omit={cell})
    extra = (
        _ego_record(cell[0], cell[1]),
        _rec(cell[0], cell[1], STATUS_UNKNOWN, cause="DYNAMIC_HIT_MIXED_HITS"),
    )
    snapshot = replace(snapshot, cell_evidence=snapshot.cell_evidence + extra)

    assessment = assess_entry_clearance(
        _trajectory(
            ((0.0, 0.0, math.radians(-90.0)), (1.0, 0.0, math.radians(-90.0))),
            ((1.0, 0.0, math.radians(-90.0)), (2.5, -0.2, math.radians(0.0))),
        ),
        snapshot,
        footprint=PARKING_FOOTPRINT,
    )
    by_xy = {(c.ix, c.iy): c for c in assessment.cells}
    assert by_xy[cell].cell == CELL_UNKNOWN
    assert by_xy[cell].provenance != PROVENANCE_EGO_SELF
    assert assessment.ego_self_cell_count == 0
    assert assessment.status == ENTRY_CLEARANCE_UNKNOWN


# --------------------------------------------------------------------------- #
# Offline validation against the archived CAP-15-07-01 real evidence
# --------------------------------------------------------------------------- #

_ARCHIVE_ORIGIN = (-15.2, -24.7)
_ARCHIVE_STEP = 0.4
_STATUS_OF = {
    "KNOWN_CLEAR_AT_TESTED_QUERY": STATUS_CLEAR,
    "KNOWN_OBSTACLE": STATUS_KNOWN,
    "UNKNOWN": STATUS_UNKNOWN,
}


def _load_archive_cells():
    if not ARCHIVE.exists():
        pytest.skip(f"archived evidence not present: {ARCHIVE}")
    data = json.loads(ARCHIVE.read_text(encoding="utf-8"))
    ec = data["evaluations"][0]["runtime_state"]["candidate_associations"][0][
        "entry_clearance"
    ]
    return ec["cells"], ec["blocked_cell_ids"], data


def _archive_ego_cells(archive_cells):
    n = 80
    values = [STATUS_CLEAR] * (n * n)
    for cell in archive_cells:
        ix, iy = cell["ix"], cell["iy"]
        if 0 <= ix < n and 0 <= iy < n:
            values[iy * n + ix] = _STATUS_OF.get(cell["grid_status"], STATUS_UNKNOWN)
    grid = CellGrid(
        origin_x=_ARCHIVE_ORIGIN[0],
        origin_y=_ARCHIVE_ORIGIN[1],
        step_m=_ARCHIVE_STEP,
        nx=n,
        ny=n,
        statuses=tuple(values),
    )
    start = (-4.200021, -11.70131, -math.pi / 2.0)
    return _ego_start_cells(PARKING_FOOTPRINT, grid, start)


def _records_for_archive_cell(cell, ego_cells):
    ix, iy = cell["ix"], cell["iy"]
    grid_status = cell["grid_status"]
    capture_statuses = cell["capture_statuses"]
    in_ego = (ix, iy) in ego_cells
    if "EGO_FOOTPRINT_EXCLUDED" in capture_statuses:
        return (
            _ego_record(ix, iy),
            _rec(ix, iy, STATUS_UNKNOWN, cause="HORIZONTAL_EVIDENCE_UNKNOWN:archive"),
        )
    if in_ego and grid_status == STATUS_UNKNOWN:
        return (_rec(ix, iy, STATUS_UNKNOWN, cause=_NO_BODY),)
    status = _STATUS_OF.get(grid_status, STATUS_UNKNOWN)
    cause = "BODY_HEIGHT_RAY_HIT" if status == STATUS_KNOWN else "UNKNOWN"
    return (_rec(ix, iy, status, capture_status=capture_statuses[0], cause=cause),)


def test_offline_archive_52_approach_unknowns_become_ego_self():
    archive_cells, blocked_ids, _data = _load_archive_cells()
    ego_cells = _archive_ego_cells(archive_cells)
    assert ego_cells, "reconstructed ego start footprint must be non-empty"

    approach_unknown = [
        c
        for c in archive_cells
        if "APPROACH" in (c.get("stages") or [])
        and c["cell"] == CELL_UNKNOWN
        and (c["ix"], c["iy"]) in ego_cells
    ]
    # The archived run resolved 52 APPROACH cells as UNKNOWN; all of them are in
    # the ego start footprint (48 ego-body + 4 corners).
    assert len(approach_unknown) == 52

    for cell in approach_unknown:
        status, provenance, _conflict = _resolve_cell(
            ix=cell["ix"],
            iy=cell["iy"],
            grid_status=cell["grid_status"],
            records=_records_for_archive_cell(cell, ego_cells),
            run_id=RUN_ID,
            ego_cells=frozenset(ego_cells),
        )
        assert status == CELL_EGO_SELF, (cell["ix"], cell["iy"], cell["cell"], status)
        assert provenance == PROVENANCE_EGO_SELF


def test_offline_archive_entry_obstacle_still_blocks():
    archive_cells, blocked_ids, _data = _load_archive_cells()
    ego_cells = _archive_ego_cells(archive_cells)
    assert blocked_ids, "archived run must have real blocked cells"

    for cell in archive_cells:
        status, provenance, _conflict = _resolve_cell(
            ix=cell["ix"],
            iy=cell["iy"],
            grid_status=cell["grid_status"],
            records=_records_for_archive_cell(cell, ego_cells),
            run_id=RUN_ID,
            ego_cells=frozenset(ego_cells),
        )
        cid = f"x{cell['ix']}_y{cell['iy']}"
        if cid in blocked_ids:
            assert status == CELL_BLOCKED
            assert provenance == PROVENANCE_OBSTACLE
        if cell["grid_status"] == STATUS_KNOWN:
            assert status == CELL_BLOCKED

    # The 7 real ENTRY obstacle cells stay blocked, so candidate grounding must
    # remain NOT_READY (ENTRY BLOCKED) even after the APPROACH ego fix.
    assert len(blocked_ids) == 7


def test_offline_archive_non_ego_unknowns_stay_unknown():
    archive_cells, _blocked_ids, _data = _load_archive_cells()
    ego_cells = _archive_ego_cells(archive_cells)
    non_ego_unknown = [
        c
        for c in archive_cells
        if c["grid_status"] == STATUS_UNKNOWN
        and (c["ix"], c["iy"]) not in ego_cells
    ]
    assert non_ego_unknown, "archive must contain non-ego UNKNOWN cells"
    for cell in non_ego_unknown:
        status, _prov, _conflict = _resolve_cell(
            ix=cell["ix"],
            iy=cell["iy"],
            grid_status=STATUS_UNKNOWN,
            records=_records_for_archive_cell(cell, ego_cells),
            run_id=RUN_ID,
            ego_cells=frozenset(ego_cells),
        )
        assert status == CELL_UNKNOWN


def _archive_approach_unknown_in_ego(archive_cells, ego_cells):
    return [
        c
        for c in archive_cells
        if "APPROACH" in (c.get("stages") or [])
        and c["cell"] == CELL_UNKNOWN
        and (c["ix"], c["iy"]) in ego_cells
    ]


def test_h1_archive_48_body_and_4_corner_cells_stay_ego_self():
    # H-1 regression: the legal ego cells are split 48 ego-record body cells
    # plus 4 collision-box-corner cells; every one must still resolve EGO_SELF.
    archive_cells, _blocked_ids, _data = _load_archive_cells()
    ego_cells = _archive_ego_cells(archive_cells)
    approach_unknown = _archive_approach_unknown_in_ego(archive_cells, ego_cells)
    body = [
        c for c in approach_unknown if "EGO_FOOTPRINT_EXCLUDED" in c["capture_statuses"]
    ]
    corners = [
        c for c in approach_unknown if "EGO_FOOTPRINT_EXCLUDED" not in c["capture_statuses"]
    ]
    assert len(body) == 48
    assert len(corners) == 4
    for cell in body + corners:
        status, provenance, _conflict = _resolve_cell(
            ix=cell["ix"],
            iy=cell["iy"],
            grid_status=cell["grid_status"],
            records=_records_for_archive_cell(cell, ego_cells),
            run_id=RUN_ID,
            ego_cells=frozenset(ego_cells),
        )
        assert status == CELL_EGO_SELF, (cell["ix"], cell["iy"], status)
        assert provenance == PROVENANCE_EGO_SELF


def test_h1_archive_other_398_cells_classification_unchanged(monkeypatch):
    # The denied-cause gate must change nothing else: replay all 450 archived
    # swept cells and require an identical resolution with the guard active and
    # with the deny set emptied (pre-fix logic), and agreement with the archive
    # for the 398 non-reclassified cells.
    archive_cells, _blocked_ids, _data = _load_archive_cells()
    ego_cells = _archive_ego_cells(archive_cells)
    reclassified = {
        (c["ix"], c["iy"])
        for c in _archive_approach_unknown_in_ego(archive_cells, ego_cells)
    }
    assert len(reclassified) == 52

    def replay():
        result = {}
        for cell in archive_cells:
            result[(cell["ix"], cell["iy"])] = _resolve_cell(
                ix=cell["ix"],
                iy=cell["iy"],
                grid_status=cell["grid_status"],
                records=_records_for_archive_cell(cell, ego_cells),
                run_id=RUN_ID,
                ego_cells=frozenset(ego_cells),
            )[0]
        return result

    after = replay()
    monkeypatch.setattr(entry_clearance, "_EGO_SELF_DENIED_CAUSES", frozenset())
    before = replay()
    assert after == before

    archived = {(c["ix"], c["iy"]): c["cell"] for c in archive_cells}
    others = [key for key in after if key not in reclassified]
    assert len(others) == 398
    for key in others:
        assert after[key] == archived[key], (key, after[key], archived[key])