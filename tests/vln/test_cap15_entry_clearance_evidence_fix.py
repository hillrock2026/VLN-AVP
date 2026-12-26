"""CAP-15-ENTRY-CLEARANCE-EVIDENCE-FIX-01 tests.

Offline tests pin the repaired ego attribution and per-cell evidence retention:

* the capture's measured ``dynamic_actor_overlap_ids`` may attribute the
  ego's own AABB overlap to the measured ego actor, but only inside the
  measured start footprint and only when no non-ego dynamic actor overlaps;
* without the ego actor identity, the unverified dynamic overlap still fails
  closed exactly as before;
* per-cell capture causes, ego attribution and classification reason survive
  the Entry Clearance summary and occupancy serialization;
* cross-scene evidence and revision mismatches stay UNKNOWN.

The real 85-cell inventory from the recorded CAP-LEARN-02-02-02B-01A
diagnosis is replayed for the 84 ego-footprint cells.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.entry_clearance import (
    CELL_BLOCKED,
    CELL_EGO_SELF,
    CELL_UNKNOWN,
    EGO_ATTRIBUTION_EGO_SELF,
    EGO_ATTRIBUTION_NON_EGO,
    ENTRY_CLEARANCE_UNKNOWN,
    EntrySweptTrajectory,
    PROVENANCE_EGO_SELF,
    TrajectoryStage,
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

REPO_ROOT = Path(__file__).resolve().parents[2]
DIAGNOSIS = REPO_ROOT / "artifacts/cap-learn-02-02-02b-01a/diagnosis.json"
SCENE_ID = "Carla/Maps/UndergroundCarPark:cap15-entry-clearance-evidence"
RUN_ID = "cap15-entry-clearance-evidence-run"
TS = "2026-11-30T12:00:00+00:00"
EGO_ACTOR_ID = 113
_EGO_SOURCE = "vln.carla.live_planning:ego_exclusion"
_UNVERIFIED = "DYNAMIC_ACTOR_OVERLAP_UNVERIFIED_STATIC_SPACE"


def _rec(
    ix: int,
    iy: int,
    status: str,
    *,
    cause: str | None = "UNKNOWN",
    capture_status: str = "UNKNOWN",
    source: str = "capture",
    run_id: str = RUN_ID,
    dynamic_ids: tuple[str, ...] = (),
    dynamic_ego: bool = False,
    non_ego_ids: tuple[str, ...] = (),
    prior_status: str | None = None,
):
    return CellEvidence(
        ix=ix,
        iy=iy,
        status=status,
        capture_status=capture_status,
        cause=cause,
        processed=True,
        in_template=True,
        run_id=run_id,
        evidence_timestamp_utc=TS,
        observation_id=RUN_ID,
        query_ids=(f"q_{ix}_{iy}",),
        source=source,
        prior_status=prior_status,
        dynamic_actor_overlap_ids=dynamic_ids,
        dynamic_ego_overlap=dynamic_ego,
        dynamic_non_ego_overlap_ids=non_ego_ids,
    )


def _ego_rec(ix: int, iy: int):
    return _rec(
        ix,
        iy,
        STATUS_CLEAR,
        cause="EGO_FOOTPRINT_EXCLUDED",
        capture_status="EGO_FOOTPRINT_EXCLUDED",
        source=_EGO_SOURCE,
    )


def _resolve(records, *, ego_cells, ego_actor_id=EGO_ACTOR_ID, grid=STATUS_UNKNOWN, ix=10, iy=10):
    return _resolve_cell(
        ix=ix,
        iy=iy,
        grid_status=grid,
        records=tuple(records),
        run_id=RUN_ID,
        ego_cells=frozenset(ego_cells),
        ego_actor_id=ego_actor_id,
    )


# --------------------------------------------------------------------------- #
# Ego attribution
# --------------------------------------------------------------------------- #


def test_border_unknown_ego_overlap_resolves_only_with_measured_ego_actor():
    records = [
        _rec(
            25,
            26,
            STATUS_UNKNOWN,
            cause=_UNVERIFIED,
            dynamic_ids=(str(EGO_ACTOR_ID),),
            dynamic_ego=True,
        )
    ]
    assert _resolve(
        records, ego_cells={(25, 26)}, ix=25, iy=26
    ) == (CELL_EGO_SELF, PROVENANCE_EGO_SELF, False)
    # Without the measured ego actor identity the exact same record stays
    # fail-closed; the fix is attribution, not a wider spatial match.
    assert _resolve(
        records, ego_cells={(25, 26)}, ego_actor_id=None, ix=25, iy=26
    )[0] == CELL_UNKNOWN


def test_ego_body_clear_grid_with_residual_dynamic_overlap_is_ego_self():
    records = [
        _ego_rec(10, 10),
        _rec(
            10,
            10,
            STATUS_UNKNOWN,
            cause=_UNVERIFIED,
            dynamic_ids=(str(EGO_ACTOR_ID),),
            dynamic_ego=True,
        ),
    ]
    assert _resolve(
        records, ego_cells={(10, 10)}, grid=STATUS_CLEAR
    ) == (CELL_EGO_SELF, PROVENANCE_EGO_SELF, False)


def test_non_ego_dynamic_overlap_is_never_ego_self():
    records = [
        _rec(
            10,
            10,
            STATUS_UNKNOWN,
            cause=_UNVERIFIED,
            dynamic_ids=(str(EGO_ACTOR_ID), "114"),
            dynamic_ego=True,
            non_ego_ids=("114",),
        )
    ]
    assert _resolve(records, ego_cells={(10, 10)})[0] == CELL_UNKNOWN


def test_confirmed_non_ego_hit_is_never_ego_self_even_with_ego_overlap_id():
    records = [
        _rec(
            10,
            10,
            STATUS_UNKNOWN,
            cause="DYNAMIC_HIT_NON_EGO_HIT_CONFIRMED",
            dynamic_ids=(str(EGO_ACTOR_ID),),
            dynamic_ego=True,
        )
    ]
    assert _resolve(records, ego_cells={(10, 10)})[0] == CELL_UNKNOWN


def test_dynamic_ego_overlap_outside_measured_start_footprint_stays_unknown():
    records = [
        _rec(
            50,
            50,
            STATUS_UNKNOWN,
            cause=_UNVERIFIED,
            dynamic_ids=(str(EGO_ACTOR_ID),),
            dynamic_ego=True,
        )
    ]
    assert _resolve(records, ego_cells={(10, 10)}, ix=50, iy=50)[0] == CELL_UNKNOWN


def test_known_obstacle_in_start_footprint_stays_blocked():
    records = [
        _rec(
            10,
            10,
            STATUS_KNOWN,
            cause="BODY_HEIGHT_RAY_HIT",
            capture_status="KNOWN_OBSTACLE",
            dynamic_ids=(str(EGO_ACTOR_ID),),
            dynamic_ego=True,
        )
    ]
    assert _resolve(records, ego_cells={(10, 10)}, grid=STATUS_KNOWN) == (
        CELL_BLOCKED,
        "OBSTACLE",
        False,
    )


def test_prior_known_blocks_ego_dynamic_attribution():
    records = [_ego_rec(10, 10), _rec(10, 10, STATUS_UNKNOWN, cause=_UNVERIFIED, prior_status=STATUS_KNOWN)]
    assert _resolve(records, ego_cells={(10, 10)}, grid=STATUS_CLEAR)[0] == CELL_UNKNOWN


# --------------------------------------------------------------------------- #
# Real 85-cell diagnosis inventory replay
# --------------------------------------------------------------------------- #


@pytest.mark.skipif(not DIAGNOSIS.is_file(), reason="CAP-LEARN-02-02-02B-01A diagnosis absent")
def test_real_diagnosis_84_ego_footprint_cells_resolve_ego_self():
    data = json.loads(DIAGNOSIS.read_text(encoding="utf-8"))
    ego_actor_id = int(data["ego"]["actor_id"])
    approach_cells = [
        cell
        for cell in data["cells"]
        if cell["stage"] == "APPROACH"
        and cell["ego_footprint_relation"] in ("EGO_INTERIOR", "EGO_BORDER")
    ]
    assert len(approach_cells) == 84
    ego_cells = {(cell["ix"], cell["iy"]) for cell in approach_cells}

    resolved = 0
    for cell in approach_cells:
        records = [
            _rec(
                cell["ix"],
                cell["iy"],
                STATUS_UNKNOWN,
                cause=_UNVERIFIED,
                dynamic_ids=(str(ego_actor_id),),
                dynamic_ego=True,
            )
        ]
        if cell["ego_footprint_relation"] == "EGO_INTERIOR":
            records.insert(0, _ego_rec(cell["ix"], cell["iy"]))
        status, provenance, _conflict = _resolve_cell(
            ix=cell["ix"],
            iy=cell["iy"],
            grid_status=STATUS_UNKNOWN
            if cell["ego_footprint_relation"] == "EGO_BORDER"
            else STATUS_CLEAR,
            records=tuple(records),
            run_id=RUN_ID,
            ego_cells=frozenset(ego_cells),
            ego_actor_id=ego_actor_id,
        )
        assert status == CELL_EGO_SELF, (cell["cell_id"], status)
        assert provenance == PROVENANCE_EGO_SELF
        resolved += 1
    assert resolved == 84


@pytest.mark.skipif(not DIAGNOSIS.is_file(), reason="CAP-LEARN-02-02-02B-01A diagnosis absent")
def test_real_diagnosis_entry_cell_without_cause_stays_unknown():
    data = json.loads(DIAGNOSIS.read_text(encoding="utf-8"))
    entry_cells = [cell for cell in data["cells"] if cell["stage"] == "ENTRY"]
    assert len(entry_cells) == 1
    cell = entry_cells[0]
    records = [
        _rec(
            cell["ix"],
            cell["iy"],
            STATUS_UNKNOWN,
            cause="HORIZONTAL_EVIDENCE_UNKNOWN:TARGETED_OBJECT_MESH_UNRESOLVED",
        )
    ]
    status, _prov, _conflict = _resolve_cell(
        ix=cell["ix"],
        iy=cell["iy"],
        grid_status=STATUS_UNKNOWN,
        records=tuple(records),
        run_id=RUN_ID,
        ego_cells=frozenset(),
        ego_actor_id=EGO_ACTOR_ID,
    )
    assert status == CELL_UNKNOWN


# --------------------------------------------------------------------------- #
# Per-cell evidence retention
# --------------------------------------------------------------------------- #


def _grid(fill=STATUS_CLEAR, *, origin=(-10.0, -20.0), step=0.4, nx=40, ny=40):
    return CellGrid(
        origin_x=origin[0],
        origin_y=origin[1],
        step_m=step,
        nx=nx,
        ny=ny,
        statuses=tuple(fill for _ in range(nx * ny)),
    )


def _capture_records(grid, run_id=RUN_ID, overrides=None):
    overrides = overrides or {}
    records = []
    for iy in range(grid.ny):
        for ix in range(grid.nx):
            status = overrides.get((ix, iy), "KNOWN_CLEAR_AT_TESTED_QUERY")
            records.append(
                {
                    "ix": ix,
                    "iy": iy,
                    "final_status": status,
                    "run_id": run_id,
                    "evidence_timestamp_utc": TS,
                    "processed": True,
                    "raw_query_ids": [f"q_{ix}_{iy}"],
                }
            )
    return records


def _snapshot(grid, records, *, scene_id=SCENE_ID, run_id=RUN_ID):
    view = ObservationView(
        observation_id="obs-entry-clearance-evidence",
        source="test:cap15-entry-clearance-evidence",
        timestamp_utc=TS,
        coverage_bounds_m=grid.coverage_bounds,
        cell_count=grid.nx * grid.ny,
    )
    return snapshot_from_capture_cells(
        records,
        scene_id=scene_id,
        template=grid,
        view=view,
        source_run_id=run_id,
        captured_at_utc=TS,
    )


def _trajectory(*, scene_id=SCENE_ID, revision=TS):
    stage = TrajectoryStage(
        stage="ENTRY",
        poses=(
            (-4.2, -11.7, -math.pi / 2.0),
            (-4.2, -12.7, -math.pi / 2.0),
            (-4.2, -13.7, -math.pi / 2.0),
        ),
        source="test Entry trajectory",
        path_points=((-4.2, -11.7), (-4.2, -13.7)),
    )
    return EntrySweptTrajectory(
        candidate_id="candidate-test",
        planner_candidate_id="planner-candidate-test",
        scene_id=scene_id,
        bay_id="bay03",
        slot_node_id="park_slot",
        observation_revision=revision,
        observation_frame=10,
        source="offline test",
        stages=(stage,),
        evidence_refs=("test",),
    )


def test_capture_evidence_retains_dynamic_identity_and_cause():
    grid = _grid()
    cell_x, cell_y = -4.2, -11.7
    ix = int(round((cell_x - grid.origin_x) / grid.step_m))
    iy = int(round((cell_y - grid.origin_y) / grid.step_m))
    record = {
        "ix": ix,
        "iy": iy,
        "final_status": "UNKNOWN",
        "final_cause": _UNVERIFIED,
        "run_id": RUN_ID,
        "evidence_timestamp_utc": TS,
        "processed": True,
        "raw_query_ids": ["q_test"],
        "dynamic_actor_overlap_ids": [str(EGO_ACTOR_ID)],
        "dynamic_ego_overlap": True,
        "dynamic_non_ego_overlap_ids": [],
        "dynamic_hit_attribution": {"classification": "UNATTRIBUTED"},
    }
    records = _capture_records(grid, overrides={(ix, iy): "UNKNOWN"})
    records = [item for item in records if (item["ix"], item["iy"]) != (ix, iy)]
    records.append(record)
    snapshot = _snapshot(grid, records)
    evidence = snapshot.evidence_for(ix, iy)
    assert len(evidence) == 1
    item = evidence[0]
    assert item.dynamic_actor_overlap_ids == (str(EGO_ACTOR_ID),)
    assert item.dynamic_ego_overlap is True
    assert item.dynamic_non_ego_overlap_ids == ()
    assert item.dynamic_hit_attribution == "UNATTRIBUTED"
    metadata = snapshot.to_metadata()
    assert metadata["cell_evidence"]
    archived = next(
        row for row in metadata["cell_evidence"] if (row["ix"], row["iy"]) == (ix, iy)
    )
    assert archived["cause"] == _UNVERIFIED
    assert archived["dynamic_actor_overlap_ids"] == [str(EGO_ACTOR_ID)]
    assert archived["dynamic_ego_overlap"] is True
    assert archived["query_ids"] == ["q_test"]


def test_entry_clearance_summary_retains_each_cell_cause_and_attribution():
    grid = _grid()
    cell_x, cell_y = -4.2, -11.7
    ix = int(round((cell_x - grid.origin_x) / grid.step_m))
    iy = int(round((cell_y - grid.origin_y) / grid.step_m))
    records = _capture_records(grid, overrides={(ix, iy): "UNKNOWN"})
    records = [item for item in records if (item["ix"], item["iy"]) != (ix, iy)]
    records.append(
        {
            "ix": ix,
            "iy": iy,
            "final_status": "UNKNOWN",
            "final_cause": "HORIZONTAL_EVIDENCE_UNKNOWN:TEST_RESIDUAL",
            "run_id": RUN_ID,
            "evidence_timestamp_utc": TS,
            "processed": True,
            "raw_query_ids": ["q_retained"],
            "dynamic_actor_overlap_ids": [],
            "dynamic_ego_overlap": False,
            "dynamic_non_ego_overlap_ids": [],
        }
    )
    assessment = assess_entry_clearance(
        _trajectory(),
        _snapshot(grid, records),
        ego_actor_id=EGO_ACTOR_ID,
    )
    summary = assessment.to_summary()
    assert summary["cells"]
    cell = next(
        item for item in summary["cells"] if (item["ix"], item["iy"]) == (ix, iy)
    )
    assert cell["cell"] == CELL_UNKNOWN
    assert "HORIZONTAL_EVIDENCE_UNKNOWN:TEST_RESIDUAL" in cell["capture_causes"]
    assert cell["ego_attribution"] in (
        "EGO_SELF_CONFIRMED",
        "EGO_SELF_DENIED",
        "UNATTRIBUTED",
    )
    assert cell["cell_reason"]
    assert cell["query_ids"] == ["q_retained"]


def test_missing_cause_is_retained_as_missing_not_fabricated():
    grid = _grid()
    cell_x, cell_y = -4.2, -11.7
    ix = int(round((cell_x - grid.origin_x) / grid.step_m))
    iy = int(round((cell_y - grid.origin_y) / grid.step_m))
    records = _capture_records(grid, overrides={(ix, iy): "UNKNOWN"})
    records = [item for item in records if (item["ix"], item["iy"]) != (ix, iy)]
    records.append(
        {
            "ix": ix,
            "iy": iy,
            "final_status": "UNKNOWN",
            "final_cause": None,
            "run_id": RUN_ID,
            "evidence_timestamp_utc": TS,
            "processed": True,
            "raw_query_ids": ["q_missing_cause"],
        }
    )
    assessment = assess_entry_clearance(
        _trajectory(),
        _snapshot(grid, records),
        ego_actor_id=EGO_ACTOR_ID,
    )
    cell = next(
        item
        for item in assessment.to_summary()["cells"]
        if (item["ix"], item["iy"]) == (ix, iy)
    )
    assert cell["cell"] == CELL_UNKNOWN
    assert cell["capture_causes"] == []
    assert cell["cell_reason"] != ""
    assert cell["ego_attribution"] in ("EGO_SELF_DENIED", "UNATTRIBUTED")


def test_scene_mismatch_and_revision_mismatch_fail_closed():
    grid = _grid()
    records = _capture_records(grid)
    snapshot = _snapshot(grid, records, scene_id=SCENE_ID)
    scene_mismatch = assess_entry_clearance(
        _trajectory(scene_id="other-scene"),
        snapshot,
        ego_actor_id=EGO_ACTOR_ID,
    )
    assert scene_mismatch.status == ENTRY_CLEARANCE_UNKNOWN
    assert "EVIDENCE_SCENE_MISMATCH" in scene_mismatch.issues

    revision_mismatch = assess_entry_clearance(
        _trajectory(revision="other-revision"),
        snapshot,
        ego_actor_id=EGO_ACTOR_ID,
        expected_captured_at_utc=TS,
    )
    assert revision_mismatch.status == ENTRY_CLEARANCE_UNKNOWN
    assert "OBSERVATION_REVISION_MISMATCH" in revision_mismatch.issues


def test_trusted_clear_scene_remains_clear_and_not_relabelled_ego():
    grid = _grid()
    assessment = assess_entry_clearance(
        _trajectory(),
        _snapshot(grid, _capture_records(grid)),
        ego_actor_id=EGO_ACTOR_ID,
    )
    assert assessment.status == "CLEAR"
    assert assessment.ego_self_cell_count == 0
    assert all(cell["cell"] != CELL_EGO_SELF for cell in assessment.to_summary()["cells"])