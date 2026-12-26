"""CAP-15-02-04-02B B1: per-cell occupancy evidence survives the status grid.

These tests use production-shaped capture records only; no CARLA, model or
Kernel call is involved. They assert that the planning status projection is
unchanged while the final cause, query ids, run/time provenance, conflict and
ego-exclusion records are kept.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from vln.carla.live_planning import exclude_ego_footprint_cells
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.runtime_occupancy import (
    CellEvidence,
    ObservationView,
    snapshot_from_capture_cells,
    snapshot_from_capture_result,
)

RUN_ID = "cap15-02-04-02b-test-run"
TS = "2026-11-25T00:00:00+00:00"
TEMPLATE = CellGrid(
    origin_x=0.0,
    origin_y=0.0,
    step_m=0.4,
    nx=4,
    ny=3,
    statuses=(STATUS_UNKNOWN,) * 12,
)
FOOTPRINT = Footprint(
    half_length=2.503,
    half_width=0.94,
    front_margin=0.3,
)


def _view(cell_count: int = 12) -> ObservationView:
    return ObservationView(
        observation_id=RUN_ID,
        source="test:read-only-capture",
        timestamp_utc=TS,
        coverage_bounds_m=TEMPLATE.coverage_bounds,
        cell_count=cell_count,
    )


def _record(
    ix: int,
    iy: int,
    *,
    final_status: str,
    final_cause: str | None,
    processed: bool = True,
    query_ids: tuple[str, ...] = (),
    targeted_ids: tuple[str, ...] = (),
    duplicate: dict | None = None,
    unresolved: bool = False,
) -> dict:
    return {
        "cell_id": f"x{ix}_y{iy}",
        "ix": ix,
        "iy": iy,
        "x_m": TEMPLATE.center(ix, iy)[0],
        "y_m": TEMPLATE.center(ix, iy)[1],
        "role": "RUNTIME_TARGET_REGION",
        "status_before": "UNKNOWN",
        "region_id": "scene-test",
        "processed": processed,
        "run_id": RUN_ID,
        "evidence_timestamp_utc": TS,
        "raw_query_ids": list(query_ids),
        "final_status": final_status,
        "final_cause": final_cause,
        "targeted_evidence": {"query_ids": list(targeted_ids)},
        "duplicate_probe": duplicate,
        "unresolved_attribution": unresolved,
    }


def _snapshot(records) -> object:
    return snapshot_from_capture_cells(
        records,
        scene_id="scene-test",
        template=TEMPLATE,
        view=_view(),
        source_run_id=RUN_ID,
        captured_at_utc=TS,
    )


def test_cell_evidence_keeps_cause_query_ids_and_provenance() -> None:
    snapshot = _snapshot(
        [
            _record(
                1,
                1,
                final_status="KNOWN_CLEAR_AT_TESTED_QUERY",
                final_cause=None,
                query_ids=(f"{RUN_ID}_vcol_x1_y1", f"{RUN_ID}_ground_x1_y1"),
            ),
            _record(
                2,
                1,
                final_status="KNOWN_OBSTACLE",
                final_cause="BODY_HEIGHT_RAY_HIT",
                query_ids=(f"{RUN_ID}_vcol_x2_y1",),
                targeted_ids=(f"{RUN_ID}_target_obj_x",),
            ),
            _record(
                3,
                1,
                final_status="UNKNOWN",
                final_cause="GROUND_EVIDENCE_INVALID:GROUND_MISS",
                query_ids=(f"{RUN_ID}_ground_x3_y1",),
                unresolved=True,
            ),
        ]
    )

    assert snapshot.cells.status(1, 1) == STATUS_CLEAR
    assert snapshot.cells.status(2, 1) == STATUS_KNOWN
    assert snapshot.cells.status(3, 1) == STATUS_UNKNOWN

    clear_evidence = snapshot.evidence_for(1, 1)
    assert len(clear_evidence) == 1
    assert clear_evidence[0].status == STATUS_CLEAR
    assert clear_evidence[0].cause is None
    assert clear_evidence[0].query_ids == (
        f"{RUN_ID}_vcol_x1_y1",
        f"{RUN_ID}_ground_x1_y1",
    )
    assert clear_evidence[0].run_id == RUN_ID
    assert clear_evidence[0].evidence_timestamp_utc == TS
    assert clear_evidence[0].observation_id == RUN_ID

    obstacle = snapshot.evidence_for(2, 1)[0]
    assert obstacle.cause == "BODY_HEIGHT_RAY_HIT"
    assert obstacle.targeted_query_ids == (f"{RUN_ID}_target_obj_x",)

    unknown = snapshot.evidence_for(3, 1)[0]
    assert unknown.cause == "GROUND_EVIDENCE_INVALID:GROUND_MISS"
    assert unknown.unresolved_attribution is True


def test_unobserved_cell_stays_unknown_without_evidence() -> None:
    snapshot = _snapshot(
        [
            _record(
                0,
                0,
                final_status="KNOWN_CLEAR_AT_TESTED_QUERY",
                final_cause=None,
                query_ids=(f"{RUN_ID}_vcol_x0_y0",),
            )
        ]
    )

    assert snapshot.cells.status(3, 2) == STATUS_UNKNOWN
    assert snapshot.evidence_for(3, 2) == ()
    summary = snapshot.evidence_metadata(include_query_ids=False)
    assert summary["observed_cell_count"] == 1
    assert summary["unobserved_cell_count"] == 11
    assert summary["cause_counts"] == {"None": 1}


def test_not_processed_record_keeps_the_reason() -> None:
    snapshot = _snapshot(
        [
            _record(
                0,
                1,
                final_status="UNKNOWN",
                final_cause="NOT_PROCESSED",
                processed=False,
            )
        ]
    )

    evidence = snapshot.evidence_for(0, 1)[0]
    assert evidence.processed is False
    assert evidence.cause == "NOT_PROCESSED"
    assert snapshot.cells.status(0, 1) == STATUS_UNKNOWN
    assert "cell_not_processed:x0_y1" in snapshot.merge_notes


def test_conflicting_duplicates_keep_both_records_and_force_unknown() -> None:
    snapshot = _snapshot(
        [
            _record(
                1,
                2,
                final_status="KNOWN_CLEAR_AT_TESTED_QUERY",
                final_cause=None,
                query_ids=("clear-query",),
            ),
            _record(
                1,
                2,
                final_status="KNOWN_OBSTACLE",
                final_cause="BODY_HEIGHT_RAY_HIT",
                query_ids=("obstacle-query",),
            ),
        ]
    )

    assert snapshot.cells.status(1, 2) == STATUS_UNKNOWN
    records = snapshot.evidence_for(1, 2)
    assert len(records) == 2
    assert {item.cause for item in records} == {None, "BODY_HEIGHT_RAY_HIT"}
    assert all(item.conflict for item in records)
    assert "conflicting_duplicate:x1_y2" in snapshot.merge_notes
    assert snapshot.evidence_metadata(include_query_ids=False)[
        "conflict_record_count"
    ] == 2


def test_unmapped_capture_status_is_unknown_with_note() -> None:
    snapshot = _snapshot(
        [
            _record(
                2,
                2,
                final_status="ABOVE_VEHICLE_STRUCTURE_HIT",
                final_cause=None,
            )
        ]
    )

    assert snapshot.cells.status(2, 2) == STATUS_UNKNOWN
    assert (
        "unmapped_capture_status:ABOVE_VEHICLE_STRUCTURE_HIT"
        in snapshot.merge_notes
    )
    assert snapshot.evidence_for(2, 2)[0].capture_status == (
        "ABOVE_VEHICLE_STRUCTURE_HIT"
    )


def test_out_of_template_record_is_recorded_as_outside() -> None:
    snapshot = _snapshot(
        [
            _record(
                9,
                9,
                final_status="KNOWN_OBSTACLE",
                final_cause="BODY_HEIGHT_RAY_HIT",
            )
        ]
    )

    assert snapshot.cells.statuses == (STATUS_UNKNOWN,) * 12
    assert "cell_outside_template:x9_y9" in snapshot.merge_notes
    outside = [
        item for item in snapshot.cell_evidence if not item.in_template
    ]
    assert len(outside) == 1
    assert outside[0].status == "OUTSIDE"
    assert outside[0].ix == 9 and outside[0].iy == 9


def test_capture_result_adapter_uses_run_provenance() -> None:
    result = SimpleNamespace(
        run_id=RUN_ID,
        timestamp_utc=TS,
        cells=(
            _record(
                0,
                0,
                final_status="KNOWN_CLEAR_AT_TESTED_QUERY",
                final_cause=None,
            ),
        ),
        runtime={"capture_region_m": list(TEMPLATE.coverage_bounds)},
    )

    snapshot = snapshot_from_capture_result(
        result, scene_id="scene-test", template=TEMPLATE
    )

    evidence = snapshot.evidence_for(0, 0)[0]
    assert evidence.observation_id == RUN_ID
    assert evidence.run_id == RUN_ID
    assert evidence.evidence_timestamp_utc == TS


def test_ego_exclusion_records_prior_status_and_cause() -> None:
    snapshot = _snapshot(
        [
            _record(
                2,
                1,
                final_status="KNOWN_OBSTACLE",
                final_cause="BODY_HEIGHT_RAY_HIT",
                query_ids=("obstacle-query",),
            )
        ]
    )

    ego_x, ego_y = TEMPLATE.center(2, 1)
    grid, excluded, evidence = exclude_ego_footprint_cells(
        snapshot.cells,
        snapshot.cell_evidence,
        ego_x=ego_x,
        ego_y=ego_y,
        ego_yaw_rad=0.0,
        footprint=FOOTPRINT,
        run_id=RUN_ID,
        timestamp_utc=TS,
        observation_id=RUN_ID,
    )

    assert excluded >= 1
    assert grid.status(2, 1) == STATUS_CLEAR
    records = [item for item in evidence if item.ix == 2 and item.iy == 1]
    assert len(records) == 2
    exclusion = records[-1]
    assert exclusion.status == STATUS_CLEAR
    assert exclusion.capture_status == "EGO_FOOTPRINT_EXCLUDED"
    assert exclusion.cause == "EGO_FOOTPRINT_EXCLUDED"
    assert exclusion.prior_status == STATUS_KNOWN
    assert exclusion.prior_cause == "BODY_HEIGHT_RAY_HIT"
    assert exclusion.source == "vln.carla.live_planning:ego_exclusion"
    assert records[0].cause == "BODY_HEIGHT_RAY_HIT"


def test_evidence_is_a_cell_evidence_instance() -> None:
    snapshot = _snapshot(
        [
            _record(
                0,
                2,
                final_status="KNOWN_CLEAR_AT_TESTED_QUERY",
                final_cause=None,
            )
        ]
    )
    assert all(isinstance(item, CellEvidence) for item in snapshot.cell_evidence)
    metadata = snapshot.to_metadata()
    assert metadata["cell_evidence_count"] == 1
    assert metadata["cell_cause_counts"] == {"None": 1}
    assert metadata["cell_evidence_conflict_count"] == 0


def test_evidence_for_outside_coordinates_is_empty() -> None:
    snapshot = _snapshot(
        [
            _record(
                0,
                0,
                final_status="KNOWN_CLEAR_AT_TESTED_QUERY",
                final_cause=None,
            )
        ]
    )
    assert snapshot.evidence_at(-5.0, -5.0) == ()
    assert snapshot.evidence_at(
        TEMPLATE.center(0, 0)[0], TEMPLATE.center(0, 0)[1]
    )[0].status == STATUS_CLEAR


def test_all_evidence_uses_planning_vocabulary() -> None:
    snapshot = _snapshot(
        [
            _record(
                0,
                0,
                final_status="KNOWN_CLEAR_AT_TESTED_QUERY",
                final_cause=None,
            ),
            _record(
                1,
                0,
                final_status="KNOWN_OBSTACLE",
                final_cause="BODY_HEIGHT_RAY_HIT",
            ),
            _record(
                2,
                0,
                final_status="UNKNOWN",
                final_cause="HORIZONTAL_EVIDENCE_UNKNOWN",
            ),
        ]
    )
    statuses = {item.status for item in snapshot.cell_evidence}
    assert statuses == {STATUS_CLEAR, STATUS_KNOWN, STATUS_UNKNOWN}
    with pytest.raises(ValueError):
        CellEvidence(
            ix=0,
            iy=0,
            status="MADE_UP",
            capture_status="UNKNOWN",
            cause=None,
            processed=True,
            in_template=True,
            run_id=RUN_ID,
            evidence_timestamp_utc=TS,
            observation_id=RUN_ID,
        )