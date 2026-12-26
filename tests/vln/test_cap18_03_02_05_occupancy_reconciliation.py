"""CAP-18.03-02-05: scene-semantic occupancy reconciliation tests.

Synthetic evidence only; no CARLA connection, no vehicle motion, no Kernel
session.  Each test maps to one required safety property from the task.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from vln.carla.north_w6_connector_search import CellGrid
from vln.carla.north_w6_corridor_geometry import CLASS_CLEAR_AT_TESTED_QUERY
from vln.carla.occupancy_geometry_reconciliation import (
    CONFLICT_FRAME_MISMATCH,
    CONFLICT_MULTI_OBJECT,
    CONFLICT_RAISED_FIXTURE,
    CONFLICT_SCENE_IDENTITY,
    CONFLICT_SEMANTIC_BODY,
    CONFLICT_SEMANTIC_PHYSICS,
    CONFLICT_STALE_GEOMETRY,
    DECISION_DOWNGRADED,
    DECISION_PRESERVED_BODY_HIT,
    DECISION_PRESERVED_BLOCKING,
    DECISION_PRESERVED_CONFLICT,
    DECISION_PRESERVED_INSUFFICIENT,
    DECISION_PRESERVED_NO_EVIDENCE,
    DECISION_PRESERVED_UNKNOWN,
    VERTICAL_PRECISION_M,
    BodyVerticalModel,
    reconcile_scene_occupancy,
)
from vln.carla.scene_adaptive_planning import (
    CELL_CLEAR,
    CELL_OCCUPIED,
    CELL_UNKNOWN,
    ObservationView,
    OccupancyEvidence,
)
from vln.carla.scene_geometry import (
    CLASS_COLUMN,
    CLASS_GROUND_SURFACE,
    CLASS_LOW_FIXTURE,
    CLASS_SURFACE_MARKING,
    CLASS_WALL,
)

BODY = BodyVerticalModel(ground_top_m=0.0, body_bottom_m=0.10, body_top_m=1.50)


class _Object:
    def __init__(
        self,
        object_id,
        *,
        z_span,
        x_span=(0.0, 0.10),
        y_span=(0.0, 0.10),
        geometry_class=CLASS_GROUND_SURFACE,
        blocks_vehicle_body=False,
        snapshot_id="snap",
    ):
        self.source_object_id = object_id
        self.name = object_id
        self.world_box = SimpleNamespace(
            x_span=tuple(x_span),
            y_span=tuple(y_span),
            z_span=tuple(z_span),
        )
        self.source_snapshot_id = snapshot_id
        self.level_classifications = (
            SimpleNamespace(
                level_id="L0",
                geometry_class=geometry_class,
                blocks_vehicle_body=blocks_vehicle_body,
            ),
        )

    def classification_for_level(self, level_id):
        return self.level_classifications[0] if level_id == "L0" else None


def _model(*objects, snapshot_id="snap"):
    return SimpleNamespace(
        snapshot_id=snapshot_id,
        dominant_level_id="L0",
        objects=tuple(objects),
    )


def _occupancy(
    *statuses,
    scene_id="scene",
    origin=(0.0, 0.0),
    step_m=0.4,
    nx=None,
    frame=10,
):
    statuses = tuple(statuses)
    nx = nx or len(statuses)
    return SimpleNamespace(
        scene_id=scene_id,
        origin_xy=tuple(origin),
        step_m=float(step_m),
        nx=int(nx),
        ny=int(len(statuses) // nx),
        statuses=statuses,
        frame_after=int(frame),
    )


def _record(
    *,
    ix=0,
    iy=0,
    vertical=CLASS_CLEAR_AT_TESTED_QUERY,
    body_object_ids=(),
    ground="GROUND_VALID",
    ground_z=0.0,
    cause=None,
    probes=None,
):
    return {
        "ix": ix,
        "iy": iy,
        "run_id": "run",
        "final_cause": cause,
        "vertical_query": {
            "status": vertical,
            "body_object_ids": list(body_object_ids),
        },
        "ground_query": {"status": ground, "ground_z_m": ground_z},
        "probe_hits_by_object": dict(probes or {}),
    }


def _report(occupancy, model, *records, **kwargs):
    return reconcile_scene_occupancy(
        occupancy,
        model,
        body=BODY,
        cell_evidence=records,
        expected_scene_id=kwargs.pop("expected_scene_id", "scene"),
        expected_frame=kwargs.pop("expected_frame", 10),
        **kwargs,
    )


# 1 ------------------------------------------------------------------------
def test_floor_surface_below_body_band_is_non_blocking():
    floor = _Object("floor", z_span=(-0.01, 0.0), geometry_class=CLASS_GROUND_SURFACE)
    report = _report(
        _occupancy(CELL_OCCUPIED),
        _model(floor),
        _record(probes={"floor": [0.0]}),
    )
    assert report.changed_cells
    assert report.corrected_statuses == (CELL_CLEAR,)
    assert report.audited_cells[0].decision == DECISION_DOWNGRADED


# 2 ------------------------------------------------------------------------
def test_flat_marking_with_reliable_nonblocking_evidence_is_downgraded():
    marking = _Object(
        "marking", z_span=(0.0, 0.0), geometry_class=CLASS_SURFACE_MARKING
    )
    report = _report(
        _occupancy(CELL_OCCUPIED),
        _model(marking),
        _record(probes={"marking": [0.0]}),
    )
    assert report.corrected_statuses == (CELL_CLEAR,)


# 3 ------------------------------------------------------------------------
def test_marking_with_unknown_collision_properties_is_preserved():
    marking = _Object(
        "marking", z_span=(0.0, 0.1055), geometry_class=CLASS_SURFACE_MARKING
    )
    report = _report(
        _occupancy(CELL_OCCUPIED),
        _model(marking),
        _record(),  # no probe, no body hit, vertical column measured clear
    )
    cell = report.audited_cells[0]
    assert report.corrected_statuses == (CELL_OCCUPIED,)
    assert cell.decision == DECISION_PRESERVED_BLOCKING
    assert CONFLICT_SEMANTIC_BODY in cell.conflicts


# 4 ------------------------------------------------------------------------
def test_bbox_overlap_within_precision_uses_physical_probe_top():
    marking = _Object(
        "marking", z_span=(0.0, 0.1005), geometry_class=CLASS_SURFACE_MARKING
    )
    report = _report(
        _occupancy(CELL_OCCUPIED),
        _model(marking),
        _record(probes={"marking": [0.098]}),
    )
    assert VERTICAL_PRECISION_M == pytest.approx(0.001)
    # The bbox overlaps the band by 0.5 mm; the measured physical surface is
    # 2 mm below it, outside the 1 mm precision band.
    assert report.corrected_statuses == (CELL_CLEAR,)
    contribution = report.audited_cells[0].contributions[0]
    assert contribution.physical_top_m == pytest.approx(0.098)


# 5 ------------------------------------------------------------------------
def test_real_wall_intersecting_body_band_stays_occupied():
    wall = _Object(
        "wall",
        z_span=(0.0, 2.0),
        geometry_class=CLASS_WALL,
        blocks_vehicle_body=True,
    )
    report = _report(
        _occupancy(CELL_OCCUPIED),
        _model(wall),
        _record(vertical="KNOWN_OBSTACLE", body_object_ids=("wall",), cause="BODY_HEIGHT_RAY_HIT"),
    )
    cell = report.audited_cells[0]
    assert report.corrected_statuses == (CELL_OCCUPIED,)
    assert cell.decision == DECISION_PRESERVED_BODY_HIT
    assert cell.contributions[0].non_blocking is False


# 6 ------------------------------------------------------------------------
def test_real_pillar_intersecting_body_band_stays_occupied():
    pillar = _Object(
        "pillar",
        z_span=(0.0, 1.2),
        geometry_class=CLASS_COLUMN,
        blocks_vehicle_body=True,
    )
    report = _report(
        _occupancy(CELL_OCCUPIED),
        _model(pillar),
        _record(vertical="KNOWN_OBSTACLE", body_object_ids=("pillar",)),
    )
    assert report.corrected_statuses == (CELL_OCCUPIED,)


# 7 ------------------------------------------------------------------------
def test_curb_below_and_above_clearance():
    below = _Object(
        "curb_low", z_span=(0.0, 0.08), geometry_class=CLASS_LOW_FIXTURE,
        blocks_vehicle_body=None,
    )
    above = _Object(
        "curb_high", z_span=(0.0, 0.12), geometry_class=CLASS_LOW_FIXTURE,
        blocks_vehicle_body=None,
    )
    low_report = _report(
        _occupancy(CELL_OCCUPIED), _model(below), _record(probes={"curb_low": [0.08]})
    )
    high_report = _report(
        _occupancy(CELL_OCCUPIED), _model(above), _record(probes={"curb_high": [0.12]})
    )
    assert low_report.corrected_statuses == (CELL_CLEAR,)
    assert high_report.corrected_statuses == (CELL_OCCUPIED,)
    assert CONFLICT_RAISED_FIXTURE in high_report.audited_cells[0].conflicts


# 8 ------------------------------------------------------------------------
def test_two_objects_one_nonblocking_one_blocking_keep_cell_occupied():
    marking = _Object("marking", z_span=(0.0, 0.0), geometry_class=CLASS_SURFACE_MARKING)
    wall = _Object(
        "wall", z_span=(0.0, 2.0), geometry_class=CLASS_WALL,
        blocks_vehicle_body=True,
    )
    report = _report(
        _occupancy(CELL_OCCUPIED),
        _model(marking, wall),
        _record(probes={"marking": [0.0]}),
    )
    cell = report.audited_cells[0]
    assert report.corrected_statuses == (CELL_OCCUPIED,)
    assert cell.decision == DECISION_PRESERVED_BLOCKING
    assert CONFLICT_MULTI_OBJECT in cell.conflicts
    assert {item.object_id for item in cell.contributions} == {"marking", "wall"}


# 9 ------------------------------------------------------------------------
def test_wall_partially_overlapping_marking_keeps_cell_occupied():
    marking = _Object(
        "marking", z_span=(0.0, 0.0), x_span=(-0.1, 0.1),
        geometry_class=CLASS_SURFACE_MARKING,
    )
    wall = _Object(
        "wall", z_span=(0.0, 2.0), x_span=(0.05, 0.30), y_span=(0.05, 0.30),
        geometry_class=CLASS_WALL, blocks_vehicle_body=True,
    )
    report = _report(
        _occupancy(CELL_OCCUPIED),
        _model(marking, wall),
        _record(probes={"marking": [0.0]}),
    )
    assert report.corrected_statuses == (CELL_OCCUPIED,)
    assert len(report.audited_cells[0].contributions) == 2


# 10 -----------------------------------------------------------------------
def test_world_coordinate_cell_association():
    occupancy = _occupancy(
        CELL_OCCUPIED, CELL_OCCUPIED, origin=(10.0, 20.0), step_m=0.4, nx=2
    )
    marking = _Object(
        "marking", z_span=(0.0, 0.0), x_span=(10.1, 10.15), y_span=(20.1, 20.15),
        geometry_class=CLASS_SURFACE_MARKING,
    )
    report = _report(
        occupancy,
        _model(marking),
        _record(ix=0, iy=0, probes={"marking": [0.0]}),
        _record(ix=1, iy=0),
    )
    cells = {cell.cell_id: cell for cell in report.audited_cells}
    assert {item.object_id for item in cells["x0_y0"].contributions} == {"marking"}
    assert cells["x1_y0"].contributions == ()
    assert cells["x1_y0"].decision == DECISION_PRESERVED_INSUFFICIENT


# 11 -----------------------------------------------------------------------
def test_ground_relative_band_never_drops_below_configured_plane():
    marking = _Object("marking", z_span=(0.0, 0.14), geometry_class=CLASS_SURFACE_MARKING)
    report = _report(
        _occupancy(CELL_OCCUPIED),
        _model(marking),
        _record(ground_z=0.05, probes={"marking": [0.14]}),
    )
    contribution = report.audited_cells[0].contributions[0]
    assert contribution.body_lower_m == pytest.approx(0.15)
    assert contribution.top_minus_body_lower_m == pytest.approx(-0.01)
    assert report.corrected_statuses == (CELL_CLEAR,)


# 12 -----------------------------------------------------------------------
def test_deterministic_output():
    marking = _Object("marking", z_span=(0.0, 0.0), geometry_class=CLASS_SURFACE_MARKING)
    first = _report(
        _occupancy(CELL_OCCUPIED), _model(marking), _record(probes={"marking": [0.0]})
    )
    second = _report(
        _occupancy(CELL_OCCUPIED), _model(marking), _record(probes={"marking": [0.0]})
    )
    assert first.to_metadata(include_audited=True) == second.to_metadata(
        include_audited=True
    )
    assert first.status_digest_after == second.status_digest_after


# 13 -----------------------------------------------------------------------
def test_unknown_is_never_cleared():
    marking = _Object("marking", z_span=(0.0, 0.0), geometry_class=CLASS_SURFACE_MARKING)
    report = _report(
        _occupancy(CELL_UNKNOWN),
        _model(marking),
        _record(probes={"marking": [0.0]}),
    )
    assert report.corrected_statuses == (CELL_UNKNOWN,)
    assert report.audited_cells[0].decision == DECISION_PRESERVED_UNKNOWN
    assert report.changed_cells == ()


# 14 -----------------------------------------------------------------------
def test_outside_coverage_is_preserved_and_never_iterated():
    view = ObservationView(
        observation_id="view",
        source="synthetic",
        timestamp_utc="2026-12-08T00:00:00+00:00",
        coverage_bounds_m=(0.0, 0.4, 0.0, 0.4),
        cell_count=1,
    )
    occupancy = OccupancyEvidence.from_cell_grid(
        CellGrid(
            origin_x=0.0,
            origin_y=0.0,
            step_m=0.4,
            nx=1,
            ny=1,
            statuses=(CELL_OCCUPIED,),
        ),
        scene_id="scene",
        captured_at_utc="2026-12-08T00:00:00+00:00",
        source_run_id="run",
        frame_before=10,
        frame_after=10,
        source="synthetic",
        views=(view,),
    )
    assert occupancy.status_at(10.0, 10.0) == "OUTSIDE_COVERAGE"
    report = reconcile_scene_occupancy(
        occupancy,
        _model(),
        body=BODY,
        cell_evidence=(_record(),),
        expected_scene_id="scene",
        expected_frame=10,
    )
    assert occupancy.status_at(10.0, 10.0) == "OUTSIDE_COVERAGE"
    assert report.corrected_statuses == (CELL_OCCUPIED,)
    assert {cell.cell_id for cell in report.audited_cells} == {"x0_y0"}


# 15 -----------------------------------------------------------------------
def test_stale_geometry_identity_preserves_cell():
    marking = _Object(
        "marking", z_span=(0.0, 0.0), geometry_class=CLASS_SURFACE_MARKING,
        snapshot_id="stale-snapshot",
    )
    report = _report(
        _occupancy(CELL_OCCUPIED),
        _model(marking, snapshot_id="snap"),
        _record(probes={"marking": [0.0]}),
    )
    cell = report.audited_cells[0]
    assert report.corrected_statuses == (CELL_OCCUPIED,)
    assert CONFLICT_STALE_GEOMETRY in cell.conflicts
    assert CONFLICT_STALE_GEOMETRY in report.conflicts


# 16 -----------------------------------------------------------------------
def test_scene_identity_and_frame_mismatch_preserve_everything():
    marking = _Object("marking", z_span=(0.0, 0.0), geometry_class=CLASS_SURFACE_MARKING)
    wrong_scene = _report(
        _occupancy(CELL_OCCUPIED),
        _model(marking),
        _record(probes={"marking": [0.0]}),
        expected_scene_id="other-scene",
    )
    wrong_frame = _report(
        _occupancy(CELL_OCCUPIED),
        _model(marking),
        _record(probes={"marking": [0.0]}),
        expected_frame=11,
    )
    assert wrong_scene.corrected_statuses == (CELL_OCCUPIED,)
    assert wrong_scene.audited_cells[0].decision == DECISION_PRESERVED_CONFLICT
    assert CONFLICT_SCENE_IDENTITY in wrong_scene.conflicts
    assert wrong_frame.corrected_statuses == (CELL_OCCUPIED,)
    assert CONFLICT_FRAME_MISMATCH in wrong_frame.conflicts


# --------------------------------------------------------------------------
def test_stale_evidence_frame_cannot_downgrade_a_cell():
    marking = _Object("marking", z_span=(0.0, 0.0), geometry_class=CLASS_SURFACE_MARKING)
    report = reconcile_scene_occupancy(
        _occupancy(CELL_OCCUPIED),
        _model(marking),
        body=BODY,
        cell_evidence=(_record(probes={"marking": [0.0]}),),
        expected_scene_id="scene",
        expected_frame=10,
        evidence_frame=11,
    )
    assert report.corrected_statuses == (CELL_OCCUPIED,)
    assert "STALE_CELL_EVIDENCE_FRAME" in report.conflicts
    assert report.audited_cells[0].decision == DECISION_PRESERVED_INSUFFICIENT


def test_semantic_label_alone_never_clears_a_cell():
    marking = _Object(
        "marking", z_span=(0.0, 0.1055), geometry_class=CLASS_SURFACE_MARKING
    )
    # No per-cell evidence at all: the semantic label must not be enough.
    report = reconcile_scene_occupancy(
        _occupancy(CELL_OCCUPIED),
        _model(marking),
        body=BODY,
        expected_scene_id="scene",
        expected_frame=10,
    )
    assert report.corrected_statuses == (CELL_OCCUPIED,)
    assert report.audited_cells[0].decision == DECISION_PRESERVED_NO_EVIDENCE


def test_missing_independent_clear_measurement_preserves_cell():
    marking = _Object("marking", z_span=(0.0, 0.0), geometry_class=CLASS_SURFACE_MARKING)
    report = _report(
        _occupancy(CELL_OCCUPIED),
        _model(marking),
        _record(vertical="UNKNOWN", probes={"marking": [0.0]}),
    )
    assert report.corrected_statuses == (CELL_OCCUPIED,)
    assert report.audited_cells[0].decision == DECISION_PRESERVED_INSUFFICIENT


def test_invalid_ground_measurement_preserves_cell():
    marking = _Object("marking", z_span=(0.0, 0.0), geometry_class=CLASS_SURFACE_MARKING)
    report = _report(
        _occupancy(CELL_OCCUPIED),
        _model(marking),
        _record(ground="GROUND_MISS", probes={"marking": [0.0]}),
    )
    assert report.corrected_statuses == (CELL_OCCUPIED,)


def test_semantic_blocking_label_below_band_is_not_cleared():
    marking = _Object(
        "marking", z_span=(0.0, 0.0), geometry_class=CLASS_SURFACE_MARKING,
        blocks_vehicle_body=True,
    )
    report = _report(
        _occupancy(CELL_OCCUPIED),
        _model(marking),
        _record(probes={"marking": [0.0]}),
    )
    assert report.corrected_statuses == (CELL_OCCUPIED,)
    assert CONFLICT_SEMANTIC_PHYSICS in report.audited_cells[0].conflicts


def test_real_cap18030205_anomaly_is_preserved():
    """The actual x=-13.13 fixture numbers from the real capture."""

    fixture = _Object(
        "8507081312699341940",
        z_span=(5.8, 5.905481),
        x_span=(-13.23781, -13.02219),
        y_span=(-21.883588, -20.075675),
        geometry_class=CLASS_LOW_FIXTURE,
        blocks_vehicle_body=None,
    )
    occupancy = _occupancy(CELL_OCCUPIED, origin=(-13.270099, -21.9), step_m=0.4)
    report = reconcile_scene_occupancy(
        occupancy,
        _model(fixture),
        body=BodyVerticalModel(
            ground_top_m=5.82, body_bottom_m=5.90, body_top_m=7.40
        ),
        cell_evidence=(
            _record(
                ground_z=5.80125,
                vertical="KNOWN_OBSTACLE",
                body_object_ids=("8507081312699341940",),
                probes={"8507081312699341940": [5.905481]},
            ),
        ),
        expected_scene_id="scene",
        expected_frame=10,
    )
    cell = report.audited_cells[0]
    contribution = cell.contributions[0]
    assert report.corrected_statuses == (CELL_OCCUPIED,)
    assert contribution.body_lower_m == pytest.approx(5.90)
    assert contribution.top_minus_body_lower_m == pytest.approx(0.005481)
    assert CONFLICT_RAISED_FIXTURE in cell.conflicts
    assert cell.decision == DECISION_PRESERVED_BODY_HIT