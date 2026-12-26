"""CAP-13-02-03-03-02-01: live runtime observation checkpoint integration.

Covers the target-region capture plan (production capture engine with a mock
read-only CARLA world), the four planning decisions, sticky duplicate
conflicts and the runner's real checkpoint call site. No CARLA process, model
or vehicle motion is involved.
"""

from __future__ import annotations

import math
import types
from pathlib import Path

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.runtime_occupancy import (
    ObservationView,
    snapshot_from_capture_cells,
    snapshot_from_cell_grid,
)
from vln.carla.target_region_capture import (
    build_target_region_spec,
    capture_target_region,
    target_region_plan,
)
from vln.skills.builtin import build_default_registry
from vln.skills.composer import ParkingTaskSpec
from vln.skills.live_observation import (
    DECISION_CONTINUE,
    DECISION_REOBSERVE,
    DECISION_REPLAN,
    DECISION_SAFE_STOP,
    decide_runtime_observation,
    run_runtime_observation_checkpoint,
)
from vln.skills.production_stages import MeasuredTargetEvidence, RuntimeObservationEvidence
from vln.skills.scene_pipeline import (
    SceneEvidence,
    derive_scene_target_bundle,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.scene_target_geometry import (
    SLOT_OCCUPANCY_CLEAR,
    SceneBoundary,
    SceneWheelStop,
)
from vln.carla.target_entry_geometry import BOUNDARY_PAINTED

REPO_ROOT = Path(__file__).resolve().parents[2]
RUNNER = REPO_ROOT / "scripts/cap130102_graph_parking.py"

_ORIGIN = (-20.0, -24.0)
_STEP = 0.2
_NX = 160
_NY = 161
_TASK = ParkingTaskSpec(
    task_id="cap13-02-03-03-02-01",
    target_id="bay03",
    slot_node_id="park_slot",
)


# ----------------------------------------------------------------------
# Mock CARLA world for the production read-only capture engine
# ----------------------------------------------------------------------


class _Vec:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)


class _Rotation:
    pitch = 0.0
    yaw = 0.0
    roll = 0.0


class _Box:
    def __init__(self, x, y, z, hx, hy, hz):
        self.location = _Vec(x, y, z)
        self.extent = _Vec(hx, hy, hz)
        self.rotation = _Rotation()


class _Transform:
    def __init__(self, x, y, z):
        self.location = _Vec(x, y, z)
        self.rotation = _Rotation()


class _EnvObject:
    def __init__(self, object_id, name, box):
        self.id = object_id
        self.name = name
        self.type = "STATIC"
        self.bounding_box = box
        self.transform = _Transform(box.location.x, box.location.y, box.location.z)


class _Hit:
    def __init__(self, location):
        self.location = location
        self.label = 0


class _CarlaModule:
    class CityObjectLabel:
        Any = 0

    Location = staticmethod(lambda x=0.0, y=0.0, z=0.0: _Vec(x, y, z))


class _MockWorld:
    def __init__(self, objects):
        self._objects = tuple(objects)

    def get_environment_objects(self, label):
        return self._objects

    def get_actors(self):
        return ()

    def cast_ray(self, origin, endpoint):
        distance = math.dist(
            (origin.x, origin.y, origin.z), (endpoint.x, endpoint.y, endpoint.z)
        )
        count = max(1, int(math.ceil(distance / 0.01)))
        hits = []
        for index in range(count + 1):
            t = index / count
            x = origin.x + (endpoint.x - origin.x) * t
            y = origin.y + (endpoint.y - origin.y) * t
            z = origin.z + (endpoint.z - origin.z) * t
            for item in self._objects:
                box = item.bounding_box
                if (
                    abs(x - box.location.x) <= box.extent.x + 1e-9
                    and abs(y - box.location.y) <= box.extent.y + 1e-9
                    and abs(z - box.location.z) <= box.extent.z + 1e-9
                ):
                    hits.append(_Hit(_Vec(x, y, z)))
                    break
        return hits


def _spec(ground_z=10.0, body_top=11.6, polygon=None):
    return build_target_region_spec(
        polygon
        or ((-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)),
        scene_id="runtime-target",
        ground_top_m=ground_z,
        body_bottom_m=ground_z,
        body_top_m=body_top,
        footprint=Footprint(half_length=2.503, half_width=0.94, front_margin=0.3),
        margin_m=0.5,
        resolution_m=0.2,
        sample_step_m=0.2,
    )


def _world(ground_z=10.0):
    floor = _EnvObject(
        "floor",
        "floor",
        _Box(0.0, 0.0, ground_z - 0.0055, 30.0, 30.0, 0.0055),
    )
    obstacle = _EnvObject(
        "obstacle",
        "obstacle",
        _Box(0.5, 0.5, ground_z + 0.6, 0.2, 0.2, 0.6),
    )
    return _MockWorld((floor, obstacle))


def test_target_region_plan_covers_the_current_target():
    spec = _spec()
    plan = target_region_plan(spec)
    template = spec.grid_template()
    assert plan.manifest["kind"] == "runtime_target_region"
    assert len(plan.cells) == template.nx * template.ny
    assert all(cell.role == "RUNTIME_TARGET_REGION" for cell in plan.cells)
    assert plan.capture_bounds_m() == pytest.approx((-1.6, 1.6, -1.6, 1.6))
    assert plan.footprint.half_length == 2.503
    # Nothing is defaulted from the C01/north-strip plan.
    assert plan.manifest_path.name != "required_region_capture_manifest.json"
    assert plan.vertical_origin_z_m == body_top_probe(spec)


def body_top_probe(spec):
    return spec.body_top_m + 2.30


def test_capture_target_region_runs_the_production_capture_engine():
    spec = _spec()
    result = capture_target_region(
        spec,
        _world(),
        _CarlaModule,
        run_id="runtime-capture-1",
        timestamp_utc="2026-11-18T13:00:00+00:00",
        max_cells=400,
    )
    assert result.run_id == "runtime-capture-1"
    assert result.cells
    statuses = {cell["final_status"] for cell in result.cells}
    assert "KNOWN_OBSTACLE" in statuses
    assert "KNOWN_CLEAR_AT_TESTED_QUERY" in statuses
    template = spec.grid_template()
    snapshot = snapshot_from_capture_cells(
        result.cells,
        scene_id=spec.scene_id,
        template=template,
        view=ObservationView(
            observation_id=result.run_id,
            source="vln.carla.north_w6_required_region_capture",
            timestamp_utc=result.timestamp_utc,
            coverage_bounds_m=spec.bounds_m(),
            cell_count=len(result.cells),
        ),
        source_run_id=result.run_id,
        captured_at_utc=result.timestamp_utc,
    )
    counts = snapshot.counts()
    assert counts[STATUS_KNOWN] > 0
    assert counts[STATUS_CLEAR] > 0


def test_duplicate_conflicts_are_sticky():
    template = CellGrid(
        origin_x=0.0,
        origin_y=0.0,
        step_m=0.2,
        nx=4,
        ny=2,
        statuses=(STATUS_UNKNOWN,) * 8,
    )
    records = [
        {"ix": 1, "iy": 1, "final_status": "KNOWN_CLEAR_AT_TESTED_QUERY", "processed": True},
        {"ix": 1, "iy": 1, "final_status": "KNOWN_OBSTACLE", "processed": True},
        # A later duplicate that repeats the first value must NOT clear it.
        {"ix": 1, "iy": 1, "final_status": "KNOWN_CLEAR_AT_TESTED_QUERY", "processed": True},
    ]
    snapshot = snapshot_from_capture_cells(
        records,
        scene_id="sticky",
        template=template,
        view=ObservationView(
            observation_id="sticky-1",
            source="test",
            timestamp_utc="2026-11-18T13:10:00+00:00",
            coverage_bounds_m=(0.0, 0.6, 0.0, 0.2),
            cell_count=len(records),
        ),
        source_run_id="sticky-run",
        captured_at_utc="2026-11-18T13:10:00+00:00",
    )
    assert snapshot.cells.status(1, 1) == STATUS_UNKNOWN
    assert any(
        "conflicting_duplicate:x1_y1" in note for note in snapshot.merge_notes
    )


# ----------------------------------------------------------------------
# Four decisions
# ----------------------------------------------------------------------


def _grid(*, known=(), unknown=()):
    statuses = [STATUS_CLEAR] * (_NX * _NY)
    for ix, iy in known:
        statuses[iy * _NX + ix] = STATUS_KNOWN
    for ix, iy in unknown:
        statuses[iy * _NX + ix] = STATUS_UNKNOWN
    return CellGrid(
        origin_x=_ORIGIN[0],
        origin_y=_ORIGIN[1],
        step_m=_STEP,
        nx=_NX,
        ny=_NY,
        statuses=tuple(statuses),
    )


def _cell(x, y):
    return (
        int(round((x - _ORIGIN[0]) / _STEP)),
        int(round((y - _ORIGIN[1]) / _STEP)),
    )


def _band(x0, x1, y0, y1):
    return [
        _cell(x0 + i * _STEP, y0 + j * _STEP)
        for i in range(int(round((x1 - x0) / _STEP)) + 1)
        for j in range(int(round((y1 - y0) / _STEP)) + 1)
    ]


def _view():
    return ObservationView(
        observation_id="runtime-obs-1",
        source="vln.carla.north_w6_required_region_capture",
        timestamp_utc="2026-11-18T13:20:00+00:00",
        coverage_bounds_m=(-20.0, 12.0, -24.0, 8.2),
        cell_count=_NX * _NY,
    )


def _baseline_bundle():
    return derive_scene_target_bundle(
        "live-scene",
        MeasuredTargetEvidence(
            target=bay03_alignment_target(task_id="live"),
            obstacle_count=0,
            occupancy_grid_available=False,
        ),
        target_identity_verified=True,
    )


def _runtime_bundle(*, known=(), unknown=(), bound_bay="bay03", bound_slot="park_slot"):
    snapshot = snapshot_from_cell_grid(
        _grid(known=known, unknown=unknown),
        scene_id="live-scene",
        view=_view(),
        source_run_id="runtime-obs-run",
        captured_at_utc="2026-11-18T13:20:00+00:00",
    )
    evidence = RuntimeObservationEvidence(
        base=MeasuredTargetEvidence(
            target=bay03_alignment_target(task_id="live"),
            obstacle_count=0,
            occupancy_grid_available=True,
        ),
        snapshot=snapshot,
        bound_bay_id=bound_bay,
        bound_slot_node_id=bound_slot,
    )
    return derive_scene_target_bundle(
        "live-scene", evidence, target_identity_verified=True
    )


_TARGET_CELLS = _band(-11.0, -8.0, -21.5, -20.5)


def test_decision_continue_when_scene_is_unchanged():
    # The baseline must be a real runtime observation: a cell-by-cell change
    # check needs two measured grids with the same geometry.
    baseline = _runtime_bundle()
    runtime = _runtime_bundle()
    decision = decide_runtime_observation(baseline=baseline, runtime=runtime)
    assert decision.action == DECISION_CONTINUE
    assert runtime.slot is not None
    assert runtime.slot.occupancy_status == SLOT_OCCUPANCY_CLEAR
    assert decision.observation["region_delta"]["newly_occupied"] == 0


def test_decision_reobserve_on_unknown_target():
    decision = decide_runtime_observation(
        baseline=_baseline_bundle(),
        runtime=_runtime_bundle(unknown=_TARGET_CELLS),
    )
    assert decision.action == DECISION_REOBSERVE
    assert any("unknown" in reason for reason in decision.reasons)


def test_decision_replan_when_target_is_occupied():
    decision = decide_runtime_observation(
        baseline=_baseline_bundle(),
        runtime=_runtime_bundle(known=_TARGET_CELLS),
    )
    assert decision.action == DECISION_REPLAN
    assert "target_slot_occupied" in decision.reasons


def test_decision_safe_stop_on_identity_conflict_and_capture_failure():
    conflict = decide_runtime_observation(
        baseline=_baseline_bundle(),
        runtime=_runtime_bundle(bound_bay="bay11", bound_slot="bay11_slot"),
    )
    assert conflict.action == DECISION_SAFE_STOP
    assert any("conflict" in reason for reason in conflict.reasons)

    failed = decide_runtime_observation(
        baseline=_baseline_bundle(),
        runtime=_runtime_bundle(),
        capture_error="RuntimeError: synthetic ray failure",
    )
    assert failed.action == DECISION_SAFE_STOP
    assert any("capture_failed" in reason for reason in failed.reasons)


def test_checkpoint_records_provenance_and_replanned_graph():
    baseline = _runtime_bundle()
    runtime = _runtime_bundle()
    checkpoint = run_runtime_observation_checkpoint(
        scene_id="live-scene",
        evidence=RuntimeObservationEvidence(
            base=MeasuredTargetEvidence(
                target=bay03_alignment_target(task_id="live"),
                obstacle_count=0,
                occupancy_grid_available=True,
            ),
            snapshot=runtime.inventory.inputs
            if runtime.inventory.inputs is not None
            else snapshot_from_cell_grid(
                _grid(),
                scene_id="live-scene",
                view=_view(),
                source_run_id="runtime-obs-run",
                captured_at_utc="2026-11-18T13:20:00+00:00",
            ),
            bound_bay_id="bay03",
            bound_slot_node_id="park_slot",
        ),
        baseline_bundle=baseline,
        registry=build_default_registry(),
        task=_TASK,
        baseline_graph_fingerprint="baseline-fp",
        captured_at_utc="2026-11-18T13:20:00+00:00",
    )
    metadata = checkpoint.to_metadata()
    assert metadata["decision"]["action"] == DECISION_CONTINUE
    assert metadata["baseline_graph_fingerprint"] == "baseline-fp"
    assert metadata["replanned_graph_fingerprint"]
    assert metadata["runtime_observation"]["source_run_id"] == "runtime-obs-run"
    assert metadata["runtime_observation"]["views"][0]["timestamp_utc"] == (
        "2026-11-18T13:20:00+00:00"
    )
    assert metadata["runtime_facts"]["slot"]["occupancy"] == "CLEAR"


def test_runner_wires_the_live_checkpoint():
    text = RUNNER.read_text(encoding="utf-8")
    assert "--runtime-observation" in text
    assert "_runtime_observation_record(" in text
    assert 'checkpoint_id="after_binding"' in text
    assert 'role="baseline"' in text
    assert 'checkpoint_id="after_approach"' in text
    assert 'role="decision"' in text
    assert "capture_target_region(" in text
    assert "run_runtime_observation_checkpoint(" in text
    assert "RuntimeObservationEvidence(" in text
    assert "snapshot_from_capture_result(" in text
    assert "runtime_observation_baseline.json" in text
    assert "runtime_observation_after_approach.json" in text
