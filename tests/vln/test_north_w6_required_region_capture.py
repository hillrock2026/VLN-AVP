"""Offline tests for C02 required-region geometry capture.

No test connects to CARLA. A small mock world implements only the read-only
APIs used by the capture path.
"""

from __future__ import annotations

import copy
import json
import math
import subprocess
import sys
from pathlib import Path

import pytest

from vln.carla.north_corridor_inventory import (
    ATTRIBUTION_NONE,
    ATTRIBUTION_UNIQUE,
    RayHit,
    RayQuery,
    Vec3,
)
from vln.carla.north_w6_corridor_geometry import ObstacleBox
from vln.carla.north_w6_required_region import (
    EvidenceFormatError,
    EvidenceHashMismatch,
)
from vln.carla.north_w6_required_region_capture import (
    CLASS_CLEAR_AT_TESTED_QUERY,
    CLASS_KNOWN_OBSTACLE,
    CLASS_UNKNOWN,
    GROUND_INVALID,
    GROUND_VALID,
    HORIZONTAL_NOT_REQUIRED,
    CaptureCell,
    CapturePlan,
    build_query_plan,
    capture_required_region,
    classify_ground_query,
    classify_horizontal_query,
    combine_cell_status,
    load_capture_plan,
    summarize_capture,
    validate_capture_payloads,
    verify_manifest_input_evidence,
)
from vln.carla.parking_geometry import Footprint


class FakeVector:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)


class FakeRotation:
    def __init__(self, pitch=0.0, yaw=0.0, roll=0.0):
        self.pitch = pitch
        self.yaw = yaw
        self.roll = roll


class FakeBox:
    def __init__(self, x, y, z, hx, hy, hz):
        self.location = FakeVector(x, y, z)
        self.extent = FakeVector(hx, hy, hz)
        self.rotation = FakeRotation()


class FakeTransform:
    def __init__(self, x, y, z):
        self.location = FakeVector(x, y, z)
        self.rotation = FakeRotation()


class FakeEnvironmentObject:
    def __init__(self, object_id, name, box):
        self.id = object_id
        self.name = name
        self.type = "STATIC"
        self.bounding_box = box
        self.transform = FakeTransform(box.location.x, box.location.y, box.location.z)


class FakeActor:
    def __init__(self, actor_id, x, y, hx=0.2, hy=0.2, hz=1.0):
        self.id = actor_id
        self.type_id = "vehicle.test"
        self.bounding_box = FakeBox(0.0, 0.0, 0.5 * hz, hx, hy, hz)
        self._transform = FakeTransform(x, y, 5.8)
        self.is_alive = True

    def get_transform(self):
        return self._transform

    def get_physics_control(self):
        return object()


class FakeHit:
    def __init__(self, location, label=0):
        self.location = location
        self.label = label


class FakeCarlaModule:
    class CityObjectLabel:
        Any = 0

    @staticmethod
    def Location(x=0.0, y=0.0, z=0.0):
        return FakeVector(x, y, z)


def _point_inside_box(point, box):
    return (
        abs(point[0] - box.location.x) <= box.extent.x + 1e-9
        and abs(point[1] - box.location.y) <= box.extent.y + 1e-9
        and abs(point[2] - box.location.z) <= box.extent.z + 1e-9
    )


def _sample_segment(origin, endpoint, step=0.01):
    distance = math.dist(
        (origin.x, origin.y, origin.z), (endpoint.x, endpoint.y, endpoint.z)
    )
    count = max(1, int(math.ceil(distance / step)))
    for index in range(count + 1):
        t = index / count
        yield (
            origin.x + (endpoint.x - origin.x) * t,
            origin.y + (endpoint.y - origin.y) * t,
            origin.z + (endpoint.z - origin.z) * t,
        )


class FakeWorld:
    """Only the read-only calls used by the capture module."""

    def __init__(
        self,
        *,
        objects=(),
        actors=(),
        phantom_hits=(),
        raise_vertical_cells=(),
        ground_miss_cells=(),
        ground_z_sequences=None,
    ):
        self._objects = tuple(objects)
        self._actors = tuple(actors)
        self._phantom_hits = tuple(phantom_hits)
        self._raise_vertical = set(raise_vertical_cells)
        self._ground_miss = set(ground_miss_cells)
        self._ground_z_sequences = {
            key: list(values) for key, values in (ground_z_sequences or {}).items()
        }
        self._ground_counts = {}

    def get_environment_objects(self, label):
        return self._objects

    def get_actors(self):
        return self._actors

    def _ground_key(self, origin):
        return (round(origin.x, 3), round(origin.y, 3))

    def cast_ray(self, origin, endpoint):
        key = self._ground_key(origin)
        is_vertical = abs(origin.x - endpoint.x) < 1e-9 and abs(
            origin.y - endpoint.y
        ) < 1e-9
        is_ground = (
            is_vertical
            and abs(origin.z - 6.90) < 1e-6
            and abs(endpoint.z - 5.50) < 1e-6
        )
        if (
            is_vertical
            and abs(origin.z - 9.62) < 1e-6
            and key in self._raise_vertical
        ):
            raise RuntimeError("synthetic cast_ray failure")
        if is_ground and key in self._ground_miss:
            return []
        if is_ground and key in self._ground_z_sequences:
            values = self._ground_z_sequences[key]
            index = self._ground_counts.get(key, 0)
            self._ground_counts[key] = index + 1
            z = values[min(index, len(values) - 1)]
            return [FakeHit(FakeVector(origin.x, origin.y, z))]
        boxes = []
        for item in self._objects:
            boxes.append(item.bounding_box)
        for x, y, z in self._phantom_hits:
            if abs(origin.x - x) < 1e-9 and abs(origin.y - y) < 1e-9:
                boxes.append(FakeBox(x, y, z, 0.001, 0.001, 0.001))
        for x, y, z in _sample_segment(origin, endpoint):
            for box in boxes:
                if _point_inside_box((x, y, z), box):
                    return [FakeHit(FakeVector(x, y, z))]
        return []


def _plan(cells, *, duplicate_obstacles=()):
    return CapturePlan(
        manifest_path=__import__("pathlib").Path("synthetic_manifest.json"),
        manifest={},
        manifest_sha256="0" * 64,
        geometry_digest="0" * 64,
        cells=tuple(cells),
        clear_halo_cells=(),
        grid_origin_m=(0.0, 0.0),
        resolution_m=0.2,
        footprint=Footprint(half_length=2.503, half_width=0.94),
        sample_step_m=0.1,
        ground_top_m=5.801,
        body_bottom_m=5.778508,
        body_top_m=7.318822,
        effective_body_lower_m=5.806,
        vertical_origin_z_m=9.62,
        vertical_endpoint_z_m=5.30,
        horizontal_heights_m=(5.82, 6.10, 6.55, 7.00),
        obstacle_boxes=tuple(duplicate_obstacles),
        source_paths={},
        source_hashes={},
        manifest_input_hashes={},
    )


def _cell(ix, iy, role="MISSING"):
    return CaptureCell(
        ix=ix,
        iy=iy,
        x=0.2 * ix,
        y=0.2 * iy,
        role=role,
        status_before="UNKNOWN_OUTSIDE_MEASURED_GRID",
        candidate_ids=("candidate",),
    )


def _base_world(**kwargs):
    floor = FakeEnvironmentObject(
        "floor", "floor", FakeBox(0.0, 0.0, 5.7955, 60.0, 10.0, 0.0055)
    )
    obstacle = FakeEnvironmentObject(
        "obstacle", "obstacle", FakeBox(2.0, 0.0, 6.4, 0.25, 0.25, 0.6)
    )
    actor = FakeActor(99, 8.0, 0.0)
    return FakeWorld(
        objects=(floor, obstacle),
        actors=(actor,),
        phantom_hits=((6.0, 0.0, 6.5),),
        raise_vertical_cells=((4.0, 0.0),),
        ground_miss_cells=((10.0, 0.0),),
        **kwargs,
    )


def _capture(cells, world=None, **kwargs):
    plan = _plan(cells)
    world = world or _base_world()
    return plan, capture_required_region(
        plan,
        world,
        FakeCarlaModule,
        run_id="test_run",
        timestamp_utc="2026-11-15T00:00:00+00:00",
        **kwargs,
    )


def _find(cell_evidence, ix, iy):
    for record in cell_evidence:
        if record["ix"] == ix and record["iy"] == iy:
            return record
    raise AssertionError(f"cell ({ix}, {iy}) missing")


def _query(
    *,
    query_id="q",
    purpose="test",
    origin=(0.0, 0.0, 6.5),
    endpoint=(1.0, 0.0, 6.5),
    hits=(),
    error=None,
    z_m=6.5,
):
    return RayQuery(
        query_id=query_id,
        purpose=purpose,
        api="test",
        timestamp_utc="2026-11-15T00:00:00+00:00",
        origin=Vec3(*origin),
        endpoint=Vec3(*endpoint),
        z_m=z_m,
        floor_z_m=5.801,
        hits=tuple(hits),
        error=error,
    )


def _hit(x, y, z, ids=("obstacle",), attribution=ATTRIBUTION_UNIQUE, at_origin=False):
    return RayHit(
        location=Vec3(x, y, z),
        label=0,
        label_repr="0",
        distance_m=0.0,
        at_query_origin=at_origin,
        candidate_object_ids=tuple(ids),
        attribution=attribution,
    )


# --- classification helpers -------------------------------------------------


def test_ground_probe_validity_requires_attributed_hit_in_band():
    valid = classify_ground_query(
        _query(
            origin=(0.0, 0.0, 6.9),
            endpoint=(0.0, 0.0, 5.5),
            hits=(_hit(0.0, 0.0, 5.801, ids=("floor",)),),
            z_m=6.9,
        ),
        expected_ground_z_m=5.801,
    )
    assert valid.status == GROUND_VALID
    assert valid.ground_z_m == pytest.approx(5.801)

    miss = classify_ground_query(
        _query(
            origin=(0.0, 0.0, 6.9),
            endpoint=(0.0, 0.0, 5.5),
            hits=(),
            z_m=6.9,
        ),
        expected_ground_z_m=5.801,
    )
    assert miss.status == GROUND_INVALID
    assert miss.cause == "GROUND_MISS"

    unattributed = classify_ground_query(
        _query(
            origin=(0.0, 0.0, 6.9),
            endpoint=(0.0, 0.0, 5.5),
            hits=(
                _hit(
                    0.0,
                    0.0,
                    5.801,
                    ids=(),
                    attribution=ATTRIBUTION_NONE,
                ),
            ),
            z_m=6.9,
        ),
        expected_ground_z_m=5.801,
    )
    assert unattributed.status == GROUND_INVALID
    assert unattributed.cause == "UNATTRIBUTED_GROUND_HIT"


def test_horizontal_probe_attribution_and_miss_rules():
    class Solid:
        is_solid = True

    objects = {"obstacle": Solid()}
    hit = classify_horizontal_query(
        _query(hits=(_hit(0.5, 0.0, 6.5),)),
        z_m=6.5,
        body_lower_m=5.806,
        body_top_m=7.318822,
        obstacles=(),
        objects_by_id=objects,
    )
    assert hit["status"] == CLASS_KNOWN_OBSTACLE
    unattributed = classify_horizontal_query(
        _query(
            hits=(
                _hit(0.5, 0.0, 6.5, ids=(), attribution=ATTRIBUTION_NONE),
            )
        ),
        z_m=6.5,
        body_lower_m=5.806,
        body_top_m=7.318822,
        obstacles=(),
        objects_by_id=objects,
    )
    assert unattributed["status"] == CLASS_UNKNOWN
    clear = classify_horizontal_query(
        _query(hits=()),
        z_m=6.5,
        body_lower_m=5.806,
        body_top_m=7.318822,
        obstacles=(),
        objects_by_id=objects,
    )
    assert clear["status"] == CLASS_CLEAR_AT_TESTED_QUERY
    envelope = ObstacleBox(
        object_id="envelope",
        name="envelope",
        x_span_m=(-1.0, 1.0),
        y_span_m=(-1.0, 1.0),
        z_span_m=(5.8, 7.0),
        status="KNOWN_OBSTACLE",
    )
    unresolved = classify_horizontal_query(
        _query(hits=()),
        z_m=6.5,
        body_lower_m=5.806,
        body_top_m=7.318822,
        obstacles=(envelope,),
        objects_by_id=objects,
    )
    assert unresolved["status"] == CLASS_UNKNOWN
    assert unresolved["cause"] == "ENVELOPE_CROSSED_WITHOUT_HIT"


def test_combine_status_keeps_conflicts_and_missing_ground_unknown():
    assert combine_cell_status(
        base_status=CLASS_CLEAR_AT_TESTED_QUERY,
        base_cause=None,
        ground_status=GROUND_VALID,
        ground_cause=None,
        horizontal_status=HORIZONTAL_NOT_REQUIRED,
        horizontal_cause=None,
        targeted_obstacle=False,
        duplicate_conflict=False,
        dynamic_actor_overlap_ids=(),
    ) == (CLASS_CLEAR_AT_TESTED_QUERY, None)
    assert combine_cell_status(
        base_status=CLASS_CLEAR_AT_TESTED_QUERY,
        base_cause=None,
        ground_status=GROUND_VALID,
        ground_cause=None,
        horizontal_status=HORIZONTAL_NOT_REQUIRED,
        horizontal_cause=None,
        targeted_obstacle=False,
        duplicate_conflict=True,
        dynamic_actor_overlap_ids=(),
    ) == (CLASS_UNKNOWN, "DUPLICATE_PROBE_CONFLICT")
    status, cause = combine_cell_status(
        base_status=CLASS_CLEAR_AT_TESTED_QUERY,
        base_cause=None,
        ground_status=GROUND_INVALID,
        ground_cause="GROUND_MISS",
        horizontal_status=HORIZONTAL_NOT_REQUIRED,
        horizontal_cause=None,
        targeted_obstacle=False,
        duplicate_conflict=False,
        dynamic_actor_overlap_ids=(),
    )
    assert status == CLASS_UNKNOWN
    assert "GROUND_EVIDENCE_INVALID" in cause


# --- manifest validation ----------------------------------------------------


@pytest.fixture(scope="module")
def real_plan():
    return load_capture_plan()


def test_real_c01_manifest_loads_and_separates_control_halo(real_plan):
    assert len(real_plan.cells) == 1360
    assert len(real_plan.missing_cells) == 1229
    assert len(real_plan.new_halo_cells) == 131
    assert len(real_plan.clear_halo_cells) == 34
    capture_ids = {cell.cell_id for cell in real_plan.cells}
    assert not ({cell.cell_id for cell in real_plan.clear_halo_cells} & capture_ids)
    assert all(cell.status_before != CLASS_CLEAR_AT_TESTED_QUERY for cell in real_plan.cells)
    assert real_plan.resolution_m == pytest.approx(0.2)
    assert real_plan.grid_origin_m == pytest.approx((-15.6, -17.4))
    assert real_plan.body_top_m == pytest.approx(7.318822)
    assert real_plan.horizontal_heights_m == pytest.approx((5.82, 6.1, 6.55, 7.0))


def test_manifest_hash_and_digest_mismatch_fail(real_plan, monkeypatch):
    with pytest.raises(EvidenceHashMismatch):
        load_capture_plan(expected_manifest_sha256="0" * 64)
    with pytest.raises(EvidenceHashMismatch):
        load_capture_plan(expected_geometry_digest="0" * 64)
    manifest = copy.deepcopy(real_plan.manifest)
    manifest["input_evidence"][0]["sha256"] = "0" * 64
    with pytest.raises(EvidenceHashMismatch):
        verify_manifest_input_evidence(manifest)


def test_manifest_rejects_duplicate_index_and_coordinate_mismatch(real_plan):
    manifest = copy.deepcopy(real_plan.manifest)
    summary = json_roundtrip(real_plan, "required_region_summary.json")
    halo = json_roundtrip(real_plan, "halo_cells.json")
    missing = json_roundtrip(real_plan, "missing_cells.json")

    duplicated = copy.deepcopy(manifest)
    duplicated["capture_cells"].append(copy.deepcopy(duplicated["capture_cells"][0]))
    duplicated["capture_cell_ids"].append(duplicated["capture_cell_ids"][0])
    with pytest.raises(EvidenceFormatError):
        validate_capture_payloads(duplicated, halo, missing, summary)

    bad_coordinate = copy.deepcopy(manifest)
    bad_coordinate["capture_cells"][0]["x_m"] += 1.0
    with pytest.raises(EvidenceFormatError):
        validate_capture_payloads(bad_coordinate, halo, missing, summary)

    bad_count = copy.deepcopy(manifest)
    bad_count["capture_cell_count"] = 1
    with pytest.raises(EvidenceFormatError):
        validate_capture_payloads(bad_count, halo, missing, summary)

    bad_digest = copy.deepcopy(summary)
    bad_digest["geometry_digest"] = "0" * 64
    with pytest.raises(EvidenceFormatError):
        validate_capture_payloads(manifest, halo, missing, bad_digest)


def json_roundtrip(real_plan, name):
    return json.loads((real_plan.manifest_path.parent / name).read_text())


def test_generated_clear_halo_must_not_be_scheduled(real_plan):
    manifest = copy.deepcopy(real_plan.manifest)
    halo = json_roundtrip(real_plan, "halo_cells.json")
    missing = json_roundtrip(real_plan, "missing_cells.json")
    summary = json_roundtrip(real_plan, "required_region_summary.json")
    clear = next(cell for cell in halo["cells"] if cell["halo_category"] == "KNOWN_CLEAR")
    scheduled = dict(clear)
    scheduled["role"] = "HALO"
    manifest["capture_cells"].append(scheduled)
    manifest["capture_cell_ids"].append(clear["cell_id"])
    manifest["capture_cell_count"] += 1
    with pytest.raises(EvidenceFormatError):
        validate_capture_payloads(manifest, halo, missing, summary)


def test_query_plan_reports_control_halo_and_fixed_counts(real_plan):
    query_plan = build_query_plan(real_plan)
    assert query_plan["carla_connected"] is False
    assert query_plan["manifest_cell_count"] == 1360
    assert query_plan["missing_cell_count"] == 1229
    assert query_plan["new_halo_cell_count"] == 131
    assert query_plan["clear_halo_control_cell_count"] == 34
    assert len(query_plan["clear_halo_control_cell_ids"]) == 34
    assert not (
        set(query_plan["clear_halo_control_cell_ids"])
        & {cell.cell_id for cell in real_plan.cells}
    )
    assert query_plan["duplicate_probe_cell_count"] == 136
    assert query_plan["fixed_query_counts"]["vertical_columns"] == 1360
    assert query_plan["fixed_query_counts"]["ground_probes"] == 1360


# --- end-to-end mock capture ------------------------------------------------


def test_mock_capture_classifies_cells_and_preserves_provenance():
    cells = [
        _cell(0, 0),   # clear
        _cell(10, 0),  # body-height obstacle
        _cell(20, 0),  # vertical cast_ray exception
        _cell(30, 0),  # unattributed body-height hit
        _cell(40, 0),  # dynamic actor overlap
        _cell(50, 0),  # ground miss
    ]
    plan, result = _capture(cells)
    summary = summarize_capture(result, plan)

    assert _find(result.cells, 0, 0)["final_status"] == CLASS_CLEAR_AT_TESTED_QUERY
    assert _find(result.cells, 10, 0)["final_status"] == CLASS_KNOWN_OBSTACLE
    assert _find(result.cells, 20, 0)["final_status"] == CLASS_UNKNOWN
    assert _find(result.cells, 30, 0)["final_status"] == CLASS_UNKNOWN
    assert _find(result.cells, 40, 0)["final_status"] == CLASS_UNKNOWN
    assert _find(result.cells, 50, 0)["final_status"] == CLASS_UNKNOWN
    assert _find(result.cells, 20, 0)["vertical_query"]["error"]
    assert _find(result.cells, 30, 0)["vertical_query"]["unattributed_body_hits"] > 0
    assert _find(result.cells, 50, 0)["ground_query"]["cause"] == "GROUND_MISS"

    query_ids = {query["query_id"] for query in result.queries}
    for cell in result.cells:
        assert set(cell["raw_query_ids"]) <= query_ids
    assert summary["manifest_capture_cell_count"] == len(cells)
    assert summary["processed_cell_count"] == len(cells)
    assert summary["untreated_cell_count"] == 0
    assert summary["query_error_count"] >= 1
    assert summary["clear_cell_count"] == 1
    assert summary["obstacle_cell_count"] == 1
    assert summary["duplicate_probe_conflict_cell_count"] == 0
    assert summary["dynamic_actor_overlap_cell_count"] == 1
    assert any(item["ray_confirmed"] for item in result.object_attribution)
    assert any(
        query["purpose"] == "targeted_object" for query in result.queries
    )
    q_counts = summary["query_count_by_purpose"]
    assert q_counts.get("targeted_object", 0) >= 2


def test_duplicate_probe_conflict_is_kept_unknown():
    cells = [_cell(0, 0)]
    world = _base_world(ground_z_sequences={(0.0, 0.0): [5.801, 5.60]})
    plan, result = _capture(cells, world=world, duplicate_stride=1)
    record = result.cells[0]
    assert record["duplicate_probe"]["performed"] is True
    assert record["duplicate_probe"]["conflict"] is True
    assert record["final_status"] == CLASS_UNKNOWN
    assert record["final_cause"] == "DUPLICATE_PROBE_CONFLICT"
    summary = summarize_capture(result, plan)
    assert summary["duplicate_probe_conflict_cell_count"] == 1


def test_horizontal_hits_outside_cell_do_not_make_the_cell_obstacle():
    # The wall is close enough to trigger a horizontal probe, but its bbox does
    # not overlap the cell square. A hit 0.4 m outside the cell must not turn the
    # cell into KNOWN_OBSTACLE.
    floor = FakeEnvironmentObject(
        "floor", "floor", FakeBox(0.0, 0.0, 5.7955, 60.0, 10.0, 0.0055)
    )
    wall = FakeEnvironmentObject(
        "wall", "wall", FakeBox(0.8, 0.0, 6.5, 0.3, 0.5, 0.5)
    )
    world = FakeWorld(objects=(floor, wall), actors=())
    plan, result = _capture([_cell(0, 0)], world=world)
    record = result.cells[0]
    assert record["horizontal_evidence"]["status"] == CLASS_CLEAR_AT_TESTED_QUERY
    assert record["final_status"] == CLASS_CLEAR_AT_TESTED_QUERY


def test_horizontal_origin_inside_unrelated_geometry_retries_reversed():
    floor = FakeEnvironmentObject(
        "floor", "floor", FakeBox(0.0, 0.0, 5.7955, 60.0, 10.0, 0.0055)
    )
    # The default 1.2 m cross-section origin (x=-1.2) falls inside this wall.
    # The wall is outside the 0.6 m nearby margin; a small object on the other
    # side triggers the horizontal probe without moving x_low.
    wall = FakeEnvironmentObject(
        "wall", "wall", FakeBox(-1.3, 0.0, 6.5, 0.3, 2.0, 0.5)
    )
    nearby = FakeEnvironmentObject(
        "nearby", "nearby", FakeBox(0.6, 0.0, 6.5, 0.1, 0.2, 0.5)
    )
    world = FakeWorld(objects=(floor, wall, nearby), actors=())
    plan, result = _capture([_cell(0, 0)], world=world)
    record = result.cells[0]
    assert record["final_status"] == CLASS_CLEAR_AT_TESTED_QUERY
    records = record["horizontal_evidence"]["records"]
    retried = [item for item in records if item.get("reverse_origin_retry_query_id")]
    assert retried
    assert all(item["origin_inside_geometry"] is False for item in retried)
    assert any(
        query["purpose"] == "horizontal_cross_section_reverse_origin_retry"
        for query in result.queries
    )


def test_max_cells_records_untreated_cells_explicitly():
    cells = [_cell(0, 0), _cell(10, 0)]
    plan, result = _capture(cells, max_cells=1)
    summary = summarize_capture(result, plan)
    assert result.untreated_cell_ids == ("x10_y0",)
    untreated = _find(result.cells, 10, 0)
    assert untreated["processed"] is False
    assert untreated["final_status"] == CLASS_UNKNOWN
    assert untreated["final_cause"] == "NOT_PROCESSED"
    assert summary["untreated_cell_count"] == 1


def test_mock_capture_is_deterministic():
    cells = [_cell(0, 0), _cell(10, 0)]
    _, first = _capture(cells)
    _, second = _capture(cells)
    assert first.cells == second.cells
    assert first.queries == second.queries
    assert first.object_attribution == second.object_attribution


def test_script_default_is_offline_dry_run(tmp_path):
    repo_root = Path(__file__).resolve().parents[2]
    out_dir = tmp_path / "capture_never_written"
    result = subprocess.run(
        [
            sys.executable,
            str(repo_root / "scripts" / "cap12030703303c02_required_region_capture.py"),
            "--out-dir",
            str(out_dir),
        ],
        cwd=repo_root,
        check=True,
        capture_output=True,
        text=True,
    )
    payload = json.loads(result.stdout)
    assert payload["status"] == "DRY_RUN_OK"
    assert payload["carla_connected"] is False
    assert payload["world_query_executed"] is False
    assert payload["execution_authorized"] is False
    assert payload["query_plan"]["manifest_cell_count"] == 1360
    assert not out_dir.exists()


def test_evidence_writer_emits_required_files_and_hashes(tmp_path):
    import hashlib
    import importlib.util

    script_path = (
        Path(__file__).resolve().parents[2]
        / "scripts"
        / "cap12030703303c02_required_region_capture.py"
    )
    spec = importlib.util.spec_from_file_location("c02_capture_script", script_path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)

    plan, result = _capture([_cell(0, 0), _cell(10, 0)])
    out_dir = tmp_path / "capture"
    summary = module._write_evidence(
        out_dir,
        plan,
        result,
        run_id="test_run",
        generated_utc="2026-11-15T00:00:00+00:00",
        carla_metadata={
            "server_version": "test",
            "client_version": "test",
            "map": "Carla/Maps/UndergroundCarPark",
            "settings_before": {},
            "settings_after": {},
            "settings_unchanged": True,
        },
        settings_before={},
        settings_after={},
        git_head="test-head",
    )
    expected = {
        "capture_summary.json",
        "capture_manifest_used.json",
        "cell_evidence.json",
        "raw_queries.json",
        "environment_objects.json",
        "dynamic_actors.json",
        "object_attribution.json",
        "capture_config.json",
    }
    assert expected <= {path.name for path in out_dir.iterdir()}
    for name, digest in summary["output_file_sha256"].items():
        actual = hashlib.sha256((out_dir / name).read_bytes()).hexdigest()
        assert actual == digest
    assert summary["answers"]["carla_capture_executed"] is True
    assert summary["manifest_capture_cell_count"] == 2
    assert summary["processed_cell_count"] == 2
    assert summary["clear_halo_control_cell_count_not_recaptured"] == 0


def _probe_stub(object_id, x_span, y_span, z_span):
    from types import SimpleNamespace

    return SimpleNamespace(
        object_id=object_id,
        world_box=SimpleNamespace(
            x_span=tuple(x_span), y_span=tuple(y_span), z_span=tuple(z_span)
        ),
    )


def test_safe_probe_placement_is_unchanged_when_unambiguous():
    from vln.carla.north_w6_required_region_capture import _safe_probe_placement

    target = _probe_stub("t", (0.0, 1.0), (5.0, 6.0), (6.0, 7.0))
    far = _probe_stub("f", (50.0, 51.0), (50.0, 51.0), (6.0, 7.0))
    through, z = _safe_probe_placement(
        target.world_box, [target, far], "t", "y", 6.5
    )
    assert through == 0.5  # centre of the through (x) span
    assert z == 6.5


def test_safe_probe_placement_lifts_short_object_through_ambiguity():
    # Reproduce the CAP-15-03-04-04 barrier (short, z<=6.8) / column (tall)
    # overlap: the barrier centre ray at z=6.5 is inside both boxes, so the
    # helper must slide the through (x) coordinate outside the column span.
    from vln.carla.north_w6_required_region_capture import (
        TARGETED_BBOX_TOLERANCE_M,
        _safe_probe_placement,
    )

    barrier = _probe_stub(
        "barrier",
        (-7.78762, -6.81238),
        (-19.40707, -18.57421),
        (5.80, 6.80),
    )
    column = _probe_stub(
        "column",
        (-7.60668, -6.98663),
        (-19.30669, -18.68663),
        (5.80, 8.60),
    )
    objects = [barrier, column]
    through, z = _safe_probe_placement(barrier.world_box, objects, "barrier", "y", 6.5)
    # placement stays inside the barrier body ...
    assert -7.78762 <= through <= -6.81238
    assert 5.80 <= z <= 6.80
    # ... and is no longer inside the column's overlapping envelope.
    tol = TARGETED_BBOX_TOLERANCE_M
    assert not (column.world_box.x_span[0] - tol <= through <= column.world_box.x_span[1] + tol)


def test_safe_probe_placement_raises_tall_object_above_short_neighbour():
    from vln.carla.north_w6_required_region_capture import (
        TARGETED_BBOX_TOLERANCE_M,
        _safe_probe_placement,
    )

    barrier = _probe_stub(
        "barrier",
        (-7.78762, -6.81238),
        (-19.40707, -18.57421),
        (5.80, 6.80),
    )
    column = _probe_stub(
        "column",
        (-7.60668, -6.98663),
        (-19.30669, -18.68663),
        (5.80, 8.60),
    )
    objects = [barrier, column]
    through, z = _safe_probe_placement(column.world_box, objects, "column", "x", 6.5)
    assert -19.30669 <= through <= -18.68663
    assert 5.80 <= z <= 8.60
    tol = TARGETED_BBOX_TOLERANCE_M
    # through (y) stays inside the barrier span, so uniqueness must come from z
    # being above the barrier top.
    assert z > barrier.world_box.z_span[1] + tol


def test_safe_probe_placement_lifts_above_a_short_blocker_row():
    # R7 bay09: a thin bracket is embedded in a continuous streetbarrier row
    # with a taller column behind it. Every placement below the barrier top is
    # occluded, so the search must climb just above the measured blocker top
    # instead of falling back to the occluded centre ray.
    from vln.carla.north_w6_required_region_capture import _safe_probe_placement

    barrier = _probe_stub("barrier", (-1.98, 4.73), (-19.06, -18.69), (5.81, 6.87))
    base = _probe_stub("base", (0.81, 1.79), (-19.41, -18.57), (5.80, 6.80))
    column = _probe_stub("column", (0.99, 1.61), (-19.31, -18.69), (5.80, 8.60))
    bracket = _probe_stub("bracket", (0.68, 0.75), (-19.25, -18.75), (5.80, 7.70))
    objects = [bracket, barrier, base, column]
    through, z = _safe_probe_placement(
        bracket.world_box, objects, "bracket", "x", 6.4
    )
    assert -19.25 <= through <= -18.75
    assert 5.80 <= z <= 7.70
    assert z > barrier.world_box.z_span[1]
    assert z != pytest.approx(6.4)


def test_safe_probe_placement_clears_blocker_with_clean_ray():
    # A tall column whose only legal ray is above the short blocker row; the
    # placement must move above the barrier even if another structure lies
    # behind the target along the same pair.
    from vln.carla.north_w6_required_region_capture import _safe_probe_placement

    barrier = _probe_stub("barrier", (-1.98, 4.73), (-19.06, -18.69), (5.81, 6.87))
    base = _probe_stub("base", (0.81, 1.79), (-19.41, -18.57), (5.80, 6.80))
    bracket = _probe_stub("bracket", (0.68, 0.75), (-19.25, -18.75), (5.80, 7.70))
    column = _probe_stub("column", (0.99, 1.61), (-19.31, -18.69), (5.80, 8.60))
    objects = [column, barrier, base, bracket]
    through, z = _safe_probe_placement(
        column.world_box, objects, "column", "x", 6.4
    )
    assert 5.80 <= z <= 8.60
    assert z > barrier.world_box.z_span[1]
    assert z != pytest.approx(6.4)


def test_safe_probe_placement_falls_back_when_no_clean_ray_exists():
    # A small box fully enclosed by a larger solid cannot be uniquely probed.
    # The helper must return the unchanged centre placement (the caller then
    # records the probe as unresolved); it must never fabricate a clean ray.
    from vln.carla.north_w6_required_region_capture import _safe_probe_placement

    outer = _probe_stub("outer", (-1.0, 1.0), (-1.0, 1.0), (5.5, 8.0))
    inner = _probe_stub("inner", (-0.2, 0.2), (-0.2, 0.2), (6.0, 7.0))
    objects = [outer, inner]
    first = _safe_probe_placement(inner.world_box, objects, "inner", "x", 6.5)
    second = _safe_probe_placement(inner.world_box, objects, "inner", "x", 6.5)
    assert first == second == (0.0, 6.5)


# Measured CARLA boxes from CAP-SIM-LOOP-13-C1-R9-02 (bay09 binder cluster):
# the binder's real surface protrudes ~10 mm past its environment AABB at the
# through centre line, so a height-only (centre-through) probe reports NONE
# hits inside the target bbox and stays unresolved.
_R9_02_BRACKET = (
    (0.6809174567461014, 0.7462481707334518),
    (-19.25216582417488, -18.74783417582512),
    (5.8, 7.7),
)
_R9_02_BASE = ((0.812378, 1.787617), (-19.407072, -18.574205), (5.8, 6.800001))
_R9_02_COLUMN = ((0.993315, 1.613369), (-19.306685, -18.686628), (5.8, 8.6))


def _r9_02_objects():
    bracket = _probe_stub("bracket", *_R9_02_BRACKET)
    base = _probe_stub("base", *_R9_02_BASE)
    column = _probe_stub("column", *_R9_02_COLUMN)
    return bracket, [bracket, base, column]


def test_safe_probe_placement_pairs_blocker_top_with_through_offset():
    # Regression for the R9-02 gap: the safe placement (through off the centre
    # line, i.e. the measured-clean band around y=-19.2, and just above the
    # short binder top) must be enumerated and selected instead of the
    # centre-through, blocker-top-only placement that the real ray rejects.
    from vln.carla.north_w6_required_region_capture import _safe_probe_placement

    bracket, objects = _r9_02_objects()
    y0, y1 = _R9_02_BRACKET[1]
    t_center = 0.5 * (y0 + y1)
    through, z = _safe_probe_placement(
        bracket.world_box, objects, "bracket", "x", 6.5
    )
    assert y0 <= through <= y1
    assert z > _R9_02_BASE[2][1]  # clear of the short binder's measured top
    offset = abs(through - t_center)
    # R9-02's read-only sweep measured the band 0.05..0.20 m off centre as
    # fully attributable; the chosen offset must leave the bulged centre line.
    assert 0.05 <= offset <= 0.25


def test_safe_probe_placement_keeps_fail_closed_with_blocker_tops():
    # A target fully enclosed by a solid cannot be uniquely probed no matter
    # which extra (through, blocker-top) pairs are enumerated: the helper must
    # still return the unchanged centre placement and let the caller record the
    # probe as unresolved.
    from vln.carla.north_w6_required_region_capture import _safe_probe_placement

    outer = _probe_stub("outer", (-1.0, 1.0), (-1.0, 1.0), (5.5, 8.0))
    inner = _probe_stub("inner", (-0.2, 0.2), (-0.2, 0.2), (6.0, 7.0))
    blocker = _probe_stub("blocker", (-0.9, 0.9), (-0.9, 0.9), (5.5, 6.5))
    objects = [outer, inner, blocker]
    first = _safe_probe_placement(inner.world_box, objects, "inner", "x", 6.5)
    second = _safe_probe_placement(inner.world_box, objects, "inner", "x", 6.5)
    assert first == second == (0.0, 6.5)


def test_probe_placement_candidates_are_deduplicated():
    # The combined enumeration can emit the same (through, z) pair more than
    # once (a blocker top landing on a z fraction, or a repeated top); the
    # evaluation order must not then see a pair twice.
    from vln.carla.north_w6_required_region_capture import _dedupe_probe_placements

    raw = [
        (0.0, 6.5),
        (0.1, 6.5),
        (0.0, 6.5),
        (0.1, 6.5000000000001),
        (0.2, 6.8),
    ]
    assert _dedupe_probe_placements(raw) == [
        (0.0, 6.5),
        (0.1, 6.5),
        (0.2, 6.8),
    ]


def _probe_record(confirmed, hits):
    return {
        "ray_confirmed": confirmed,
        "hits": hits,
        "error": None,
    }


def _probe_hit(candidates, attribution, inside, location):
    return {
        "candidate_object_ids": list(candidates),
        "attribution": attribution,
        "inside_target_bbox": inside,
        "location_m": list(location),
    }


def test_targeted_unresolved_ignores_ambiguous_hits_on_other_structures():
    # The target's own face is uniquely confirmed; a deeper ambiguous hit is
    # another structure inside the coarse AABB and must not poison the target.
    from vln.carla.north_w6_required_region_capture import _targeted_unresolved

    box = _probe_stub("t", (0.0, 1.0), (-1.0, 1.0), (6.0, 7.0)).world_box
    records = [
        _probe_record(
            True,
            [
                _probe_hit(("t",), "UNIQUE", True, (0.0, 0.0, 6.5)),
                _probe_hit(("other", "third"), "AMBIGUOUS", True, (0.5, 0.2, 6.5)),
            ],
        )
    ]
    assert _targeted_unresolved("t", True, records, box=box) is False


def test_targeted_unresolved_keeps_ambiguous_hit_on_target_face():
    from vln.carla.north_w6_required_region_capture import _targeted_unresolved

    box = _probe_stub("t", (0.0, 1.0), (-1.0, 1.0), (6.0, 7.0)).world_box
    records = [
        _probe_record(
            True,
            [
                _probe_hit(("t",), "UNIQUE", True, (0.0, 0.0, 6.5)),
                _probe_hit(("t", "other"), "AMBIGUOUS", True, (1.0, 0.0, 6.5)),
            ],
        )
    ]
    assert _targeted_unresolved("t", True, records, box=box) is True


def test_targeted_unresolved_keeps_unattributed_hit_inside_target():
    from vln.carla.north_w6_required_region_capture import _targeted_unresolved

    box = _probe_stub("t", (0.0, 1.0), (-1.0, 1.0), (6.0, 7.0)).world_box
    records = [
        _probe_record(
            True,
            [
                _probe_hit(("t",), "UNIQUE", True, (0.0, 0.0, 6.5)),
                _probe_hit((), "NONE", True, (0.5, 0.0, 6.5)),
            ],
        )
    ]
    assert _targeted_unresolved("t", True, records, box=box) is True


def test_targeted_unresolved_requires_confirmation_and_keeps_errors():
    from vln.carla.north_w6_required_region_capture import _targeted_unresolved

    assert _targeted_unresolved("t", False, [_probe_record(False, [])]) is True
    record = _probe_record(True, [])
    record["error"] = "RuntimeError: ray failed"
    assert _targeted_unresolved("t", True, [record]) is True



    # The ego is not an obstacle to itself: when the only body-band dynamic
    # actor overlapping a cell is the ego (identified by ego_actor_id, no
    # non-ego overlap), the cell must fall through to the environment evidence
    # instead of being reported UNKNOWN. Without ego_actor_id the same overlap
    # stays conservatively UNKNOWN.
    floor = FakeEnvironmentObject(
        "floor", "floor", FakeBox(0.0, 0.0, 5.7955, 60.0, 10.0, 0.0055)
    )
    ego = FakeActor(500, 0.0, 0.0)
    world = FakeWorld(objects=(floor,), actors=(ego,))

    _, without_id = _capture([_cell(0, 0)], world=world)
    record = _find(without_id.cells, 0, 0)
    assert record["final_status"] == CLASS_UNKNOWN
    assert "DYNAMIC" in (record["final_cause"] or "")

    _, with_id = _capture([_cell(0, 0)], world=world, ego_actor_id=500)
    record = _find(with_id.cells, 0, 0)
    assert record["dynamic_ego_overlap"] is True
    assert record["dynamic_non_ego_overlap_ids"] == []
    assert record["final_status"] == CLASS_CLEAR_AT_TESTED_QUERY


def test_non_ego_dynamic_overlap_stays_unknown_with_ego_actor_id():
    # A third-party dynamic actor overlapping the cell is still conservative
    # UNKNOWN even when the ego actor id is supplied.
    floor = FakeEnvironmentObject(
        "floor", "floor", FakeBox(0.0, 0.0, 5.7955, 60.0, 10.0, 0.0055)
    )
    ego = FakeActor(500, 20.0, 0.0)
    other = FakeActor(501, 0.0, 0.0)
    world = FakeWorld(objects=(floor,), actors=(ego, other))
    _, result = _capture([_cell(0, 0)], world=world, ego_actor_id=500)
    record = _find(result.cells, 0, 0)
    assert record["dynamic_ego_overlap"] is False
    assert record["dynamic_non_ego_overlap_ids"] == ["501"]
    assert record["final_status"] == CLASS_UNKNOWN
