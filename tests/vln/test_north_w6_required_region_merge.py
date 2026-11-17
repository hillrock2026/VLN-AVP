"""Tests for the CAP-12-03-07-03-03-03C-03 required-region evidence merge.

The merge tests read the real 03A/C01/C02 evidence but never connect to CARLA,
call the model, or run the 03B connector search.
"""

from __future__ import annotations

import json
import shutil
import tempfile
from pathlib import Path

import pytest

from vln.carla.north_w6_connector_search import load_cell_grid, load_search_inputs
from vln.carla.north_w6_required_region import (
    EvidenceFormatError,
    EvidenceHashMismatch,
    sha256_file,
)
from vln.carla.north_w6_required_region_merge import (
    DEFAULT_CAPTURE_DIR,
    DEFAULT_CORRIDOR_DIR,
    DEFAULT_INVENTORY_DIR,
    MERGED_GRID,
    MERGE_RULE_ID,
    SourceCellRecord,
    assemble_merged_grid,
    build_merged_payloads,
    map_source_cell,
    merge_required_region_evidence,
    merge_statuses,
    verify_capture_output_hashes,
    write_merged_evidence,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
STATUS_CLEAR = "KNOWN_CLEAR_AT_TESTED_QUERY"
STATUS_OBSTACLE = "KNOWN_OBSTACLE"
STATUS_UNKNOWN = "UNKNOWN"
CONTROL_COUNT = 34


@pytest.fixture(scope="module")
def result():
    return merge_required_region_evidence()


@pytest.fixture(scope="module")
def written(result):
    scratch = Path(tempfile.mkdtemp(prefix=".c03-merge-test-", dir=REPO_ROOT))
    try:
        output = scratch / "required_region_merged"
        manifest = write_merged_evidence(
            result, output, generated_utc="2026-11-15T00:00:00+00:00"
        )
        yield output, manifest
    finally:
        shutil.rmtree(scratch, ignore_errors=True)


@pytest.fixture(scope="module")
def source_03a():
    payload = json.loads(
        (DEFAULT_CORRIDOR_DIR / "path_corridor_classification.json").read_text(
            encoding="utf-8"
        )
    )
    return {(cell["ix"], cell["iy"]): cell for cell in payload["cells"]}


@pytest.fixture(scope="module")
def source_c02():
    payload = json.loads(
        (DEFAULT_CAPTURE_DIR / "cell_evidence.json").read_text(encoding="utf-8")
    )
    return {cell["cell_id"]: cell for cell in payload["cells"]}


def _record(source_key: str, ix: int, iy: int, status: str) -> SourceCellRecord:
    return SourceCellRecord(
        source_key=source_key,
        source_cell_id=f"x{ix}_y{iy}",
        source_ix=ix,
        source_iy=iy,
        source_x_m=-15.6 + 0.2 * ix,
        source_y_m=-17.4 + 0.2 * iy,
        status=status,
        cause=None,
        run_id=None,
        timestamp_utc=None,
        query_ids=None,
        source_file="synthetic",
    )


def _cell_at(result, ix: int, iy: int):
    return next(cell for cell in result.cells if cell.ix == ix and cell.iy == iy)


def test_merged_grid_mapping(result, source_03a, source_c02):
    assert result.grid.nx == 104
    assert result.grid.ny == 80
    assert result.grid.count == 8320
    assert (result.grid.x0, result.grid.y0) == (-15.6, -21.4)
    assert result.grid.step_m == 0.2

    original = source_03a[(54, 0)]
    cell = _cell_at(result, 54, 20)
    assert cell.x_m == original["x_m"]
    assert cell.y_m == original["y_m"]
    assert [source.source_key for source in cell.sources] == ["03a"]

    c02_cell = source_c02["x73_y-19"]
    mapped = _cell_at(result, 73, 1)
    assert (mapped.x_m, mapped.y_m) == (c02_cell["x_m"], c02_cell["y_m"])
    assert [source.source_cell_id for source in mapped.sources] == ["x73_y-19"]

    for cell in result.cells:
        expected_x, expected_y = MERGED_GRID.center(cell.ix, cell.iy)
        assert (cell.x_m, cell.y_m) == (expected_x, expected_y)
        assert 0 <= cell.ix < 104
        assert 0 <= cell.iy < 80

    assert map_source_cell(73, -19, -1.0, -21.2, source_key="c02") == (73, 1)
    with pytest.raises(EvidenceFormatError):
        map_source_cell(0, -21, -15.6, -21.6, source_key="c02")
    with pytest.raises(EvidenceFormatError):
        map_source_cell(104, 0, 5.2, -17.4, source_key="c02")
    with pytest.raises(EvidenceFormatError):
        map_source_cell(73, -19, 0.0, -21.2, source_key="c02")


def test_cell_completeness(result, source_03a, source_c02):
    assert len(result.cells) == 8320
    assert len({(cell.ix, cell.iy) for cell in result.cells}) == 8320
    assert result.counts == {
        STATUS_CLEAR: 5384,
        STATUS_OBSTACLE: 234,
        STATUS_UNKNOWN: 2702,
    }
    source_03a_cells = [
        source for cell in result.cells for source in cell.sources
        if source.source_key == "03a"
    ]
    source_c02_cells = [
        source for cell in result.cells for source in cell.sources
        if source.source_key == "c02"
    ]
    assert len(source_03a_cells) == len(source_03a) == 4680
    assert len(source_c02_cells) == len(source_c02) == 1360
    assert result.gap_cell_count == 2280
    assert len(source_03a_cells) + len(source_c02_cells) + result.gap_cell_count == 8320
    assert {
        (source.source_ix, source.source_iy) for source in source_03a_cells
    } == set(source_03a)
    assert {source.source_cell_id for source in source_c02_cells} == set(source_c02)
    gap_cells = [cell for cell in result.cells if not cell.sources]
    assert len(gap_cells) == 2280
    assert all(cell.status == STATUS_UNKNOWN for cell in gap_cells)
    assert all(cell.conflict_reason is None for cell in gap_cells)


def test_evidence_semantics(result, source_03a, source_c02):
    for cell in result.cells:
        for source in cell.sources:
            if source.source_key == "03a":
                assert source.status == source_03a[
                    (source.source_ix, source.source_iy)
                ]["status"]
                if len(cell.sources) == 1:
                    assert cell.status == source.status
            else:
                assert source.status == source_c02[source.source_cell_id][
                    "final_status"
                ]

    c02_unknown = [
        cell for cell in result.cells
        if len(cell.sources) == 1
        and cell.sources[0].source_key == "c02"
        and cell.sources[0].status == STATUS_UNKNOWN
    ]
    assert len(c02_unknown) == 199
    assert all(cell.status == STATUS_UNKNOWN for cell in c02_unknown)

    c02_obstacle = [
        cell for cell in result.cells
        if len(cell.sources) == 1
        and cell.sources[0].source_key == "c02"
        and cell.sources[0].status == STATUS_OBSTACLE
    ]
    assert len(c02_obstacle) == 58
    assert all(cell.status == STATUS_OBSTACLE for cell in c02_obstacle)

    summary = json.loads(
        (DEFAULT_CAPTURE_DIR / "capture_summary.json").read_text(encoding="utf-8")
    )
    controls = set(summary["clear_halo_control_cell_ids_not_recaptured"])
    assert len(controls) == CONTROL_COUNT
    assert not any(
        source.source_key == "c02" and source.source_cell_id in controls
        for cell in result.cells
        for source in cell.sources
    )
    for control_id in controls:
        ix, iy = control_id[1:].split("_y")
        cell = _cell_at(result, int(ix), int(iy) + 20)
        assert [source.source_key for source in cell.sources] == ["03a"]
        assert cell.status == source_03a[(int(ix), int(iy))]["status"]

    for cell in result.cells:
        if not cell.sources:
            assert cell.status == STATUS_UNKNOWN


@pytest.mark.parametrize(
    ("source_statuses", "merged", "conflict"),
    [
        ([STATUS_CLEAR, STATUS_CLEAR], STATUS_CLEAR, None),
        ([STATUS_CLEAR, STATUS_OBSTACLE], STATUS_UNKNOWN, "CLEAR_KNOWN_OBSTACLE_CONFLICT"),
        ([STATUS_CLEAR, STATUS_UNKNOWN], STATUS_UNKNOWN, "CLEAR_UNKNOWN_CONFLICT"),
        ([STATUS_OBSTACLE, STATUS_CLEAR], STATUS_UNKNOWN, "CLEAR_KNOWN_OBSTACLE_CONFLICT"),
        ([STATUS_OBSTACLE, STATUS_OBSTACLE], STATUS_OBSTACLE, None),
        ([STATUS_OBSTACLE, STATUS_UNKNOWN], STATUS_OBSTACLE, None),
        ([STATUS_UNKNOWN, STATUS_CLEAR], STATUS_UNKNOWN, "CLEAR_UNKNOWN_CONFLICT"),
        ([STATUS_UNKNOWN, STATUS_OBSTACLE], STATUS_OBSTACLE, None),
        ([STATUS_UNKNOWN, STATUS_UNKNOWN], STATUS_UNKNOWN, None),
        ([], STATUS_UNKNOWN, None),
    ],
)
def test_status_merge_rules(source_statuses, merged, conflict):
    assert merge_statuses(source_statuses) == (merged, conflict)


def test_overlap_provenance_and_duplicate_detection():
    cells, stats = assemble_merged_grid(
        [
            _record("03a", 70, 0, STATUS_CLEAR),
            _record("c02", 70, 0, STATUS_OBSTACLE),
        ]
    )
    target = next(cell for cell in cells if (cell.ix, cell.iy) == (70, 20))
    assert target.status == STATUS_UNKNOWN
    assert target.conflict_reason == "CLEAR_KNOWN_OBSTACLE_CONFLICT"
    assert {source.source_key for source in target.sources} == {"03a", "c02"}
    assert stats["overlap_cells"] == 1
    assert stats["conflict_cells"] == 1
    assert stats["gap_cells"] == 8319

    cells, stats = assemble_merged_grid(
        [
            _record("03a", 70, 0, STATUS_UNKNOWN),
            _record("c02", 70, 0, STATUS_CLEAR),
        ]
    )
    target = next(cell for cell in cells if (cell.ix, cell.iy) == (70, 20))
    assert target.status == STATUS_UNKNOWN
    assert target.conflict_reason == "CLEAR_UNKNOWN_CONFLICT"

    cells, stats = assemble_merged_grid(
        [
            _record("03a", 70, 0, STATUS_OBSTACLE),
            _record("c02", 70, 0, STATUS_UNKNOWN),
        ]
    )
    target = next(cell for cell in cells if (cell.ix, cell.iy) == (70, 20))
    assert target.status == STATUS_OBSTACLE
    assert target.conflict_reason is None

    with pytest.raises(EvidenceFormatError):
        assemble_merged_grid(
            [_record("03a", 70, 0, STATUS_CLEAR), _record("03a", 70, 0, STATUS_CLEAR)]
        )


def test_input_integrity(tmp_path):
    payload_path = tmp_path / "cell_evidence.json"
    payload_path.write_text('{"cells": []}\n', encoding="utf-8")
    digest = sha256_file(payload_path)
    summary = {
        "output_files": ["cell_evidence.json", "capture_summary.json"],
        "output_file_sha256": {"cell_evidence.json": digest},
    }
    assert verify_capture_output_hashes(summary, tmp_path) == {
        "cell_evidence.json": digest
    }

    summary["output_file_sha256"]["cell_evidence.json"] = "0" * 64
    with pytest.raises(EvidenceHashMismatch):
        verify_capture_output_hashes(summary, tmp_path)

    summary["output_file_sha256"]["cell_evidence.json"] = digest
    payload_path.unlink()
    with pytest.raises(FileNotFoundError):
        verify_capture_output_hashes(summary, tmp_path)

    payload_path.write_text('{"cells": []}\n', encoding="utf-8")
    summary["output_file_sha256"]["capture_summary.json"] = "0" * 64
    with pytest.raises(EvidenceFormatError):
        verify_capture_output_hashes(summary, tmp_path)

    with pytest.raises(FileNotFoundError):
        merge_required_region_evidence(corridor_dir=tmp_path / "missing")


def test_c01_manifest_hash_mismatch(tmp_path):
    inventory = tmp_path / "inventory"
    shutil.copytree(DEFAULT_INVENTORY_DIR, inventory)
    manifest = inventory / "capture_manifest.json"
    manifest.write_text(
        manifest.read_text(encoding="utf-8") + "\n", encoding="utf-8"
    )
    with pytest.raises(EvidenceHashMismatch):
        merge_required_region_evidence(inventory_dir=inventory)


def test_c02_output_hash_mismatch(tmp_path):
    capture = tmp_path / "capture"
    shutil.copytree(DEFAULT_CAPTURE_DIR, capture)
    evidence = capture / "cell_evidence.json"
    evidence.write_text(
        evidence.read_text(encoding="utf-8") + "\n", encoding="utf-8"
    )
    with pytest.raises(EvidenceHashMismatch):
        merge_required_region_evidence(capture_dir=capture)


def test_determinism(tmp_path, result):
    second = merge_required_region_evidence()
    assert second.content_digest == result.content_digest
    assert [(cell.ix, cell.iy, cell.status) for cell in second.cells] == [
        (cell.ix, cell.iy, cell.status) for cell in result.cells
    ]

    first_dir = tmp_path / "first"
    second_dir = tmp_path / "second"
    write_merged_evidence(result, first_dir, generated_utc="2026-11-15T00:00:00+00:00")
    write_merged_evidence(
        second, second_dir, generated_utc="2026-11-16T00:00:00+00:00"
    )

    def stripped(path: Path):
        payload = json.loads(path.read_text(encoding="utf-8"))
        payload.pop("generated_utc", None)
        return payload

    for name in (
        "path_corridor_classification.json",
        "corridor_geometry.json",
        "cell_provenance.json",
        "merge_summary.json",
    ):
        assert stripped(first_dir / name) == stripped(second_dir / name)
    first_cells = stripped(first_dir / "path_corridor_classification.json")["cells"]
    assert first_cells == sorted(first_cells, key=lambda cell: cell["cell_index"])


def test_03b_loader_compatibility(written):
    output, manifest = written
    grid = load_cell_grid(output / "path_corridor_classification.json")
    assert (grid.nx, grid.ny) == (104, 80)
    assert (grid.origin_x, grid.origin_y) == (-15.6, -21.4)
    assert grid.step_m == pytest.approx(0.2)
    assert len(grid.statuses) == 8320
    assert grid.status(54, 20) == STATUS_CLEAR
    assert grid.status(73, 1) == STATUS_CLEAR

    inputs = load_search_inputs(corridor_evidence_dir=output)
    assert (inputs.cells.nx, inputs.cells.ny) == (104, 80)
    assert len(inputs.cells.statuses) == 8320
    assert inputs.corridor_geometry["grid"]["nx"] == 104
    assert inputs.corridor_geometry["grid"]["ny"] == 80
    assert inputs.corridor_geometry["required_footprint_region"]["x_span_m"] == [
        -11.553,
        -1.719466,
    ]
    assert inputs.corridor_geometry["scan_region"]["x_span_m"] == [
        -15.6,
        -0.019466,
    ]
    assert manifest["merge_rule_id"] == MERGE_RULE_ID
    assert manifest["connector_search_executed"] is False


def test_source_preservation(tmp_path, result):
    paths = [
        Path(item.path)
        if Path(item.path).is_absolute()
        else REPO_ROOT / item.path
        for item in result.inputs
    ]
    before = {path: sha256_file(path) for path in paths}
    merge_required_region_evidence()
    write_merged_evidence(result, tmp_path / "merged")
    after = {path: sha256_file(path) for path in paths}
    assert before == after


def test_payload_provenance_shape(result):
    payloads = build_merged_payloads(result, generated_utc="2026-11-15T00:00:00+00:00")
    classification = payloads["path_corridor_classification.json"]
    provenance = payloads["cell_provenance.json"]
    assert len(classification["cells"]) == 8320
    assert len(provenance["cells"]) == 8320
    by_index = {
        (cell["ix"], cell["iy"]): cell for cell in classification["cells"]
    }
    cell = by_index[(73, 1)]
    assert cell["status"] == STATUS_CLEAR
    assert cell["sources"][0]["source"] == "c02"
    assert cell["sources"][0]["source_role"] == "required_region_capture"
    gap = by_index[(0, 0)]
    assert gap["status"] == STATUS_UNKNOWN
    assert gap["sources"] == []
    provenance_gap = next(
        entry for entry in provenance["cells"] if entry["merged_cell_id"] == "x0_y0"
    )
    assert provenance_gap["gap_cell"] is True
    assert provenance_gap["sources"] == []
    provenance_c02 = next(
        entry for entry in provenance["cells"] if entry["merged_cell_id"] == "x73_y1"
    )
    assert provenance_c02["sources"][0]["source_query_ids"] is not None
