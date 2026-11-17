#!/usr/bin/env python3
"""Build the offline w6 required-region inventory and capture manifest.

Offline only: no CARLA import, no vehicle motion, no model call, no production
planner or Agent-Kernel change. The script refuses to overwrite a non-empty
output directory and records the SHA256 of every input evidence file.
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[1]
if str(_REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT / "src"))

from vln.carla.north_w6_connector_search import STATUS_CLEAR, STATUS_KNOWN
from vln.carla.north_w6_required_region import (
    DEFAULT_CORRIDOR_EVIDENCE_DIR,
    DEFAULT_SEARCH_EVIDENCE_DIR,
    MANIFEST_SCHEMA_VERSION,
    SCHEMA_VERSION,
    STATUS_OUTSIDE_MEASURED_GRID,
    TASK_ID,
    build_halo_cells,
    cell_coordinates,
    cell_id,
    cell_status,
    connected_missing_regions,
    geometry_digest,
    load_inventory_inputs,
    missing_cells,
    required_cells_from_candidates,
    summarize_required_region,
)

_DEFAULT_OUT = (
    _REPO_ROOT
    / "docs"
    / "evidence"
    / "cap-12-03-07-03-03-03c"
    / "required_region_inventory"
)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8"
    )


def _ordered(cells) -> list[tuple[int, int]]:
    return sorted(cells, key=lambda item: (item[1], item[0]))


def _in_measured_grid(cells, ix: int, iy: int) -> bool:
    return 0 <= ix < cells.nx and 0 <= iy < cells.ny


def _cell_record(
    cells,
    inventory,
    cell: tuple[int, int],
    *,
    role: str | None = None,
    region_id: str | None = None,
    source_missing_cells=(),
) -> dict:
    ix, iy = cell
    x, y = cell_coordinates(cells, ix, iy)
    record = {
        "cell_id": cell_id(ix, iy),
        "ix": ix,
        "iy": iy,
        "x_m": x,
        "y_m": y,
        "status": cell_status(cells, ix, iy),
        "in_measured_grid": _in_measured_grid(cells, ix, iy),
        "measured_cell_index": (
            iy * cells.nx + ix if _in_measured_grid(cells, ix, iy) else None
        ),
        "candidate_ids": list(inventory.candidates_for_cell(cell)),
    }
    if role is not None:
        record["role"] = role
    if region_id is not None:
        record["region_id"] = region_id
    if source_missing_cells:
        record["source_missing_cell_ids"] = [
            cell_id(ix2, iy2) for ix2, iy2 in _ordered(source_missing_cells)
        ]
    return record


def _missing_cause(status: str) -> str:
    if status == STATUS_OUTSIDE_MEASURED_GRID:
        return "OUTSIDE_MEASURED_GRID"
    if status == STATUS_KNOWN:
        return "KNOWN_OBSTACLE_CELL"
    return "NO_MEASURED_CLEAR_EVIDENCE"


def _halo_category(status: str) -> str:
    if status == STATUS_CLEAR:
        return "KNOWN_CLEAR"
    if status == STATUS_KNOWN:
        return "KNOWN_OBSTACLE"
    return "NOT_PREVIOUSLY_MEASURED"


def _grid_payload(cells, required_cells, extra_cells=()) -> dict:
    ordered = _ordered(set(required_cells) | set(extra_cells))
    ix_min = min(ix for ix, _ in ordered)
    ix_max = max(ix for ix, _ in ordered)
    iy_min = min(iy for _, iy in ordered)
    iy_max = max(iy for _, iy in ordered)
    half = 0.5 * cells.step_m
    return {
        "origin_xy_m": [round(cells.origin_x, 6), round(cells.origin_y, 6)],
        "resolution_m": round(cells.step_m, 6),
        "cell_square_definition": (
            "square of side resolution centred on origin + resolution * (ix, iy)"
        ),
        "measured_grid": {
            "nx": cells.nx,
            "ny": cells.ny,
            "cell_count": len(cells.statuses),
            "coverage_xy_m": [round(value, 6) for value in cells.coverage_bounds],
        },
        "extended_index_bounds": {
            "ix": [ix_min, ix_max],
            "iy": [iy_min, iy_max],
        },
        "extended_coverage_xy_m": [
            round(cells.origin_x + ix_min * cells.step_m - half, 6),
            round(cells.origin_x + ix_max * cells.step_m + half, 6),
            round(cells.origin_y + iy_min * cells.step_m - half, 6),
            round(cells.origin_y + iy_max * cells.step_m + half, 6),
        ],
        "outside_measured_grid_status": STATUS_OUTSIDE_MEASURED_GRID,
        "status_rule": (
            "a cell is missing unless its measured status is exactly "
            "KNOWN_CLEAR_AT_TESTED_QUERY; UNKNOWN, KNOWN_OBSTACLE and cells "
            "outside the measured grid are never treated as clear"
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", default=str(_DEFAULT_OUT))
    parser.add_argument(
        "--corridor-dir", default=str(DEFAULT_CORRIDOR_EVIDENCE_DIR)
    )
    parser.add_argument(
        "--search-dir", default=str(DEFAULT_SEARCH_EVIDENCE_DIR)
    )
    parser.add_argument(
        "--expected-manifest",
        default=None,
        help=(
            "existing capture_manifest.json whose input_evidence SHA256 values "
            "must match the current inputs"
        ),
    )
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    if out_dir.exists() and any(out_dir.iterdir()):
        raise SystemExit(f"refusing to overwrite non-empty directory: {out_dir}")
    out_dir.mkdir(parents=True, exist_ok=True)

    generated_utc = _utc_now()
    inputs = load_inventory_inputs(
        corridor_evidence_dir=args.corridor_dir,
        search_evidence_dir=args.search_dir,
        expected_manifest=args.expected_manifest,
    )
    inventory = required_cells_from_candidates(
        inputs.candidates,
        inputs.footprint,
        inputs.cells,
        sample_step_m=inputs.sample_step_m,
    )
    missing = missing_cells(inventory.cells, inputs.cells)
    halo = build_halo_cells(
        missing, inputs.cells, required_cells=inventory.cells
    )
    regions = connected_missing_regions(missing, inputs.cells)
    region_by_cell = {
        cell: region.region_id for region in regions for cell in region.cells
    }

    exact_missing = frozenset()
    if inputs.exact_center_candidate_id is not None:
        exact_missing = frozenset(
            missing
            & inventory.associations[inputs.exact_center_candidate_id].cells
        )

    digest = geometry_digest(
        inventory.cells, missing, halo.capture_cells, inputs.cells
    )
    summary = summarize_required_region(
        inventory,
        missing,
        halo,
        inputs.cells,
        exact_center_candidate_id=inputs.exact_center_candidate_id,
        exact_center_missing_cells=exact_missing,
        missing_regions=regions,
    )
    input_evidence = inputs.to_metadata()["input_evidence"]

    common = {
        "schema_version": SCHEMA_VERSION,
        "task_id": TASK_ID,
        "generated_utc": generated_utc,
        "read_only": True,
        "offline": True,
        "carla_connection": False,
        "vehicle_motion": False,
        "model_call": False,
        "agent_kernel_change": False,
        "production_planner_change": False,
        "coordinate_frame": (
            "CARLA world frame; metres; yaw degrees counter-clockwise around +z"
        ),
    }

    _write_json(
        out_dir / "required_region_summary.json",
        {
            **common,
            **summary,
            "geometry_digest": digest,
            "input_evidence": input_evidence,
            "scope": (
                "geometric inventory of the 75 existing CAP-12-03-07-03-03B "
                "candidates; not a motion plan and not continuous free-space proof"
            ),
            "limitations": [
                "0.20 m cell squares and 0.10 m pose sampling are discrete evidence",
                "cells outside the CAP-12-03-07-03-03-03A measured grid are UNKNOWN",
                "the inventory does not run CARLA, the model or the production planner",
                "capture cells are a measurement request, not a safety claim",
            ],
        },
    )

    required_records = [
        _cell_record(inputs.cells, inventory, cell)
        for cell in _ordered(inventory.cells)
    ]
    _write_json(
        out_dir / "required_cells.json",
        {
            **common,
            "grid": _grid_payload(inputs.cells, inventory.cells),
            "cell_count": len(required_records),
            "cells": required_records,
        },
    )

    missing_records = []
    for cell in _ordered(missing):
        record = _cell_record(
            inputs.cells,
            inventory,
            cell,
            role="MISSING",
            region_id=region_by_cell[cell],
        )
        record["missing_cause"] = _missing_cause(record["status"])
        missing_records.append(record)
    _write_json(
        out_dir / "missing_cells.json",
        {
            **common,
            "grid": _grid_payload(inputs.cells, inventory.cells),
            "cell_count": len(missing_records),
            "cells": missing_records,
        },
    )

    missing_set = frozenset(missing)
    halo_records = []
    for cell in _ordered(halo.halo_cells):
        ix, iy = cell
        sources = [
            neighbour
            for neighbour in (
                (ix + 1, iy),
                (ix - 1, iy),
                (ix, iy + 1),
                (ix, iy - 1),
            )
            if neighbour in missing_set
        ]
        candidate_ids = sorted(
            {
                candidate_id
                for source in sources
                for candidate_id in inventory.candidates_for_cell(source)
            }
        )
        record = _cell_record(
            inputs.cells,
            inventory,
            cell,
            role="HALO",
            source_missing_cells=sources,
        )
        record["halo_category"] = _halo_category(record["status"])
        record["in_required_region"] = cell in inventory.cells
        record["candidate_ids"] = candidate_ids
        halo_records.append(record)
    _write_json(
        out_dir / "halo_cells.json",
        {
            **common,
            "grid": _grid_payload(
                inputs.cells, inventory.cells, halo.halo_cells
            ),
            "cell_count": len(halo_records),
            "halo": halo.to_metadata(),
            "cells": halo_records,
        },
    )

    capture_records = []
    for cell in _ordered(missing):
        capture_records.append(
            dict(
                _cell_record(
                    inputs.cells,
                    inventory,
                    cell,
                    role="MISSING",
                    region_id=region_by_cell[cell],
                ),
                missing_cause=_missing_cause(
                    cell_status(inputs.cells, cell[0], cell[1])
                ),
            )
        )
    for cell in _ordered(halo.new_capture_cells):
        ix, iy = cell
        sources = [
            neighbour
            for neighbour in (
                (ix + 1, iy),
                (ix - 1, iy),
                (ix, iy + 1),
                (ix, iy - 1),
            )
            if neighbour in missing_set
        ]
        record = _cell_record(
            inputs.cells,
            inventory,
            cell,
            role="HALO",
            source_missing_cells=sources,
        )
        record["halo_category"] = _halo_category(record["status"])
        record["candidate_ids"] = sorted(
            {
                candidate_id
                for source in sources
                for candidate_id in inventory.candidates_for_cell(source)
            }
        )
        capture_records.append(record)

    candidates_payload = [
        association.to_metadata()
        for _, association in sorted(inventory.associations.items())
    ]
    _write_json(
        out_dir / "capture_manifest.json",
        {
            **common,
            "manifest_schema_version": MANIFEST_SCHEMA_VERSION,
            "grid": _grid_payload(
                inputs.cells, inventory.cells, halo.capture_cells
            ),
            "sampling": {
                "sample_step_m": inputs.sample_step_m,
                "method": "existing sample_primitives analytic pose sampling",
                "pose_rule": (
                    "each primitive is split into ceil(length/step) equal "
                    "intervals; candidate joint poses are kept"
                ),
                "source": "CAP-12-03-07-03-03-03B search_config.json",
            },
            "footprint": inputs.footprint.to_metadata(),
            "input_evidence": input_evidence,
            "candidate_count": len(inventory.associations),
            "candidates": candidates_payload,
            "required_cell_ids": [
                cell_id(ix, iy) for ix, iy in _ordered(inventory.cells)
            ],
            "missing_cell_ids": [
                cell_id(ix, iy) for ix, iy in _ordered(missing)
            ],
            "capture_cell_ids": [
                cell_id(ix, iy) for ix, iy in _ordered(halo.capture_cells)
            ],
            "capture_cell_count": len(halo.capture_cells),
            "capture_cells": capture_records,
            "counts": {
                "required_cell_count": len(inventory.cells),
                "known_clear_cell_count": summary["known_clear_cell_count"],
                "missing_cell_count": len(missing),
                "exact_center_missing_cell_count": (
                    None
                    if inputs.exact_center_candidate_id is None
                    else len(exact_missing)
                ),
                "halo_known_clear_cell_count": len(halo.known_clear_cells),
                "halo_not_previously_measured_cell_count": len(
                    halo.not_measured_cells
                ),
                "new_capture_halo_cell_count": len(halo.new_capture_cells),
                "total_capture_cell_count": len(halo.capture_cells),
            },
            "geometry_digest": digest,
            "determinism": (
                "required, missing and capture cell sets and coordinates depend "
                "only on the hashed input evidence and code geometry; generated_utc "
                "is the only run-specific field"
            ),
        },
    )

    print(json.dumps(summary, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
