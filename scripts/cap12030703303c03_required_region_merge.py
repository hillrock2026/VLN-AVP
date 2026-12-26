#!/usr/bin/env python3
"""CAP-12-03-07-03-03-03C-03 required-region evidence merge.

The default mode is an offline dry-run: it reads and validates every required
input, performs the merge in memory and prints the resulting statistics without
writing evidence. ``--execute`` writes the merged evidence to ``--out-dir``.
A non-empty output directory is never overwritten.

No CARLA connection, world tick, actor operation, Taichu call or connector
search is performed by this script.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[1]
if str(_REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT / "src"))

from vln.carla.north_w6_required_region_merge import (
    DEFAULT_CAPTURE_DIR,
    DEFAULT_CORRIDOR_DIR,
    DEFAULT_INVENTORY_DIR,
    DEFAULT_MERGE_OUT_DIR,
    DEFAULT_REASSESSMENT_DIR,
    MERGE_RULE_ID,
    MERGE_SCHEMA_VERSION,
    TASK_ID,
    merge_required_region_evidence,
    merged_grid_metadata,
    write_merged_evidence,
)


def _summary_payload(result, out_dir: Path, *, execute: bool) -> dict:
    return {
        "task_id": TASK_ID,
        "merge_schema_version": MERGE_SCHEMA_VERSION,
        "merge_rule_id": MERGE_RULE_ID,
        "mode": "execute" if execute else "dry_run",
        "grid": merged_grid_metadata(),
        "source_cell_counts": {
            "03a": sum(
                1
                for cell in result.cells
                for source in cell.sources
                if source.source_key == "03a"
            ),
            "c02": result.capture_cell_count,
        },
        "merged_status_counts": {
            status: count for status, count in sorted(result.counts.items())
        },
        "merged_cell_count": len(result.cells),
        "gap_cell_count": result.gap_cell_count,
        "overlap_cell_count": result.overlap_cell_count,
        "conflict_cell_count": result.conflict_cell_count,
        "historical_clear_halo_control_count": result.historical_control_count,
        "historical_controls_used_as_c02_source": (
            result.historical_controls_used_as_c02_source
        ),
        "content_digest": result.content_digest,
        "c01_manifest_sha256": result.c01_manifest_sha256,
        "input_count": len(result.inputs),
        "out_dir": str(out_dir),
        "out_dir_exists": out_dir.exists(),
        "out_dir_non_empty": out_dir.exists() and any(out_dir.iterdir()),
        "connector_search_executed": False,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Merge CAP-12-03-07-03-03-03A corridor evidence with the "
            "CAP-12-03-07-03-03-03C-02 required-region capture."
        )
    )
    parser.add_argument(
        "--corridor-dir",
        default=str(DEFAULT_CORRIDOR_DIR),
        help="03A corridor evidence directory",
    )
    parser.add_argument(
        "--inventory-dir",
        default=str(DEFAULT_INVENTORY_DIR),
        help="C01 required-region inventory directory",
    )
    parser.add_argument(
        "--capture-dir",
        default=str(DEFAULT_CAPTURE_DIR),
        help="C02 required-region capture directory",
    )
    parser.add_argument(
        "--reassessment-dir",
        default=str(DEFAULT_REASSESSMENT_DIR),
        help="w6 reassessment evidence directory used by the C01 validator",
    )
    parser.add_argument(
        "--out-dir",
        default=str(DEFAULT_MERGE_OUT_DIR),
        help="merged evidence output directory (must be empty or absent)",
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="write the merged evidence; without this flag only validate",
    )
    args = parser.parse_args(argv)
    out_dir = Path(args.out_dir)

    try:
        result = merge_required_region_evidence(
            corridor_dir=args.corridor_dir,
            inventory_dir=args.inventory_dir,
            capture_dir=args.capture_dir,
            reassessment_dir=args.reassessment_dir,
        )
        if args.execute:
            manifest = write_merged_evidence(result, out_dir)
            report = _summary_payload(result, out_dir, execute=True)
            report["outputs"] = manifest["outputs"]
        else:
            report = _summary_payload(result, out_dir, execute=False)
    except (FileNotFoundError, FileExistsError, ValueError, RuntimeError) as error:
        print(f"{TASK_ID} failed: {error}", file=sys.stderr)
        return 1
    print(json.dumps(report, ensure_ascii=False, indent=2, sort_keys=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
