#!/usr/bin/env python3
"""Build the LEARN-03 Occupancy SFT dataset from LEARN-01/02 artifacts."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.learning.occupancy_sft_dataset import (  # noqa: E402
    build_dataset,
    validate_dataset,
    write_identity,
    write_stats,
)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--source-dir",
        default=str(REPO_ROOT / "docs/learning/learn-01-occupancy-v1"),
    )
    parser.add_argument(
        "--r1-dir",
        default=str(REPO_ROOT / "docs/learning/learn-02-occupancy-sft-r1"),
    )
    parser.add_argument(
        "--output-dir",
        default=str(REPO_ROOT / "docs/learning/learn-03-occupancy-sft-v1"),
    )
    parser.add_argument("--sample-limit", type=int, default=None)
    parser.add_argument("--no-decode", action="store_true")
    args = parser.parse_args(argv)

    source_dir = Path(args.source_dir)
    r1_dir = Path(args.r1_dir)
    output_dir = Path(args.output_dir)
    build = build_dataset(REPO_ROOT, source_dir, r1_dir, output_dir)
    validation = validate_dataset(
        output_dir,
        REPO_ROOT,
        sample_limit=args.sample_limit,
        decode_images=not args.no_decode,
    )
    (output_dir / "validation_report.json").write_text(
        json.dumps(validation, ensure_ascii=False, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    stats = write_stats(output_dir, build, validation, source_dir, REPO_ROOT)
    identity = write_identity(output_dir)
    summary = {
        "output": str(output_dir),
        "canonical_samples": stats["canonical_samples"],
        "sft_samples": stats["sft_samples"],
        "split_counts": stats["split_counts"],
        "split_role_counts": stats["split_role_counts"],
        "target_gt_counts": stats["target_gt_counts"],
        "sft_target_gt_counts": stats["sft_target_gt_counts"],
        "validation_status_counts": stats["validation_status_counts"],
        "validation_ok": validation["ok"],
        "validation_checks": validation["checks"],
        "files": len(identity["files_sha256"]),
    }
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if validation["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
