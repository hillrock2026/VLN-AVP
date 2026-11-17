#!/usr/bin/env python3
"""Validate an existing LEARN-03 Occupancy SFT dataset."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.learning.occupancy_sft_dataset import validate_dataset, write_identity  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output-dir",
        default=str(REPO_ROOT / "docs/learning/learn-03-occupancy-sft-v1"),
    )
    parser.add_argument("--sample-limit", type=int, default=None)
    parser.add_argument("--no-decode", action="store_true")
    args = parser.parse_args(argv)
    output_dir = Path(args.output_dir)
    report = validate_dataset(
        output_dir,
        REPO_ROOT,
        sample_limit=args.sample_limit,
        decode_images=not args.no_decode,
    )
    if args.sample_limit is None:
        (output_dir / "validation_report.json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        write_identity(output_dir)
    print(
        json.dumps(
            {
                "dataset": str(output_dir),
                "ok": report["ok"],
                "status_counts": report["status_counts"],
                "model_ready_samples": report["model_ready_samples"],
                "checks": report["checks"],
            },
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
