#!/usr/bin/env python3
"""Build the LEARN-02-01 R1 physical-scene isolation manifest."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.learning.r1_manifest import write_r1_manifest  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--dataset-dir",
        default=str(REPO_ROOT / "docs/learning/learn-01-occupancy-v1"),
    )
    parser.add_argument(
        "--output",
        default=str(REPO_ROOT / "docs/learning/learn-02-occupancy-sft-r1"),
    )
    args = parser.parse_args(argv)
    payload = write_r1_manifest(
        Path(args.dataset_dir), Path(args.output), REPO_ROOT
    )
    summary = {
        "output": args.output,
        "role_counts": payload["manifest"]["actual_role_counts"],
        "checks_ok": payload["manifest"]["checks"]["ok"],
        "checks_errors": payload["manifest"]["checks"]["errors"],
        "training_label_distribution": payload["manifest"][
            "training_label_distribution"
        ],
    }
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if summary["checks_ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
