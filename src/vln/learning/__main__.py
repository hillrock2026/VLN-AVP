"""Command line entry point: ``python -m vln.learning``."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .occupancy_dataset import build_dataset, compute_stats, write_dataset
from .occupancy_validator import summarize_dataset, validate_dataset


def _cmd_build(args: argparse.Namespace) -> int:
    evidence_root = Path(args.evidence_root).resolve()
    output = Path(args.output).resolve()
    result = build_dataset(
        evidence_root,
        split_seed=args.split_seed,
        split_strategy=args.split_strategy,
        episode_filter=args.episode,
    )
    stats = compute_stats(result)
    stats = write_dataset(
        result,
        output,
        evidence_root=evidence_root,
        stats=stats,
    )
    summary = {
        "output": str(output),
        "samples": stats["samples_total"],
        "episodes_scanned": stats["episodes_scanned"],
        "episodes_extracted": stats["episodes_extracted"],
        "gt_occupancy_counts": stats["gt_occupancy_counts"],
        "train_eligibility_counts": stats["train_eligibility_counts"],
        "split_counts": stats["split_counts"],
        "split_sufficiency": stats["split_sufficiency"],
        "excluded_records": stats["excluded_records"],
        "warnings": len(stats["warnings"]),
    }
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    if stats["warnings"]:
        print(
            f"warning: {len(stats['warnings'])} schema/duplicate warnings; "
            f"see {output / 'stats.json'}",
            file=sys.stderr,
        )
    return 0


def _cmd_validate(args: argparse.Namespace) -> int:
    report = validate_dataset(Path(args.dataset).resolve())
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report["ok"] else 1


def _cmd_stats(args: argparse.Namespace) -> int:
    print(
        json.dumps(
            summarize_dataset(Path(args.dataset).resolve()),
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m vln.learning",
        description="LEARN-01 adjacent parking occupancy dataset tools",
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    build = subparsers.add_parser("build", help="build the JSONL dataset")
    build.add_argument("--evidence-root", default="docs/evidence")
    build.add_argument("--output", required=True)
    build.add_argument(
        "--episode",
        action="append",
        default=[],
        help="episode id / directory name / absolute path (repeatable)",
    )
    build.add_argument("--split-seed", default="learn01-v1")
    build.add_argument(
        "--split-strategy",
        choices=("family", "episode"),
        default="family",
        help="grouping unit for leak-free splits",
    )
    build.set_defaults(func=_cmd_build)

    validate = subparsers.add_parser("validate", help="validate a JSONL dataset")
    validate.add_argument("--dataset", required=True)
    validate.set_defaults(func=_cmd_validate)

    stats = subparsers.add_parser("stats", help="summarise a JSONL dataset")
    stats.add_argument("--dataset", required=True)
    stats.set_defaults(func=_cmd_stats)
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
