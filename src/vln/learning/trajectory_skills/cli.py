"""Command line entry point for LEARN-04."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from .analysis import analyze_output
from .ingest import ingest_evidence
from .library import LearnedSkillLibrary
from .pipeline import DEFAULT_OUTPUT, DEFAULT_TRAIN_SCENE, DEFAULT_VALIDATION_SCENE, run_pipeline
from .retrieval import evidence_from_analysis, load_measured_evidence, retrieve
from .schema import read_json


def _cmd_demo(args: argparse.Namespace) -> int:
    report = run_pipeline(
        evidence_root=args.evidence_root,
        output_dir=args.output,
        train_scene=args.train_scene,
        validation_scene=args.validation_scene,
    )
    print(json.dumps(report["summary"], indent=2, ensure_ascii=False, default=str))
    return 0


def _cmd_ingest(args: argparse.Namespace) -> int:
    index = ingest_evidence(args.evidence_root, args.output)
    print(
        json.dumps(
            {
                key: index.get(key)
                for key in (
                    "episode_count",
                    "with_entry_trajectory",
                    "unique_entry_fingerprints",
                    "duplicate_entry_episodes",
                )
            },
            indent=2,
        )
    )
    return 0


def _cmd_analyze(args: argparse.Namespace) -> int:
    summary = analyze_output(args.output)
    print(
        json.dumps(
            {
                key: summary.get(key)
                for key in (
                    "analyzed",
                    "valid",
                    "maneuver_detected",
                    "unique_fingerprints",
                    "label_conflict_episodes",
                )
            },
            indent=2,
        )
    )
    return 0


def _cmd_retrieve(args: argparse.Namespace) -> int:
    library = LearnedSkillLibrary.load(args.library)
    scene = Path(args.scene)
    if scene.exists():
        evidence = load_measured_evidence(
            scene,
            staging_record=args.staging_record,
            staging_key=args.staging_key,
        )
    elif args.analysis:
        analysis = read_json(args.analysis, default={})
        analyses = (analysis or {}).get("analyses") or []
        match = next(
            (item for item in analyses if item.get("episode_id") == args.scene),
            None,
        )
        if match is None:
            raise SystemExit(f"episode {args.scene!r} not found in {args.analysis}")
        evidence = evidence_from_analysis(match)
    else:
        raise SystemExit(
            "--scene must be an existing measured JSON/directory or an episode id "
            "with --analysis supplied"
        )
    result = retrieve(library, evidence)
    print(
        json.dumps(
            {
                "scene_ref": result["scene_ref"],
                "status": result["status"],
                "reasons": result["reasons"],
                "missing_capabilities": result["missing_capabilities"],
                "parameters": (
                    None if result["selected"] is None else result["selected"]["parameters"]
                ),
                "motion_authorized": result["motion_authorized"],
                "blockers": result["blockers"],
            },
            indent=2,
            ensure_ascii=False,
        )
    )
    if args.output:
        Path(args.output).write_text(
            json.dumps(result, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m vln.learning.trajectory_skills",
        description="LEARN-04 trajectory-to-skill learning pipeline",
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    demo = subparsers.add_parser("demo", help="run the complete learning demonstration")
    demo.add_argument("--evidence-root", default="docs/evidence")
    demo.add_argument("--output", default=DEFAULT_OUTPUT)
    demo.add_argument("--train-scene", default=DEFAULT_TRAIN_SCENE)
    demo.add_argument("--validation-scene", default=DEFAULT_VALIDATION_SCENE)
    demo.set_defaults(func=_cmd_demo)

    ingest = subparsers.add_parser("ingest", help="ingest archived episodes only")
    ingest.add_argument("--evidence-root", default="docs/evidence")
    ingest.add_argument("--output", default=DEFAULT_OUTPUT)
    ingest.set_defaults(func=_cmd_ingest)

    analyze = subparsers.add_parser("analyze", help="recompute trajectory analysis")
    analyze.add_argument("--output", default=DEFAULT_OUTPUT)
    analyze.set_defaults(func=_cmd_analyze)

    retrieve_cmd = subparsers.add_parser("retrieve", help="retrieve a learned skill for a scene")
    retrieve_cmd.add_argument("--library", required=True)
    retrieve_cmd.add_argument("--scene", required=True, help="measured JSON/dir or episode id")
    retrieve_cmd.add_argument("--analysis", default=None)
    retrieve_cmd.add_argument(
        "--staging-record",
        default=None,
        help="read-only run JSON containing a measured live ego pose",
    )
    retrieve_cmd.add_argument("--staging-key", default="live_start_pose")
    retrieve_cmd.add_argument("--output", default=None)
    retrieve_cmd.set_defaults(func=_cmd_retrieve)
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())