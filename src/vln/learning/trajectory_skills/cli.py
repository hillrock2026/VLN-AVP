"""Command line entry point for LEARN-04."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from .analysis import analyze_output
from .behavior_discovery import DEFAULT_MERGE_DISTANCE, run_behavior_discovery
from .candidate_generation import CandidateGenerationError, generate_contract_candidates
from .contract_validation import ContractValidationError, validate_contract_candidates
from .features import CanonicalDataError
from .ingest import ingest_canonical, ingest_evidence
from .library import LearnedSkillLibrary
from .mvp import DEFAULT_RUNS_ROOT, MvpError, run_mvp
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


def _cmd_ingest_canonical(args: argparse.Namespace) -> int:
    index = ingest_canonical(args.evidence_root, args.output)
    print(
        json.dumps(
            {
                key: index.get(key)
                for key in (
                    "episode_count",
                    "behavior_segment_count",
                    "motion_transaction_count",
                    "raw_record_count",
                    "unique_source_record_count",
                    "duplicate_record_count",
                    "behavior_totals",
                    "duplicate_behavior_segments",
                )
            },
            indent=2,
            ensure_ascii=False,
        )
    )
    return 0


def _cmd_discover_skills(args: argparse.Namespace) -> int:
    from .behavior_discovery import DiscoveryInputError

    try:
        result = run_behavior_discovery(
            args.input,
            args.output,
            merge_distance=args.merge_distance,
        )
    except (CanonicalDataError, DiscoveryInputError, OSError, ValueError) as exc:
        raise SystemExit(f"discover-skills failed: {exc}")
    print(
        json.dumps(
            {
                "output_root": result["output_root"],
                "paths": result["paths"],
                "episode_count": result["summary"]["episode_count"],
                "behavior_feature_count": result["summary"]["behavior_feature_count"],
                "cluster_count": result["summary"]["cluster_count"],
                "candidate_count": result["summary"]["candidate_count"],
                "candidate_status_counts": result["summary"]["candidate_status_counts"],
                "limitations": result["limitations"],
            },
            indent=2,
            ensure_ascii=False,
        )
    )
    return 0


def _cmd_generate_skill_candidates(args: argparse.Namespace) -> int:
    try:
        result = generate_contract_candidates(args.input, args.output)
    except (CandidateGenerationError, OSError, ValueError) as exc:
        raise SystemExit(f"generate-skill-candidates failed: {exc}")
    print(
        json.dumps(
            {
                "output_root": result["output_root"],
                "paths": result["paths"],
                "summary": result["summary"],
            },
            indent=2,
            ensure_ascii=False,
        )
    )
    return 0


def _cmd_validate_skill_candidates(args: argparse.Namespace) -> int:
    try:
        result = validate_contract_candidates(args.input, args.output)
    except (ContractValidationError, OSError, ValueError) as exc:
        raise SystemExit(f"validate-skill-candidates failed: {exc}")
    print(
        json.dumps(
            {
                "output_root": result["output_root"],
                "paths": result["paths"],
                "summary": result["summary"],
            },
            indent=2,
            ensure_ascii=False,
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


def _cmd_mvp(args: argparse.Namespace) -> int:
    try:
        summary = run_mvp(
            evidence_root=args.evidence_root,
            explicit_episode_roots=args.episode_root,
            canonical_root=args.canonical_root,
            runs_root=args.runs_root,
            run_id=args.run_id,
            holdout_scenes=args.holdout_scene,
            train_scenes=args.train_scene,
            merge_distance=args.merge_distance,
            stage=args.stage,
            retrieve_scene=args.retrieve_scene,
            retrieve_behaviors=args.retrieve_behavior,
            require_real_episodes=not args.allow_synthetic,
        )
    except MvpError as exc:
        print(json.dumps({"status": "FAILED", "error": str(exc)}, ensure_ascii=False, indent=2))
        return 2
    print(
        json.dumps(
            {
                "run_id": summary["run_id"],
                "completed_stages": summary["completed_stages"],
                "dataset": summary["dataset"],
                "discovery": summary["discovery"],
                "contracts": summary["contracts"],
                "contract_validation": summary["contract_validation"],
                "cross_scene": summary["cross_scene"],
                "registry": summary["registry"],
                "retrieval": summary["retrieval"],
                "artifacts": summary["artifacts"],
            },
            ensure_ascii=False,
            indent=2,
        )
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

    ingest_canonical = subparsers.add_parser(
        "ingest-canonical",
        help="normalize episodes into canonical multi-behavior segments (CAP-LEARN-02-03)",
    )
    ingest_canonical.add_argument("--evidence-root", default="docs/evidence")
    ingest_canonical.add_argument("--output", default=DEFAULT_OUTPUT)
    ingest_canonical.set_defaults(func=_cmd_ingest_canonical)

    discover_skills = subparsers.add_parser(
        "discover-skills",
        help="extract behavior features and discover skill candidates (CAP-LEARN-02-04-01)",
    )
    discover_skills.add_argument(
        "--input",
        required=True,
        help="canonical root containing index.json, episodes/ and trajectories/",
    )
    discover_skills.add_argument(
        "--output",
        required=True,
        help="output root for features.json, discovery.json and candidates.json",
    )
    discover_skills.add_argument(
        "--merge-distance",
        type=float,
        default=DEFAULT_MERGE_DISTANCE,
        help="complete-linkage threshold on the normalized distance (default: %(default)s)",
    )
    discover_skills.set_defaults(func=_cmd_discover_skills)

    generate_candidates = subparsers.add_parser(
        "generate-skill-candidates",
        help="generate evidence-only Skill Contract candidates (CAP-LEARN-02-04-02-01)",
    )
    generate_candidates.add_argument(
        "--input",
        required=True,
        help="CAP-LEARN-02-04-01 artifact root (features/discovery/candidates JSON)",
    )
    generate_candidates.add_argument(
        "--output",
        required=True,
        help="output root for contract_candidates.json and the generation report",
    )
    generate_candidates.set_defaults(func=_cmd_generate_skill_candidates)

    validate_candidates = subparsers.add_parser(
        "validate-skill-candidates",
        help="validate contract candidates with the real SkillGraphValidator (CAP-LEARN-02-04-02-02)",
    )
    validate_candidates.add_argument(
        "--input",
        required=True,
        help="CAP-LEARN-02-04-02-01 artifact root containing contract_candidates.json",
    )
    validate_candidates.add_argument(
        "--output",
        required=True,
        help="output root for candidate_validation.json and validation_report.json",
    )
    validate_candidates.set_defaults(func=_cmd_validate_skill_candidates)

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

    mvp = subparsers.add_parser(
        "mvp",
        help="run the minimal cross-scene learning loop (CAP-LEARN-02-05-MVP)",
    )
    mvp.add_argument("--evidence-root", default="docs/evidence")
    mvp.add_argument(
        "--episode-root",
        action="append",
        default=[],
        help="explicit real episode root (repeatable; for archives without episode.json)",
    )
    mvp.add_argument(
        "--canonical-root",
        default=None,
        help="use an existing canonical root instead of normalizing evidence",
    )
    mvp.add_argument("--runs-root", default=DEFAULT_RUNS_ROOT)
    mvp.add_argument("--run-id", default=None)
    mvp.add_argument(
        "--holdout-scene",
        action="append",
        default=[],
        help="scene id held out for cross-scene validation (repeatable)",
    )
    mvp.add_argument(
        "--train-scene",
        action="append",
        default=[],
        help="scene id used for discovery (repeatable; default all other scenes)",
    )
    mvp.add_argument("--merge-distance", type=float, default=0.30)
    mvp.add_argument(
        "--stage",
        choices=(
            "all",
            "canonical",
            "discover",
            "contracts",
            "validate",
            "cross-scene",
            "registry",
            "retrieve",
        ),
        default="all",
    )
    mvp.add_argument("--retrieve-scene", default=None)
    mvp.add_argument("--retrieve-behavior", action="append", default=[])
    mvp.add_argument(
        "--allow-synthetic",
        action="store_true",
        help="allow synthetic/test fixture episodes (debug and tests only)",
    )
    mvp.set_defaults(func=_cmd_mvp)
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())