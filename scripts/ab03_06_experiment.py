#!/usr/bin/env python
"""AB-03-06: run and summarize one automated CARLA parking experiment.

The ``run`` command launches the existing production entry
(``scripts/cap130102_graph_parking.py --live-planning``) in one process. Every
motion still goes through the single Agent-Kernel session and the existing
production stage runners. This script only prepares the configuration,
enforces the experiment timeout, and archives success, refusal, SAFE_STOP,
timeout and process failure as an episode.

Examples::

    python scripts/ab03_06_experiment.py run \
        --config configs/ab03_06_w7_yaw90.json

    python scripts/ab03_06_experiment.py run \
        --config configs/ab03_06_w7_yaw90.json --dry-run

    python scripts/ab03_06_experiment.py summarize --root artifacts/ab03-06
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import replace
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from vln.experiment import (  # noqa: E402
    CampaignRunner,
    ExperimentCampaign,
    ExperimentConfig,
    ExperimentConfigError,
    ExperimentIdConflict,
    ExperimentPaths,
    ExperimentRunner,
    build_production_command,
    compare_episodes,
    load_json,
    write_experiment_summary,
)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)

    run_parser = subparsers.add_parser("run", help="run one experiment or a campaign")
    source = run_parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--config")
    source.add_argument(
        "--campaign",
        help="campaign config listing several independent acquisition tasks",
    )
    run_parser.add_argument(
        "--output-root",
        default=None,
        help="override the config output_root for this invocation",
    )
    run_parser.add_argument(
        "--dry-run",
        action="store_true",
        help="resolve and print the production command; no directory or process is created",
    )

    summarize_parser = subparsers.add_parser(
        "summarize", help="summarize experiment episodes under a root"
    )
    summarize_parser.add_argument("--root", required=True)

    show_parser = subparsers.add_parser("show", help="print one episode")
    show_parser.add_argument("--episode", required=True)

    compare_parser = subparsers.add_parser(
        "compare", help="show which recorded dimensions differ between two episodes"
    )
    compare_parser.add_argument("--baseline", required=True)
    compare_parser.add_argument("--candidate", required=True)

    args = parser.parse_args(argv)
    try:
        if args.command == "run":
            return _run(args)
        if args.command == "summarize":
            path = write_experiment_summary(args.root)
            summary = load_json(path, default={})
            print(
                json.dumps(
                    {
                        "summary": str(path),
                        "experiment_count": summary.get("experiment_count"),
                        "counts": summary.get("counts"),
                        "rates": summary.get("rates"),
                    },
                    indent=2,
                    ensure_ascii=False,
                )
            )
            return 0
        if args.command == "show":
            episode = load_json(args.episode, default=None)
            if not isinstance(episode, dict):
                print(json.dumps({"error": f"episode not found or invalid: {args.episode}"}))
                return 2
            print(
                json.dumps(
                    {
                        "experiment_id": episode.get("experiment_id"),
                        "terminal_state": episode.get("terminal_state"),
                        "termination": episode.get("termination"),
                        "last_completed_stage": episode.get("last_completed_stage"),
                        "flags": episode.get("flags"),
                        "duration_s": episode.get("duration_s"),
                        "token_usage": (episode.get("model") or {}).get("token_usage"),
                        "path": str(args.episode),
                    },
                    indent=2,
                    ensure_ascii=False,
                )
            )
            return 0
        if args.command == "compare":
            baseline = load_json(args.baseline, default=None)
            candidate = load_json(args.candidate, default=None)
            if not isinstance(baseline, dict) or not isinstance(candidate, dict):
                print(json.dumps({"error": "both episodes must be valid JSON"}))
                return 2
            print(json.dumps(compare_episodes(baseline, candidate), indent=2, ensure_ascii=False))
            return 0
    except ExperimentIdConflict as error:
        print(json.dumps({"error": str(error)}), file=sys.stderr)
        return 2
    except ExperimentConfigError as error:
        print(json.dumps({"config_error": str(error)}), file=sys.stderr)
        return 2
    return 2


def _run(args: argparse.Namespace) -> int:
    if args.campaign:
        return _run_campaign(args)
    config = ExperimentConfig.from_path(args.config, repo_root=REPO_ROOT)
    if args.output_root:
        config = replace(config, output_root=Path(args.output_root).resolve())
    if args.dry_run:
        experiment_id = config.experiment_ids()[0]
        paths = ExperimentPaths(
            experiment_id=experiment_id,
            root=config.output_root / experiment_id,
        )
        command = build_production_command(config, paths, experiment_id)
        print(
            json.dumps(
                {
                    "dry_run": True,
                    "experiment_id": experiment_id,
                    "output_dir": str(paths.root),
                    "command": command.to_dict(),
                    "preflight_problems": list(config.preflight_problems()),
                },
                indent=2,
                ensure_ascii=False,
            )
        )
        return 0 if not config.preflight_problems() else 2

    runner = ExperimentRunner(config, repo_root=REPO_ROOT)
    runs = runner.run_all()
    summary_path = config.output_root / "experiment_summary.json"
    print(
        json.dumps(
            {
                "runs": [
                    {
                        "experiment_id": run.experiment_id,
                        "terminal_state": run.terminal_state,
                        "parking_completed": run.parking_completed,
                        "termination_stage": run.episode.get("termination_stage"),
                        "termination_reason": run.episode.get("termination_reason"),
                        "episode": str(run.paths.episode),
                        "report": str(run.paths.report_json),
                    }
                    for run in runs
                ],
                "summary": str(summary_path),
            },
            indent=2,
            ensure_ascii=False,
        )
    )
    return 0 if all(run.parking_completed for run in runs) else 3


def _run_campaign(args: argparse.Namespace) -> int:
    campaign = ExperimentCampaign.from_path(args.campaign, repo_root=REPO_ROOT)
    if args.output_root:
        campaign = replace(campaign, output_root=Path(args.output_root).resolve())
    if args.dry_run:
        rows = []
        problems: list[str] = []
        for task in campaign.tasks:
            for experiment_id in task.config.experiment_ids():
                paths = ExperimentPaths(
                    experiment_id=experiment_id,
                    root=task.config.output_root / experiment_id,
                )
                command = build_production_command(task.config, paths, experiment_id)
                problems.extend(task.config.preflight_problems())
                rows.append(
                    {
                        "task_id": task.task_id,
                        "experiment_id": experiment_id,
                        "output_dir": str(paths.root),
                        "scenario_config": str(task.config.scenario_config),
                        "target_bay": task.config.scenario.target_bay,
                        "start_node": task.config.scenario.start_node,
                        "command": command.to_dict(),
                    }
                )
        print(
            json.dumps(
                {
                    "dry_run": True,
                    "campaign_id": campaign.campaign_id,
                    "learning_ingest_root": str(campaign.learning_ingest_root),
                    "tasks": rows,
                    "preflight_problems": problems,
                },
                indent=2,
                ensure_ascii=False,
            )
        )
        return 0 if not problems else 2

    runs = CampaignRunner(campaign, repo_root=REPO_ROOT).run_all()
    summary_path = campaign.output_root / "campaign_summary.json"
    print(
        json.dumps(
            {
                "campaign_id": campaign.campaign_id,
                "learning_ingest_root": str(campaign.learning_ingest_root),
                "runs": [
                    {
                        "task_id": run.task_id,
                        "experiment_id": run.experiment_id,
                        "episode_id": run.episode_id,
                        "terminal_state": run.terminal_state,
                        "parking_completed": run.parking_completed,
                        "episode": str(run.paths.episode),
                        "production_dir": str(run.paths.production),
                    }
                    for run in runs
                ],
                "summary": str(summary_path),
            },
            indent=2,
            ensure_ascii=False,
        )
    )
    return 0 if all(run.parking_completed for run in runs) else 3


if __name__ == "__main__":
    raise SystemExit(main())