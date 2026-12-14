#!/usr/bin/env python3
"""CAP-18.01A: multi-scene acquisition integration entry point.

Subcommands:

* ``inventory``  load the machine-readable scene inventory and verify every
  scene against its real geometry sources (no CARLA).
* ``plan``       build the existing ``vln.experiment.campaign.v1`` kernel
  campaign plus the CAP-17 evidence-only tasks and print the exact runnable
  commands. It launches nothing.
* ``ingest``     feed an acquisition output root into the existing LEARN-04
  ``run_mvp`` pipeline (ingest -> discovery -> candidates -> validation).

CAP-18.01A never creates a Kernel session, permit or motion. CAP-18.01B runs
the commands printed by ``plan``.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.acquisition.campaign import (  # noqa: E402
    DEFAULT_EVIDENCE_OUTPUT_ROOT,
    DEFAULT_KERNEL_OUTPUT_ROOT,
    DEFAULT_MAX_KERNEL_RUNS,
    AcquisitionPlanError,
    build_acquisition_plan,
)
from vln.acquisition.learning_ingest import run_learning_pipeline  # noqa: E402
from vln.acquisition.scene_inventory import (  # noqa: E402
    SceneInventoryError,
    load_scene_inventory,
    validate_scene_inventory,
)
from vln.experiment.config import ExperimentConfigError  # noqa: E402
from vln.learning.trajectory_skills.mvp import MvpError  # noqa: E402

DEFAULT_INVENTORY = "configs/cap18_01_scene_inventory.json"
DEFAULT_PLAN_ROOT = "artifacts/cap-18-01/plan"


def _json(payload: Any) -> str:
    return json.dumps(payload, indent=1, ensure_ascii=False, default=str)


def _write_json(path: Path, payload: Any) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(_json(payload) + "\n", encoding="utf-8")
    return path


def _cmd_inventory(args: argparse.Namespace) -> int:
    inventory = load_scene_inventory(
        REPO_ROOT / args.inventory, repo_root=REPO_ROOT
    )
    report = validate_scene_inventory(
        inventory,
        min_distinct=args.min_distinct,
        min_acquisition_ready=args.min_acquisition_ready,
        repo_root=REPO_ROOT,
    )
    if args.json:
        print(_json({"inventory": inventory.to_metadata(), "validation": report}))
    else:
        print(
            _json(
                {
                    "inventory_id": report["inventory_id"],
                    "ok": report["ok"],
                    "issues": report["issues"],
                    "scene_count": report["scene_count"],
                    "usable_count": report["usable_count"],
                    "distinct_geometry_count": report[
                        "distinct_geometry_count"
                    ],
                    "acquisition_ready_count": report[
                        "acquisition_ready_count"
                    ],
                    "geometry_classes": report["geometry_classes"],
                    "pairwise_differences": report[
                        "pairwise_differences"
                    ],
                }
            )
        )
    return 0 if report["ok"] else 5


def _cmd_plan(args: argparse.Namespace) -> int:
    inventory = load_scene_inventory(
        REPO_ROOT / args.inventory, repo_root=REPO_ROOT
    )
    report = validate_scene_inventory(
        inventory, repo_root=REPO_ROOT
    )
    if not report["ok"] and not args.allow_invalid:
        print(
            _json(
                {
                    "status": "INVENTORY_INVALID",
                    "issues": report["issues"],
                }
            )
        )
        return 5
    out_dir = (REPO_ROOT / args.out_dir).resolve()
    plan = build_acquisition_plan(
        inventory,
        campaign_id=args.campaign_id,
        kernel_output_root=args.kernel_output_root,
        evidence_output_root=args.evidence_output_root,
        plan_root=out_dir,
        max_kernel_runs=args.max_kernel_runs,
        repo_root=REPO_ROOT,
    )
    _write_json(out_dir / "inventory_resolved.json", inventory.to_metadata())
    _write_json(out_dir / "inventory_validation.json", report)
    _write_json(out_dir / "executable_campaign.json", plan["kernel_campaign"])
    _write_json(out_dir / "evidence_tasks.json", plan["evidence_tasks"])
    _write_json(out_dir / "acquisition_plan.json", plan)
    if args.json:
        print(_json(plan))
    else:
        summary = dict(plan["summary"])
        summary["out_dir"] = str(out_dir)
        summary["kernel_runner_argv"] = plan["kernel_runner_argv"]
        summary["first_kernel_command"] = (
            plan["kernel_commands"][0]["argv"]
            if plan["kernel_commands"]
            else None
        )
        summary["evidence_command_count"] = len(plan["evidence_tasks"])
        print(_json(summary))
    return 0


def _cmd_ingest(args: argparse.Namespace) -> int:
    result = run_learning_pipeline(
        evidence_root=REPO_ROOT / args.evidence_root,
        runs_root=REPO_ROOT / args.runs_root,
        run_id=args.run_id,
        holdout_scenes=tuple(args.holdout_scene or ()),
        train_scenes=tuple(args.train_scene or ()),
        merge_distance=args.merge_distance,
        repo_root=REPO_ROOT,
    )
    dataset = result.get("dataset") if isinstance(result.get("dataset"), dict) else {}
    cross_scene = (
        result.get("cross_scene")
        if isinstance(result.get("cross_scene"), dict)
        else {}
    )
    compact = {
        "schema": result.get("schema"),
        "run_id": result.get("run_id"),
        "dataset": {
            "status": dataset.get("dataset_status"),
            "episode_count": dataset.get("episode_count"),
            "train_scenes": dataset.get("train", {}).get("scene_ids"),
            "holdout_scenes": dataset.get("holdout", {}).get("scene_ids"),
            "leakage_checks": dataset.get("leakage_checks"),
        },
        "discovery": result.get("discovery"),
        "contracts": result.get("contracts"),
        "contract_validation": result.get("contract_validation"),
        "cross_scene": {
            "status": cross_scene.get("dataset_status"),
            "status_counts": cross_scene.get("status_counts"),
        },
        "registry": result.get("registry"),
        "completed_stages": result.get("completed_stages"),
        "artifacts": result.get("artifacts"),
    }
    print(_json(compact))
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)

    inventory = subparsers.add_parser(
        "inventory", help="verify the multi-scene inventory"
    )
    inventory.add_argument("--inventory", default=DEFAULT_INVENTORY)
    inventory.add_argument("--min-distinct", type=int, default=3)
    inventory.add_argument("--min-acquisition-ready", type=int, default=3)
    inventory.add_argument("--json", action="store_true")
    inventory.set_defaults(handler=_cmd_inventory)

    plan = subparsers.add_parser(
        "plan", help="build the kernel campaign and evidence task plan"
    )
    plan.add_argument("--inventory", default=DEFAULT_INVENTORY)
    plan.add_argument("--campaign-id", default="cap18-01-kernel-acquisition")
    plan.add_argument(
        "--kernel-output-root", default=DEFAULT_KERNEL_OUTPUT_ROOT
    )
    plan.add_argument(
        "--evidence-output-root", default=DEFAULT_EVIDENCE_OUTPUT_ROOT
    )
    plan.add_argument("--out-dir", default=DEFAULT_PLAN_ROOT)
    plan.add_argument(
        "--max-kernel-runs", type=int, default=DEFAULT_MAX_KERNEL_RUNS
    )
    plan.add_argument("--allow-invalid", action="store_true")
    plan.add_argument("--json", action="store_true")
    plan.set_defaults(handler=_cmd_plan)

    ingest = subparsers.add_parser(
        "ingest", help="run the existing LEARN-04 MVP over archived episodes"
    )
    ingest.add_argument("--evidence-root", required=True)
    ingest.add_argument("--runs-root", default="artifacts/cap-18-01/learning")
    ingest.add_argument("--run-id", default=None)
    ingest.add_argument("--holdout-scene", action="append", default=[])
    ingest.add_argument("--train-scene", action="append", default=[])
    ingest.add_argument("--merge-distance", type=float, default=0.30)
    ingest.set_defaults(handler=_cmd_ingest)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return args.handler(args)
    except (
        SceneInventoryError,
        AcquisitionPlanError,
        ExperimentConfigError,
        MvpError,
    ) as error:
        print(
            _json(
                {
                    "status": "FAILED",
                    "error": f"{type(error).__name__}: {error}",
                }
            )
        )
        return 5


if __name__ == "__main__":
    raise SystemExit(main())