#!/usr/bin/env python3
"""CAP-16-02-03-02A-03A offline steering-response analysis and preparation.

Three subcommands, all offline. None imports ``carla``, opens a socket, creates
a Kernel session/permit or moves a vehicle:

    analyze             read existing kernel_bridge_transactions.jsonl and write
                        a self-describing steering-response report;
    prepare-experiment  write a bounded steering-experiment specification
                        (declaration only; auto_execute=False);
    readiness           print the grounded production-capability assessment.

Examples::

    python scripts/cap16_02_03_02a03a_steering_response.py analyze \\
        --input docs/evidence --output /tmp/steering_report.json

    python scripts/cap16_02_03_02a03a_steering_response.py prepare-experiment \\
        --output configs/cap16_02_03_02a03a_experiment.json

    python scripts/cap16_02_03_02a03a_steering_response.py readiness

Exit codes: 0 success, 2 invalid input / spec, 3 analysis found no usable
paired telemetry (the report is still written).
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla import steering_experiment  # noqa: E402
from vln.carla import steering_experiment_runtime  # noqa: E402
from vln.carla import steering_response_analysis as analysis  # noqa: E402


def _write_json(payload: dict, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )


def _config_from_args(args: argparse.Namespace) -> analysis.AnalysisConfig:
    return analysis.AnalysisConfig(
        stationary_speed_mps=args.stationary_speed_mps,
        near_zero_speed_mps=args.near_zero_speed_mps,
        steer_zero_tol=args.steer_zero_tol,
        max_yaw_step_deg=args.max_yaw_step_deg,
        expected_frame_step=args.expected_frame_step,
        min_trial_samples=args.min_trial_samples,
        include_samples=not args.omit_samples,
    )


def _print_analysis_summary(report: dict) -> None:
    evidence = report["evidence"]
    conclusions = report["conclusions"]
    samples = report["samples"]
    print(f"status: {conclusions['status']}")
    print(
        "transactions: "
        f"{evidence['transaction_count']} "
        f"(telemetry-configured: "
        f"{evidence['transactions_with_telemetry_configuration']})"
    )
    print(
        f"records: {evidence['records_total']} "
        f"paired: {evidence['paired_records']} "
        f"legacy-unpaired: {evidence['legacy_unpaired_records']} "
        f"safety-stop-no-command: {evidence['safety_stop_no_command_records']}"
    )
    print(
        f"usable primary samples: {samples['usable_primary']} "
        f"(valid {samples['valid']}, partial {samples['partial']}, "
        f"invalid {samples['invalid']})"
    )
    print(
        "configuration hashes: "
        f"{len(evidence['configuration_hashes'])} "
        f"(missing: {evidence['transactions_missing_configuration_hash']})"
    )
    coverage = report["analysis"]["coverage"]
    print(
        f"coverage: {coverage['covered_cells']}/{coverage['total_cells']} cells, "
        f"unknown cells {len(coverage['unknown_cells'])}"
    )
    for statement in conclusions["statements"]:
        print(f"- {statement}")


def _cmd_analyze(args: argparse.Namespace) -> int:
    try:
        config = _config_from_args(args)
        report = analysis.analyze_paths(args.input, config=config)
    except (TypeError, ValueError) as error:
        print(f"invalid analysis configuration: {error}", file=sys.stderr)
        return 2
    output = Path(args.output)
    _write_json(report, output)
    _print_analysis_summary(report)
    print(f"report: {output}")
    if report["conclusions"]["status"] != "AVAILABLE":
        return 3
    return 0


def _cmd_prepare_experiment(args: argparse.Namespace) -> int:
    try:
        provenance: dict = {
            "source": args.source,
            "generated_by": "cap16_02_03_02a03a_steering_response",
        }
        if args.analysis:
            analysis_payload = json.loads(
                Path(args.analysis).read_text(encoding="utf-8")
            )
            if not isinstance(analysis_payload, dict):
                print("--analysis must point to a report JSON object", file=sys.stderr)
                return 2
            spec = steering_experiment.build_spec_from_analysis(
                analysis_payload,
                spec_id=args.spec_id,
                dt_s=args.dt_s,
                max_steps=args.max_steps,
            )
            provenance["analysis_status"] = (
                analysis_payload.get("conclusions", {}).get("status")
            )
        else:
            spec = steering_experiment.build_default_spec(
                spec_id=args.spec_id,
                dt_s=args.dt_s,
                provenance=provenance,
            )
        output = Path(args.output)
        payload = steering_experiment.write_spec(spec, output)
    except (ValueError, OSError, json.JSONDecodeError) as error:
        print(f"experiment preparation failed: {error}", file=sys.stderr)
        return 2

    totals = payload["totals"]
    print(f"spec: {output}")
    print(
        f"steps: {totals['step_count']} "
        f"total sim: {totals['max_total_sim_seconds']} s "
        f"total distance: {totals['max_total_distance_m']} m "
        f"max |steer|: {totals['max_abs_steer']} "
        f"max speed cap: {totals['max_speed_cap_mps']} m/s"
    )
    print("auto_execute: False (declaration only; no session/permit/motion)")
    if args.print_plan:
        plan = steering_experiment.plan_dry_run(spec)
        print(json.dumps(plan, indent=2))
    return 0


def _cmd_readiness(args: argparse.Namespace) -> int:
    payload = steering_experiment.assess_production_readiness()
    payload["authorization_contract"] = (
        steering_experiment_runtime.assess_authorization_contract()
    )
    if args.output:
        _write_json(payload, Path(args.output))
        print(f"readiness: {args.output}")
    else:
        print(json.dumps(payload, indent=2, ensure_ascii=False))
    return 0


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Offline steering-response analysis and bounded experiment "
            "preparation (no CARLA, no session, no motion)."
        )
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    analyze = subparsers.add_parser(
        "analyze", help="analyze existing transaction JSONL files"
    )
    analyze.add_argument(
        "--input",
        nargs="+",
        required=True,
        help="transaction JSONL file(s) or directory (recurses for "
        "kernel_bridge_transactions.jsonl)",
    )
    analyze.add_argument("--output", required=True, help="report JSON path")
    analyze.add_argument(
        "--omit-samples",
        action="store_true",
        help="omit the per-sample records (aggregates are still written)",
    )
    analyze.add_argument(
        "--stationary-speed-mps", type=float, default=0.02
    )
    analyze.add_argument("--near-zero-speed-mps", type=float, default=0.10)
    analyze.add_argument("--steer-zero-tol", type=float, default=0.01)
    analyze.add_argument("--max-yaw-step-deg", type=float, default=45.0)
    analyze.add_argument("--expected-frame-step", type=int, default=1)
    analyze.add_argument("--min-trial-samples", type=int, default=2)
    analyze.set_defaults(func=_cmd_analyze)

    prepare = subparsers.add_parser(
        "prepare-experiment",
        help="write a bounded experiment specification (not executed)",
    )
    prepare.add_argument("--output", required=True, help="spec JSON path")
    prepare.add_argument(
        "--analysis",
        help="optional analysis report used to target UNKNOWN coverage cells",
    )
    prepare.add_argument(
        "--spec-id", default="cap16-02-03-02a03a-default"
    )
    prepare.add_argument("--dt-s", type=float, default=0.05)
    prepare.add_argument("--max-steps", type=int, default=12)
    prepare.add_argument(
        "--source", default="steering_response_analysis evidence"
    )
    prepare.add_argument(
        "--print-plan",
        action="store_true",
        help="print the PREDICTED_ONLY dry-run plan",
    )
    prepare.set_defaults(func=_cmd_prepare_experiment)

    readiness = subparsers.add_parser(
        "readiness", help="print the production-capability assessment"
    )
    readiness.add_argument("--output", help="optional JSON path")
    readiness.set_defaults(func=_cmd_readiness)
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
