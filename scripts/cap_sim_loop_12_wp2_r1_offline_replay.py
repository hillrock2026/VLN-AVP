#!/usr/bin/env python3
"""CAP-SIM-LOOP-12-WP2-R1: counterfactual LOOP-09/LOOP-11 offline replay CLI."""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.loop12_offline_replay import run_loop09_offline_replay  # noqa: E402


def _parse_now(value: str | None) -> datetime | None:
    if not value:
        return None
    parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=timezone.utc)
    return parsed.astimezone(timezone.utc)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Counterfactual offline replay of LOOP-09 terminal pose with "
            "LOOP-11-05 reverse calibration data. No CARLA motion."
        )
    )
    parser.add_argument(
        "--loop09-evidence",
        default=str(
            REPO_ROOT
            / "docs"
            / "evidence"
            / "cap-sim-closed-loop-09-20261218-013417"
        ),
    )
    parser.add_argument(
        "--loop11-evidence",
        default=str(
            REPO_ROOT / "docs" / "evidence" / "cap-sim-loop-11-wp1-05"
        ),
    )
    parser.add_argument(
        "--output-dir",
        default=str(
            REPO_ROOT
            / "docs"
            / "evidence"
            / "cap-sim-loop-12-wp2-r1-offline-replay"
        ),
    )
    parser.add_argument("--now-utc", default=None)
    parser.add_argument("--pose-limit", type=int, default=None)
    parser.add_argument(
        "--obstacle-probe",
        default=None,
        help=(
            "Optional explicitly provenance-labelled obstacle probe JSON. "
            "The LOOP-09 29-point probe is not preserved and is not "
            "reconstructed automatically."
        ),
    )
    parser.add_argument("--max-generated-per-pose", type=int, default=100)
    parser.add_argument("--max-evaluated-per-pose", type=int, default=12)
    parser.add_argument("--include-reeds-shepp", action="store_true")
    parser.add_argument("--preview-uncertainty-sigma", type=float, default=1.0)
    args = parser.parse_args(argv)

    output_dir = Path(args.output_dir)
    if output_dir.exists():
        raise RuntimeError(
            f"output directory already exists; refusing to overwrite: {output_dir}"
        )
    output_dir.mkdir(parents=True)
    result = run_loop09_offline_replay(
        args.loop09_evidence,
        args.loop11_evidence,
        now_utc=_parse_now(args.now_utc),
        pose_limit=args.pose_limit,
        obstacle_probe_path=args.obstacle_probe,
        max_generated_per_pose=args.max_generated_per_pose,
        max_evaluated_per_pose=args.max_evaluated_per_pose,
        include_reeds_shepp=args.include_reeds_shepp,
        preview_uncertainty_sigma=args.preview_uncertainty_sigma,
    )
    output_path = output_dir / "offline_replay.json"
    output_path.write_text(
        json.dumps(result, ensure_ascii=False, indent=1),
        encoding="utf-8",
    )
    summary = {
        "schema": result["schema"],
        "replay_label": result["replay_label"],
        "discovery_status": result["discovery_status"],
        "discovery_decision": result["discovery_decision"],
        "termination_reason": result["termination_reason"],
        "pose_disposition_counts": result["pose_disposition_counts"],
        "candidate_count": result["candidate_count"],
        "direction_counts": result["direction_counts"],
        "earliest_remaining_blocker": result["earliest_remaining_blocker"],
        "obstacle_geometry_status": result["inputs"]["obstacle_geometry"][
            "status"
        ],
        "reverse_profile_status": result["inputs"]["reverse_profile_use"][
            "label"
        ],
        "output_path": str(output_path),
    }
    print(json.dumps(summary, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
