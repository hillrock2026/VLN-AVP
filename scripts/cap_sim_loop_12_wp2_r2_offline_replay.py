#!/usr/bin/env python3
"""CAP-SIM-LOOP-12-WP2-R2: measured-support-aligned offline replay CLI."""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.loop12_offline_replay import (  # noqa: E402
    run_loop09_wp2_r2_offline_replay,
)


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
            "Counterfactual WP2-R2 offline replay of LOOP-09 terminal pose with "
            "LOOP-11-05 reverse calibration data under measured-support-aligned "
            "bidirectional staging planning. No CARLA motion."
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
        "--baseline-replay",
        default=str(
            REPO_ROOT
            / "docs"
            / "evidence"
            / "cap-sim-loop-12-wp2-r1-offline-replay"
            / "offline_replay.json"
        ),
    )
    parser.add_argument(
        "--output-dir",
        default=str(
            REPO_ROOT
            / "docs"
            / "evidence"
            / "cap-sim-loop-12-wp2-r2"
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
    parser.add_argument(
        "--pose-input",
        default=None,
        help=(
            "Optional WP3-A live-snapshot ego pose adapter JSON (schema "
            "vln.carla.wp3a_geometry_adapter.v1). Default keeps the "
            "historical LOOP-09 Alignment terminal pose."
        ),
    )
    parser.add_argument("--max-generated-per-pose", type=int, default=80)
    parser.add_argument("--max-evaluated-per-pose", type=int, default=3)
    parser.add_argument("--include-reeds-shepp", action="store_true")
    parser.add_argument("--preview-uncertainty-sigma", type=float, default=1.0)
    args = parser.parse_args(argv)

    output_dir = Path(args.output_dir)
    if output_dir.exists():
        raise RuntimeError(
            f"output directory already exists; refusing to overwrite: {output_dir}"
        )
    output_dir.mkdir(parents=True)
    result = run_loop09_wp2_r2_offline_replay(
        args.loop09_evidence,
        args.loop11_evidence,
        baseline_replay_path=args.baseline_replay,
        now_utc=_parse_now(args.now_utc),
        pose_limit=args.pose_limit,
        obstacle_probe_path=args.obstacle_probe,
        pose_input_path=args.pose_input,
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
        "discovery_status": result["final_decision"]["discovery_status"],
        "discovery_decision": result["final_decision"]["discovery_decision"],
        "termination_reason": result["final_decision"]["termination_reason"],
        "current_pose_source": result.get("current_pose_source"),
        "input_lineage": result.get("input_lineage"),
        "calibration_freshness": result["calibration_freshness"],
        "candidate_counts": result["candidate_counts"],
        "candidate_id_uniqueness": result["candidate_id_uniqueness"],
        "support_compatibility": result["support_compatibility"],
        "topology_continuity": result["topology_continuity"],
        "entry_qualification": result["entry_qualification"],
        "entry_qualification_summary": result.get(
            "entry_qualification_summary"
        ),
        "entry_route_selector": result.get("entry_route_selector"),
        "clearance": result["clearance"],
        "comparison": result["comparison"],
        "output_path": str(output_path),
    }
    print(json.dumps(summary, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
