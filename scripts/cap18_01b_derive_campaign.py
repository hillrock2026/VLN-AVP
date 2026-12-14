#!/usr/bin/env python3
"""CAP-18.01B: derive a repeat-index subset of the accepted CAP-18.01A plan.

The CAP-18.01A campaign owns 30 kernel runs: six bay03 tasks repeated three
times and three bay11 tasks repeated four times. This script selects whole
repeat indices for the pilot (r01 for bay03, r01-r02 for bay11 = 12 runs) or
the remaining runs (r02-r03 for bay03, r03-r04 for bay11 = 18 runs).

It never invents a start pose or rewrites a scenario/safety field: every
derived task keeps the original scenario config and only gains a derived
task/experiment id plus provenance tags. The source plan is never modified.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.acquisition.campaign import (  # noqa: E402
    AcquisitionPlanError,
    derive_repeat_subset,
)
from vln.experiment.config import ExperimentCampaign  # noqa: E402

DEFAULT_SOURCE = "artifacts/cap-18-01/plan/executable_campaign.json"
PHASE_INDICES = {
    "pilot": {"bay03": (1,), "bay11": (1, 2)},
    "remaining": {"bay03": (2, 3), "bay11": (3, 4)},
}


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _selections(campaign: ExperimentCampaign, phase: str) -> dict:
    wanted = PHASE_INDICES[phase]
    selections: dict[str, list[int]] = {}
    for task in campaign.tasks:
        bay = task.config.scenario.target_bay
        if bay not in wanted:
            raise AcquisitionPlanError(
                f"{task.task_id}: target bay {bay!r} is not in the {phase} plan"
            )
        indices = list(wanted[bay])
        if max(indices) > task.config.repeat:
            raise AcquisitionPlanError(
                f"{task.task_id}: phase {phase} needs repeat {max(indices)} "
                f"but the source task repeats {task.config.repeat}"
            )
        selections[task.task_id] = indices
    return selections


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", default=DEFAULT_SOURCE)
    parser.add_argument("--phase", choices=sorted(PHASE_INDICES), required=True)
    parser.add_argument(
        "--campaign-id",
        default=None,
        help="defaults to cap18-01b-<phase>",
    )
    parser.add_argument(
        "--output-root",
        required=True,
        help="acquisition output root for the derived batch",
    )
    parser.add_argument("--out", required=True, help="derived campaign JSON")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)

    source_path = Path(args.source)
    if not source_path.is_absolute():
        source_path = REPO_ROOT / source_path
    payload = json.loads(source_path.read_text(encoding="utf-8"))
    campaign = ExperimentCampaign.from_dict(payload, repo_root=REPO_ROOT)
    selections = _selections(campaign, args.phase)

    derived = derive_repeat_subset(
        payload,
        selections,
        campaign_id=args.campaign_id or f"cap18-01b-{args.phase}",
        output_root=args.output_root,
        phase_tag=args.phase,
        repo_root=REPO_ROOT,
    )
    out_path = Path(args.out)
    if not out_path.is_absolute():
        out_path = REPO_ROOT / out_path
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(
        json.dumps(derived, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )

    parsed = ExperimentCampaign.from_dict(derived, repo_root=REPO_ROOT)
    counts = {
        bay: sum(
            1
            for task in parsed.tasks
            if task.config.scenario.target_bay == bay
        )
        for bay in sorted({task.config.scenario.target_bay for task in parsed.tasks})
    }
    manifest = {
        "schema": "vln.acquisition.derived_campaign.v1",
        "phase": args.phase,
        "source_campaign": str(source_path.relative_to(REPO_ROOT)),
        "source_campaign_sha256": _sha256(source_path),
        "derived_campaign": str(out_path.relative_to(REPO_ROOT)),
        "derived_campaign_sha256": _sha256(out_path),
        "selections": selections,
        "task_count": len(parsed.tasks),
        "episode_count": sum(task.config.repeat for task in parsed.tasks),
        "target_counts": counts,
        "production_mode": sorted(
            {task.config.production_mode for task in parsed.tasks}
        ),
        "live_planning": any(
            task.config.production_mode == "live_planning" for task in parsed.tasks
        ),
        "motion_in_this_artifact": "NONE",
        "kernel_session_in_this_artifact": "ABSENT_BY_DESIGN",
        "note": (
            "plan derivation only; execution creates one Agent-Kernel session "
            "per run through the existing production entry"
        ),
    }
    manifest_path = out_path.with_suffix(".manifest.json")
    manifest_path.write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    if args.json:
        print(json.dumps(manifest, indent=2, ensure_ascii=False))
    else:
        print(
            json.dumps(
                {
                    "phase": args.phase,
                    "campaign": str(out_path),
                    "manifest": str(manifest_path),
                    "task_count": manifest["task_count"],
                    "episode_count": manifest["episode_count"],
                    "target_counts": manifest["target_counts"],
                    "production_mode": manifest["production_mode"],
                    "live_planning": manifest["live_planning"],
                },
                indent=1,
                ensure_ascii=False,
            )
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())