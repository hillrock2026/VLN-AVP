#!/usr/bin/env python3
"""CAP-SIM-LOOP-14-MVP-WP1: build unified parking episodes from real runs.

Reads existing CARLA ``result.json`` artifacts (no CARLA, no model, no
vehicle motion), builds one :class:`vln.memory.UnifiedEpisode` per run —
SUCCESS, FAILURE and INCOMPLETE alike — and writes them plus an ingest
report into a fresh output directory. Original evidence files are only
referenced and hashed, never copied or modified.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

# Import order matters standalone: vln.carla must load before the memory
# package (see tests/vln/test_cap_sim_loop_14_wp1_unified_episode.py).
import vln.carla  # noqa: F401,E402

from vln.learning.trajectory_skills.schema import write_json_atomic  # noqa: E402
from vln.memory import (  # noqa: E402
    EpisodeOutcome,
    ingest_run_directories,
    save_unified_episode,
)

DEFAULT_RUNS = (
    "docs/evidence/cap-08c-01",
    "docs/evidence/cap-08c-01-attempt2-session-mismatch",
    "docs/evidence/vln-avp-cap-08c-02",
)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--run-dir",
        action="append",
        default=[],
        help="Run directory containing result.json (repeatable).",
    )
    parser.add_argument(
        "--out-dir",
        default="artifacts/cap-sim-loop-14-wp1-01",
        help="Fresh output directory for episodes and the ingest report.",
    )
    args = parser.parse_args()

    run_dirs = [
        REPO_ROOT / item for item in (args.run_dir or DEFAULT_RUNS)
    ]
    out_dir = REPO_ROOT / args.out_dir
    if out_dir.exists() and any(out_dir.iterdir()):
        print(
            f"REFUSED: output directory is not empty: {out_dir}",
            file=sys.stderr,
        )
        return 2

    episodes, skipped = ingest_run_directories(run_dirs)
    if not episodes:
        print("REFUSED: no episodes were ingested", file=sys.stderr)
        return 3

    saved: list[dict] = []
    for episode in episodes:
        episode_dir = out_dir / "episodes" / episode.episode_id
        path = save_unified_episode(episode, episode_dir)
        saved.append(
            {
                "episode_id": episode.episode_id,
                "outcome": episode.outcome,
                "source_session_id": episode.source_session_id,
                "task_id": episode.task_id,
                "failed_stage": episode.failed_stage,
                "root_cause": episode.root_cause,
                "verification_status": episode.verification_status,
                "parking_experience_id": episode.parking_experience_id,
                "episode_file": str(path.relative_to(REPO_ROOT)),
            }
        )
    report = {
        "schema": "vln.parking.episode_ingest_report.v1",
        "run_dirs": [str(item.relative_to(REPO_ROOT)) for item in run_dirs],
        "episodes": saved,
        "skipped": [dict(item) for item in skipped],
        "outcome_counts": {
            outcome: sum(
                1 for episode in episodes if episode.outcome == outcome
            )
            for outcome in sorted(EpisodeOutcome.ALL)
        },
    }
    report_path = write_json_atomic(out_dir / "ingest_report.json", report)
    print(f"ingested {len(episodes)} episodes -> {report_path}")
    for item in saved:
        print(
            f"  {item['outcome']:10s} {item['episode_id']} "
            f"session={item['source_session_id']} "
            f"failed_stage={item['failed_stage']} root={item['root_cause']}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
