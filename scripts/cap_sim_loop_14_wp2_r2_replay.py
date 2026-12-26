#!/usr/bin/env python3
"""CAP-SIM-LOOP-14-WP2-R2: reproducible historical run-18 planning replay.

Rebuilds the real run-18 ENTRY failure context and produces a genuine
production Entry Planning Proposal through the real ``ENTRY_ROUTE_SELECTORS``
audit over a diverse candidate family — once without experience (baseline)
and once with the R1 experience preference — then records the
candidate-level comparison into ``artifacts/cap-sim-loop-14-wp2-r2/``.

No CARLA, no session, no permit, no vehicle motion. The replay pose is a
historical measurement and is marked as such everywhere.
"""

from __future__ import annotations

import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import vln.carla  # noqa: F401,E402

from vln.carla.experience_preference import (  # noqa: E402
    build_experience_preference,
)
from vln.learning.trajectory_skills.schema import write_json_atomic  # noqa: E402
from vln.memory.episode_retrieval import (  # noqa: E402
    EpisodeSceneQuery,
    load_episode_library,
    retrieve_episodes,
)
from vln.memory.experience_applicability import (  # noqa: E402
    evaluate_experience_applicability,
)
from vln.memory.unified_episode import build_unified_episode  # noqa: E402
from vln.parking.entry_failure_replanning import (  # noqa: E402
    build_entry_planning_proposal,
    plan_entry_recovery,
    scene_inputs_from_entry_result,
)

RUN18 = REPO_ROOT / "artifacts" / "cap-18-03-08-17" / "runs" / "run-18"
R1_DIR = REPO_ROOT / "artifacts" / "cap-sim-loop-14-r1"
EPISODE_ID = "pep-f1c3e4ae97f75a5f0d676425"


def main() -> int:
    out_dir = REPO_ROOT / "artifacts" / "cap-sim-loop-14-wp2-r2"
    if out_dir.exists() and any(out_dir.iterdir()):
        print(f"REFUSED: output directory is not empty: {out_dir}", file=sys.stderr)
        return 2

    root = json.loads((RUN18 / "result.json").read_text(encoding="utf-8"))
    entry_result = json.loads(
        (RUN18 / "entry" / "result.json").read_text(encoding="utf-8")
    )
    episode = build_unified_episode(
        root, result_path=str(RUN18 / "result.json"), run_root=RUN18
    )
    assert episode.episode_id == EPISODE_ID, (
        f"reference episode mismatch: {episode.episode_id}"
    )
    scene_inputs = scene_inputs_from_entry_result(entry_result)
    assert scene_inputs.get("start_pose") is not None

    library, _skipped = load_episode_library([R1_DIR])
    success = next(e for e in library if e.outcome == "SUCCESS")

    # ---- baseline proposal (no experience) ------------------------------
    started = time.time()
    baseline = build_entry_planning_proposal(
        task_id="wp2-r2-replay-run18-baseline",
        scene_inputs=scene_inputs,
        experience_preference=None,
        scene_scope="historical_replay",
    )
    baseline_elapsed = time.time() - started

    # ---- experience preference from the R1 library ------------------------
    query = EpisodeSceneQuery.from_episode(success)
    retrieval = retrieve_episodes(query, library)
    evaluations = [
        evaluate_experience_applicability(match, query)
        for match in retrieval.matches
    ]
    preference = build_experience_preference(evaluations)
    episode_ids = [match.episode_id for match in retrieval.relevant]

    started = time.time()
    augmented = build_entry_planning_proposal(
        task_id="wp2-r2-replay-run18-augmented",
        scene_inputs=scene_inputs,
        experience_preference=preference,
        retrieved_episode_ids=episode_ids,
        scene_scope="historical_replay",
    )
    augmented_elapsed = time.time() - started

    # ---- full recovery plan wired to the real proposal --------------------
    plan = plan_entry_recovery(
        episode,
        library=library,
        result=root,
        live_vehicle_state={
            "source": "historical_replay (entry_result.restored_pose)",
            "pose": list(scene_inputs["start_pose"]),
            "speed_mps": 0.0,
            "stopped": True,
        },
        live_scene_evidence={
            "obstacle_points": len(scene_inputs["obstacle_points"]),
            "source": "historical_replay (entry_result.obstacles)",
        },
        live_session_state={"session_state": "REPLAY_ONLY"},
        live_context_revision=-1,
        scene_inputs=scene_inputs,
        experience_preference=preference,
        experience_episode_ids=episode_ids,
    )

    write_json_atomic(
        out_dir / "run18_planning_replay.json",
        {
            "schema": "vln.parking.wp2_r2_replay.v1",
            "generated_at": datetime.now(timezone.utc).isoformat(),
            "reference_episode_id": EPISODE_ID,
            "run_identity": str(RUN18.relative_to(REPO_ROOT)),
            "replay_pose": {
                "pose": list(scene_inputs["start_pose"]),
                "source": scene_inputs["pose_source"],
                "live_state": False,
            },
            "experience": {
                "retrieved_episode_ids": episode_ids,
                "preference": preference.to_metadata(),
                "applicability": [
                    evaluation.to_dict() for evaluation in evaluations
                ],
            },
            "baseline": {
                **baseline.to_dict(),
                "elapsed_s": round(baseline_elapsed, 1),
            },
            "memory_augmented": {
                **augmented.to_dict(),
                "elapsed_s": round(augmented_elapsed, 1),
            },
            "candidate_comparison": {
                "baseline_order": [
                    c["candidate_id"]
                    for c in baseline.candidates
                    if c["execution_ready"]
                ],
                "augmented_order": [
                    c["candidate_id"]
                    for c in augmented.candidates
                    if c["execution_ready"]
                ],
                "ranking_changed": (
                    [c["candidate_id"] for c in baseline.candidates if c["execution_ready"]]
                    != [c["candidate_id"] for c in augmented.candidates if c["execution_ready"]]
                ),
                "all_candidates_baseline": [
                    {
                        "candidate_id": c["candidate_id"],
                        "feasible": c["execution_ready"],
                        "rejection_reasons": c["rejection_reasons"][:3],
                        "qualification": c["qualification"],
                    }
                    for c in baseline.candidates
                ],
            },
            "recovery_plan": plan.to_dict(),
            "status_ladder": {
                "IMPLEMENTED": True,
                "TESTED": True,
                "HISTORICAL_REPLAY_VALIDATED": baseline.status
                == "FEASIBLE_CANDIDATE_FOUND",
                "LIVE_RECOVERY_VALIDATED": False,
                "EXECUTION_AUTHORIZED": False,
                "PARKING_COMPLETED": False,
            },
            "limitations": [
                "replay pose is a historical measurement, not live state",
                "selector-internal evidence-conditioned recovery families "
                "are not expanded in replay (bounded fixed/alternate audit "
                "per candidate, same hard constraints)",
                "no session/permit/HMAC exists or is reused; nothing here "
                "authorizes vehicle motion",
            ],
        },
    )
    print(f"written {out_dir / 'run18_planning_replay.json'}")
    print(f"baseline: {baseline.status} ({baseline_elapsed:.0f}s)")
    print(f"augmented: {augmented.status} ({augmented_elapsed:.0f}s)")
    print(f"recovery plan: {plan.planning_result} (auth={plan.execution_authorized})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
