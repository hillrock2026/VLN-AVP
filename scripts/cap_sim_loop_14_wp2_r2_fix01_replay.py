#!/usr/bin/env python3
"""CAP-SIM-LOOP-14-WP2-R2-FIX-01: phase-faithful run-18 planning replay.

R2's replay spliced the run-level SAFE_STOP classification with the
Entry sub-stage pose. This corrected replay makes the Entry sub-stage
planning failure (``entry/result.json``: ENTRY_REJECTED,
required_steer 55.945 deg, zero kernel executions) the replay object:

* the failure event, the classification (PLANNING, production rules on
  the sub-stage's own error text), the replay pose (restored_pose,
  frame 1756724, cross-checked against the route the sub-stage built)
  and the scene inputs (29 obstacle points, bay polygon, tolerances)
  all come from the Entry sub-stage artifact;
* the phase timeline keeps the sub-stage failure, the whole-run
  SAFE_STOP, the pre-relocalization state and the real 6.92 m
  relocalization motion + post-relocalization re-audit distinct — a
  run that really moved is never described as a no-motion planning
  failure;
* candidate coverage counts only candidates actually submitted to the
  production selector (coverage core first: original pose plus every
  single-axis deviation), each with its coordinates;
* state scope is the explicit ``state_scope="historical_replay"``
  parameter — no ``source``-prefix inference.

No CARLA, no session, no permit, no vehicle motion. The replay pose is
a historical measurement and is marked as such everywhere.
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
    build_entry_phase_timeline,
    build_entry_planning_proposal,
    plan_entry_recovery,
    reconstruct_entry_failure,
    reconstruct_entry_substage_failure,
    scene_inputs_from_entry_result,
)

RUN18 = REPO_ROOT / "artifacts" / "cap-18-03-08-17" / "runs" / "run-18"
R1_DIR = REPO_ROOT / "artifacts" / "cap-sim-loop-14-r1"
EPISODE_ID = "pep-f1c3e4ae97f75a5f0d676425"

#: Audit budget per proposal: the 12 coverage-core candidates plus 12
#: extension (multi-axis) candidates, so the audited set covers every
#: required class AND records combined-axis behaviour beyond the core.
MAX_SELECTOR_INVOCATIONS = 24


def main() -> int:
    out_dir = REPO_ROOT / "artifacts" / "cap-sim-loop-14-wp2-r2-fix01"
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

    # ---- P1-A: the Entry sub-stage failure is the replay object -------
    substage = reconstruct_entry_substage_failure(
        entry_result,
        entry_result_path=str(RUN18 / "entry" / "result.json"),
        root_result=root,
        episode=episode,
    )
    assert substage.replay_pose is not None
    assert substage.production_failure_class == "PLANNING", (
        "the Entry sub-stage planning failure must classify as PLANNING"
    )
    timeline = build_entry_phase_timeline(root, substage)
    root_record = reconstruct_entry_failure(episode, result=root)

    scene_inputs = scene_inputs_from_entry_result(entry_result)
    assert scene_inputs.get("start_pose") is not None
    assert (
        scene_inputs["provenance"]["route_start_pose_crosscheck"][
            "matches_scene_pose"
        ]
        is True
    )

    library, _skipped = load_episode_library([R1_DIR])
    success = next(e for e in library if e.outcome == "SUCCESS")

    # ---- baseline proposal (no experience) ------------------------------
    started = time.time()
    baseline = build_entry_planning_proposal(
        task_id="wp2-r2-fix01-replay-run18-baseline",
        scene_inputs=scene_inputs,
        experience_preference=None,
        scene_scope="historical_replay",
        max_selector_invocations=MAX_SELECTOR_INVOCATIONS,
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
        task_id="wp2-r2-fix01-replay-run18-augmented",
        scene_inputs=scene_inputs,
        experience_preference=preference,
        retrieved_episode_ids=episode_ids,
        scene_scope="historical_replay",
        max_selector_invocations=MAX_SELECTOR_INVOCATIONS,
    )
    augmented_elapsed = time.time() - started

    # ---- full recovery plan on the sub-stage failure ----------------------
    started = time.time()
    plan = plan_entry_recovery(
        episode,
        library=library,
        result=root,
        entry_failure=substage,
        state_scope="historical_replay",
        live_vehicle_state={
            "pose": list(scene_inputs["start_pose"]),
            "speed_mps": 0.0,
            "stopped": True,
            "note": "historical replay of the Entry sub-stage restored_pose",
        },
        live_scene_evidence={
            "obstacle_points": len(scene_inputs["obstacle_points"]),
            "note": "historical replay of the Entry sub-stage obstacles",
        },
        live_session_state={"session_state": "REPLAY_ONLY"},
        live_context_revision=-1,
        scene_inputs=scene_inputs,
        experience_preference=preference,
        experience_episode_ids=episode_ids,
        max_selector_invocations=12,
    )
    plan_elapsed = time.time() - started
    assert plan.failure_class == "PLANNING_FAILURE"
    assert plan.execution_authorized is False
    assert plan.parking_completed is False

    def _scope(proposal) -> str:
        return proposal.recovery_scope

    write_json_atomic(
        out_dir / "run18_entry_substage_replay.json",
        {
            "schema": "vln.parking.wp2_r2_fix01_replay.v1",
            "generated_at": datetime.now(timezone.utc).isoformat(),
            "fix_id": "CAP-SIM-LOOP-14-WP2-R2-FIX-01",
            "phase_identity": {
                "episode_id": EPISODE_ID,
                "run_identity": str(RUN18.relative_to(REPO_ROOT)),
                "session_id": root.get("session_id"),
                "root_task_id": root.get("task_id"),
                "entry_task_id": entry_result.get("task_id"),
                "substage_failure": substage.to_dict(),
                "phase_timeline": timeline,
                "classification_comparison": {
                    "entry_substage_production_class":
                        substage.production_failure_class,
                    "entry_substage_recovery_class": "PLANNING_FAILURE",
                    "root_level_production_class":
                        root_record.production_failure_class,
                    "root_level_recovery_class": "EVIDENCE_INSUFFICIENT",
                    "note": (
                        "the replay object is the Entry sub-stage planning "
                        "failure; the run-level SAFE_STOP classification "
                        "(EVIDENCE via closed_loop_evidence_expired) is "
                        "recorded for distinction and is never spliced "
                        "into the replay identity"
                    ),
                },
                "scene_inputs_provenance": scene_inputs["provenance"],
            },
            "replay_pose": {
                "pose": list(scene_inputs["start_pose"]),
                "frame": substage.pose_frame,
                "source": (
                    "entry/result.json restored_pose (Entry sub-stage "
                    "historical measurement, pre-relocalization)"
                ),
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
                    [
                        c["candidate_id"]
                        for c in baseline.candidates
                        if c["execution_ready"]
                    ]
                    != [
                        c["candidate_id"]
                        for c in augmented.candidates
                        if c["execution_ready"]
                    ]
                ),
                "submitted_candidates_baseline": [
                    {
                        "candidate_id": c["candidate_id"],
                        "pose": c["pose"],
                        "offsets": c["offsets"],
                        "feasible": c["execution_ready"],
                        "rejection_reasons": c["rejection_reasons"][:3],
                        "qualification": c["qualification"],
                    }
                    for c in baseline.candidates
                ],
            },
            "recovery_plan": plan.to_dict(),
            "recovery_plan_elapsed_s": round(plan_elapsed, 1),
            "status_ladder": {
                "IMPLEMENTED": True,
                "TESTED": True,
                "HISTORICAL_REPLAY_VALIDATED": baseline.status
                == "FEASIBLE_CANDIDATE_FOUND",
                "HISTORICAL_REPLAY_SCOPE": _scope(baseline),
                "HISTORICAL_REPLAY_NOTE": (
                    "only route re-selection at the original pose is "
                    "claimed when the original pose is the sole "
                    "hard-constraint pass; no new pose recovery "
                    "opportunity is claimed unless an offset pose passes"
                ),
                "LIVE_RECOVERY_VALIDATED": False,
                "EXECUTION_AUTHORIZED": False,
                "PARKING_COMPLETED": False,
            },
            "limitations": [
                "replay pose is a historical measurement (Entry sub-stage "
                "restored_pose, pre-relocalization), not live state",
                "the run executed a real 6.92 m relocalization motion "
                "after the replayed sub-stage failure; the replay covers "
                "the pre-relocalization planning failure only",
                "selector-internal evidence-conditioned recovery families "
                "are not expanded in replay (bounded fixed/alternate audit "
                "per candidate, same hard constraints)",
                "obstacle points carry artifact-level provenance only (no "
                "per-point capture frame in entry/result.json)",
                "no session/permit/HMAC exists or is reused; nothing here "
                "authorizes vehicle motion",
            ],
        },
    )
    print(f"written {out_dir / 'run18_entry_substage_replay.json'}")
    print(f"substage class: {substage.production_failure_class} "
          f"(root: {root_record.production_failure_class})")
    print(f"baseline: {baseline.status} scope={_scope(baseline)} "
          f"({baseline_elapsed:.0f}s)")
    print(f"augmented: {augmented.status} scope={_scope(augmented)} "
          f"({augmented_elapsed:.0f}s)")
    print(f"recovery plan: {plan.planning_result} (auth={plan.execution_authorized})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
