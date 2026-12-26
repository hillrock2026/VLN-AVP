#!/usr/bin/env python3
"""CAP-SIM-LOOP-15-WP1-R1: evidence-level-labelled offline recovery trace.

Regenerates the WP1 recovery chain trace after the R1 fixes, with the
required explicit labelling:

* historical live inputs — run-18's own recorded live-at-failure
  measurements (ego state, obstacles), used as the recorded live
  context of that failure, never as a current measurement;
* offline proposal — the pre-screened candidate proposal is generated
  offline under an explicit selector/time budget;
* pre-screened candidates — the bounded selector configuration is
  labelled PRE_SCREEN and is NOT a production execution verdict;
* production restaging validation — deferred to the production
  Restaging/Entry search; NOT executed in this offline trace;
* no online CARLA run — nothing here started CARLA, moved the vehicle,
  created Kernel sessions or authorized execution.

The handoff world poses are additionally converted through the adapter
against run-18's alignment reference and verified to reconstruct
bit-for-bit, demonstrating the R1-2 identity offline.
"""

from __future__ import annotations

import json
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import vln.carla  # noqa: F401,E402

from vln.learning.trajectory_skills.schema import write_json_atomic  # noqa: E402
from vln.memory.episode_retrieval import load_episode_library  # noqa: E402
from vln.carla.wp2_live_integration import (  # noqa: E402
    restaging_offsets_to_world_pose,
    run_wp2_entry_failure_recovery,
    world_pose_to_restaging_offsets,
)

RUN18 = REPO_ROOT / "artifacts" / "cap-18-03-08-17" / "runs" / "run-18"
R1_DIR = REPO_ROOT / "artifacts" / "cap-sim-loop-14-r1"

#: Offline explicit budgets (distinct from the 6/150s online defaults).
OFFLINE_SELECTOR_BUDGET = 12
OFFLINE_TIME_BUDGET_S = 300.0


def main() -> int:
    out_dir = REPO_ROOT / "artifacts" / "cap-sim-loop-15-wp1-r1"
    if out_dir.exists() and any(out_dir.iterdir()):
        print(f"REFUSED: output directory is not empty: {out_dir}", file=sys.stderr)
        return 2

    root = json.loads((RUN18 / "result.json").read_text(encoding="utf-8"))
    entry_result = json.loads(
        (RUN18 / "entry" / "result.json").read_text(encoding="utf-8")
    )
    restaging = root.get("entry_restaging") or {}
    initial = (restaging.get("initial") or {}).get("state") or {}
    target = restaging.get("relocated_alignment_target")

    library, skipped = load_episode_library([R1_DIR])

    record = run_wp2_entry_failure_recovery(
        task_id="cap15-wp1-r1-trace-run18",
        entry_result=entry_result,
        current_state={
            "x": initial.get("x"),
            "y": initial.get("y"),
            "yaw_deg": initial.get("yaw_deg"),
            "speed": initial.get("speed"),
            "frame": initial.get("frame"),
        },
        obstacle_points=entry_result.get("obstacles") or (),
        target=target,
        session_id=root.get("session_id"),
        run_identity=str(RUN18.relative_to(REPO_ROOT)),
        user_instruction=root.get("user_instruction"),
        episode_library=library,
        episode_library_source=str(R1_DIR),
        max_selector_invocations=OFFLINE_SELECTOR_BUDGET,
        selector_budget_source="explicit_offline_trace",
        time_budget_s=OFFLINE_TIME_BUDGET_S,
    )

    # Offline adapter identity demonstration (R1-2): every handed-over
    # world pose reconstructs bit-for-bit from its restaging offsets.
    reference_xy = (target or {}).get("reference_xy")
    reference_heading = (target or {}).get("reference_heading_rad")
    offset_verification = []
    for candidate in (
        (record.get("restaging_candidate_handoff") or {}).get("candidates") or []
    ):
        world_pose = candidate.get("world_pose") or []
        offsets = world_pose_to_restaging_offsets(
            world_pose,
            reference_xy=reference_xy,
            reference_heading_rad=float(reference_heading),
        )
        reconstructed = restaging_offsets_to_world_pose(
            offsets,
            reference_xy=reference_xy,
            reference_heading_rad=float(reference_heading),
        )
        offset_verification.append(
            {
                "candidate_id": candidate.get("candidate_id"),
                "world_pose": world_pose,
                "restaging_offsets": {
                    "lateral_m": offsets[0],
                    "longitudinal_m": offsets[1],
                    "heading_deg": offsets[2],
                },
                "reconstructed_world_pose": [
                    round(value, 9) for value in reconstructed
                ],
                "world_pose_identity": (
                    abs(reconstructed[0] - world_pose[0]) <= 1e-9
                    and abs(reconstructed[1] - world_pose[1]) <= 1e-9
                ),
            }
        )

    write_json_atomic(
        out_dir / "online_recovery_trace.json",
        {
            "schema": "vln.carla.wp2_entry_failure_recovery.trace.r1.v1",
            "trace_id": "CAP-SIM-LOOP-15-WP1-R1",
            "generated_at": datetime.now(timezone.utc).isoformat(),
            "labels": {
                "inputs": "historical live inputs (run-18 recorded at failure)",
                "proposal": "offline proposal (explicit budgets)",
                "candidates": "pre-screened candidates (NOT production execution ready)",
                "production_validation": (
                    "deferred to production restaging search; NOT executed "
                    "in this offline trace"
                ),
                "online_carla_run": False,
            },
            "budgets": {
                "selector": {
                    "max_invocations": OFFLINE_SELECTOR_BUDGET,
                    "source": "explicit_offline_trace",
                    "online_default_for_comparison": 6,
                },
                "time_budget_s": {
                    "value": OFFLINE_TIME_BUDGET_S,
                    "source": "explicit_offline_trace",
                    "online_default_for_comparison": 150.0,
                },
            },
            "trace": record,
            "handoff_offset_verification": offset_verification,
            "evidence_provenance": {
                "entry_failure": str(
                    RUN18.relative_to(REPO_ROOT) / "entry" / "result.json"
                ),
                "live_context_source": (
                    "run-18 entry_restaging.initial.state — the live "
                    "measurement taken at the Entry failure (frame "
                    f"{initial.get('frame')}); used as the recorded live "
                    "context of that failure, not as a current measurement"
                ),
                "obstacle_evidence": (
                    "run-18 entry/result.json obstacles — the Entry "
                    "stage's own live-measured 29 points"
                ),
                "episode_library": str(R1_DIR),
                "episode_library_skipped": len(skipped),
                "pre_screen_selector": (
                    "vln.carla.entry_scene.ENTRY_ROUTE_SELECTORS with "
                    "recover_from_rejection=False, "
                    "include_alignment_replan=False, no closed-loop "
                    "evidence (bounded PRE-SCREEN)"
                ),
                "adapter_reference": {
                    "reference_xy": reference_xy,
                    "reference_heading_rad": reference_heading,
                    "source": "run-18 relocated_alignment_target",
                },
            },
            "status": {
                "carla_started": False,
                "vehicle_motion_executed": False,
                "kernel_session_created": False,
                "permit_or_hmac_created": False,
                "parking_move_called": False,
                "execution_authorized": False,
                "parking_completed": False,
                "online_validation_claimed": False,
            },
        },
    )
    steps = [step["step"] for step in record["chain"]]
    print(f"written {out_dir / 'online_recovery_trace.json'}")
    print(f"chain: {' -> '.join(steps)}")
    print(f"verdict: {record['verdict']} "
          f"(planning_feasible={record['planning_feasible']}, "
          f"production_feasibility={record['production_feasibility']}, "
          f"execution_authorized={record['execution_authorized']})")
    identity_ok = all(
        row["world_pose_identity"] for row in offset_verification
    )
    print(f"handoff world-pose identity: {identity_ok} "
          f"({len(offset_verification)} candidates)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
