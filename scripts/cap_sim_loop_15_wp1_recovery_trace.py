#!/usr/bin/env python3
"""CAP-SIM-LOOP-15-WP1: machine-readable online recovery chain trace.

Produces the minimal execution trace required by the task, without
CARLA and without vehicle motion:

    Entry Failure -> WP2 Live Integration -> Experience Retrieval ->
    Applicability -> Recovery Proposal -> Restaging Candidate ->
    Production Entry Selector

The trace uses the REAL production ``ENTRY_ROUTE_SELECTORS`` audit (the
same authoritative hard-feasibility check the live Entry stage uses)
over the REAL run-18 Entry failure context and the REAL R1 episode
library. The ego pose / obstacles are run-18's own live-at-failure
measurements, used here as the recorded live context of that failure —
clearly labelled, never presented as a current measurement, and no
motion of any kind is executed.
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
    run_wp2_entry_failure_recovery,
)

RUN18 = REPO_ROOT / "artifacts" / "cap-18-03-08-17" / "runs" / "run-18"
R1_DIR = REPO_ROOT / "artifacts" / "cap-sim-loop-14-r1"


def main() -> int:
    out_dir = REPO_ROOT / "artifacts" / "cap-sim-loop-15-wp1"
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
        task_id="cap15-wp1-trace-run18",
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
        # Live budget: the coverage core (original pose + single-axis
        # deviations) through the real production selector.
        max_selector_invocations=12,
        stop_after_feasible=4,
    )

    write_json_atomic(
        out_dir / "online_recovery_trace.json",
        {
            "schema": "vln.carla.wp2_entry_failure_recovery.trace.v1",
            "trace_id": "CAP-SIM-LOOP-15-WP1-IMPLEMENT-01",
            "generated_at": datetime.now(timezone.utc).isoformat(),
            "trace": record,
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
                "production_selector": (
                    "vln.carla.entry_scene.ENTRY_ROUTE_SELECTORS "
                    "(real audit; recover_from_rejection=False)"
                ),
            },
            "status": {
                "carla_started": False,
                "vehicle_motion_executed": False,
                "kernel_session_created": False,
                "permit_or_hmac_created": False,
                "parking_move_called": False,
                "execution_authorized": False,
                "parking_completed": False,
            },
        },
    )
    steps = [step["step"] for step in record["chain"]]
    print(f"written {out_dir / 'online_recovery_trace.json'}")
    print(f"chain: {' -> '.join(steps)}")
    print(f"verdict: {record['verdict']} "
          f"(planning_feasible={record['planning_feasible']}, "
          f"execution_authorized={record['execution_authorized']})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
