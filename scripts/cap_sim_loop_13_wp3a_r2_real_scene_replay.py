"""CAP-SIM-LOOP-13-WP3-A-R2 offline replay on the saved WP2-B real scene.

Directed-parameter follow-up to the R1 replay. Production discovery and the
authoritative ENTRY_ROUTE_SELECTORS[("bay03", "park_slot")] are used
unchanged; the only difference is a focused restaging offset grid around the
R1 winning pose. Offline evidence mode only; no CARLA, Agent-Kernel session,
permit or vehicle motion.
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = Path(__file__).resolve().parent
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import cap_sim_loop_13_wp3a_r1_real_scene_replay as r1_replay  # noqa: E402

# Focused offset grid evaluated by the unchanged production discovery:
#   x = -4.0 + 0.3 = -3.7
#   y = -17.19 + 1.19 = -16.0
#   yaw = -90 - 5 = -95 deg
R2_LATERAL_OFFSETS_M = (0.3,)
R2_LONGITUDINAL_OFFSETS_M = (1.19,)
R2_HEADING_OFFSETS_DEG = (-5.0,)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--run-dir", default=str(r1_replay.DEFAULT_RUN_DIR)
    )
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    run_dir = Path(args.run_dir).resolve()

    r1_replay.ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M = (
        R2_LATERAL_OFFSETS_M
    )
    r1_replay.ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M = (
        R2_LONGITUDINAL_OFFSETS_M
    )
    r1_replay.ENTRY_RESTAGING_EXTENDED_HEADING_OFFSETS_DEG = (
        R2_HEADING_OFFSETS_DEG
    )
    target = r1_replay.wp3a_replay._target_replay(run_dir)
    entry = r1_replay._entry_replay(run_dir, max_poses=1)
    payload = {
        "schema": "vln.cap_sim_loop_13_wp3a_r2.real_scene_offline_replay.v1",
        "label": "OFFLINE_REPLAY_REAL_WP2B_SCENE_R2_DIRECTED_OFFSETS_NO_MOTION",
        "run_dir": str(run_dir),
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "live_execution_claim": False,
        "focused_offsets": {
            "lateral_offsets_m": list(R2_LATERAL_OFFSETS_M),
            "longitudinal_offsets_m": list(R2_LONGITUDINAL_OFFSETS_M),
            "heading_offsets_deg": list(R2_HEADING_OFFSETS_DEG),
            "max_poses": 1,
        },
        "non_claims": [
            "Offline replay only; no CARLA, Agent-Kernel session, permit or vehicle motion.",
            "Historical forward/reverse steering evidence is labeled offline replay and is never promoted to live eligibility.",
            "Focused offset grid is a directed research search, not the live default offset grid.",
            "Offline selector selection is not real vehicle execution or parking completion.",
        ],
        "target_selection": target,
        "entry_candidate_generation": entry,
    }
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False), encoding="utf-8"
    )
    selected = entry["discovery"]["selected_summary"]
    print(
        json.dumps(
            {
                "out": str(out_path),
                "entry_status": entry["discovery"]["status"],
                "entry_decision": entry["discovery"]["decision"],
                "selected_candidate": entry["discovery"]["selected"],
                "entry_poses": entry["discovery"]["pose_disposition_count"],
                "entry_candidates": entry["discovery"]["candidate_count"],
                "selected_reasons": (
                    None if selected is None else selected.get("reasons")
                ),
                "selector_calls": len(entry["selector_calls"]),
            },
            ensure_ascii=False,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
