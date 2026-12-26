#!/usr/bin/env python3
"""CAP-18.03-02-04 acceptance statistics from route_discovery.json artifacts.

Offline, read-only. Prints per-target per-round candidate counts, topology
family, radius and staging distributions, and rejection reason classes, plus a
breadth comparison against the CAP-18.03-02-03 run.
"""

from __future__ import annotations

import json
import re
import sys
from collections import Counter
from pathlib import Path

RADIUS_RE = re.compile(r"_r(\d+\.\d+)")
STAGING_RE = re.compile(r"staging_s(-?\d+\.\d+)_l([+-]\d+\.\d+)")


def family_of(candidate_id: str) -> str:
    # I_staging_s1.380_l+0.000_DUBINS_LSL_r3.30 -> DUBINS
    # I_staging_..._LAL_LONG_r4.50 -> LAL_LONG ; LALAL_LR_d1... -> LALAL_LR
    # K_<endpoint>_HYBRID_ASTAR -> HYBRID_ASTAR
    if candidate_id.startswith("K_"):
        return "HYBRID_ASTAR"
    for token in ("LAL_LONG", "LAL_SHORT", "LALAL_LR", "LALAL_RL"):
        if token in candidate_id:
            return token
    match = re.search(r"DUBINS_([LSR]+)", candidate_id)
    if match:
        return f"DUBINS_{match.group(1)}"
    return "OTHER"


def radius_of(candidate_id: str) -> str:
    radii = RADIUS_RE.findall(candidate_id)
    return "+".join(radii) if radii else "-"


def staging_of(candidate_id: str) -> str:
    match = STAGING_RE.search(candidate_id)
    return f"s{match.group(1)}/l{match.group(2)}" if match else "-"


def round_stats(round_record: dict) -> dict:
    rejections = round_record.get("rejections") or ()
    families = Counter()
    radii = Counter()
    stagings = Counter()
    reason_classes = Counter()
    for item in rejections:
        candidate_id = str(item.get("candidate_id"))
        families[family_of(candidate_id)] += 1
        radii[radius_of(candidate_id)] += 1
        stagings[staging_of(candidate_id)] += 1
        for cls in item.get("classes") or ():
            reason_classes[str(cls)] += 1
    return {
        "round": round_record.get("round"),
        "plan_status": round_record.get("plan_status"),
        "candidates": round_record.get("candidate_count"),
        "feasible": round_record.get("feasible_count"),
        "selected": round_record.get("selected_candidate_id"),
        "strategy": (round_record.get("strategy") or {}).get("strategy_id"),
        "families": dict(sorted(families.items())),
        "radii": dict(sorted(radii.items())),
        "stagings": dict(sorted(stagings.items())),
        "reason_classes": dict(sorted(reason_classes.items())),
        "recorded_rejections": len(rejections),
    }


def target_stats(item: dict) -> dict:
    return {
        "target_id": item["target_id"],
        "binding": item.get("binding_status"),
        "route_feasible": item.get("route_feasible"),
        "termination": item.get("termination"),
        "route_state": (item.get("assessment") or {}).get("route_state"),
        "composition": item.get("composition_status"),
        "validation_ok": item.get("validation_ok"),
        "rejection_reasons": list(item.get("rejection_reasons") or ()),
        "rounds": [round_stats(rd) for rd in item.get("rounds") or ()],
    }


def main() -> int:
    path = Path(sys.argv[1] if len(sys.argv) > 1 else "artifacts/cap-18-03-02-04/route_discovery.json")
    payload = json.loads(path.read_text(encoding="utf-8"))
    for item in payload.get("results") or ():
        stats = target_stats(item)
        print(json.dumps(stats, indent=1, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
