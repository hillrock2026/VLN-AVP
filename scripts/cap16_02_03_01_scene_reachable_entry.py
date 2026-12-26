"""CAP-16-02-03-01 offline scene regression: reproducible candidate generation.

Reads the real bay-03 geometry probe, regenerates the pre-change candidate set
and the enhanced scene-derived reachable family through the *production*
pipeline, and writes a deterministic JSON + Markdown summary.  No CARLA, Kernel
or motion is involved; a selected candidate is a planning result, never an
execution authorization.

Usage:
    PYTHONPATH=src python scripts/cap16_02_03_01_scene_reachable_entry.py
"""

from __future__ import annotations

import collections
import datetime
import json
import math
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.entry_maneuvers import generate_entry_candidates  # noqa: E402
from vln.carla.entry_scene import (  # noqa: E402
    build_bay03_entry_route,
    select_profile_entry_route,
)
from vln.carla.entry_reachability import (  # noqa: E402
    PRODUCTION_CLOSED_LOOP_EVIDENCE,
    SteeringModel,
)
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT  # noqa: E402
from vln.carla.target_profiles import require_target_profile  # noqa: E402
from vln.carla.underground_carpark_parking import (  # noqa: E402
    PARKING_ENTRY_XY,
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_XY,
)

PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"
OUT_DIR = REPO_ROOT / "docs/evidence/cap-16-02-03-01"
REAL_POSE = (-4.0633, -17.1743, math.radians(-89.7109))


def _git(*args: str) -> str:
    try:
        return subprocess.run(
            ["git", "-C", str(REPO_ROOT), *args],
            check=True,
            capture_output=True,
            text=True,
        ).stdout.strip()
    except Exception:  # pragma: no cover - evidence tooling only
        return ""


def _binding_layer(reachability: dict) -> str:
    if not reachability:
        return "build_failed"
    if reachability.get("geometric_status") != "FEASIBLE":
        return "geometry"
    if reachability.get("physical_steering_status") != "FEASIBLE":
        return "physical_steering"
    if reachability.get("command_mapping_status") != "FEASIBLE":
        return "command_mapping"
    closed_loop = reachability.get("closed_loop_status")
    if closed_loop == "FEASIBLE":
        return "execution_ready"
    if closed_loop == "UNKNOWN":
        return "closed_loop_evidence_unknown"
    return "closed_loop_evidence_infeasible"


def _summarise_candidates(candidates: list[dict]) -> dict:
    families = collections.Counter(item["family"] for item in candidates)
    statuses = collections.Counter(item["status"] for item in candidates)
    overall = collections.Counter(
        (item.get("reachability") or {}).get("overall_reachability")
        for item in candidates
    )
    layers = collections.Counter(
        _binding_layer(item.get("reachability") or {}) for item in candidates
    )
    execution_ready = sum(
        1
        for item in candidates
        if (item.get("reachability") or {}).get("execution_ready") is True
    )
    validated = [
        item for item in candidates if item["status"] == "VALIDATED"
    ]
    best_steer = min(
        (
            item
            for item in validated
            if (item.get("reachability") or {}).get("required_steer_deg")
            is not None
        ),
        key=lambda item: item["reachability"]["required_steer_deg"],
        default=None,
    )
    best_summary = None
    if best_steer is not None:
        reach = best_steer["reachability"]
        best_summary = {
            "candidate_id": best_steer["candidate_id"],
            "family": best_steer["family"],
            "route_length_m": best_steer["route_length_m"],
            "required_steer_deg": reach["required_steer_deg"],
            "required_command": reach["required_command"],
            "min_curvature_radius_m": reach["min_curvature_radius_m"],
            "overall_reachability": reach["overall_reachability"],
            "execution_ready": reach["execution_ready"],
            "min_obstacle_clearance_m": best_steer.get(
                "min_obstacle_clearance_m"
            ),
        }
    feasible_radii = [
        float(item["reachability"]["min_curvature_radius_m"])
        for item in candidates
        if (item.get("reachability") or {}).get("geometric_status") == "FEASIBLE"
        and (item.get("reachability") or {}).get("physical_steering_status")
        == "FEASIBLE"
        and (item.get("reachability") or {}).get("command_mapping_status")
        == "FEASIBLE"
        and (item.get("reachability") or {}).get("min_curvature_radius_m")
        is not None
    ]
    return {
        "candidate_count": len(candidates),
        "family_counts": dict(sorted(families.items())),
        "status_counts": dict(sorted(statuses.items())),
        "overall_reachability_counts": {
            str(key): value for key, value in sorted(overall.items())
        },
        "binding_layer_counts": dict(sorted(layers.items())),
        "execution_ready_count": execution_ready,
        "lowest_steer_validated_candidate": best_summary,
        "max_geometry_physical_command_feasible_radius_m": (
            round(max(feasible_radii), 4) if feasible_radii else None
        ),
    }


def main() -> int:
    if not PROBE.is_file():
        print(f"missing probe evidence: {PROBE}", file=sys.stderr)
        return 2
    payload = json.loads(PROBE.read_text(encoding="utf-8"))
    obstacles = tuple(
        (float(point[0]), float(point[1]))
        for point in payload["obstacle_points"]
    )

    baseline_route, _baseline_audit = build_bay03_entry_route(
        task_id="cap16-02-03-01-baseline",
        actual_pose=REAL_POSE,
        obstacle_points=obstacles,
    )
    baseline = generate_entry_candidates(
        task_id="cap16-02-03-01-baseline",
        start_pose=REAL_POSE,
        production_route=baseline_route,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        include_scene_reachable=False,
    )
    baseline_meta = [item.to_metadata() for item in baseline]

    route, audit = select_profile_entry_route(
        require_target_profile("bay03", "park_slot"),
        task_id="cap16-02-03-01-enhanced",
        actual_pose=REAL_POSE,
        obstacle_points=obstacles,
    )
    selection = audit["candidate_selection"]
    enhanced_meta = selection["candidates"]

    model = SteeringModel.from_production()
    support_deg = (
        PRODUCTION_CLOSED_LOOP_EVIDENCE.response_ratio_low
        * model.max_steer_deg
        * model.command_limit
    )
    upper_deg = (
        PRODUCTION_CLOSED_LOOP_EVIDENCE.response_ratio_high
        * model.max_steer_deg
        * model.command_limit
    )
    support_radius_m = model.wheelbase_m / math.tan(math.radians(support_deg))

    selected = selection.get("selected")
    enhanced_summary = _summarise_candidates(enhanced_meta)
    max_feasible_radius = enhanced_summary[
        "max_geometry_physical_command_feasible_radius_m"
    ]
    scene_ceiling = {
        "max_geometry_physical_command_feasible_radius_m": max_feasible_radius,
        "closed_loop_support_min_radius_m": round(support_radius_m, 4),
        "radius_gap_m": (
            None
            if max_feasible_radius is None
            else round(support_radius_m - float(max_feasible_radius), 4)
        ),
        "note": (
            "closed-loop evidence needs this radius to prove tracking; the "
            "larger-radius candidates within the Entry budget do not reach it"
        ),
    }
    result = {
        "schema": "vln.carla.cap16_02_03_01.scene_reachable_entry.v1",
        "generated_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "read_only": True,
        "inputs": {
            "geometry_probe": str(PROBE.relative_to(REPO_ROOT)),
            "obstacle_point_count": len(obstacles),
            "ego_pose": {
                "x": REAL_POSE[0],
                "y": REAL_POSE[1],
                "yaw_deg": round(math.degrees(REAL_POSE[2]), 6),
            },
            "target_pose": {
                "x": PARKING_SLOT_XY[0],
                "y": PARKING_SLOT_XY[1],
                "yaw_deg": round(math.degrees(PARKING_SLOT_HEADING_RAD), 6),
            },
            "entry_xy": list(PARKING_ENTRY_XY),
            "bay_polygon": [list(point) for point in BAY03_POLYGON],
        },
        "baseline": _summarise_candidates(baseline_meta),
        "enhanced": enhanced_summary,
        "scene_ceiling": scene_ceiling,
        "baseline_family_ids": sorted(
            item["candidate_id"] for item in baseline_meta
        ),
        "selected": selected,
        "selected_route": (
            None
            if selected is None
            else {
                "route_hash": route.route_hash,
                "route_id": route.route_id,
                "point_count": len(route.points),
                "points": [
                    [round(float(x), 6), round(float(y), 6)]
                    for x, y in route.points
                ],
            }
        ),
        "selected_reachability": audit.get("reachability"),
        "execution_ready": audit.get("execution_ready"),
        "closed_loop_evidence": {
            "source_id": PRODUCTION_CLOSED_LOOP_EVIDENCE.source_id,
            "sample_count": PRODUCTION_CLOSED_LOOP_EVIDENCE.sample_count,
            "high_command_sample_count": (
                PRODUCTION_CLOSED_LOOP_EVIDENCE.high_command_sample_count
            ),
            "response_ratio_low": PRODUCTION_CLOSED_LOOP_EVIDENCE.response_ratio_low,
            "response_ratio_median": (
                PRODUCTION_CLOSED_LOOP_EVIDENCE.response_ratio_median
            ),
            "response_ratio_high": PRODUCTION_CLOSED_LOOP_EVIDENCE.response_ratio_high,
            "supported_steer_deg": round(support_deg, 4),
            "proven_infeasible_above_deg": round(upper_deg, 4),
            "supported_min_radius_m": round(support_radius_m, 4),
        },
        "worktree": {
            "branch": _git("rev-parse", "--abbrev-ref", "HEAD"),
            "head": _git("rev-parse", "HEAD"),
            "note": "working tree contains uncommitted changes for this task",
        },
    }

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    (OUT_DIR / "RESULT.json").write_text(
        json.dumps(result, indent=2, sort_keys=False), encoding="utf-8"
    )

    lines = [
        "# CAP-16-02-03-01 offline scene regression",
        "",
        f"- probe: `{PROBE.relative_to(REPO_ROOT)}` "
        f"({len(obstacles)} obstacle points)",
        f"- Ego pose: `{REAL_POSE}`",
        f"- baseline candidates (new family disabled): "
        f"**{result['baseline']['candidate_count']}**",
        f"- enhanced candidates: **{result['enhanced']['candidate_count']}**",
        f"- enhanced families: `{result['enhanced']['family_counts']}`",
        f"- enhanced status: `{result['enhanced']['status_counts']}`",
        f"- enhanced overall reachability: "
        f"`{result['enhanced']['overall_reachability_counts']}`",
        f"- enhanced binding layer: "
        f"`{result['enhanced']['binding_layer_counts']}`",
        f"- execution_ready count: **{result['enhanced']['execution_ready_count']}**",
        f"- selected: `{None if selected is None else selected['candidate_id']}`",
        f"- max geometry/physical/command-feasible radius: "
        f"**{scene_ceiling['max_geometry_physical_command_feasible_radius_m']} m** "
        f"vs closed-loop support {scene_ceiling['closed_loop_support_min_radius_m']} m "
        f"(gap {scene_ceiling['radius_gap_m']} m)",
        "",
        "## Closed-loop evidence band",
        "",
        f"- supported wheel angle: {support_deg:.4f} deg "
        f"(=> radius >= {support_radius_m:.4f} m)",
        f"- proven infeasible above: {upper_deg:.4f} deg",
        "",
        "## Selected candidate",
        "",
        "```",
        json.dumps(selected, indent=2),
        "```",
        "",
        "A candidate is selected for planning only; execution authorization "
        "still requires Alignment completion, Entry authorization and a "
        "single-use Agent-Kernel permit.",
    ]
    (OUT_DIR / "REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    print(
        json.dumps(
            {
                "baseline_candidates": result["baseline"]["candidate_count"],
                "enhanced_candidates": result["enhanced"]["candidate_count"],
                "enhanced_families": result["enhanced"]["family_counts"],
                "enhanced_overall": result["enhanced"][
                    "overall_reachability_counts"
                ],
                "binding_layers": result["enhanced"]["binding_layer_counts"],
                "execution_ready_count": result["enhanced"][
                    "execution_ready_count"
                ],
                "selected": None if selected is None else selected["candidate_id"],
                "outputs": [
                    str((OUT_DIR / "RESULT.json").relative_to(REPO_ROOT)),
                    str((OUT_DIR / "REPORT.md").relative_to(REPO_ROOT)),
                ],
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
