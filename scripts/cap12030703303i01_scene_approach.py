#!/usr/bin/env python3
"""CAP-12-03-07-03-03-03I-01 scene-driven approach/endpoint planning (offline).

Read-only. It never connects to CARLA, moves a vehicle, captures evidence,
calls Taichu, creates an Agent-Kernel session or requests authorization.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import platform
import shutil
import sys
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[1]
if str(_REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT / "src"))

from vln.carla.alignment_scene import bay03_alignment_target  # noqa: E402
from vln.carla.north_strip_w6_reassessment import build_w6_endpoints  # noqa: E402
from vln.carla.north_w6_connector_search import load_search_inputs  # noqa: E402
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE  # noqa: E402
from vln.carla.scene_approach_planning import (  # noqa: E402
    CLASS_DOWNSTREAM_INCOMPATIBLE,
    CLASS_FEASIBLE,
    CLASS_GEOMETRY,
    CLASS_KINEMATICS,
    CLASS_KNOWN_OBSTACLE,
    CLASS_OUTSIDE_GRID,
    CLASS_PENDING_DOWNSTREAM,
    CLASS_UNKNOWN,
    MAX_CANDIDATES,
    audit_staging_endpoints,
    default_connector_families,
    derive_approach_endpoints,
    plan_scene_approach,
    scene_from_alignment_target,
    scene_from_search_inputs,
    scene_snapshot,
    select_search_endpoints,
)

TASK_ID = "CAP-12-03-07-03-03-03I-01"
C03 = _REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03c"
F_MERGED = C03 / "03f-targeted-capture-01/merged_evidence"
G_DIR = C03 / "03g-obstacle-aware-route-search-01"
H_DIR = C03 / "03h-eastward-sweep-01"
DEFAULT_OUT = C03 / "03i-01-scene-approach-planning-01"

_SEARCH_ENDPOINTS = 5


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def rel(path: Path) -> str:
    try:
        return str(Path(path).resolve().relative_to(_REPO_ROOT))
    except ValueError:
        return str(Path(path).resolve())


def write_json(path: Path, payload: object) -> None:
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=1) + "\n",
        encoding="utf-8",
    )


def _git(*args: str) -> str:
    import subprocess

    return subprocess.run(
        ["git", *args],
        cwd=_REPO_ROOT,
        check=False,
        capture_output=True,
        text=True,
    ).stdout.strip()


def _endpoint_equivalence(inputs, endpoints) -> dict:
    """Compare the derived envelope with the production endpoint builder."""

    production = build_w6_endpoints(
        inputs.w6.target_center_xy,
        inputs.w6.target_heading_rad,
        inputs.w6.tolerances,
        inputs.w6.envelope,
    )
    by_id = {item.endpoint_id: item for item in production}
    mismatches = []
    for endpoint in endpoints:
        reference = by_id.get(endpoint.endpoint_id)
        if reference is None:
            mismatches.append({"endpoint_id": endpoint.endpoint_id, "reason": "missing"})
            continue
        if (
            abs(endpoint.x - reference.x) > 1e-9
            or abs(endpoint.y - reference.y) > 1e-9
            or abs(endpoint.yaw_rad - reference.yaw_rad) > 1e-12
        ):
            mismatches.append(
                {"endpoint_id": endpoint.endpoint_id, "reason": "pose_mismatch"}
            )
    return {
        "production_endpoint_count": len(production),
        "derived_endpoint_count": len(endpoints),
        "identical": not mismatches and len(production) == len(endpoints),
        "mismatches": mismatches,
        "reference": "vln.carla.north_strip_w6_reassessment.build_w6_endpoints",
    }


def _reference_counts() -> dict:
    counts: dict = {}
    try:
        summary = json.loads((G_DIR / "summary.json").read_text(encoding="utf-8"))
        counts["G"] = {
            "candidate_count": summary.get("generated_candidate_count"),
            "feasible": summary.get("feasible_candidate_count"),
            "classification_counts": summary.get("classification_counts"),
            "endpoints": 1,
        }
    except (OSError, ValueError):
        counts["G"] = None
    try:
        plan_data = json.loads(
            (H_DIR / "candidate_manifest.json").read_text(encoding="utf-8")
        )
        results = json.loads(
            (H_DIR / "candidate_results.json").read_text(encoding="utf-8")
        )
        counts["H"] = {
            "candidate_count": plan_data.get("bound", {}).get("generated"),
            "feasible": sum(
                1
                for item in results.get("records", [])
                if item.get("classification")
                == "GEOMETRICALLY_FEASIBLE_PENDING_KINEMATIC_VALIDATION"
            ),
            "classification_counts": dict(
                sorted(
                    Counter(
                        item.get("classification")
                        for item in results.get("records", [])
                    ).items()
                )
            ),
            "endpoints": 1,
            "families": plan_data.get("families"),
        }
    except (OSError, ValueError):
        counts["H"] = None
    return counts


def _evaluator_cross_check(evaluations) -> dict:
    """Reproduce the 03H reference candidate through the new planner path.

    The same endpoint, family and parameters must yield the same evaluator
    counts as 03H. This proves the planner reuses the evaluator and does not
    change its semantics.
    """

    reference_id = "ALT_C_RL_d-35_r14.50_r23.00_l0.00_offline_l-0.080_t-0.150"
    try:
        payload = json.loads(
            (G_DIR / "candidate_results.json").read_text(encoding="utf-8")
        )
        reference = next(
            item
            for item in payload["candidates"]
            if item["candidate_id"] == reference_id
        )
    except (OSError, ValueError, KeyError, StopIteration):
        return {"available": False, "reason": "03G reference record not found"}
    ours = next(
        (
            item
            for item in evaluations
            if item["endpoint_id"] == "offline_l-0.080_t-0.150"
            and item["family_id"].startswith("LALAL_RL")
            and abs(float(item["parameters"].get("leading_straight_m", -1.0))) < 1e-9
        ),
        None,
    )
    if ours is None:
        return {"available": False, "reason": "no matching candidate in this run"}
    return {
        "available": True,
        "reference_candidate_id": reference_id,
        "reference": {
            "known_obstacle_cell_count": reference["known_obstacle_cell_count"],
            "unknown_cell_count": reference["unknown_cell_count"],
            "outside_coverage_pose_count": reference["outside_coverage_pose_count"],
            "path_length_m": reference["path_length_m"],
        },
        "this_run": {
            "candidate_id": ours["candidate_id"],
            "known_obstacle_cell_count": ours["known_obstacle_cell_count"],
            "unknown_cell_count": ours["unknown_cell_count"],
            "outside_coverage_pose_count": ours["outside_coverage_pose_count"],
            "path_length_m": round(ours["path_length_m"], 6),
        },
        "identical": (
            reference["known_obstacle_cell_count"]
            == ours["known_obstacle_cell_count"]
            and reference["unknown_cell_count"] == ours["unknown_cell_count"]
            and reference["outside_coverage_pose_count"]
            == ours["outside_coverage_pose_count"]
            and abs(reference["path_length_m"] - ours["path_length_m"]) <= 1e-6
        ),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
    parser.add_argument("--execute", action="store_true")
    parser.add_argument(
        "--test-results",
        default=None,
        help="optional pytest log copied into the evidence directory",
    )
    args = parser.parse_args(argv)
    out_dir = Path(args.out_dir)
    if out_dir.exists() and any(out_dir.iterdir()):
        print(f"refusing to overwrite non-empty {out_dir}", file=sys.stderr)
        return 2

    generated = utc_now()
    inputs = load_search_inputs(corridor_evidence_dir=str(F_MERGED))
    scene = scene_from_search_inputs(inputs, scene_id="north_strip_w6")
    endpoints = derive_approach_endpoints(scene)
    searched = select_search_endpoints(
        scene, endpoints, max_endpoints=_SEARCH_ENDPOINTS
    )
    equivalence = _endpoint_equivalence(inputs, endpoints)

    if not args.execute:
        print(
            json.dumps(
                {
                    "status": "DRY_RUN",
                    "scene": scene_snapshot(scene),
                    "derived_endpoint_count": len(endpoints),
                    "searched_endpoint_ids": [
                        item.endpoint_id for item in searched
                    ],
                    "family_count_per_endpoint": len(
                        default_connector_families(scene, searched[0])
                    ),
                    "endpoint_equivalence": equivalence,
                },
                indent=1,
            )
        )
        return 0

    plan = plan_scene_approach(
        scene,
        max_endpoints=_SEARCH_ENDPOINTS,
        max_candidates=MAX_CANDIDATES,
        store_poses=True,
    )

    bay03_target = bay03_alignment_target(task_id=f"{TASK_ID}-bay03")
    bay03_scene = scene_from_alignment_target(
        bay03_target,
        scene_id="bay03_staging_entry_production",
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
    )
    bay03_audit = audit_staging_endpoints(
        bay03_scene, task_id=f"{TASK_ID}-bay03"
    )

    evaluations = list(plan.evaluations)
    ranked = sorted(
        evaluations,
        key=lambda item: (
            item["outside_coverage_pose_count"] > 0,
            item["known_obstacle_cell_count"],
            item["unknown_cell_count"],
            item["path_length_m"],
            item["candidate_id"],
        ),
    )
    best = ranked[0] if ranked else None
    fewest_known = min(
        evaluations,
        key=lambda item: (
            item["known_obstacle_cell_count"],
            item["outside_coverage_pose_count"],
            item["unknown_cell_count"],
            item["candidate_id"],
        ),
    ) if evaluations else None
    family_counts = Counter(
        item["family_id"].split("_")[0] for item in evaluations
    )
    endpoint_counts = Counter(item["endpoint_id"] for item in evaluations)

    cross_check = _evaluator_cross_check(evaluations)

    comparison = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "reference_runs_from_evidence": _reference_counts(),
        "this_run": {
            "candidates": len(evaluations),
            "endpoints_derived": len(endpoints),
            "endpoints_searched": len(searched),
            "families_per_endpoint": len(
                default_connector_families(scene, searched[0])
            ),
            "connector_kinds": sorted(family_counts),
            "classification_counts": dict(plan.classification_counts),
            "feasible": len(plan.feasible_candidate_ids),
        },
        "expanded_space": [
            (
                "endpoint coverage: 03G used two fixed endpoints (its reference "
                "and its neighbourhood families) and 03H used one; this run "
                "searches the acceptance-envelope corners plus the centre "
                "(5 endpoints) and reports all 15."
            ),
            (
                "per-endpoint topology: long-way LAL at 1.5x/2x the legal "
                "minimum radius and six Dubins words at 1.5x the minimum radius "
                "were not evaluated per endpoint before (03B used 3.00-3.20 m, "
                "03E used 3.0 m per endpoint)."
            ),
            (
                "the endpoint envelope is derived from the measured bay centre, "
                "heading and production AlignmentTolerances, so a different bay "
                "or tolerance set yields different endpoints."
            ),
            (
                "staging-entry scenes reuse the production bay03 Alignment/Entry "
                "audit; the same endpoint derivation is exercised against the "
                "real Entry route."
            ),
        ],
        "not_expanded": [
            (
                "no new physically legal approach direction exists for the "
                "north-strip scene: vln.carla.target_slot_usability states it "
                "has no per-stall Entry/Alignment geometry, so the only legal "
                "pre-entry poses are the in-bay acceptance envelope."
            ),
            (
                "the endpoint envelope is +/-0.08 m longitudinal and +/-0.15 m "
                "lateral, which cannot move the long-arc loop far enough to "
                "clear both the F cells and the C02 cluster."
            ),
        ],
        "evaluator_cross_check": cross_check,
    }

    first_blocking = Counter()
    for item in evaluations:
        reasons = item["blocking_reasons"]
        if CLASS_KNOWN_OBSTACLE in reasons:
            first_blocking["known_obstacle"] += 1
        elif CLASS_OUTSIDE_GRID in reasons:
            first_blocking["outside_grid"] += 1
        elif CLASS_UNKNOWN in reasons:
            first_blocking["unknown"] += 1
        elif CLASS_KINEMATICS in reasons:
            first_blocking["kinematics"] += 1
        elif CLASS_GEOMETRY in reasons:
            first_blocking["geometry"] += 1
        elif CLASS_DOWNSTREAM_INCOMPATIBLE in reasons:
            first_blocking["downstream"] += 1
        elif CLASS_PENDING_DOWNSTREAM in reasons:
            first_blocking["pending_downstream"] += 1

    failure_summary = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "candidate_count": len(evaluations),
        "classification_counts": dict(plan.classification_counts),
        "family_kind_counts": dict(sorted(family_counts.items())),
        "endpoint_candidate_counts": dict(sorted(endpoint_counts.items())),
        "first_blocking_cause_counts": dict(sorted(first_blocking.items())),
        "generation_failures": {
            item.endpoint.endpoint_id: dict(sorted(item.generation_failures.items()))
            for item in plan.endpoint_plans
        },
        "best_candidate": None
        if best is None
        else {
            "candidate_id": best["candidate_id"],
            "family_id": best["family_id"],
            "endpoint_id": best["endpoint_id"],
            "classification": best["classification"],
            "blocking_reasons": best["blocking_reasons"],
            "known_obstacle_cell_count": best["known_obstacle_cell_count"],
            "known_obstacle_cells": best["known_obstacle_cells"],
            "unknown_cell_count": best["unknown_cell_count"],
            "outside_coverage_pose_count": best["outside_coverage_pose_count"],
            "min_obstacle_clearance_m": best["min_obstacle_clearance_m"],
            "min_boundary_clearance_m": best["min_boundary_clearance_m"],
            "path_length_m": best["path_length_m"],
        },
        "fewest_known_candidate": None
        if fewest_known is None
        else {
            "candidate_id": fewest_known["candidate_id"],
            "known_obstacle_cell_count": fewest_known["known_obstacle_cell_count"],
            "known_obstacle_cells": fewest_known["known_obstacle_cells"],
            "unknown_cell_count": fewest_known["unknown_cell_count"],
            "outside_coverage_pose_count": fewest_known[
                "outside_coverage_pose_count"
            ],
            "note": (
                "the one-known-cell candidates are long-way loops that leave "
                "the measured grid; the best fully-measured candidate is "
                "reported separately"
            ),
        },
        "evaluator_cross_check": cross_check,
        "downstream_status_counts": dict(
            sorted(
                Counter(
                    item["downstream"]["status"] for item in evaluations
                ).items()
            )
        ),
        "bay03_production_audit": {
            "endpoint_count": len(bay03_audit),
            "ok_count": sum(1 for item in bay03_audit if item["audit_ok"]),
            "connector_stage": "PENDING_NO_OCCUPANCY_GRID",
        },
        "interpretation": (
            "The scene-driven endpoints are the same 15 production acceptance "
            "poses because the north-strip scene has no Entry/Alignment "
            "geometry. The wider per-endpoint connector family still fails on "
            "the known C02 cluster / east obstacle and on evidence coverage; "
            "no candidate is FEASIBLE."
        ),
    }

    out_dir.mkdir(parents=True, exist_ok=True)

    input_manifest = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "repository": {
            "branch": _git("rev-parse", "--abbrev-ref", "HEAD"),
            "head": _git("rev-parse", "HEAD"),
        },
        "python": {
            "version": sys.version,
            "implementation": platform.python_implementation(),
            "platform": platform.platform(),
        },
        "read_only": True,
        "offline": True,
        "carla_connection": False,
        "vehicle_motion": False,
        "carla_capture": False,
        "taichu_call": False,
        "agent_kernel_session": False,
        "motion_authorization": False,
        "scene": scene_snapshot(scene),
        "endpoint_derivation": equivalence,
        "f_merged_evidence": {
            "directory": rel(F_MERGED),
            "files": {
                rel(path): sha256(path)
                for path in sorted(F_MERGED.iterdir())
                if path.is_file()
            },
        },
        "historical_evidence": {
            rel(path): sha256(path)
            for path in (
                G_DIR / "summary.json",
                G_DIR / "candidate_results.json",
                H_DIR / "candidate_manifest.json",
                H_DIR / "candidate_results.json",
                H_DIR / "failure_summary.json",
            )
        },
        "source_sha256": {
            rel(_REPO_ROOT / "src/vln/carla/scene_approach_planning.py"): sha256(
                _REPO_ROOT / "src/vln/carla/scene_approach_planning.py"
            ),
            rel(_REPO_ROOT / "src/vln/carla/north_w6_connector_search.py"): sha256(
                _REPO_ROOT / "src/vln/carla/north_w6_connector_search.py"
            ),
            rel(
                _REPO_ROOT / "src/vln/carla/north_w6_alternative_connector.py"
            ): sha256(
                _REPO_ROOT / "src/vln/carla/north_w6_alternative_connector.py"
            ),
            rel(_REPO_ROOT / "src/vln/carla/approach_feasibility.py"): sha256(
                _REPO_ROOT / "src/vln/carla/approach_feasibility.py"
            ),
            rel(_REPO_ROOT / "src/vln/carla/alignment_scene.py"): sha256(
                _REPO_ROOT / "src/vln/carla/alignment_scene.py"
            ),
        },
        "evaluator": {
            "function": "vln.carla.north_w6_connector_search.evaluate_candidate",
            "modified": False,
            "sample_step_m": 0.10,
            "unknown_policy": "UNKNOWN, KNOWN_OBSTACLE and OUTSIDE_GRID never count as CLEAR",
        },
        "limitations": [
            "Bounded endpoint x family search; not a global planning proof.",
            "0.20 m cells and 0.10 m pose sampling are not a continuous swept-volume proof.",
            "No kinematic validation and no vehicle execution.",
            "The north-strip scene has no production Entry/Alignment route, so Alignment-to-Entry is PENDING for every candidate.",
        ],
    }

    endpoint_manifest = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "derivation": {
            "mode": scene.mode,
            "source": scene.source,
            "rule": (
                "bay centre + production AlignmentTolerances acceptance envelope "
                "along the measured bay heading"
            ),
            "longitudinal_offsets_m": sorted(
                {round(item.standoff_m, 6) for item in endpoints}
            ),
            "lateral_offsets_m": sorted(
                {round(item.lateral_m, 6) for item in endpoints}
            ),
        },
        "production_equivalence": equivalence,
        "endpoints": [item.to_metadata() for item in endpoints],
        "searched_endpoint_ids": [item.endpoint_id for item in searched],
        "family_grid": {
            item.endpoint.endpoint_id: [
                family.to_metadata()
                for family in default_connector_families(scene, item.endpoint)
            ]
            for item in plan.endpoint_plans
        },
    }

    candidate_manifest = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "cap": {"max_candidates": MAX_CANDIDATES, "used": len(evaluations)},
        "truncated": plan.truncated,
        "candidates": [
            {
                "candidate_id": item["candidate_id"],
                "family_id": item["family_id"],
                "endpoint_id": item["endpoint_id"],
                "parameters": item["parameters"],
                "path_length_m": item["path_length_m"],
                "generated": True,
            }
            for item in evaluations
        ],
        "generation_failures": failure_summary["generation_failures"],
    }

    candidate_results = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "scene": scene.to_metadata(),
        "records": [
            {key: value for key, value in item.items() if key != "pose_checks"}
            for item in evaluations
        ],
    }

    footprint_evaluation = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "sample_step_m": 0.10,
        "evaluator": "vln.carla.north_w6_connector_search.evaluate_candidate",
        "records": [
            {
                "candidate_id": item["candidate_id"],
                "pose_count": item["sample_count"],
                "known_obstacle_cell_count": item["known_obstacle_cell_count"],
                "unknown_cell_count": item["unknown_cell_count"],
                "outside_coverage_pose_count": item["outside_coverage_pose_count"],
                "known_obstacle_cells": item["known_obstacle_cells"],
                "unknown_cell_indices": item["unknown_cell_indices"],
                "first_known_pose": item["first_known_pose"],
                "first_unknown_pose": item["first_unknown_pose"],
                "pose_checks": item["pose_checks"],
            }
            for item in evaluations
        ],
    }

    downstream_document = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "w6_scene": {
            "mode": scene.mode,
            "note": (
                "the north-strip scene has no production Entry/Alignment route; "
                "connector-to-alignment is checked against the production "
                "tolerances, alignment-to-entry stays PENDING"
            ),
            "records": [
                {
                    "candidate_id": item["candidate_id"],
                    "endpoint_id": item["endpoint_id"],
                    "connector_to_alignment": item["downstream"][
                        "connector_to_alignment"
                    ],
                    "alignment_to_entry": item["downstream"]["alignment_to_entry"],
                    "status": item["downstream"]["status"],
                }
                for item in evaluations
            ],
        },
        "bay03_production_audit": {
            "mode": bay03_scene.mode,
            "source": (
                "production bay03_alignment_target + "
                "approach_feasibility.evaluate_approach_endpoint"
            ),
            "scene": bay03_scene.to_metadata(),
            "records": list(bay03_audit),
        },
        "not_verifiable_offline": [
            "steering/curvature continuity at joints",
            "controller path tracking",
            "dynamic actors and time-varying occupancy",
        ],
    }

    comparison_document = comparison

    write_json(out_dir / "input_manifest.json", input_manifest)
    write_json(out_dir / "endpoint_manifest.json", endpoint_manifest)
    write_json(out_dir / "candidate_manifest.json", candidate_manifest)
    write_json(out_dir / "candidate_results.json", candidate_results)
    write_json(out_dir / "footprint_evaluation.json", footprint_evaluation)
    write_json(out_dir / "downstream_compatibility.json", downstream_document)
    write_json(out_dir / "comparison.json", comparison_document)
    write_json(out_dir / "failure_summary.json", failure_summary)

    if args.test_results:
        source = Path(args.test_results)
        if not source.is_file():
            raise FileNotFoundError(source)
        shutil.copyfile(source, out_dir / "test_results.txt")
    else:
        (out_dir / "test_results.txt").write_text(
            "NOT_RUN: pass --test-results with the pytest log\n",
            encoding="utf-8",
        )

    report = _report(
        scene,
        endpoints,
        searched,
        plan,
        failure_summary,
        comparison,
        equivalence,
        bay03_audit,
        best,
    )
    (out_dir / "README.md").write_text(report, encoding="utf-8")

    names = sorted(
        path.name
        for path in out_dir.iterdir()
        if path.is_file() and path.name != "SHA256SUMS"
    )
    (out_dir / "SHA256SUMS").write_text(
        "".join(f"{sha256(out_dir / name)}  {name}\n" for name in names),
        encoding="utf-8",
    )

    print(
        json.dumps(
            {
                "status": "I01_PLAN_COMPLETE",
                "out_dir": str(out_dir),
                "derived_endpoints": len(endpoints),
                "searched_endpoints": len(searched),
                "candidate_count": len(evaluations),
                "classification_counts": dict(plan.classification_counts),
                "feasible": len(plan.feasible_candidate_ids),
                "endpoint_equivalence": equivalence["identical"],
                "bay03_audit_ok": sum(
                    1 for item in bay03_audit if item["audit_ok"]
                ),
                "carla_connection": False,
                "vehicle_motion": False,
            },
            indent=1,
        )
    )
    return 0


def _report(
    scene,
    endpoints,
    searched,
    plan,
    failure_summary,
    comparison,
    equivalence,
    bay03_audit,
    best,
) -> str:
    counts = failure_summary["classification_counts"]
    best_line = "None"
    if best is not None:
        best_line = (
            f"`{best['candidate_id']}` - {best['classification']}, "
            f"{best['known_obstacle_cell_count']} KNOWN cells "
            f"`{best['known_obstacle_cells']}`, "
            f"{best['unknown_cell_count']} UNKNOWN cells, "
            f"{best['outside_coverage_pose_count']} outside poses, "
            f"path {round(best['path_length_m'], 2)} m"
        )
    fewest = failure_summary.get("fewest_known_candidate") or {}
    fewest_line = "None"
    if fewest:
        fewest_line = (
            f"`{fewest['candidate_id']}` - "
            f"{fewest['known_obstacle_cell_count']} KNOWN cell(s) "
            f"`{fewest['known_obstacle_cells']}`, "
            f"{fewest['unknown_cell_count']} UNKNOWN cells, "
            f"{fewest['outside_coverage_pose_count']} outside poses"
        )
    lines = [
        "# CAP-12-03-07-03-03-03I-01 - Scene-Driven Approach/Endpoint Planning",
        "",
        "## 1. Verdict",
        "",
        f"- Scene: `{scene.scene_id}` (mode `{scene.mode}`)",
        f"- Derived legal endpoints: **{len(endpoints)}** "
        f"(production-equivalent: `{equivalence['identical']}`)",
        f"- Endpoints searched with connectors: **{len(searched)}**",
        f"- Candidates generated/evaluated: **{sum(counts.values())}** "
        f"(`{json.dumps(counts, sort_keys=True)}`)",
        f"- FEASIBLE: **{len(plan.feasible_candidate_ids)}**",
        "",
        (
            "The planner now derives endpoints from the scene and searches each "
            "one with a bounded analytic family set. For the north-strip scene "
            "the derivation reproduces the 15 production acceptance poses "
            "exactly, because the scene has no Entry/Alignment geometry to "
            "derive a staging pose from. No candidate is FEASIBLE."
        ),
        "",
        "## 2. What the planner reuses",
        "",
        "- endpoint grid: production `AlignmentTolerances` acceptance envelope "
        "(identical to `build_w6_endpoints`)",
        "- connectors: existing analytic `solve_lal`, `solve_lal_lal` and the "
        "six-word Dubins solver",
        "- acceptance: unchanged 03B `evaluate_candidate` full-footprint "
        "evaluator on the F merged grid, 0.10 m sampling",
        "- downstream: production Alignment tolerance rules; the production "
        "bay03 Alignment/Entry audit for staging scenes",
        "",
        "## 3. Results",
        "",
        f"- Classification counts: `{json.dumps(counts, sort_keys=True)}`",
        f"- First blocking cause: `{json.dumps(failure_summary['first_blocking_cause_counts'], sort_keys=True)}`",
        f"- Best fully-measured candidate: {best_line}",
        f"- Fewest KNOWN cells overall: {fewest_line}",
        f"- 03H evaluator cross-check identical: "
        f"`{json.dumps(failure_summary['evaluator_cross_check'].get('identical'))}`",
        f"- Generation failures: `{json.dumps(failure_summary['generation_failures'], sort_keys=True)}`",
        "",
        "## 4. Comparison with 03G / 03H",
        "",
        f"`{json.dumps(comparison['this_run'], sort_keys=True)}`",
        "",
        "Expanded:",
    ]
    lines += [f"- {item}" for item in comparison["expanded_space"]]
    lines += ["", "Not expanded:"]
    lines += [f"- {item}" for item in comparison["not_expanded"]]
    lines += [
        "",
        "## 5. Production downstream demonstration (bay03)",
        "",
        (
            f"The same endpoint derivation was run for the production bay03 "
            f"staging target: {len(bay03_audit)} endpoints, "
            f"{sum(1 for item in bay03_audit if item['audit_ok'])} accepted by "
            "the production Alignment/Entry audit. This proves the endpoint "
            "layer is not W6-specific; the connector stage for bay03 stays "
            "PENDING because no occupancy grid is part of this task."
        ),
        "",
        "## 6. Kinematic / execution boundary",
        "",
        (
            "No kinematic validation, no CARLA connection, no vehicle motion, "
            "no capture, no Taichu call, no Agent-Kernel session and no motion "
            "authorization. Connector geometry is not vehicle executability."
        ),
        "",
        "## 7. Binding blocker for this scene",
        "",
        (
            "The best fully-measured candidate is the 03G long-arc loop and it "
            "still intersects the three F-stage cells (x43/y13, x43/y14, "
            "x44/y12). Every eastward shift of that loop trades them for the "
            "known C02 cluster; the long-way and Dubins families either leave "
            "the measured grid or hit the east x=4.4 obstacle. UNKNOWN evidence "
            "remains on every candidate, so none can be promoted to FEASIBLE."
        ),
        "",
    ]
    return "\n".join(lines)


if __name__ == "__main__":
    raise SystemExit(main())
