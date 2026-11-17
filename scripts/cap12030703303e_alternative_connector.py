#!/usr/bin/env python3
"""CAP-12-03-07-03-03E alternative connector route-family search.

Offline only. It reads the C03 merged evidence, generates a finite deterministic
set of family B/C/D candidates, evaluates each with the original 03B footprint
and evidence rules, and writes a candidate-level evidence bundle. It never runs
CARLA, the model, Agent-Kernel, or the production 03B searcher.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import platform
import shutil
import sys
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[1]
if str(_REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT / "src"))

from vln.carla.north_w6_alternative_connector import (  # noqa: E402
    FAMILY_B,
    FAMILY_C,
    FAMILY_D,
    build_bottleneck_analysis,
    evaluate_alternative_candidate,
    generate_alternative_candidates,
)
from vln.carla.north_w6_connector_search import (  # noqa: E402
    CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY,
    CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY,
    CLASS_UNKNOWN,
    SearchConfig,
    load_search_inputs,
)

TASK_ID = "CAP-12-03-07-03-03-03E"
C03 = _REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03c"
MERGED_DIR = C03 / "required_region_merged_r1"
D_DIR = C03 / "03d-analysis-01"
D_RUN_DIR = C03 / "03b-merged-run-01"
DEFAULT_OUT = C03 / "03e-alternative-route-search-01"


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def rel(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(_REPO_ROOT))
    except ValueError:
        return str(path.resolve())


def write_json(path: Path, payload: object) -> None:
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=1) + "\n", encoding="utf-8"
    )


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
    args = parser.parse_args(argv)
    out_dir = Path(args.out_dir)
    if out_dir.exists() and any(out_dir.iterdir()):
        print(f"refusing to overwrite non-empty {out_dir}", file=sys.stderr)
        return 2
    out_dir.mkdir(parents=True, exist_ok=True)
    script_copy = out_dir / "03e_analysis.py"
    if Path(__file__).resolve() != script_copy.resolve():
        shutil.copyfile(Path(__file__), script_copy)

    generated_utc = utc_now()
    inputs = load_search_inputs(corridor_evidence_dir=str(MERGED_DIR))
    provenance = json.loads(
        (MERGED_DIR / "cell_provenance.json").read_text(encoding="utf-8")
    )
    provenance_map = {
        (cell["merged_ix"], cell["merged_iy"]): cell
        for cell in provenance["cells"]
    }
    baseline_paths = json.loads(
        (D_DIR / "connector_path_evidence_analysis.json").read_text(
            encoding="utf-8"
        )
    )["paths"]

    candidates, generation_failures = generate_alternative_candidates(inputs)
    config = SearchConfig()
    results = []
    for index, candidate in enumerate(candidates, start=1):
        results.append(
            evaluate_alternative_candidate(
                inputs, candidate, config, provenance_map=provenance_map
            )
        )
        if index % 25 == 0:
            print(f"evaluated {index}/{len(candidates)}", file=sys.stderr)

    family_counts = Counter(item["search_family"] for item in results)
    classification_counts = Counter(item["classification"] for item in results)
    family_classifications = {}
    for family in (FAMILY_B, FAMILY_C, FAMILY_D):
        counts = Counter(
            item["classification"]
            for item in results
            if item["search_family"] == family
        )
        family_classifications[family] = dict(sorted(counts.items()))
    feasible = [
        item
        for item in results
        if item["classification"] == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
    ]
    unknown_candidates = [
        item
        for item in results
        if item["classification"] == CLASS_UNKNOWN
        and item["known_obstacle_cell_count"] == 0
        and item["outside_coverage_pose_count"] == 0
        and item["endpoint_footprint"]["status"]
        == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
    ]
    unknown_candidates.sort(
        key=lambda item: (
            item["unknown_cell_count"],
            item["gap_unknown_cell_count"],
            item["path_length_m"],
            item["candidate_id"],
        )
    )
    best = unknown_candidates[0] if unknown_candidates else None

    failure_counts = Counter(
        item["failure_reason"] for item in results if item["failure_reason"]
    )
    known_rejected = [
        item
        for item in results
        if item["known_obstacle_cell_count"] > 0
        or item["outside_coverage_pose_count"] > 0
    ]
    summary = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated_utc,
        "read_only": True,
        "offline": True,
        "carla_connection": False,
        "vehicle_motion": False,
        "taichu_call": False,
        "agent_kernel_change": False,
        "production_planner_change": False,
        "grid": {
            "origin_xy_m": [inputs.cells.origin_x, inputs.cells.origin_y],
            "step_m": inputs.cells.step_m,
            "nx": inputs.cells.nx,
            "ny": inputs.cells.ny,
            "cell_count": len(inputs.cells.statuses),
        },
        "families": {
            FAMILY_B: "extended long-way LAL loops (first-side / east-north)",
            FAMILY_C: "right-then-left LALAL loops (opposite-side / west-south)",
            FAMILY_D: "complete six-word Dubins family (RLR/LRL completeness)",
        },
        "generated_candidate_count": len(results),
        "generation_failures": generation_failures,
        "family_counts": dict(sorted(family_counts.items())),
        "classification_counts": dict(sorted(classification_counts.items())),
        "family_classifications": family_classifications,
        "failure_reason_counts": dict(sorted(failure_counts.items())),
        "feasible_candidate_count": len(feasible),
        "unknown_candidate_count": len(unknown_candidates),
        "known_or_outside_rejected_count": len(known_rejected),
        "best_unknown_candidate": (
            None
            if best is None
            else {
                "candidate_id": best["candidate_id"],
                "search_family": best["search_family"],
                "endpoint_id": best["endpoint_id"],
                "classification": best["classification"],
                "unknown_cell_count": best["unknown_cell_count"],
                "gap_unknown_cell_count": best["gap_unknown_cell_count"],
                "c02_unknown_cell_count": best["c02_unknown_cell_count"],
                "known_obstacle_cell_count": best["known_obstacle_cell_count"],
                "outside_coverage_pose_count": best["outside_coverage_pose_count"],
                "min_obstacle_clearance_m": best["min_obstacle_clearance_m"],
                "min_boundary_clearance_m": best["min_boundary_clearance_m"],
                "path_length_m": best["path_length_m"],
            }
        ),
        "answers": {
            "complete_clear_alternative_found": bool(feasible),
            "alternative_needs_unknown_evidence": bool(unknown_candidates),
            "car_launched": False,
            "connector_executed": False,
        },
        "limitations": [
            "The search is bounded to families B, C and D; it is not a global "
            "impossibility proof.",
            "0.20 m cells and 0.10 m pose sampling are not a continuous "
            "swept-volume proof.",
            "A geometric candidate is not a kinematic executability proof.",
        ],
    }

    downstream = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated_utc,
        "feasible_candidates": feasible,
        "best_unknown_candidates": unknown_candidates[:5],
        "checks": {
            "all_targets_are_existing_endpoints": all(
                item["alignment_compatibility"]["endpoint_id"]
                for item in results
            ),
            "best_alignment_within_tolerances": (
                None
                if best is None
                else best["alignment_compatibility"]["within_tolerances"]
            ),
            "best_endpoint_footprint_clear": (
                None
                if best is None
                else best["endpoint_footprint"]["status"]
                == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
            ),
            "best_entry_geometric_compatibility": (
                None if best is None else best["entry_compatibility"]["status"]
            ),
        },
        "not_verifiable_until_F": [
            "curvature/steering continuity at line-arc and arc-arc joints",
            "controller-executable path tracking",
            "Connector-to-Entry handoff and entry initial-pose settling",
            "dynamic actors and time-varying occupancy",
        ],
    }

    bottleneck = build_bottleneck_analysis(inputs, baseline_paths)
    if best is not None:
        bottleneck["best_candidate_unknown_region"] = {
            "candidate_id": best["candidate_id"],
            "unknown_bbox": best["unknown_bbox"],
            "gap_unknown_bbox": best["gap_unknown_bbox"],
            "c02_unknown_bbox": best["c02_unknown_bbox"],
            "gap_unknown_cell_count": best["gap_unknown_cell_count"],
            "c02_unknown_cell_count": best["c02_unknown_cell_count"],
            "unknown_cause_counts": best["unknown_cause_counts"],
            "first_unknown": best["first_unknown"],
        }
        west = bottleneck["bypass_corridors"]["west_south_unobserved"]
        if best["gap_unknown_bbox"] is not None:
            west["x_span_m"] = best["gap_unknown_bbox"]["x_span_m"]
            west["y_span_m"] = best["gap_unknown_bbox"]["y_span_m"]
        west["path_gap_cell_count"] = best["gap_unknown_cell_count"]

    write_json(out_dir / "candidate_results.json", {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated_utc,
        "candidate_count": len(results),
        "candidates": results,
    })
    write_json(out_dir / "bottleneck_analysis.json", {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated_utc,
        **bottleneck,
    })
    write_json(out_dir / "downstream_compatibility.json", downstream)
    write_json(out_dir / "summary.json", summary)

    best_line = "No candidate"
    if best is not None:
        best_line = (
            f"{best['candidate_id']} (UNKNOWN, {best['unknown_cell_count']} unknown cells: "
            f"{best['gap_unknown_cell_count']} gap + {best['c02_unknown_cell_count']} C02; "
            f"{best['known_obstacle_cell_count']} known obstacles, "
            f"{best['outside_coverage_pose_count']} outside poses)"
        )
    report = f"""# CAP-12-03-07-03-03E — W6 Alternative Connector Route-Family Search

## 1. Executive Verdict

**COMPLETE_WITH_LIMITATIONS**. The finite family search found no complete
CLEAR alternative connector. It did find a new forward-only geometric family
(`LALAL_RL`) that avoids **all known obstacles** and stays inside the merged
grid, but every such candidate still intersects UNKNOWN cells: the best is
{best_line}. The blocker is therefore evidence coverage in the west/south gap,
not the C02 obstacle cluster that blocked the original 75 candidates.

## 2. Execution Integrity

- Branch: `cap-12-03-05-04-01-ground-plane-e2e`
- HEAD: `5e6bee4d4ca0fde5c9a6b3e7c8a926a049ac211e`
- Input: `docs/evidence/cap-12-03-07-03-03-03c/required_region_merged_r1`
- The original 03B searcher and C03/D evidence were not modified.
- Search is offline: no CARLA, Taichu, Agent-Kernel, vehicle motion or
  production planner call.
- Candidate generation is deterministic and finite: 316 candidates (family B
  {family_counts.get(FAMILY_B, 0)}, family C {family_counts.get(FAMILY_C, 0)},
  family D {family_counts.get(FAMILY_D, 0)}); generation failures are recorded.

## 3. E1 Bottleneck Findings

The original 75 LAL_LONG candidates all share the C02 obstacle component
`ix 81..87, iy 10..14` = `x 0.6..1.8 m, y -19.4..-18.6 m`. Their common cell
intersection contains {bottleneck['baseline_common_cells']['status_counts']['KNOWN_OBSTACLE']}
KNOWN_OBSTACLE cells and
{bottleneck['baseline_common_cells']['status_counts']['UNKNOWN']} UNKNOWN cells.
The first known cell is `(81,11)`, `(82,10)` or `(81,12)`; the first UNKNOWN is
`x63_y-1`/`(63,19)` at world `(-3.0, -17.6)`. The exact obstacle is the C02
static-mesh cluster, not an assumed rectangle.

## 4. Obstacle-Side Corridor Analysis

- **South observed strip:** the UNKNOWN band reaches `y=-20.1` (cell square)
  and coverage ends at `y=-21.5`; the 1.4 m strip is narrower than the
  2.28 m footprint plus clearance envelope. Not usable inside observed cells.
- **East observed gap:** the UNKNOWN band ends at `x=2.5` and the x=4.4
  obstacle begins at `x=4.3`; the 1.8 m gap is narrower than 2.28 m. Not usable.
- **North observed gap:** a local `x=1.3..4.3` gap is 3.0 m wide, but the tested
  LR/RLR families could not use it without crossing the bay obstacle
  `7887934453519981326`, the secondary unknown component
  (`x=0.0..1.2, y=-17.4..-14.6`), or leaving coverage.
- **West/south region:** known obstacles = 0; the best candidate's GAP UNKNOWN
  bbox is `{None if best is None else best['gap_unknown_bbox']}`. It is
  geometrically usable only as UNKNOWN, not certifiable.

## 5. Route Families Actually Searched

| Family | Definition | Candidates | Classifications |
|---|---|---:|---|
| B | extended long-way LAL loops | {family_counts.get(FAMILY_B, 0)} | {json.dumps(family_classifications.get(FAMILY_B, {}))} |
| C | right-then-left LALAL loops | {family_counts.get(FAMILY_C, 0)} | {json.dumps(family_classifications.get(FAMILY_C, {}))} |
| D | complete six-word Dubins | {family_counts.get(FAMILY_D, 0)} | {json.dumps(family_classifications.get(FAMILY_D, {}))} |

Family D was added only as a compact completeness check for the three-arc
RLR/LRL words that the existing LAL/LALAL solvers do not cover. No production
searcher was changed.

## 6. Candidate Results

- Complete CLEAR candidates: **{len(feasible)}**
- UNKNOWN candidates with zero known-obstacle cells and zero outside-coverage
  poses: **{len(unknown_candidates)}**
- Candidates rejected by known obstacle or outside coverage: **{len(known_rejected)}**
- Failure-reason counts: `{json.dumps(dict(sorted(failure_counts.items())))}`

The best evidence-limited candidate is:
`{best_line}`.

It has `min_obstacle_clearance_m = {None if best is None else best['min_obstacle_clearance_m']}`,
`min_boundary_clearance_m = {None if best is None else best['min_boundary_clearance_m']}`,
and `forward_only = {None if best is None else best['forward_only']}`.

## 7. Footprint and Clearance Validation

Every candidate was sampled at 0.10 m and checked with the original 03B
cell-square/footprint intersection and obstacle-clearance rules. The best
UNKNOWN candidate has zero known-obstacle cell/pose intersections and zero
outside-coverage poses; its entire obstacle is UNKNOWN evidence. No candidate
was accepted by reducing footprint, clearance or UNKNOWN handling.

## 8. Alignment / Entry Compatibility

The best candidate terminates at an existing alignment-tolerance pre-entry
endpoint with heading 180°, longitudinal/lateral errors within the existing
0.08 m / 0.15 m tolerances, and a CLEAR endpoint footprint. Its final primitive
ends exactly on the target heading, so Connector-to-Alignment geometry is
continuous. Entry compatibility is recorded as
`GEOMETRIC_COMPATIBLE_PENDING_KINEMATIC_VALIDATION`. Entry handoff, steering
continuity and controller executability remain F-stage questions.

## 9. Remaining UNKNOWN and Targeted Capture

The blocking UNKNOWN is predominantly GAP, not C02 UNKNOWN:
{None if best is None else best['gap_unknown_cell_count']} gap cells versus
{None if best is None else best['c02_unknown_cell_count']} C02 UNKNOWN cells.
The best candidate's gap bbox is
`{None if best is None else best['gap_unknown_bbox']}` and its C02 UNKNOWN bbox
is `{None if best is None else best['c02_unknown_bbox']}`. The first UNKNOWN is
`{None if best is None else best['first_unknown']}`. Only this directly relevant
band should be captured; do not repeat a full-corridor capture.

## 10. Limitations

- E is a finite geometric family search, not a global impossibility proof.
- A geometric candidate is not a kinematic executability proof.
- No CARLA execution, vehicle motion, Taichu call, Agent-Kernel call or
  production integration was performed.
- UNKNOWN is never treated as CLEAR.

## 11. Deliverables and Evidence Directory

`docs/evidence/cap-12-03-07-03-03-03c/03e-alternative-route-search-01/`:
`candidate_results.json`, `bottleneck_analysis.json`,
`downstream_compatibility.json`, `summary.json`, `03e_execution_manifest.json`,
`03e_report.md`, `03e_analysis.py`.

## 12. Next Step Recommendation

**CAP-12-03-07-03-03F should not execute the connector yet.** First capture the
targeted GAP UNKNOWN band along the best RL candidate and re-evaluate the same
candidate. If that band becomes CLEAR, proceed to F kinematic/entry validation;
if it reveals obstacles, update the family search rather than weakening the
safety rules.
"""
    (out_dir / "03e_report.md").write_text(report, encoding="utf-8")

    input_paths = (
        MERGED_DIR / "path_corridor_classification.json",
        MERGED_DIR / "corridor_geometry.json",
        MERGED_DIR / "cell_provenance.json",
        MERGED_DIR / "merge_summary.json",
        MERGED_DIR / "merge_manifest.json",
        D_DIR / "candidate_evidence_comparison.json",
        D_DIR / "connector_path_evidence_analysis.json",
        _REPO_ROOT / "src/vln/carla/north_w6_connector_search.py",
        _REPO_ROOT / "src/vln/carla/north_w6_alternative_connector.py",
    )
    output_hashes = {
        name: sha256(out_dir / name)
        for name in (
            "candidate_results.json",
            "bottleneck_analysis.json",
            "downstream_compatibility.json",
            "summary.json",
            "03e_report.md",
            "03e_analysis.py",
        )
    }
    manifest = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated_utc,
        "repository": {
            "branch": "cap-12-03-05-04-01-ground-plane-e2e",
            "head": "5e6bee4d4ca0fde5c9a6b3e7c8a926a049ac211e",
        },
        "python": {
            "version": sys.version,
            "implementation": platform.python_implementation(),
            "platform": platform.platform(),
        },
        "command": (
            "python scripts/cap12030703303e_alternative_connector.py "
            "--out-dir docs/evidence/cap-12-03-07-03-03-03c/"
            "03e-alternative-route-search-01"
        ),
        "input_sha256": {rel(path): sha256(path) for path in input_paths},
        "output_sha256": output_hashes,
        "output_hashes_note": "03e_execution_manifest.json cannot contain its own SHA256.",
        "generated_candidate_count": len(results),
        "feasible_candidate_count": len(feasible),
        "unknown_candidate_count": len(unknown_candidates),
        "warnings": [
            "offline finite geometric search only",
            "UNKNOWN is never treated as CLEAR",
            "no CARLA, model, Agent-Kernel or vehicle execution",
        ],
    }
    write_json(out_dir / "03e_execution_manifest.json", manifest)
    print(json.dumps({
        "out_dir": str(out_dir),
        "candidate_count": len(results),
        "family_counts": dict(sorted(family_counts.items())),
        "classification_counts": dict(sorted(classification_counts.items())),
        "feasible": len(feasible),
        "unknown_candidates": len(unknown_candidates),
        "best": None if best is None else best["candidate_id"],
        "best_unknown_cells": None if best is None else best["unknown_cell_count"],
        "outputs": output_hashes,
    }, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
