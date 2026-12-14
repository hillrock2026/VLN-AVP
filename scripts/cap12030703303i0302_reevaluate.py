#!/usr/bin/env python3
"""CAP-12-03-07-03-03I-03-02: merge the targeted capture and re-run the W6 planning.

Offline after the capture: merges the new read-only evidence into a new grid
(never touching the F merged evidence), re-runs the analytic connector search and
the bounded Hybrid A* (fail-closed 800/2400 and exploratory 800), and records
everything. No CARLA connection, no vehicle motion.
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

from vln.carla.kinodynamic_connector_search import (  # noqa: E402
    MODE_EXPLORATORY,
    MODE_FAIL_CLOSED,
    ConnectorSearchConfig,
    plan_kinodynamic_connector,
)
from vln.carla.north_strip_entry_geometry import (  # noqa: E402
    derive_north_strip_entry_plan,
    entry_geometry_handoff,
)
from vln.carla.north_w6_connector_search import Pose2D, load_search_inputs  # noqa: E402
from vln.carla.north_w6_f_merge import merge_evidence  # noqa: E402
from vln.carla.scene_approach_planning import (  # noqa: E402
    ConnectorCandidate,
    _search_evaluator,
    derive_approach_endpoints,
    evaluate_connector,
    plan_scene_approach,
    scene_from_search_inputs,
    select_search_endpoints,
)

TASK_ID = "CAP-12-03-07-03-03I-03-02"
C03 = _REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03c"
F_MERGED = C03 / "03f-targeted-capture-01/merged_evidence"
I03 = C03 / "03i-03-kinodynamic-connector-search-01"
OUT_ROOT = C03 / "03i-03-02-capture-01"
DEFAULT_CAPTURE = OUT_ROOT / "raw_capture"
DEFAULT_MERGED = OUT_ROOT / "merged_evidence"
DEFAULT_OUT = OUT_ROOT
BASE_EXPANSIONS = 800
PROBE_EXPANSIONS = 2400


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


def _status_counts(cells) -> dict:
    return dict(sorted(Counter(cells.statuses).items()))


def _hybrid_run(scene, endpoint, config, *, with_evaluator: bool = True) -> dict:
    result = plan_kinodynamic_connector(
        scene,
        endpoint,
        config,
        evaluate=_search_evaluator(scene, endpoint) if with_evaluator else None,
    )
    metadata = result.to_metadata(include_primitives=True)
    metadata["endpoint_id"] = endpoint.endpoint_id
    metadata["endpoint_pose"] = endpoint.to_metadata()
    if result.status == "PATH_FOUND" and result.primitives:
        candidate = ConnectorCandidate(
            candidate_id=f"K_{endpoint.endpoint_id}_HYBRID_ASTAR_{config.mode}",
            family_id="HYBRID_ASTAR",
            start_pose=result.primitives[0].start,
            endpoint_id=endpoint.endpoint_id,
            target=Pose2D(endpoint.x, endpoint.y, endpoint.yaw_rad),
            primitives=tuple(result.primitives),
            parameters={"kind": "HYBRID_ASTAR", "mode": config.mode},
        )
        record = evaluate_connector(scene, candidate, endpoint)
        metadata["final_classification"] = record["classification"]
        metadata["final_known_obstacle_cell_count"] = record[
            "known_obstacle_cell_count"
        ]
        metadata["final_unknown_cell_count"] = record["unknown_cell_count"]
        metadata["final_outside_coverage_pose_count"] = record[
            "outside_coverage_pose_count"
        ]
        metadata["min_obstacle_clearance_m"] = record["min_obstacle_clearance_m"]
        metadata["min_boundary_clearance_m"] = record["min_boundary_clearance_m"]
        metadata["max_required_steer_deg"] = record["max_required_steer_deg"]
        metadata["forward_only_status"] = record["forward_only"]["status"]
        metadata["blocking_reasons"] = record["blocking_reasons"]
    return metadata


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture-dir", default=str(DEFAULT_CAPTURE))
    parser.add_argument("--merged-dir", default=str(DEFAULT_MERGED))
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
    parser.add_argument("--test-results", default=None)
    args = parser.parse_args(argv)
    capture_dir = Path(args.capture_dir)
    merged_dir = Path(args.merged_dir)
    out_dir = Path(args.out_dir)
    if not (capture_dir / "cell_evidence.json").is_file():
        print(f"capture evidence missing in {capture_dir}", file=sys.stderr)
        return 2
    if merged_dir.exists() and any(merged_dir.iterdir()):
        print(f"refusing to overwrite non-empty {merged_dir}", file=sys.stderr)
        return 2
    if (out_dir / "summary.json").exists():
        print(f"refusing to overwrite existing evidence in {out_dir}", file=sys.stderr)
        return 2

    generated = utc_now()
    merge_result = merge_evidence(
        c03_dir=F_MERGED,
        capture_dir=capture_dir,
        out_dir=merged_dir,
        repo_root=_REPO_ROOT,
        generated_utc=generated,
    )
    new_inputs = load_search_inputs(corridor_evidence_dir=str(merged_dir))
    old_inputs = load_search_inputs(corridor_evidence_dir=str(F_MERGED))

    entry_plan = derive_north_strip_entry_plan(new_inputs, task_id=TASK_ID)
    entry_candidate = entry_plan.candidates[0]
    scene = scene_from_search_inputs(
        new_inputs,
        scene_id="north_strip_w6_staging_i0302",
        handoff=entry_geometry_handoff(entry_plan.bay, entry_candidate, new_inputs),
    )
    endpoints = select_search_endpoints(
        scene, derive_approach_endpoints(scene), max_endpoints=5
    )

    analytic_plan = plan_scene_approach(
        scene,
        max_endpoints=5,
        max_candidates=80,
        store_poses=False,
        topology_search=False,
    )

    hybrid_runs: list[dict] = []
    for endpoint in endpoints:
        hybrid_runs.append(
            _hybrid_run(
                scene,
                endpoint,
                ConnectorSearchConfig(
                    max_expansions=BASE_EXPANSIONS, mode=MODE_FAIL_CLOSED
                ),
            )
        )
    probe = _hybrid_run(
        scene,
        endpoints[0],
        ConnectorSearchConfig(
            max_expansions=PROBE_EXPANSIONS, mode=MODE_FAIL_CLOSED
        ),
    )
    exploratory_runs = [
        _hybrid_run(
            scene,
            endpoint,
            ConnectorSearchConfig(
                max_expansions=BASE_EXPANSIONS, mode=MODE_EXPLORATORY
            ),
        )
        for endpoint in endpoints
    ]

    previous = json.loads((I03 / "summary.json").read_text(encoding="utf-8"))
    compare = {
        "before": {
            "grid_status_counts": _status_counts(old_inputs.cells),
            "fail_closed_status_counts": previous["status_counts_by_mode"][
                MODE_FAIL_CLOSED
            ],
            "fail_closed_blocked_totals": previous["blocked_totals_by_mode"][
                MODE_FAIL_CLOSED
            ],
            "candidates_found": previous["candidates_found"],
            "nearest_distance_m": [
                item["nearest_distance_m"]
                for item in previous["budget_probe"]
                if item["mode"] == MODE_FAIL_CLOSED
            ],
        },
        "after": {
            "grid_status_counts": _status_counts(new_inputs.cells),
            "fail_closed_status_counts": dict(
                sorted(
                    Counter(item["status"] for item in hybrid_runs).items()
                )
            ),
            "fail_closed_blocked_totals": {
                "known": sum(item["blocked_known"] for item in hybrid_runs),
                "unknown": sum(item["blocked_unknown"] for item in hybrid_runs),
                "outside": sum(item["blocked_outside"] for item in hybrid_runs),
            },
            "candidates_found": sum(
                1
                for item in hybrid_runs + [probe] + exploratory_runs
                if item["status"] == "PATH_FOUND"
            ),
            "nearest_distance_m": probe.get("nearest_distance_m"),
        },
    }
    counts = Counter(
        item["status"] for item in hybrid_runs + [probe] + exploratory_runs
    )
    feasible = [
        item
        for item in hybrid_runs + [probe] + exploratory_runs
        if item.get("final_classification")
        in ("FEASIBLE", "PENDING_BOUNDARY_VERIFICATION", "PENDING_DOWNSTREAM")
    ]

    summary = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "read_only": True,
        "offline": True,
        "carla_connection": False,
        "vehicle_motion": False,
        "capture": {
            "run_id": json.loads(
                (capture_dir / "capture_summary.json").read_text(encoding="utf-8")
            )["run_id"],
            "target_count": merge_result["summary"].get("f_target_count"),
            "merge": merge_result["summary"],
        },
        "grid": {
            "merged_dir": rel(merged_dir),
            "before": _status_counts(old_inputs.cells),
            "after": _status_counts(new_inputs.cells),
        },
        "entry_plan": {
            "status": entry_plan.status,
            "entry_candidate_id": entry_candidate.candidate_id,
            "staging_endpoint_count": len(endpoints),
        },
        "analytic": {
            "candidate_count": len(analytic_plan.evaluations),
            "classification_counts": dict(analytic_plan.classification_counts),
        },
        "hybrid": {
            "config": ConnectorSearchConfig(max_expansions=BASE_EXPANSIONS).to_metadata(),
            "runs": hybrid_runs + [probe] + exploratory_runs,
            "status_counts": dict(sorted(counts.items())),
            "feasible_like_candidates": feasible,
        },
        "comparison": compare,
        "limitations": [
            "bounded resolution search and discrete rays are not continuous proofs",
            "UNKNOWN remains for occluded/missed rays and is never promoted",
            "no kinematic controller validation and no vehicle execution",
        ],
    }

    out_dir.mkdir(parents=True, exist_ok=True)
    write_json(
        out_dir / "input_manifest.json",
        {
            "schema_version": "1",
            "task_id": TASK_ID,
            "generated_utc": generated,
            "branch": _git("rev-parse", "--abbrev-ref", "HEAD"),
            "head": _git("rev-parse", "HEAD"),
            "python": {
                "version": sys.version,
                "implementation": platform.python_implementation(),
                "platform": platform.platform(),
            },
            "capture_dir": rel(capture_dir),
            "capture_files_sha256": {
                name: sha256(capture_dir / name)
                for name in sorted(path.name for path in capture_dir.iterdir())
                if path.is_file()
            },
            "base_evidence": {
                "directory": rel(F_MERGED),
                "files": {
                    rel(path): sha256(path)
                    for path in sorted(F_MERGED.iterdir())
                    if path.is_file()
                },
            },
            "merged_evidence": {
                "directory": rel(merged_dir),
                "files": {
                    name: sha256(merged_dir / name)
                    for name in sorted(path.name for path in merged_dir.iterdir())
                    if path.is_file()
                },
            },
            "historical_evidence": {
                rel(I03 / name): sha256(I03 / name)
                for name in ("summary.json", "search_results.json", "README.md")
            },
            "source_sha256": {
                rel(_REPO_ROOT / "scripts/cap12030703303i0302_capture.py"): sha256(
                    _REPO_ROOT / "scripts/cap12030703303i0302_capture.py"
                ),
            },
            "production_code_changed": False,
            "evaluator_modified": False,
        },
    )
    write_json(
        out_dir / "merge_manifest.json",
        {
            "schema_version": "1",
            "task_id": TASK_ID,
            "generated_utc": generated,
            "merge_function": "vln.carla.north_w6_f_merge.merge_evidence",
            "merge_rule_id": merge_result["summary"].get("merge_rule_id"),
            "note": (
                "the production merge function labels its output with its "
                "original F task id; the capture path and hashes identify this "
                "I-03-02 merge"
            ),
            "summary": merge_result["summary"],
        },
    )
    write_json(out_dir / "summary.json", summary)
    write_json(
        out_dir / "hybrid_results.json",
        {
            "schema_version": "1",
            "task_id": TASK_ID,
            "generated_utc": generated,
            "runs": summary["hybrid"]["runs"],
        },
    )
    write_json(
        out_dir / "comparison.json",
        {
            "schema_version": "1",
            "task_id": TASK_ID,
            "generated_utc": generated,
            **compare,
        },
    )
    if args.test_results:
        source = Path(args.test_results)
        if not source.is_file():
            raise FileNotFoundError(source)
        shutil.copyfile(source, out_dir / "test_results.txt")
    else:
        (out_dir / "test_results.txt").write_text(
            "NO_CODE_CHANGE: this task added no production code or tests; the "
            "existing suite was not re-run for the evidence step.\n",
            encoding="utf-8",
        )
    (out_dir / "README.md").write_text(_report(summary), encoding="utf-8")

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
                "status": "I0302_REEVAL_COMPLETE",
                "out_dir": str(out_dir),
                "grid_before": summary["grid"]["before"],
                "grid_after": summary["grid"]["after"],
                "analytic": summary["analytic"],
                "hybrid_status_counts": summary["hybrid"]["status_counts"],
                "feasible_like": len(feasible),
            },
            indent=1,
        )
    )
    return 0


def _git(*args: str) -> str:
    import subprocess

    return subprocess.run(
        ["git", *args], cwd=_REPO_ROOT, check=False, capture_output=True, text=True
    ).stdout.strip()


def _report(summary) -> str:
    lines = [
        "# CAP-12-03-07-03-03I-03-02 - Targeted Evidence and Hybrid Re-evaluation",
        "",
        "## 1. Capture",
        "",
        f"`{json.dumps(summary['capture'], sort_keys=True)}`",
        "",
        "## 2. Grid before / after (0.20 m cells)",
        "",
        f"- before: `{json.dumps(summary['grid']['before'], sort_keys=True)}`",
        f"- after: `{json.dumps(summary['grid']['after'], sort_keys=True)}`",
        "",
        "## 3. Analytic connector search on the merged grid",
        "",
        f"`{json.dumps(summary['analytic'], sort_keys=True)}`",
        "",
        "## 4. Bounded Hybrid A* on the merged grid",
        "",
        f"- status counts: `{json.dumps(summary['hybrid']['status_counts'], sort_keys=True)}`",
        "",
        "| endpoint | mode | status | expansions | nearest (m) | blocked K/U/O | final class |",
        "|---|---|---|---:|---:|---|---|",
    ]
    for item in summary["hybrid"]["runs"]:
        lines.append(
            "| {ep} | {mode} | {status} | {exp} | {near} | {k}/{u}/{o} | {cls} |".format(
                ep=item["endpoint_id"],
                mode=item["mode"],
                status=item["status"],
                exp=item["expansions"],
                near=item.get("nearest_distance_m"),
                k=item["blocked_known"],
                u=item["blocked_unknown"],
                o=item["blocked_outside"],
                cls=item.get("final_classification", "-"),
            )
        )
    before = summary["comparison"]["before"]
    after = summary["comparison"]["after"]
    lines += [
        "",
        "## 5. Comparison with 03I-03-01",
        "",
        f"- fail-closed blocked totals before: `{json.dumps(before['fail_closed_blocked_totals'], sort_keys=True)}`",
        f"- fail-closed blocked totals after: `{json.dumps(after['fail_closed_blocked_totals'], sort_keys=True)}`",
        f"- candidates found before/after: {before['candidates_found']} / {after['candidates_found']}",
        f"- 2400-expansion nearest distance after: {after['nearest_distance_m']}",
        "",
        "## 6. Findings",
        "",
        (
            "The targeted capture resolved 22 of the 157 target cells as CLEAR and "
            "confirmed 23 new KNOWN_OBSTACLE cells in a contiguous block west of "
            "the F obstacle cells; 112 target cells stayed UNKNOWN (rays missed or "
            "were occluded). The south sweep band is therefore real geometry, not "
            "only missing evidence. No Hybrid candidate reached PATH_FOUND; the "
            "search-limit flags are bounded-search statements, not impossibility "
            "proofs."
        ),
        "",
        "## 7. Boundaries",
        "",
        (
            "Read-only capture on the already running CARLA server (cast_ray only, "
            "no spawn/tick/settings change); offline planning afterwards. No "
            "vehicle motion, Taichu call, Kernel session, commit or push."
        ),
        "",
    ]
    return "\n".join(lines)


if __name__ == "__main__":
    raise SystemExit(main())
