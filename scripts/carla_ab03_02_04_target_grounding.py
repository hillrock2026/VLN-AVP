#!/usr/bin/env python3
"""AB-03-02-04: automatic target grounding evidence.

Offline: loads AB-03-02-03 structured parking tasks, the AB-03-02-01
SceneConstraintSet and the AB-03-02-02 RuntimeSceneState, evaluates every
geometry candidate, and writes the grounding result.

By default no production identity mapping is supplied: geometry candidates do
not become bay ids. A caller may pass ``--identity-mapping`` with an explicit,
traceable registry produced elsewhere; this script never infers identity from
position, ordering or candidate index.

No CARLA connection, Taichu call, Kernel call or vehicle motion.

Exit codes: 0 completed, 5 unexpected error.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.auto_task_understanding import (  # noqa: E402
    load_autonomous_parking_task,
)
from vln.carla.automatic_target_grounding import (  # noqa: E402
    TARGET_GROUNDING_SCHEMA_VERSION,
    ProductionIdentityMapping,
    ground_targets,
)
from vln.carla.runtime_scene_state import (  # noqa: E402
    load_runtime_scene_state,
)
from vln.carla.scene_constraints import load_scene_constraints  # noqa: E402

TASK_ID = "AB-03-02-04"
EXIT_OK = 0
EXIT_ERROR = 5


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )


def load_mappings(path: Path | None) -> tuple[ProductionIdentityMapping, ...]:
    if path is None:
        return ()
    payload = json.loads(path.read_text(encoding="utf-8"))
    items = payload.get("mappings") if isinstance(payload, dict) else payload
    if not isinstance(items, list):
        raise ValueError("identity mapping file must contain a list")
    mappings = []
    for item in items:
        mappings.append(
            ProductionIdentityMapping(
                constraint_candidate_key=str(item["constraint_candidate_key"]),
                bay_id=str(item["bay_id"]),
                slot_node_id=str(item["slot_node_id"]),
                source=str(item["source"]),
                evidence_ref=str(item["evidence_ref"]),
            )
        )
    return tuple(mappings)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--task",
        action="append",
        default=None,
        help="AB-03-02-03 parking-task JSON; repeat for multiple tasks",
    )
    parser.add_argument(
        "--constraints",
        default=str(
            REPO_ROOT
            / "docs"
            / "evidence"
            / "ab-03-02-01"
            / "run-01"
            / "scene_constraints.json"
        ),
    )
    parser.add_argument(
        "--runtime-state",
        default=str(
            REPO_ROOT
            / "docs"
            / "evidence"
            / "ab-03-02-02"
            / "run-01"
            / "runtime_state_cand-L5.785--1998-550-h0-l541x238.json"
        ),
    )
    parser.add_argument(
        "--identity-mapping",
        default=None,
        help="explicit trusted mapping JSON; omitted by default",
    )
    parser.add_argument(
        "--out-dir",
        default=str(REPO_ROOT / "docs" / "evidence" / "ab-03-02-04" / "run-01"),
    )
    args = parser.parse_args()

    default_tasks = [
        REPO_ROOT
        / "docs"
        / "evidence"
        / "ab-03-02-03"
        / "run-01"
        / "case-01-parking-task.json",
        REPO_ROOT
        / "docs"
        / "evidence"
        / "ab-03-02-03"
        / "run-01"
        / "case-04-parking-task.json",
    ]
    task_paths = [Path(item) for item in (args.task or default_tasks)]
    constraints_path = Path(args.constraints)
    runtime_path = Path(args.runtime_state)
    mapping_path = None if args.identity_mapping is None else Path(args.identity_mapping)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    started = utc_now()
    clock = time.time()
    manifest = {
        "task_id": TASK_ID,
        "schema_version": TARGET_GROUNDING_SCHEMA_VERSION,
        "started_utc": started,
        "tasks": [str(item) for item in task_paths],
        "constraints": str(constraints_path),
        "runtime_state": str(runtime_path),
        "identity_mapping": None if mapping_path is None else str(mapping_path),
        "command": sys.argv,
        "status": None,
        "error": None,
    }
    exit_code = EXIT_ERROR
    try:
        constraints = load_scene_constraints(constraints_path)
        runtime = load_runtime_scene_state(runtime_path)
        mappings = load_mappings(mapping_path)
        entries = []
        for index, task_path in enumerate(task_paths, start=1):
            if not task_path.is_file():
                raise FileNotFoundError(f"parking task not found: {task_path}")
            task = load_autonomous_parking_task(task_path)
            result = ground_targets(
                task,
                constraints,
                runtime,
                identity_mappings=mappings,
                task_path=str(task_path),
                constraints_path=str(constraints_path),
                runtime_path=str(runtime_path),
            )
            result_path = out_dir / f"grounding-{index:02d}.json"
            result.save(result_path)
            entries.append(
                {
                    "task": str(task_path),
                    "task_id": task.task_id,
                    "instruction": task.instruction,
                    "target_selection": task.filters.target_selection,
                    "target_bay_id": task.filters.target_bay_id,
                    "grounding_status": result.grounding_status,
                    "planning_readiness": result.planning_readiness,
                    "selected_candidate_key": result.selected_candidate_key,
                    "selected_bay_id": result.selected_bay_id,
                    "selected_slot_node_id": result.selected_slot_node_id,
                    "qualified_candidate_count": sum(
                        1 for item in result.candidates if item.target_qualified
                    ),
                    "candidate_count": len(result.candidates),
                    "occupancy_counts": dict(result.occupancy_counts),
                    "identity_summary": dict(result.identity_summary),
                    "blocking_reasons": list(result.blocking_reasons),
                    "output": {
                        "path": str(result_path),
                        "sha256": sha256_file(result_path),
                        "bytes": result_path.stat().st_size,
                    },
                }
            )
            print(
                "task=%d selection=%s grounding=%s planning=%s candidates=%d "
                "qualified=%d"
                % (
                    index,
                    task.filters.target_selection,
                    result.grounding_status,
                    result.planning_readiness,
                    len(result.candidates),
                    sum(1 for item in result.candidates if item.target_qualified),
                )
            )

        summary = {
            "task_id": TASK_ID,
            "schema_version": TARGET_GROUNDING_SCHEMA_VERSION,
            "started_utc": started,
            "finished_utc": utc_now(),
            "elapsed_s": round(time.time() - clock, 3),
            "constraints": {
                "path": str(constraints_path),
                "scene_id": constraints.scene_id,
                "candidate_count": constraints.candidate_count,
            },
            "runtime_state": {
                "path": str(runtime_path),
                "runtime_scene_id": runtime.runtime_scene_id,
                "association_status": runtime.association_status,
                "is_valid_runtime_state": runtime.is_valid_runtime_state,
                "ego_available": runtime.ego.available,
            },
            "identity_mapping_supplied": mapping_path is not None,
            "identity_mapping_count": len(mappings),
            "tasks": entries,
            "read_only": {
                "carla_connected": False,
                "taichu_invoked": False,
                "kernel_invoked": False,
                "vehicle_motion": False,
                "planner_invoked": False,
            },
            "notes": [
                "geometry candidates are not production bay identities",
                "no identity mapping was supplied by default",
                "CLEAR_AT_TESTED_QUERY is not VACANT",
                "UNKNOWN/OCCUPIED/CONFLICT are preserved",
            ],
        }
        summary_path = out_dir / "grounding_summary.json"
        write_json(summary_path, summary)
        manifest["status"] = "grounding_written"
        manifest["task_count"] = len(entries)
        exit_code = EXIT_OK
        print("wrote", summary_path)
        return exit_code
    except Exception as exc:  # noqa: BLE001 - recorded, never hidden
        manifest["status"] = "error"
        manifest["error"] = {"type": type(exc).__name__, "message": str(exc)}
        exit_code = EXIT_ERROR
        return exit_code
    finally:
        manifest["finished_utc"] = utc_now()
        manifest["exit_code"] = exit_code
        write_json(out_dir / "run_manifest.json", manifest)


if __name__ == "__main__":
    sys.exit(main())