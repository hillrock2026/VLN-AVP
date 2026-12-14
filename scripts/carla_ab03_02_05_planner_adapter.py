#!/usr/bin/env python3
"""AB-03-02-05: Planner Adapter evidence on real AB-03-02-04 output.

Offline: loads the real task/grounding/constraints/runtime evidence and runs the
readiness gate. No measured AlignmentTarget, Ego start or runtime CellGrid is
supplied, so the correct result is BLOCKED and the planner is never called.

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
    load_automatic_target_grounding,
)
from vln.carla.planner_adapter import (  # noqa: E402
    PLANNER_ADAPTER_SCHEMA_VERSION,
    adapt_and_plan_joint_parking,
)
from vln.carla.runtime_scene_state import (  # noqa: E402
    load_runtime_scene_state,
)
from vln.carla.scene_constraints import load_scene_constraints  # noqa: E402

TASK_ID = "AB-03-02-05"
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


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out-dir",
        default=str(REPO_ROOT / "docs" / "evidence" / "ab-03-02-05" / "run-01"),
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
        "--case",
        action="append",
        default=None,
        help="task_json,grounding_json; repeat for multiple cases",
    )
    args = parser.parse_args()

    task_dir = REPO_ROOT / "docs" / "evidence" / "ab-03-02-03" / "run-01"
    grounding_dir = REPO_ROOT / "docs" / "evidence" / "ab-03-02-04" / "run-01"
    default_cases = [
        (task_dir / "case-01-parking-task.json", grounding_dir / "grounding-01.json"),
        (task_dir / "case-04-parking-task.json", grounding_dir / "grounding-02.json"),
    ]
    cases = default_cases
    if args.case:
        cases = []
        for item in args.case:
            task_text, grounding_text = item.split(",", 1)
            cases.append((Path(task_text), Path(grounding_text)))

    constraints_path = Path(args.constraints)
    runtime_path = Path(args.runtime_state)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    started = utc_now()
    clock = time.time()
    manifest = {
        "task_id": TASK_ID,
        "schema_version": PLANNER_ADAPTER_SCHEMA_VERSION,
        "started_utc": started,
        "cases": [[str(task), str(grounding)] for task, grounding in cases],
        "constraints": str(constraints_path),
        "runtime_state": str(runtime_path),
        "command": sys.argv,
        "status": None,
        "error": None,
    }
    exit_code = EXIT_ERROR
    try:
        constraints = load_scene_constraints(constraints_path)
        runtime = load_runtime_scene_state(runtime_path)
        entries = []
        for index, (task_path, grounding_path) in enumerate(cases, start=1):
            for label, path in (
                ("task", task_path),
                ("grounding", grounding_path),
            ):
                if not path.is_file():
                    raise FileNotFoundError(f"{label} not found: {path}")
            task = load_autonomous_parking_task(task_path)
            grounding = load_automatic_target_grounding(grounding_path)
            result = adapt_and_plan_joint_parking(
                task,
                grounding,
                constraints,
                runtime,
                target_geometry=None,
                ego_start=None,
                cells=None,
                task_path=str(task_path),
                grounding_path=str(grounding_path),
                constraints_path=str(constraints_path),
                runtime_path=str(runtime_path),
            )
            result_path = out_dir / f"adapter-{index:02d}.json"
            result.save(result_path)
            entries.append(
                {
                    "task": str(task_path),
                    "grounding": str(grounding_path),
                    "instruction": task.instruction,
                    "target_selection": task.filters.target_selection,
                    "target_bay_id": task.filters.target_bay_id,
                    "status": result.status,
                    "gate_status": result.gate.status,
                    "blocking_reasons": list(result.blocking_reasons),
                    "planner_invoked": result.planner_invoked,
                    "planner_call_count": result.planner_call_count,
                    "planner_status": result.planner_status,
                    "planner_input": result.planner_input,
                    "output": {
                        "path": str(result_path),
                        "sha256": sha256_file(result_path),
                        "bytes": result_path.stat().st_size,
                    },
                }
            )
            print(
                "case=%d status=%s gate=%s planner_calls=%d"
                % (
                    index,
                    result.status,
                    result.gate.status,
                    result.planner_call_count,
                )
            )

        summary = {
            "task_id": TASK_ID,
            "schema_version": PLANNER_ADAPTER_SCHEMA_VERSION,
            "started_utc": started,
            "finished_utc": utc_now(),
            "elapsed_s": round(time.time() - clock, 3),
            "constraints": {
                "path": str(constraints_path),
                "scene_id": constraints.scene_id,
            },
            "runtime_state": {
                "path": str(runtime_path),
                "runtime_scene_id": runtime.runtime_scene_id,
                "is_valid_runtime_state": runtime.is_valid_runtime_state,
                "ego_available": runtime.ego.available,
            },
            "cases": entries,
            "case_count": len(entries),
            "planner_call_total": sum(
                item["planner_call_count"] for item in entries
            ),
            "read_only": {
                "carla_connected": False,
                "taichu_invoked": False,
                "kernel_invoked": False,
                "vehicle_motion": False,
            },
            "notes": [
                "real run-01 has no production identity mapping, no sufficient "
                "VACANT evidence and no Ego",
                "BLOCKED is the expected result",
                "a blocked adapter never calls plan_joint_parking",
            ],
        }
        summary_path = out_dir / "adapter_summary.json"
        write_json(summary_path, summary)
        manifest["status"] = "adapter_evidence_written"
        manifest["case_count"] = len(entries)
        manifest["planner_call_total"] = summary["planner_call_total"]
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