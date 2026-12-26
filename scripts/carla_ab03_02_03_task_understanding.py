#!/usr/bin/env python3
"""AB-03-02-03: real task understanding via the local Taichu service.

Offline orchestration: loads one AB-03-02-01 SceneConstraintSet and one
AB-03-02-02 RuntimeSceneState, sends one text prompt per instruction to the
already-running ZDTaichu service, validates the model output deterministically,
and writes the structured parking task plus raw evidence.

No CARLA connection, no actor spawn, no world tick, no vehicle control, no
Kernel call and no external API key. The model service is only posted to.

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
    TASK_SCHEMA_VERSION,
    build_task_understanding_prompt,
    taichu_text_generator,
    understand_parking_task,
)
from vln.carla.runtime_scene_state import (  # noqa: E402
    load_runtime_scene_state,
)
from vln.carla.scene_constraints import load_scene_constraints  # noqa: E402
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402

TASK_ID = "AB-03-02-03"
EXIT_OK = 0
EXIT_ERROR = 5

DEFAULT_INSTRUCTIONS = (
    "请把车停到空闲车位。",
    "请把车停在左侧空闲车位。",
    "请找一个最近的空车位。",
    "请把车停到 B03 车位。",
    "请把车停到 3 号车位。",
    "请把车停在 L9 层的空闲车位。",
)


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
        "--no-runtime",
        action="store_true",
        help="run without a RuntimeSceneState to exercise PARTIAL understanding",
    )
    parser.add_argument(
        "--instruction",
        action="append",
        default=None,
        help="instruction to run; repeat for multiple cases",
    )
    parser.add_argument(
        "--out-dir",
        default=str(REPO_ROOT / "docs" / "evidence" / "ab-03-02-03" / "run-01"),
    )
    parser.add_argument("--base-url", default="http://127.0.0.1:8100")
    parser.add_argument("--max-new-tokens", type=int, default=768)
    parser.add_argument("--temperature", type=float, default=0.0)
    parser.add_argument("--timeout", type=float, default=180.0)
    parser.add_argument("--max-prompt-candidates", type=int, default=40)
    parser.add_argument("--vehicle-length", type=float, default=None)
    parser.add_argument("--vehicle-width", type=float, default=None)
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    constraints_path = Path(args.constraints)
    runtime_path = None if args.no_runtime else Path(args.runtime_state)
    instructions = tuple(args.instruction) if args.instruction else DEFAULT_INSTRUCTIONS

    started = utc_now()
    clock = time.time()
    manifest = {
        "task_id": TASK_ID,
        "schema_version": TASK_SCHEMA_VERSION,
        "started_utc": started,
        "constraints": str(constraints_path),
        "runtime_state": None if runtime_path is None else str(runtime_path),
        "base_url": args.base_url,
        "max_new_tokens": args.max_new_tokens,
        "temperature": args.temperature,
        "command": sys.argv,
        "status": None,
        "error": None,
    }
    exit_code = EXIT_ERROR
    try:
        if not constraints_path.is_file():
            raise FileNotFoundError(f"constraints not found: {constraints_path}")
        constraints = load_scene_constraints(constraints_path)
        runtime = None
        if runtime_path is not None:
            if not runtime_path.is_file():
                raise FileNotFoundError(f"runtime state not found: {runtime_path}")
            runtime = load_runtime_scene_state(runtime_path)

        vehicle_dimensions = None
        if args.vehicle_length is not None or args.vehicle_width is not None:
            if args.vehicle_length is None or args.vehicle_width is None:
                raise ValueError(
                    "--vehicle-length and --vehicle-width must be given together"
                )
            vehicle_dimensions = (args.vehicle_length, args.vehicle_width)

        backend = ZDTaichuServerBackend(
            base_url=args.base_url,
            timeout=args.timeout,
            max_new_tokens=args.max_new_tokens,
            temperature=args.temperature,
            enable_thinking=False,
        )
        generate = taichu_text_generator(backend)

        entries = []
        for index, instruction in enumerate(instructions, start=1):
            prompt, prompt_metadata = build_task_understanding_prompt(
                instruction,
                constraints,
                runtime,
                vehicle_dimensions_m=vehicle_dimensions,
                max_candidates=args.max_prompt_candidates,
            )
            prompt_path = out_dir / f"case-{index:02d}-prompt.txt"
            prompt_path.write_text(prompt, encoding="utf-8")
            task = understand_parking_task(
                instruction,
                constraints,
                runtime,
                generate=generate,
                vehicle_dimensions_m=vehicle_dimensions,
                max_prompt_candidates=args.max_prompt_candidates,
                task_id=f"ab03-task-{index:02d}-{_digest_short(instruction)}",
                source_paths={
                    "constraints": str(constraints_path),
                    "runtime_state": (
                        None if runtime_path is None else str(runtime_path)
                    ),
                    "prompt": str(prompt_path),
                },
            )
            task_path = out_dir / f"case-{index:02d}-parking-task.json"
            task.save(task_path)
            entries.append(
                {
                    "case": index,
                    "instruction": instruction,
                    "understanding_status": task.understanding_status,
                    "grounding_status": task.grounding_status,
                    "grounding_readiness": task.grounding_readiness,
                    "planning_readiness": task.planning_readiness,
                    "target_selection": task.filters.target_selection,
                    "target_bay_id": task.filters.target_bay_id,
                    "floor_requirement": task.filters.floor_requirement,
                    "model_decision": (
                        None
                        if task.model_understanding is None
                        else task.model_understanding.decision
                    ),
                    "eligible_candidate_count": len(task.eligible_candidate_keys),
                    "candidate_eligibility_counts": _eligibility_counts(task),
                    "unknown_conditions": list(task.unknown_conditions),
                    "conflicts": list(task.conflicts),
                    "missing_evidence": list(task.missing_evidence),
                    "model_duration_ms": task.model_duration_ms,
                    "prompt_chars": prompt_metadata["prompt_chars"],
                    "prompt_sha256": prompt_metadata["prompt_sha256"],
                    "raw_model_output": task.raw_model_output,
                    "files": {
                        "prompt": {
                            "sha256": sha256_file(prompt_path),
                            "bytes": prompt_path.stat().st_size,
                        },
                        "parking_task": {
                            "sha256": sha256_file(task_path),
                            "bytes": task_path.stat().st_size,
                        },
                    },
                }
            )
            print(
                "case=%d status=%s grounding=%s planning=%s eligible=%d"
                % (
                    index,
                    task.understanding_status,
                    task.grounding_status,
                    task.planning_readiness,
                    len(task.eligible_candidate_keys),
                )
            )

        summary = {
            "task_id": TASK_ID,
            "schema_version": TASK_SCHEMA_VERSION,
            "started_utc": started,
            "finished_utc": utc_now(),
            "elapsed_s": round(time.time() - clock, 3),
            "constraints": {
                "path": str(constraints_path),
                "scene_id": constraints.scene_id,
                "candidate_count": constraints.candidate_count,
                "effective_candidate_count": constraints.effective_candidate_count,
            },
            "runtime_state": (
                None
                if runtime is None
                else {
                    "path": str(runtime_path),
                    "runtime_scene_id": runtime.runtime_scene_id,
                    "association_status": runtime.association_status,
                    "is_valid_runtime_state": runtime.is_valid_runtime_state,
                    "ego_available": runtime.ego.available,
                }
            ),
            "model_service": {
                "base_url": args.base_url,
                "max_new_tokens": args.max_new_tokens,
                "temperature": args.temperature,
            },
            "cases": entries,
            "case_count": len(entries),
            "read_only": {
                "carla_connected": False,
                "spawned_actors": 0,
                "tick_calls": 0,
                "vehicle_control": False,
                "parking_session_created": False,
                "kernel_invoked": False,
                "external_api_key_used": False,
            },
            "notes": [
                "task understanding is separate from target binding, planning "
                "and parking completion",
                "CLEAR_AT_TESTED_QUERY is not VACANT",
                "UNKNOWN/OCCUPIED/CONFLICT evidence is preserved",
            ],
        }
        summary_path = out_dir / "task_understanding_summary.json"
        write_json(summary_path, summary)
        manifest["status"] = "task_understanding_written"
        manifest["case_count"] = len(entries)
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


def _digest_short(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()[:8]


def _eligibility_counts(task) -> dict:
    counts: dict[str, int] = {}
    for item in task.candidate_grounding:
        counts[item.eligibility] = counts.get(item.eligibility, 0) + 1
    return counts


if __name__ == "__main__":
    sys.exit(main())
