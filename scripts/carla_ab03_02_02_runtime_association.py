#!/usr/bin/env python3
"""AB-03-02-02: read-only runtime scene association on real CARLA evidence.

The script connects to an already-running CARLA server and performs only:

* one read-only :func:`collect_scene_snapshot` (live ego pose),
* a few read-only target-region occupancy captures from the production ray-cast
  path,
* the AB-03-02-02 association against the static SceneConstraintSet from
  AB-03-02-01.

It never spawns or destroys actors, applies vehicle control, ticks the world,
changes WorldSettings, creates a parking session, calls Taichu / Kernel or moves
a vehicle. Without a live ego it records ``EGO_UNAVAILABLE`` instead of
fabricating a pose.

Exit codes: 0 completed, 2 ``--require-ego`` and no live ego, 3 map mismatch,
5 unexpected error.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import carla  # noqa: E402  (available only in the CARLA venv)

from vln.carla.parking_geometry import Footprint  # noqa: E402
from vln.carla.runtime_occupancy import snapshot_from_capture_result  # noqa: E402
from vln.carla.runtime_scene_state import (  # noqa: E402
    FLOOR_EVIDENCE_UNKNOWN,
    RUNTIME_SCENE_STATE_SCHEMA_VERSION,
    OccupancyCaptureClock,
    RuntimeFloorEvidence,
    associate_runtime_scene_state,
    world_frame,
)
from vln.carla.scene_constraints import load_scene_constraints  # noqa: E402
from vln.carla.scene_snapshot import collect_scene_snapshot  # noqa: E402
from vln.carla.target_region_capture import (  # noqa: E402
    build_target_region_spec,
    capture_target_region,
)

TASK_ID = "AB-03-02-02"
EXIT_OK = 0
EXIT_EGO_MISSING = 2
EXIT_MAP_MISMATCH = 3
EXIT_UNEXPECTED = 5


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


def slug(value: str) -> str:
    text = re.sub(r"[^A-Za-z0-9._-]+", "-", value).strip("-")
    return text[-80:] or "candidate"


def capture_result_metadata(result) -> dict:
    return {
        "run_id": result.run_id,
        "timestamp_utc": result.timestamp_utc,
        "cells": [dict(item) for item in result.cells],
        "queries": [dict(item) for item in result.queries],
        "environment_objects": [dict(item) for item in result.environment_objects],
        "dynamic_actors": [dict(item) for item in result.dynamic_actors],
        "object_attribution": [dict(item) for item in result.object_attribution],
        "untreated_cell_ids": list(result.untreated_cell_ids),
        "runtime": dict(result.runtime),
    }


def select_candidates(constraints, args):
    if args.candidate_key:
        return [constraints.candidate_by_key(key) for key in args.candidate_key]
    pool = list(constraints.effective_candidates())
    if not args.all_floors and constraints.dominant_level_id is not None:
        pool = [
            item
            for item in pool
            if item.level_id == constraints.dominant_level_id
        ]
    if not pool:
        pool = [
            item for item in constraints.candidates if len(item.polygon_xy_m) == 4
        ]
    return pool[: args.max_candidates]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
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
        "--out-dir",
        default=str(REPO_ROOT / "docs" / "evidence" / "ab-03-02-02" / "run-01"),
    )
    parser.add_argument(
        "--candidate-key",
        action="append",
        default=None,
        help="association candidate key; repeat to select multiple",
    )
    parser.add_argument("--max-candidates", type=int, default=2)
    parser.add_argument(
        "--all-floors",
        action="store_true",
        help="do not restrict the default selection to the dominant static floor",
    )
    parser.add_argument("--resolution-m", type=float, default=0.4)
    parser.add_argument("--margin-m", type=float, default=0.8)
    parser.add_argument("--ego-actor-id", type=int, default=None)
    parser.add_argument("--require-map", default=None)
    parser.add_argument("--require-ego", action="store_true")
    parser.add_argument("--timeout", type=float, default=120.0)
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    constraints_path = Path(args.constraints)
    started = utc_now()
    clock = time.time()
    result = {
        "task_id": TASK_ID,
        "started_utc": started,
        "carla_endpoint": f"{args.host}:{args.port}",
        "constraints": str(constraints_path),
        "command": sys.argv,
        "status": None,
        "error": None,
    }
    exit_code = EXIT_UNEXPECTED
    try:
        if not constraints_path.is_file():
            raise FileNotFoundError(f"constraints not found: {constraints_path}")
        constraints = load_scene_constraints(constraints_path)

        client = carla.Client(args.host, args.port)
        client.set_timeout(args.timeout)
        world = client.get_world()
        map_name = str(world.get_map().name)
        if args.require_map and args.require_map not in map_name:
            result["status"] = "map_mismatch"
            result["error"] = {
                "type": "map_mismatch",
                "message": f"map {map_name!r} does not contain {args.require_map!r}",
            }
            exit_code = EXIT_MAP_MISMATCH
            return exit_code

        snapshot = collect_scene_snapshot(
            world,
            carla,
            ego_actor_id=args.ego_actor_id,
            server_version=client.get_server_version(),
            client_version=client.get_client_version(),
            endpoint=f"{args.host}:{args.port}",
        )
        snapshot_path = snapshot.save(out_dir / "scene_snapshot.json")
        runtime_scene_id = f"{map_name}:{snapshot.snapshot_id}"

        floor_z_by_level = {
            level.level_id: level.z_m for level in constraints.floor_levels
        }
        selected = select_candidates(constraints, args)
        if not selected:
            raise ValueError("no candidate constraints selected")

        entries = []
        for candidate in selected:
            if len(candidate.polygon_xy_m) != 4:
                entries.append(
                    {
                        "constraint_candidate_key": candidate.constraint_candidate_key,
                        "original_candidate_id": candidate.original_candidate_id,
                        "capture_status": "SKIPPED",
                        "reason": "candidate has no four-corner capture polygon",
                    }
                )
                continue
            ground_top = floor_z_by_level.get(candidate.level_id)
            if ground_top is None:
                entries.append(
                    {
                        "constraint_candidate_key": candidate.constraint_candidate_key,
                        "original_candidate_id": candidate.original_candidate_id,
                        "capture_status": "SKIPPED",
                        "reason": "candidate level is absent from the static floor model",
                    }
                )
                continue
            footprint = Footprint(
                half_length=candidate.length_m / 2.0,
                half_width=candidate.width_m / 2.0,
                front_margin=0.0,
            )
            spec = build_target_region_spec(
                candidate.polygon_xy_m,
                scene_id=runtime_scene_id,
                ground_top_m=ground_top,
                body_bottom_m=ground_top + 0.30,
                body_top_m=ground_top + 1.80,
                footprint=footprint,
                resolution_m=args.resolution_m,
                margin_m=args.margin_m,
            )
            frame_before = world_frame(world)
            capture_started = utc_now()
            capture = capture_target_region(
                spec,
                world,
                carla,
                run_id=f"ab03-02-02-{slug(candidate.original_candidate_id)}",
                timestamp_utc=capture_started,
            )
            frame_after = world_frame(world)
            clock_record = OccupancyCaptureClock(
                frame_before=frame_before,
                frame_after=frame_after,
                captured_at_utc=capture_started,
                source="world.get_snapshot().frame before/after read-only capture",
            )
            occupancy = snapshot_from_capture_result(
                capture,
                scene_id=runtime_scene_id,
                template=spec.grid_template(),
            )
            name = slug(candidate.original_candidate_id)
            capture_path = out_dir / f"capture_{name}.json"
            occupancy_path = out_dir / f"occupancy_{name}.json"
            state_path = out_dir / f"runtime_state_{name}.json"
            write_json(capture_path, capture_result_metadata(capture))
            write_json(occupancy_path, occupancy.to_metadata())

            dynamic_actor_ids = [
                item.get("object_id") for item in capture.dynamic_actors
            ]
            state = associate_runtime_scene_state(
                constraints,
                snapshot,
                occupancy,
                footprint=footprint,
                capture_clock=clock_record,
                runtime_scene_id=runtime_scene_id,
                candidate_keys=(candidate.constraint_candidate_key,),
                runtime_floor_evidence=RuntimeFloorEvidence(
                    status=FLOOR_EVIDENCE_UNKNOWN,
                    level_id=None,
                    z_m=None,
                    source=(
                        "no independent runtime floor evidence was measured in "
                        "this read-only capture"
                    ),
                    independent_of_candidate_geometry=False,
                ),
                capture_plane_z_m=ground_top,
                capture_plane_source=(
                    f"static floor model level {candidate.level_id} z_m="
                    f"{ground_top:.6f}; not derived from candidate z"
                ),
                dynamic_actor_ids=dynamic_actor_ids,
                source_paths={
                    "constraints": str(constraints_path),
                    "runtime_snapshot": str(snapshot_path),
                    "occupancy": str(occupancy_path),
                },
            )
            state.save(state_path)
            candidate_result = state.candidate_associations[0]
            entries.append(
                {
                    "constraint_candidate_key": candidate.constraint_candidate_key,
                    "original_candidate_id": candidate.original_candidate_id,
                    "capture_status": "CAPTURED",
                    "level_id": candidate.level_id,
                    "pose": {
                        "center_world_m": [
                            round(value, 6) for value in candidate.center_world_m
                        ],
                        "heading_deg": round(candidate.heading_deg, 6),
                    },
                    "capture_frames": {
                        "frame_before": frame_before,
                        "frame_after": frame_after,
                        "frames_advanced": clock_record.frames_advanced,
                    },
                    "occupancy_counts": occupancy.counts(),
                    "merge_notes": list(occupancy.merge_notes),
                    "coverage_status": candidate_result.coverage_status,
                    "intersected_cell_count": candidate_result.intersected_cell_count,
                    "clear_cell_count": candidate_result.clear_cell_count,
                    "known_obstacle_cell_count": (
                        candidate_result.known_obstacle_cell_count
                    ),
                    "unknown_cell_count": candidate_result.unknown_cell_count,
                    "tested_query_status": candidate_result.tested_query_status,
                    "occupancy_status": candidate_result.occupancy_status,
                    "trusted_clear": candidate_result.trusted_clear,
                    "candidate_floor_association": (
                        candidate_result.candidate_floor_association
                    ),
                    "association_status": candidate_result.association_status,
                    "association_issues": list(candidate_result.association_issues),
                    "runtime_state": str(state_path),
                    "files": {
                        "capture": {
                            "path": str(capture_path),
                            "sha256": sha256_file(capture_path),
                            "bytes": capture_path.stat().st_size,
                        },
                        "occupancy": {
                            "path": str(occupancy_path),
                            "sha256": sha256_file(occupancy_path),
                            "bytes": occupancy_path.stat().st_size,
                        },
                        "runtime_state": {
                            "path": str(state_path),
                            "sha256": sha256_file(state_path),
                            "bytes": state_path.stat().st_size,
                        },
                    },
                }
            )

        captured = [item for item in entries if item["capture_status"] == "CAPTURED"]
        summary = {
            "task_id": TASK_ID,
            "schema_version": RUNTIME_SCENE_STATE_SCHEMA_VERSION,
            "started_utc": started,
            "finished_utc": utc_now(),
            "elapsed_s": round(time.time() - clock, 3),
            "carla_endpoint": f"{args.host}:{args.port}",
            "map_name": map_name,
            "constraints_scene_id": constraints.scene_id,
            "constraints_snapshot_id": constraints.snapshot_id,
            "runtime_scene_id": runtime_scene_id,
            "runtime_snapshot": snapshot.to_metadata()["world_identity"],
            "ego": snapshot.ego_state.to_metadata(),
            "ego_status": (
                "AVAILABLE" if snapshot.ego_state.available else "EGO_UNAVAILABLE"
            ),
            "candidate_entries": entries,
            "captured_count": len(captured),
            "status_counts": {
                status: sum(
                    1
                    for item in captured
                    if item["occupancy_status"] == status
                )
                for status in (
                    "CLEAR_AT_TESTED_QUERY",
                    "OCCUPIED",
                    "UNKNOWN",
                    "OUTSIDE",
                )
            },
            "trusted_clear_count": sum(
                1 for item in captured if item["trusted_clear"]
            ),
            "read_only": {
                "spawned_actors": 0,
                "destroyed_actors": 0,
                "tick_calls": 0,
                "apply_control_calls": 0,
                "world_settings_changed": False,
                "vehicle_motion_executed": False,
                "parking_session_created": False,
                "taichu_invoked": False,
                "kernel_invoked": False,
            },
            "notes": [
                "occupancy status vocabulary is CLEAR_AT_TESTED_QUERY / "
                "OCCUPIED / UNKNOWN / OUTSIDE; VACANT is not produced",
                "CLEAR_AT_TESTED_QUERY is not a bay vacancy proof",
                "runtime floor evidence is UNKNOWN by design; static floor "
                "association alone cannot produce a trusted clear",
                "no live ego pose means EGO_UNAVAILABLE and no runtime start",
            ],
            "files": {
                "scene_snapshot.json": {
                    "sha256": sha256_file(snapshot_path),
                    "bytes": snapshot_path.stat().st_size,
                }
            },
        }
        summary_path = out_dir / "association_summary.json"
        write_json(summary_path, summary)
        result["status"] = "association_written"
        result["runtime_scene_id"] = runtime_scene_id
        result["ego_status"] = summary["ego_status"]
        result["captured_count"] = len(captured)
        result["status_counts"] = summary["status_counts"]
        exit_code = EXIT_OK

        print("wrote", summary_path)
        print(
            "ego=%s captured=%d statuses=%s trusted_clear=%d"
            % (
                summary["ego_status"],
                len(captured),
                summary["status_counts"],
                summary["trusted_clear_count"],
            )
        )
        if not snapshot.ego_state.available:
            print("note: no live ego actor; runtime state recorded EGO_UNAVAILABLE")
            if args.require_ego:
                result["status"] = "ego_missing"
                result["error"] = {
                    "type": "ego_missing",
                    "message": "no live ego actor and --require-ego was set",
                }
                exit_code = EXIT_EGO_MISSING
        return exit_code
    except Exception as exc:  # noqa: BLE001 - recorded, never hidden
        result["status"] = "error"
        result["error"] = {"type": type(exc).__name__, "message": str(exc)}
        exit_code = EXIT_UNEXPECTED
        return exit_code
    finally:
        result["finished_utc"] = utc_now()
        result["exit_code"] = exit_code
        write_json(out_dir / "run_manifest.json", result)


if __name__ == "__main__":
    sys.exit(main())
