#!/usr/bin/env python3
"""CAP-12-03-07-03-03-03F targeted read-only CARLA capture.

Default is a dry-run: reconstruct the exact E candidate, verify its geometry and
print the 320-cell target plan without connecting CARLA or writing evidence.

``--execute`` connects to the already running CARLA 0.10.0 server and reuses the
C02 read-only cast_ray capture engine. It never spawns/moves a vehicle, ticks
the world, changes settings, calls Taichu, or touches Agent-Kernel.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import platform
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[1]
if str(_REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT / "src"))

from vln.carla.north_w6_connector_search import load_search_inputs  # noqa: E402
from vln.carla.north_w6_required_region_capture import (  # noqa: E402
    capture_required_region,
    summarize_capture,
)
from vln.carla.north_w6_targeted_capture import (  # noqa: E402
    CANDIDATE_ID,
    DEFAULT_OUT_DIR,
    DEFAULT_RUN_ID,
    MERGED_DIR,
    build_capture_plan,
    build_capture_plan_payload,
    extract_target_set,
    load_candidate_record,
    verify_candidate,
)

TASK_ID = "CAP-12-03-07-03-03-03F"
MAP_NAME = "UndergroundCarPark"
READ_ONLY_APIS = (
    "cast_ray",
    "get_environment_objects",
    "get_actors",
    "get_map",
    "get_settings",
)
FORBIDDEN_METHODS = (
    "spawn_actor",
    "destroy",
    "apply_control",
    "tick",
    "set_weather",
    "apply_settings",
)


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def write_json(path: Path, payload: object) -> None:
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=1) + "\n", encoding="utf-8"
    )


def git_head() -> str | None:
    try:
        result = subprocess.run(
            ["git", "rev-parse", "HEAD"],
            cwd=_REPO_ROOT,
            check=True,
            capture_output=True,
            text=True,
        )
        return result.stdout.strip()
    except Exception:
        return None


def settings_metadata(world) -> dict:
    settings = world.get_settings()
    return {
        "synchronous_mode": settings.synchronous_mode,
        "fixed_delta_seconds": settings.fixed_delta_seconds,
        "no_rendering_mode": settings.no_rendering_mode,
    }


def prepare(args):
    inputs = load_search_inputs(corridor_evidence_dir=str(MERGED_DIR))
    record = load_candidate_record(CANDIDATE_ID)
    candidate, checks = verify_candidate(inputs, record)
    provenance = json.loads(
        (MERGED_DIR / "cell_provenance.json").read_text(encoding="utf-8")
    )
    provenance_map = {
        (cell["merged_ix"], cell["merged_iy"]): cell
        for cell in provenance["cells"]
    }
    targets, target_summary = extract_target_set(
        inputs, candidate, record, provenance_map
    )
    plan = build_capture_plan(
        inputs,
        candidate,
        targets,
        plan_path=Path(args.out_dir) / "capture_plan.json",
        run_id=args.run_id,
    )
    payload = build_capture_plan_payload(
        plan,
        candidate,
        targets,
        generated_utc=utc_now(),
        candidate_record=record,
    )
    return inputs, record, candidate, checks, targets, target_summary, plan, payload


def execute(args, plan, payload, record, checks) -> int:
    try:
        import carla  # noqa: F401
    except Exception as exc:
        raise SystemExit(
            "CARLA Python module unavailable in this interpreter: "
            f"{type(exc).__name__}: {exc}. Use "
            "/home/gaosong/workspace/.venv-carla010/bin/python"
        )

    out_dir = Path(args.out_dir)
    if out_dir.exists() and any(out_dir.iterdir()):
        raise SystemExit(f"refusing to overwrite non-empty directory: {out_dir}")
    out_dir.mkdir(parents=True, exist_ok=True)
    payload["run_id"] = args.run_id
    write_json(out_dir / "capture_plan.json", payload)
    plan_hash = sha256(out_dir / "capture_plan.json")
    plan = plan.__class__(
        **{
            **plan.__dict__,
            "manifest": payload,
            "manifest_sha256": plan_hash,
        }
    )

    client = carla.Client(args.host, args.port)
    client.set_timeout(180.0)
    world = client.get_world()
    carla_map = world.get_map()
    if not carla_map.name.endswith(MAP_NAME):
        raise SystemExit(
            f"expected map {MAP_NAME!r}, got {carla_map.name!r}; refusing to probe"
        )
    missing = [
        name for name in READ_ONLY_APIS if not callable(getattr(world, name, None))
    ]
    if missing:
        raise SystemExit(f"world is missing read-only APIs: {missing}")
    before = settings_metadata(world)
    generated_utc = utc_now()
    print(
        json.dumps(
            {
                "status": "F_CAPTURE_STARTING",
                "carla_connected": True,
                "map": carla_map.name,
                "run_id": args.run_id,
                "target_count": len(plan.cells),
                "out_dir": str(out_dir),
            },
            ensure_ascii=False,
            indent=1,
        ),
        flush=True,
    )

    result = capture_required_region(
        plan,
        world,
        carla,
        run_id=args.run_id,
        timestamp_utc=generated_utc,
        duplicate_stride=args.duplicate_stride,
        max_cells=args.max_cells,
        progress=lambda done, total: print(
            f"F capture cells {done}/{total}", flush=True
        ),
    )
    after = settings_metadata(world)
    map_after = world.get_map().name
    if before != after or map_after != carla_map.name:
        raise SystemExit(
            "read-only guard failed: world settings or map changed: "
            f"before={before} after={after} map={map_after}"
        )

    common = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "run_id": args.run_id,
        "generated_utc": generated_utc,
        "candidate_id": CANDIDATE_ID,
        "read_only": True,
        "carla_connection": True,
        "vehicle_motion": False,
        "vehicle_spawn": False,
        "world_tick": False,
        "world_setting_change": False,
        "taichu_call": False,
        "agent_kernel_change": False,
        "production_planner_change": False,
        "coordinate_frame": "CARLA world frame; metres; yaw degrees counter-clockwise around +z",
    }
    world_payload = {
        **common,
        "file": "carla_world.json",
        "server_version": client.get_server_version(),
        "client_version": client.get_client_version(),
        "map": carla_map.name,
        "settings_before": before,
        "settings_after": after,
        "settings_unchanged": before == after,
        "read_only_apis": list(READ_ONLY_APIS),
        "forbidden_methods": list(FORBIDDEN_METHODS),
        "actor_count": len(world.get_actors()),
    }
    cell_payload = {
        **common,
        "file": "cell_evidence.json",
        "cell_count": len(result.cells),
        "cells": list(result.cells),
    }
    raw_payload = {
        **common,
        "file": "raw_queries.json",
        "count": len(result.queries),
        "queries": list(result.queries),
    }
    environment_payload = {
        **common,
        "file": "environment_objects.json",
        "counts": {
            "environment_objects_total": result.runtime[
                "environment_objects_total"
            ],
            "environment_objects_in_capture_region": result.runtime[
                "environment_objects_selected"
            ],
        },
        "objects": list(result.environment_objects),
        "uncertainty": [
            "bounding boxes are world envelopes, not collision meshes",
            "CARLA 0.10 exposes no collision-enabled flag or mesh path",
        ],
    }
    dynamic_payload = {
        **common,
        "file": "dynamic_actors.json",
        "count": len(result.dynamic_actors),
        "actors": list(result.dynamic_actors),
        "note": "recorded for provenance; not used as static obstacle targets",
    }
    attribution_payload = {
        **common,
        "file": "object_attribution.json",
        "count": len(result.object_attribution),
        "objects": list(result.object_attribution),
    }
    config_payload = {
        **common,
        "file": "capture_config.json",
        "capture_plan_sha256": plan_hash,
        "candidate_record_sha256": sha256(
            _REPO_ROOT
            / "docs/evidence/cap-12-03-07-03-03-03c/03e-alternative-route-search-01/candidate_results.json"
        ),
        "code": {
            "script": "scripts/cap12030703303f_targeted_capture.py",
            "module": "src/vln/carla/north_w6_targeted_capture.py",
            "capture_engine": "src/vln/carla/north_w6_required_region_capture.py",
        },
        "candidate_geometry_checks": checks,
        "python": sys.version,
        "platform": platform.platform(),
        "git_head": git_head(),
    }
    payloads = {
        "capture_config.json": config_payload,
        "carla_world.json": world_payload,
        "cell_evidence.json": cell_payload,
        "raw_queries.json": raw_payload,
        "environment_objects.json": environment_payload,
        "dynamic_actors.json": dynamic_payload,
        "object_attribution.json": attribution_payload,
    }
    for name, item in payloads.items():
        write_json(out_dir / name, item)
    output_hashes = {name: sha256(out_dir / name) for name in payloads}
    output_hashes["capture_plan.json"] = plan_hash
    summary_counts = summarize_capture(result, plan)
    summary = {
        **common,
        "file": "capture_summary.json",
        "purpose": (
            "targeted read-only static-geometry capture for the fixed E-stage "
            "RL connector candidate; not a motion plan and not a safety certificate"
        ),
        **summary_counts,
        "source_sha256": {
            **dict(plan.source_hashes),
            "capture_plan": plan_hash,
            "candidate_results": sha256(
                _REPO_ROOT
                / "docs/evidence/cap-12-03-07-03-03-03c/03e-alternative-route-search-01/candidate_results.json"
            ),
        },
        "target_set_sha256": payload["target_set_sha256"],
        "target_counts": payload["target_counts"],
        "carla": {
            "server_version": client.get_server_version(),
            "client_version": client.get_client_version(),
            "map": carla_map.name,
            "settings_before": before,
            "settings_after": after,
            "settings_unchanged": before == after,
        },
        "safety": {
            "read_only_apis": list(READ_ONLY_APIS),
            "forbidden_methods": list(FORBIDDEN_METHODS),
            "vehicle_motion": False,
            "vehicle_spawn": False,
            "world_tick": False,
            "world_setting_change": False,
            "taichu_call": False,
            "agent_kernel_change": False,
        },
        "output_file_sha256": output_hashes,
        "output_file_sha256_note": (
            "all capture files except capture_summary.json are hashed"
        ),
        "output_files": sorted(list(payloads) + ["capture_plan.json", "capture_summary.json"]),
        "limitations": [
            "0.20 m cells and discrete rays are not a continuous swept-volume proof",
            "ray misses only prove the tested segment at the tested height",
            "bounding-box attribution is not a collision mesh",
            "dynamic occupancy at another time is not measured",
            "no vehicle motion, model call, planner change or Kernel change",
        ],
    }
    write_json(out_dir / "capture_summary.json", summary)
    print(
        json.dumps(
            {
                "status": "F_CAPTURE_COMPLETE",
                "out_dir": str(out_dir),
                "target_count": len(plan.cells),
                "clear_cell_count": summary["clear_cell_count"],
                "obstacle_cell_count": summary["obstacle_cell_count"],
                "unknown_cell_count": summary["unknown_cell_count"],
                "query_error_count": summary["query_error_count"],
                "vehicle_motion": False,
            },
            ensure_ascii=False,
            indent=1,
        )
    )
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT_DIR))
    parser.add_argument("--run-id", default=DEFAULT_RUN_ID)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--duplicate-stride", type=int, default=10)
    parser.add_argument("--max-cells", type=int, default=None)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args(argv)
    inputs, record, candidate, checks, targets, target_summary, plan, payload = prepare(args)
    if not args.execute:
        print(
            json.dumps(
                {
                    "status": "F_DRY_RUN",
                    "carla_connected": False,
                    "candidate_id": candidate.candidate_id,
                    "candidate_checks": checks,
                    "target_summary": target_summary,
                    "capture_bounds_m": payload["capture_bounds_m"],
                    "capture_region_m": payload["capture_region_m"],
                    "target_count": len(targets),
                    "query_plan": payload["query_plan"],
                    "out_dir": args.out_dir,
                },
                ensure_ascii=False,
                indent=1,
            )
        )
        return 0
    return execute(args, plan, payload, record, checks)


if __name__ == "__main__":
    raise SystemExit(main())
