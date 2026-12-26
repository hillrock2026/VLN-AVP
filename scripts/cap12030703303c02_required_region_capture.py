#!/usr/bin/env python3
"""C02 w6 required-region geometry capture.

Default behaviour is an offline dry-run: it validates the C01 manifest and
prints the query plan without importing or connecting CARLA. Real read-only
capture requires the explicit ``--execute`` flag and an already running CARLA
0.10.0 server with ``UndergroundCarPark`` loaded.

The capture path calls only read-only CARLA APIs: world/map reads,
``get_environment_objects``, ``get_actors`` and ``world.cast_ray``. It never
spawns, destroys, moves, ticks, changes settings/weather/physics or calls the
model, production planner or Agent-Kernel.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[1]
if str(_REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT / "src"))

from vln.carla.north_w6_required_region_capture import (
    CAPTURE_SCHEMA_VERSION,
    DEFAULT_C01_DIR,
    DEFAULT_CAPTURE_OUT_DIR,
    DEFAULT_CORRIDOR_03A_DIR,
    DEFAULT_REASSESSMENT_DIR,
    GROUND_HEIGHT_TOLERANCE_M,
    GROUND_HIT_MAX_Z_M,
    GROUND_HIT_MIN_Z_M,
    GROUND_PROBE_ENDPOINT_Z_M,
    GROUND_PROBE_ORIGIN_Z_M,
    TARGETED_PROBE_Z_M,
    TASK_ID,
    build_query_plan,
    capture_required_region,
    load_capture_plan,
    summarize_capture,
)

MAP_NAME = "UndergroundCarPark"
READ_ONLY_APIS = (
    "cast_ray",
    "get_environment_objects",
    "get_actors",
    "get_map",
    "get_settings",
)
FORBIDDEN_METHOD_NAMES = (
    "spawn_actor",
    "destroy",
    "apply_control",
    "tick",
    "set_weather",
    "apply_settings",
)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8"
    )


def _git_head() -> str | None:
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


def _settings_metadata(world) -> dict:
    try:
        settings = world.get_settings()
        return {
            "synchronous_mode": bool(settings.synchronous_mode),
            "fixed_delta_seconds": settings.fixed_delta_seconds,
            "no_rendering_mode": bool(settings.no_rendering_mode),
        }
    except Exception as exc:
        return {"error": f"{type(exc).__name__}: {exc}"}


def _common(run_id: str, generated_utc: str) -> dict:
    return {
        "schema_version": "1",
        "capture_schema_version": CAPTURE_SCHEMA_VERSION,
        "task_id": TASK_ID,
        "run_id": run_id,
        "generated_utc": generated_utc,
        "read_only": True,
        "vehicle_motion": False,
        "vehicle_spawn": False,
        "taichu_call": False,
        "agent_kernel_change": False,
        "production_planner_change": False,
        "coordinate_frame": (
            "CARLA world frame; metres; yaw degrees counter-clockwise around +z"
        ),
    }


def _classification_rules(plan) -> dict:
    return {
        "known_obstacle": (
            "a world.cast_ray hit inside the vehicle body height band that is "
            "attributed to a volumetric environment object"
        ),
        "clear": (
            "the vertical tested column is KNOWN_CLEAR_AT_TESTED_QUERY, the "
            "ground probe is valid and attributed, required horizontal probes "
            "are clear, no body-height cell hit is attributed to a solid object "
            "and the duplicate probe is consistent"
        ),
        "unknown": (
            "anything else, including query errors, ray misses without valid "
            "ground evidence, unattributed or ambiguous hits, unconfirmed "
            "object envelopes, duplicate-probe conflicts, dynamic-actor "
            "overlap and adaptive probes that could not be classified"
        ),
        "envelope_rule": (
            "an obstacle bounding box is not a collision mesh; a cell inside a "
            "measured envelope without a body-height hit stays UNKNOWN"
        ),
        "ground_rule": (
            "a ground hit is valid only inside the 03A ground band, attributed "
            "uniquely and within tolerance of the measured floor; a miss or "
            "unattributed/anomalous hit makes the cell UNKNOWN"
        ),
        "body_band_m": [
            round(plan.effective_body_lower_m, 6),
            round(plan.body_top_m, 6),
        ],
        "ground_surface_top_m": round(plan.ground_top_m, 6),
        "continuous_free_space_claim": False,
        "ray_miss_is_clear": False,
        "unknown_or_unmeasured_is_clear": False,
    }


def _write_evidence(
    out_dir: Path,
    plan,
    result,
    *,
    run_id: str,
    generated_utc: str,
    carla_metadata: dict,
    settings_before: dict,
    settings_after: dict,
    git_head: str | None,
) -> dict:
    common = _common(run_id, generated_utc)
    summary_counts = summarize_capture(result, plan)
    code = {
        "git_head": git_head,
        "script": "scripts/cap12030703303c02_required_region_capture.py",
        "module": "src/vln/carla/north_w6_required_region_capture.py",
        "classification_source": (
            "src/vln/carla/north_w6_corridor_geometry.py "
            "(CAP-12-03-07-03-03-03A)"
        ),
    }
    limitations = [
        "0.20 m cells and discrete rays are not a continuous swept-volume proof",
        "ray misses only prove the tested segment at the tested height",
        "bounding-box attribution is an inference; CARLA LabelledPoint has no actor id",
        "dynamic occupancy at another time is not measured",
        "no vehicle motion, model call, planner change or Kernel change",
    ]

    config = {
        **common,
        "file": "capture_config.json",
        "plan": plan.to_metadata(),
        "classification_rules": _classification_rules(plan),
        "query_parameters": {
            "vertical_columns": {
                "origin_z_m": round(plan.vertical_origin_z_m, 6),
                "endpoint_z_m": round(plan.vertical_endpoint_z_m, 6),
                "source": "CAP-12-03-07-03-03-03A measurement_config.json",
            },
            "ground_probes": {
                "origin_z_m": GROUND_PROBE_ORIGIN_Z_M,
                "endpoint_z_m": GROUND_PROBE_ENDPOINT_Z_M,
                "valid_hit_band_m": [GROUND_HIT_MIN_Z_M, GROUND_HIT_MAX_Z_M],
                "height_tolerance_m": GROUND_HEIGHT_TOLERANCE_M,
                "source": "CAP-12-03-07-03-03-03A floor probe",
            },
            "horizontal_cross_sections": {
                "heights_m": list(plan.horizontal_heights_m),
                "axes": ["x", "y"],
                "selection_margin_m": result.runtime["horizontal_margin_m"],
                "max_half_span_m": result.runtime["horizontal_max_half_span_m"],
            },
            "targeted_object_probes": {
                "margin_m": result.runtime["targeted_margin_m"],
                "z_policy_m": TARGETED_PROBE_Z_M,
                "directions": 2,
            },
            "duplicate_probe_stride": result.runtime["duplicate_stride"],
        },
        "carla": carla_metadata,
        "carla_settings_before": settings_before,
        "carla_settings_after": settings_after,
        "code": code,
        "execute_command": (
            "/home/gaosong/workspace/.venv-carla010/bin/python "
            "scripts/cap12030703303c02_required_region_capture.py "
            "--execute --host 127.0.0.1 --port 2000"
        ),
        "safety": {
            "allowed_calls": list(READ_ONLY_APIS),
            "forbidden_calls": list(FORBIDDEN_METHOD_NAMES),
            "spawn_actor": False,
            "destroy_actor": False,
            "vehicle_motion": False,
            "world_tick": False,
            "world_setting_change": False,
            "model_call": False,
        },
        "limitations": limitations,
    }
    manifest_used = {
        **common,
        "file": "capture_manifest_used.json",
        "source_manifest_path": str(plan.manifest_path),
        "source_manifest_sha256": plan.manifest_sha256,
        "source_geometry_digest": plan.geometry_digest,
        "manifest": plan.manifest,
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
        "note": (
            "dynamic actors are recorded for provenance; they are not used as "
            "static geometry attribution targets"
        ),
    }
    attribution_payload = {
        **common,
        "file": "object_attribution.json",
        "count": len(result.object_attribution),
        "objects": list(result.object_attribution),
        "rule": (
            "candidate object ids come from world-space bounding-box "
            "attribution; ambiguous overlap and unconfirmed meshes stay unresolved"
        ),
    }
    raw_payload = {
        **common,
        "file": "raw_queries.json",
        "count": len(result.queries),
        "queries": list(result.queries),
    }
    cell_payload = {
        **common,
        "file": "cell_evidence.json",
        "cell_count": len(result.cells),
        "cells": list(result.cells),
    }

    paths = {
        "capture_config.json": config,
        "capture_manifest_used.json": manifest_used,
        "environment_objects.json": environment_payload,
        "dynamic_actors.json": dynamic_payload,
        "object_attribution.json": attribution_payload,
        "raw_queries.json": raw_payload,
        "cell_evidence.json": cell_payload,
    }
    for name, payload in paths.items():
        _write_json(out_dir / name, payload)

    import hashlib

    hashes = {}
    for name in paths:
        digest = hashlib.sha256()
        with (out_dir / name).open("rb") as handle:
            for chunk in iter(lambda: handle.read(1024 * 1024), b""):
                digest.update(chunk)
        hashes[name] = digest.hexdigest()

    answers = {
        "carla_capture_executed": True,
        "manifest_capture_cell_count": summary_counts["manifest_capture_cell_count"],
        "all_manifest_cells_processed": (
            summary_counts["untreated_cell_count"] == 0
        ),
        "clear_cell_count": summary_counts["clear_cell_count"],
        "obstacle_cell_count": summary_counts["obstacle_cell_count"],
        "unknown_cell_count": summary_counts["unknown_cell_count"],
        "w6_connector_feasibility_changed": False,
        "evidence_is_static_geometry_only": True,
        "continuous_free_space_claim": False,
    }
    summary = {
        **common,
        "file": "capture_summary.json",
        "purpose": (
            "read-only static geometry capture for the C01 required-region "
            "manifest; not a motion plan and not a safety certificate"
        ),
        **summary_counts,
        "answers": answers,
        "carla": carla_metadata,
        "carla_settings_before": settings_before,
        "carla_settings_after": settings_after,
        "source_manifest_sha256": plan.manifest_sha256,
        "source_geometry_digest": plan.geometry_digest,
        "input_evidence_sha256": dict(plan.source_hashes),
        "manifest_input_evidence_sha256": dict(plan.manifest_input_hashes),
        "code": code,
        "output_file_sha256": hashes,
        "output_file_sha256_note": (
            "all capture files except capture_summary.json are hashed; the "
            "summary cannot contain its own SHA256"
        ),
        "output_files": sorted(list(paths) + ["capture_summary.json"]),
        "limitations": limitations,
    }
    _write_json(out_dir / "capture_summary.json", summary)
    return summary


def _carla_metadata(
    client, world, carla_map, settings_before: dict, settings_after: dict
) -> dict:
    return {
        "server_version": client.get_server_version(),
        "client_version": client.get_client_version(),
        "map": carla_map.name,
        "settings_before": settings_before,
        "settings_after": settings_after,
        "settings_unchanged": settings_before == settings_after,
        "read_only_apis": list(READ_ONLY_APIS),
    }


def _execute(args, plan, query_plan: dict) -> int:
    try:
        import carla  # noqa: F401
    except Exception as exc:  # pragma: no cover - environment dependent
        raise SystemExit(
            "CARLA Python module is unavailable in this interpreter: "
            f"{type(exc).__name__}: {exc}. Use the CARLA 0.10 venv, e.g. "
            "/home/gaosong/workspace/.venv-carla010/bin/python"
        )

    out_dir = Path(args.out_dir)
    if out_dir.exists() and any(out_dir.iterdir()):
        raise SystemExit(f"refusing to overwrite non-empty directory: {out_dir}")

    client = carla.Client(args.host, args.port)
    client.set_timeout(180.0)
    world = client.get_world()
    carla_map = world.get_map()
    if not carla_map.name.endswith(MAP_NAME):
        raise SystemExit(
            f"expected map {MAP_NAME!r}, got {carla_map.name!r}; refusing to probe"
        )
    missing_apis = [
        name for name in READ_ONLY_APIS if not callable(getattr(world, name, None))
    ]
    if missing_apis:
        raise SystemExit(
            f"world is missing required read-only APIs: {missing_apis}"
        )
    before = _settings_metadata(world)
    generated_utc = _utc_now()
    run_id = args.run_id
    print(
        json.dumps(
            {
                "status": "CAPTURE_STARTING",
                "carla_connected": True,
                "map": carla_map.name,
                "run_id": run_id,
                "out_dir": str(out_dir),
                "query_plan": query_plan,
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
        run_id=run_id,
        timestamp_utc=generated_utc,
        duplicate_stride=args.duplicate_stride,
        max_cells=args.max_cells,
        progress=lambda done, total: print(
            f"capture cells {done}/{total}", flush=True
        ),
    )

    after = _settings_metadata(world)
    map_after = world.get_map().name
    if before != after or map_after != carla_map.name:
        raise SystemExit(
            "read-only guard failed: world settings or map changed during "
            f"capture: before={before} after={after} map={map_after}"
        )
    metadata = _carla_metadata(client, world, carla_map, before, after)
    out_dir.mkdir(parents=True, exist_ok=True)
    summary = _write_evidence(
        out_dir,
        plan,
        result,
        run_id=run_id,
        generated_utc=generated_utc,
        carla_metadata=metadata,
        settings_before=before,
        settings_after=after,
        git_head=_git_head(),
    )
    print(
        json.dumps(
            {
                "status": "CAPTURE_COMPLETE",
                "out_dir": str(out_dir),
                "capture_manifest_cell_count": summary[
                    "manifest_capture_cell_count"
                ],
                "clear_cell_count": summary["clear_cell_count"],
                "obstacle_cell_count": summary["obstacle_cell_count"],
                "unknown_cell_count": summary["unknown_cell_count"],
                "query_error_count": summary["query_error_count"],
            },
            ensure_ascii=False,
            indent=1,
        )
    )
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--execute",
        action="store_true",
        help="connect to CARLA and run the read-only capture (requires authorization)",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="explicitly request the default offline validation and query plan",
    )
    parser.add_argument("--manifest", default=str(DEFAULT_C01_DIR / "capture_manifest.json"))
    parser.add_argument("--c01-dir", default=str(DEFAULT_C01_DIR))
    parser.add_argument(
        "--corridor-03a-dir", default=str(DEFAULT_CORRIDOR_03A_DIR)
    )
    parser.add_argument(
        "--reassessment-dir", default=str(DEFAULT_REASSESSMENT_DIR)
    )
    parser.add_argument("--out-dir", default=str(DEFAULT_CAPTURE_OUT_DIR))
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--run-id", default="cap12030703303c02_r1")
    parser.add_argument("--duplicate-stride", type=int, default=10)
    parser.add_argument("--max-cells", type=int, default=None)
    parser.add_argument("--expected-manifest-sha256", default=None)
    parser.add_argument("--expected-c01-digest", default=None)
    args = parser.parse_args()
    if args.dry_run and args.execute:
        raise SystemExit("--dry-run and --execute are mutually exclusive")

    plan = load_capture_plan(
        manifest_path=args.manifest,
        c01_dir=args.c01_dir,
        corridor_03a_dir=args.corridor_03a_dir,
        reassessment_dir=args.reassessment_dir,
        expected_manifest_sha256=args.expected_manifest_sha256,
        expected_geometry_digest=args.expected_c01_digest,
    )
    query_plan = build_query_plan(
        plan,
        duplicate_stride=args.duplicate_stride,
        max_cells=args.max_cells,
    )
    out_dir = Path(args.out_dir)
    out_dir_exists = out_dir.exists()
    out_dir_nonempty = out_dir_exists and any(out_dir.iterdir())

    if not args.execute:
        print(
            json.dumps(
                {
                    "status": "DRY_RUN_OK",
                    "carla_connected": False,
                    "world_query_executed": False,
                    "execution_authorized": False,
                    "plan": plan.to_metadata(),
                    "query_plan": query_plan,
                    "output_dir": str(out_dir),
                    "output_dir_exists": out_dir_exists,
                    "output_dir_nonempty": out_dir_nonempty,
                    "execute_command": (
                        "/home/gaosong/workspace/.venv-carla010/bin/python "
                        "scripts/cap12030703303c02_required_region_capture.py "
                        "--execute --host 127.0.0.1 --port 2000"
                    ),
                    "note": (
                        "dry-run only; no CARLA connection, no world query and "
                        "no evidence was written"
                    ),
                },
                ensure_ascii=False,
                indent=1,
            )
        )
        return 0

    if out_dir_nonempty:
        raise SystemExit(f"refusing to overwrite non-empty directory: {out_dir}")
    return _execute(args, plan, query_plan)


if __name__ == "__main__":
    raise SystemExit(main())
