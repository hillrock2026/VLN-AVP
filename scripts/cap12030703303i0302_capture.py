#!/usr/bin/env python3
"""CAP-12-03-07-03-03I-03-02 targeted read-only capture of the UNKNOWN cells
that actually blocked the I-03-01 bounded Hybrid A* connector search.

Reuses the production C-02 read-only cast_ray capture engine and the F-stage
CapturePlan builder. It never spawns, moves or ticks anything, and it writes a
new directory only.

Usage:
    /home/gaosong/workspace/.venv-carla010/bin/python \
        scripts/cap12030703303i0302_capture.py --execute \
        --out-dir docs/evidence/cap-12-03-07-03-03-03c/03i-03-02-capture-01/raw_capture
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import platform
import subprocess
import sys
import types
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[1]
if str(_REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT / "src"))

from vln.carla.north_w6_connector_search import STATUS_UNKNOWN, load_search_inputs  # noqa: E402
from vln.carla.north_w6_required_region_capture import (  # noqa: E402
    capture_required_region,
    summarize_capture,
)
from vln.carla.north_w6_targeted_capture import build_capture_plan  # noqa: E402
from vln.carla.kinodynamic_connector_search import (  # noqa: E402
    ConnectorSearchConfig,
    plan_kinodynamic_connector,
)
from vln.carla.north_strip_entry_geometry import (  # noqa: E402
    derive_north_strip_entry_plan,
    entry_geometry_handoff,
)
from vln.carla.scene_approach_planning import (  # noqa: E402
    derive_approach_endpoints,
    scene_from_search_inputs,
    select_search_endpoints,
)

TASK_ID = "CAP-12-03-07-03-03I-03-02"
C03 = _REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03c"
F_MERGED = C03 / "03f-targeted-capture-01/merged_evidence"
I03 = C03 / "03i-03-kinodynamic-connector-search-01"
DEFAULT_OUT = C03 / "03i-03-02-capture-01/raw_capture"
RUN_ID = "cap12030703303i0302_r1"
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
CAPTURE_BAND_PADDING_CELLS = 2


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


def git_head() -> str | None:
    result = subprocess.run(
        ["git", "rev-parse", "HEAD"], cwd=_REPO_ROOT, capture_output=True, text=True
    )
    return result.stdout.strip() or None


def _cell_xy(ix: int, iy: int) -> tuple[float, float]:
    return (-15.6 + 0.2 * ix, -21.4 + 0.2 * iy)


def compute_blockers(inputs) -> tuple[Counter, list[dict]]:
    """Re-run the I-03-01 fail-closed searches with the full blocked-record cap.

    The 03I-03 evidence stores only the first 40 blocked records per run, so the
    blocker set is recomputed here with the same 800-expansion configuration and
    an uncapped record list. The search itself is deterministic.
    """

    plan = derive_north_strip_entry_plan(inputs, task_id="I03-02-blocker-analysis")
    candidate = plan.candidates[0]
    scene = scene_from_search_inputs(
        inputs,
        scene_id="north_strip_w6_staging",
        handoff=entry_geometry_handoff(plan.bay, candidate, inputs),
    )
    endpoints = select_search_endpoints(
        scene, derive_approach_endpoints(scene), max_endpoints=5
    )
    blockers: Counter = Counter()
    runs: list[dict] = []
    for endpoint in endpoints:
        result = plan_kinodynamic_connector(
            scene,
            endpoint,
            ConnectorSearchConfig(max_expansions=800, max_blocked_records=5000),
        )
        for blocked in result.blocked_records:
            violation = blocked.get("violation") or {}
            if violation.get("class") != "UNKNOWN":
                continue
            for cell_id in violation.get("cells", []):
                ix = int(cell_id[1:].split("_y")[0])
                iy = int(cell_id.split("_y")[1])
                blockers[(ix, iy)] += 1
        runs.append(
            {
                "endpoint_id": endpoint.endpoint_id,
                "status": result.status,
                "expansions": result.expansions,
                "blocked_known": result.blocked_known,
                "blocked_unknown": result.blocked_unknown,
                "blocked_outside": result.blocked_outside,
                "recorded_records": len(result.blocked_records),
            }
        )
    if not blockers:
        raise SystemExit("no UNKNOWN blocking cells were recorded")
    return blockers, runs


def build_targets(inputs) -> tuple[list[dict], dict]:
    """UNKNOWN cells that blocked the fail-closed search, plus a 2-cell band."""

    blockers, runs = compute_blockers(inputs)
    evidence_payload = json.loads(
        (I03 / "search_results.json").read_text(encoding="utf-8")
    )
    evidence_blockers = set()
    for record in evidence_payload["records"]:
        if record["mode"] != "fail_closed":
            continue
        for blocked in record.get("blocked_records", []):
            violation = blocked.get("violation") or {}
            if violation.get("class") != "UNKNOWN":
                continue
            evidence_blockers.update(violation.get("cells", []))

    provenance = json.loads(
        (F_MERGED / "cell_provenance.json").read_text(encoding="utf-8")
    )
    provenance_map = {
        (cell["merged_ix"], cell["merged_iy"]): cell for cell in provenance["cells"]
    }
    xs = [ix for ix, _ in blockers]
    ys = [iy for _, iy in blockers]
    box = (
        max(0, min(xs) - CAPTURE_BAND_PADDING_CELLS),
        min(inputs.cells.nx - 1, max(xs) + CAPTURE_BAND_PADDING_CELLS),
        max(0, min(ys) - CAPTURE_BAND_PADDING_CELLS),
        min(inputs.cells.ny - 1, max(ys) + CAPTURE_BAND_PADDING_CELLS),
    )
    targets: list[dict] = []
    for ix in range(box[0], box[1] + 1):
        for iy in range(box[2], box[3] + 1):
            if inputs.cells.status(ix, iy) != STATUS_UNKNOWN:
                continue
            x, y = _cell_xy(ix, iy)
            record = provenance_map.get((ix, iy), {})
            source = (record.get("sources") or [{}])[0]
            is_blocker = (ix, iy) in blockers
            targets.append(
                {
                    "cell_index": iy * inputs.cells.nx + ix,
                    "cell_id": f"x{ix}_y{iy}",
                    "ix": ix,
                    "iy": iy,
                    "x_m": round(x, 6),
                    "y_m": round(y, 6),
                    "cell_bounds_m": [
                        round(x - 0.1, 6),
                        round(x + 0.1, 6),
                        round(y - 0.1, 6),
                        round(y + 0.1, 6),
                    ],
                    "old_status": STATUS_UNKNOWN,
                    "old_origin": (
                        "i03_search_blocker" if is_blocker else "i03_band_padding"
                    ),
                    "source": source.get("source"),
                    "source_cell_id": source.get("source_cell_id"),
                    "source_cause": source.get("source_cause"),
                    "source_query_ids": source.get("source_query_ids") or [],
                    "blocker_hit_count": blockers.get((ix, iy), 0),
                    "local_context_radius_m": 0.6,
                }
            )
    targets.sort(key=lambda item: item["cell_index"])
    computed = {f"x{ix}_y{iy}" for ix, iy in blockers}
    summary = {
        "fail_closed_runs": len(runs),
        "run_results": runs,
        "blocker_cell_count": len(blockers),
        "evidence_capped_blocker_count": len(evidence_blockers),
        "evidence_capped_subset_of_computed": evidence_blockers <= computed,
        "blocker_bbox_ix": [min(xs), max(xs)],
        "blocker_bbox_iy": [min(ys), max(ys)],
        "target_box_ix": list(box),
        "target_box_world_m": [
            round(-15.6 + 0.2 * box[0], 6),
            round(-15.6 + 0.2 * box[1] + 0.2, 6),
            round(-21.4 + 0.2 * box[2], 6),
            round(-21.4 + 0.2 * box[3] + 0.2, 6),
        ],
        "target_count": len(targets),
        "blocker_target_count": sum(
            1 for item in targets if item["old_origin"] == "i03_search_blocker"
        ),
        "padding_target_count": sum(
            1 for item in targets if item["old_origin"] == "i03_band_padding"
        ),
        "status_counts_in_box": dict(
            sorted(
                Counter(
                    inputs.cells.status(ix, iy)
                    for ix in range(box[0], box[1] + 1)
                    for iy in range(box[2], box[3] + 1)
                ).items()
            )
        ),
    }
    return targets, summary


def _target_digest(targets: list[dict]) -> str:
    canonical = json.dumps(
        [
            {
                "cell_index": item["cell_index"],
                "cell_id": item["cell_id"],
                "x_m": item["x_m"],
                "y_m": item["y_m"],
            }
            for item in targets
        ],
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")
    return hashlib.sha256(canonical).hexdigest()


def _settings_metadata(world) -> dict:
    settings = world.get_settings()
    return {
        "synchronous_mode": settings.synchronous_mode,
        "fixed_delta_seconds": settings.fixed_delta_seconds,
        "no_rendering_mode": settings.no_rendering_mode,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
    parser.add_argument("--run-id", default=RUN_ID)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--duplicate-stride", type=int, default=10)
    parser.add_argument("--max-cells", type=int, default=None)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args(argv)

    inputs = load_search_inputs(corridor_evidence_dir=str(F_MERGED))
    targets, target_summary = build_targets(inputs)
    out_dir = Path(args.out_dir)
    candidate = types.SimpleNamespace(candidate_id="I03_SOUTH_SWEEP_BAND")
    plan = build_capture_plan(
        inputs,
        candidate,
        targets,
        plan_path=out_dir / "capture_plan.json",
        run_id=args.run_id,
        duplicate_stride=args.duplicate_stride,
    )
    bounds = plan.capture_bounds_m()
    payload = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": utc_now(),
        "run_id": args.run_id,
        "read_only": True,
        "vehicle_motion": False,
        "vehicle_spawn": False,
        "world_tick": False,
        "taichu_call": False,
        "agent_kernel_change": False,
        "production_planner_change": False,
        "coordinate_frame": "CARLA world frame; metres; yaw degrees CCW around +z",
        "candidate": {
            "candidate_id": candidate.candidate_id,
            "purpose": (
                "UNKNOWN cells that blocked the I-03-01 fail-closed bounded "
                "Hybrid A* search"
            ),
        },
        "source_sha256": dict(plan.source_hashes),
        "grid": {
            "origin_xy_m": list(plan.grid_origin_m),
            "step_m": plan.resolution_m,
            "index_convention": "cell_id = x{ix}_y{iy}; index = iy * 104 + ix",
        },
        "target_set_sha256": _target_digest(targets),
        "target_counts": {
            "total": len(targets),
            "search_blocker": target_summary["blocker_target_count"],
            "band_padding": target_summary["padding_target_count"],
        },
        "target_summary": target_summary,
        "capture_bounds_m": [round(value, 6) for value in bounds],
        "capture_region_m": [
            round(bounds[0] - 0.6, 6),
            round(bounds[1] + 0.6, 6),
            round(bounds[2] - 0.6, 6),
            round(bounds[3] + 0.6, 6),
        ],
        "targets": targets,
        "capture_rules": {
            "mechanism": "CAP-12-03-07-03-03C-02 read-only cast_ray capture",
            "vertical_column": "per target cell",
            "ground_probe": "per target cell",
            "cell": "0.20 m square; discrete rays are not a continuous proof",
        },
    }

    if not args.execute:
        print(
            json.dumps(
                {
                    "status": "I0302_DRY_RUN",
                    "carla_connected": False,
                    "target_summary": target_summary,
                    "capture_bounds_m": payload["capture_bounds_m"],
                    "capture_region_m": payload["capture_region_m"],
                    "out_dir": str(out_dir),
                },
                ensure_ascii=False,
                indent=1,
            )
        )
        return 0

    try:
        import carla  # noqa: F401
    except Exception as exc:
        raise SystemExit(
            "CARLA Python module unavailable in this interpreter: "
            f"{type(exc).__name__}: {exc}. Use "
            "/home/gaosong/workspace/.venv-carla010/bin/python"
        )

    if out_dir.exists() and any(out_dir.iterdir()):
        raise SystemExit(f"refusing to overwrite non-empty directory: {out_dir}")
    out_dir.mkdir(parents=True, exist_ok=True)
    write_json(out_dir / "capture_plan.json", payload)
    plan_hash = sha256(out_dir / "capture_plan.json")
    plan = plan.__class__(
        **{**plan.__dict__, "manifest": payload, "manifest_sha256": plan_hash}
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
    before = _settings_metadata(world)
    generated_utc = utc_now()
    print(
        json.dumps(
            {
                "status": "I0302_CAPTURE_STARTING",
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
            f"I03-02 capture cells {done}/{total}", flush=True
        ),
    )
    after = _settings_metadata(world)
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
        "candidate_id": candidate.candidate_id,
        "read_only": True,
        "carla_connection": True,
        "vehicle_motion": False,
        "vehicle_spawn": False,
        "world_tick": False,
        "world_setting_change": False,
        "taichu_call": False,
        "agent_kernel_change": False,
        "production_planner_change": False,
        "coordinate_frame": "CARLA world frame; metres; yaw degrees CCW around +z",
    }
    memory = result.cells
    payloads = {
        "capture_config.json": {
            **common,
            "file": "capture_config.json",
            "capture_plan_sha256": plan_hash,
            "python": sys.version,
            "platform": platform.platform(),
            "git_head": git_head(),
            "code": {
                "script": "scripts/cap12030703303i0302_capture.py",
                "capture_engine": "src/vln/carla/north_w6_required_region_capture.py",
                "plan_builder": "src/vln/carla/north_w6_targeted_capture.py",
            },
        },
        "carla_world.json": {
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
        },
        "cell_evidence.json": {
            **common,
            "file": "cell_evidence.json",
            "cell_count": len(memory),
            "cells": list(memory),
        },
        "raw_queries.json": {
            **common,
            "file": "raw_queries.json",
            "count": len(result.queries),
            "queries": list(result.queries),
        },
        "environment_objects.json": {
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
        },
        "dynamic_actors.json": {
            **common,
            "file": "dynamic_actors.json",
            "count": len(result.dynamic_actors),
            "actors": list(result.dynamic_actors),
            "note": "recorded for provenance; not used as static obstacle targets",
        },
        "object_attribution.json": {
            **common,
            "file": "object_attribution.json",
            "count": len(result.object_attribution),
            "objects": list(result.object_attribution),
        },
    }
    for name, item in payloads.items():
        write_json(out_dir / name, item)
    output_hashes = {name: sha256(out_dir / name) for name in payloads}
    output_hashes["capture_plan.json"] = plan_hash
    summary = {
        **common,
        "file": "capture_summary.json",
        "purpose": (
            "targeted read-only capture of the UNKNOWN cells that blocked the "
            "I-03-01 fail-closed connector search; not a motion plan"
        ),
        **summarize_capture(result, plan),
        "source_sha256": {**dict(plan.source_hashes), "capture_plan": plan_hash},
        "target_set_sha256": payload["target_set_sha256"],
        "target_counts": payload["target_counts"],
        "target_summary": target_summary,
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
        "limitations": [
            "0.20 m cells and discrete rays are not a continuous swept-volume proof",
            "ray misses only prove the tested segment at the tested height",
            "bounding-box attribution is not a collision mesh",
            "no vehicle motion, model call, planner change or Kernel change",
        ],
    }
    write_json(out_dir / "capture_summary.json", summary)
    print(
        json.dumps(
            {
                "status": "I0302_CAPTURE_COMPLETE",
                "out_dir": str(out_dir),
                "target_count": len(plan.cells),
                **{
                    key: summary[key]
                    for key in (
                        "clear_cell_count",
                        "obstacle_cell_count",
                        "unknown_cell_count",
                        "query_error_count",
                    )
                },
                "vehicle_motion": False,
            },
            ensure_ascii=False,
            indent=1,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
