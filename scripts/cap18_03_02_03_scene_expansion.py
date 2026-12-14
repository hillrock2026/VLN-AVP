#!/usr/bin/env python3
"""CAP-18.03-02-03: expanded real-scene target discovery + production routes.

It reuses the archived real snapshot, the accepted production discovery and
the accepted CAP-18.03-02-02 route chain. Only the candidate sampling density
is expanded. No vehicle motion, control, Kernel session or permit.
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import replace
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

import cap18_03_02_02_route_discovery as route_runner  # noqa: E402
from vln.carla.parking_target_discovery import (  # noqa: E402
    OCCUPANCY_CLEAR_AT_TESTED_QUERY,
    TARGET_VALID,
    scene_identity_for_model,
)
from vln.carla.scene_expansion import (  # noqa: E402
    build_expanded_model,
    discover_expanded_inventory,
)
from vln.carla.scene_route_discovery import (  # noqa: E402
    discover_and_search,
    load_target_inventory,
)
from vln.carla.scene_snapshot import (  # noqa: E402
    load_scene_snapshot,
)

TASK_ID = "CAP-18.03-02-03"
SOURCE_DIR = REPO_ROOT / "artifacts/cap-18-03-02-02"
INVENTORY = (
    REPO_ROOT / "artifacts/cap-18-03-02-01/clusters/cluster-01/targets.json",
    REPO_ROOT / "artifacts/cap-18-03-02-01/clusters/cluster-02/targets.json",
)


def utc_now() -> str:
    import datetime

    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", default=str(REPO_ROOT / "artifacts/cap-18-03-02-03"))
    parser.add_argument("--source-dir", default=str(SOURCE_DIR))
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--max-candidates", type=int, default=16)
    parser.add_argument("--max-endpoints", type=int, default=3)
    parser.add_argument("--max-rounds", type=int, default=2)
    parser.add_argument("--target-id", default="")
    parser.add_argument("--topology-search", action="store_true")
    parser.add_argument("--occupancy-path", default="")
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    source_dir = Path(args.source_dir)
    summary = {
        "task_id": TASK_ID,
        "started_utc": utc_now(),
        "status": "STARTED",
        "error": None,
        "safety": {
            "vehicle_control": "NONE",
            "apply_control": False,
            "vehicle_motion": "NONE",
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
    }
    try:
        snapshot = load_scene_snapshot(source_dir / "scene_snapshot.json")
        ego = route_runner._ego_observation(snapshot, snapshot.timestamp_utc)
        if ego.speed_mps > 0.05:
            raise RuntimeError(f"archived ego is not stationary: {ego.speed_mps}")
        occupancy_path = (
            Path(args.occupancy_path)
            if args.occupancy_path
            else source_dir / "occupancy_merged.json"
        )
        occupancy = route_runner._load_occupancy(occupancy_path)
        previous = load_target_inventory(INVENTORY)

        model_path = out_dir / "expanded_geometry_model.json"
        if model_path.is_file():
            model = route_runner.load_scene_geometry(model_path)
            model_source = "archived_expanded_model"
        else:
            model = build_expanded_model(snapshot)
            model.save(model_path)
            model_source = "reconstructed_from_archived_snapshot"
        summary["expanded_geometry"] = {
            "model_id": model.model_id,
            "model_status": model.model_status,
            "candidate_count": len(model.candidates),
            "candidate_status_counts": _counts(item.status for item in model.candidates),
            "source": model_source,
        }

        canonical = scene_identity_for_model(model)
        runtime = replace(occupancy.to_runtime_snapshot(), scene_id=canonical.scene_id)
        occupancy = replace(occupancy, scene_id=canonical.scene_id)
        expansion = discover_expanded_inventory(
            model,
            runtime,
            previous,
            now_utc=None,
            max_evidence_age_s=None,
            max_capture_skew_s=900.0,
        )
        expansion.save(out_dir / "expanded_inventory.json")
        summary["discovery"] = dict(expansion.summary)
        summary["discovery"]["previous_inventory_paths"] = [
            str(path.relative_to(REPO_ROOT)) for path in INVENTORY
        ]
        summary["discovery"]["canonical_scene_id"] = canonical.scene_id
        summary["discovery"]["original_occupancy_scene_id"] = occupancy.scene_id

        import carla

        client = carla.Client(args.host, args.port)
        client.set_timeout(30.0)
        world = client.get_world()
        previously_searched = set()
        source_route_path = source_dir / "route_discovery.json"
        if source_route_path.is_file():
            source_route = json.loads(source_route_path.read_text(encoding="utf-8"))
            previously_searched = {
                str(item["target_id"])
                for item in source_route.get("results") or ()
                if item.get("binding_status") == "BOUND"
            }
        route_records = tuple(
            item
            for item in expansion.inventory.records
            if item.target_status == TARGET_VALID
            and item.occupancy_status == OCCUPANCY_CLEAR_AT_TESTED_QUERY
            and item.target_id not in previously_searched
        )
        if args.target_id:
            wanted = {
                value.strip()
                for value in args.target_id.split(",")
                if value.strip()
            }
            route_records = tuple(
                item for item in route_records if item.target_id in wanted
            )
        summary["discovery"]["newly_eligible_target_ids"] = [
            item.target_id for item in route_records
        ]
        summary["discovery"]["newly_eligible_count"] = len(route_records)
        summary["discovery"]["previously_searched_target_ids"] = sorted(previously_searched)
        result = discover_and_search(
            records=route_records,
            model=model,
            ego=ego,
            occupancy=occupancy,
            scene_id=occupancy.scene_id,
            world=world,
            carla_module=carla,
            observation_id=occupancy.source_run_id,
            frame=occupancy.frame_after,
            timestamp_utc=occupancy.captured_at_utc,
            floor_z_m=float(model.floor_levels[0].z_m) if model.floor_levels else 0.0,
            task_id=TASK_ID,
            max_rounds=args.max_rounds,
            max_candidates=args.max_candidates,
            max_endpoints=args.max_endpoints,
            topology_search=args.topology_search,
        )
        result.save(out_dir / "route_discovery.json")
        summary["route_result_summary"] = dict(result.summary)
        summary["ego_source"] = {
            "kind": "archived_real_capture",
            "snapshot_id": snapshot.snapshot_id,
            "actor_id": ego.actor_id,
            "pose": {
                "x": ego.x,
                "y": ego.y,
                "yaw_deg": ego.yaw_deg,
            },
            "speed_mps": ego.speed_mps,
            "no_transform_modification": True,
        }
        summary["status"] = "COMPLETE"
        summary["finished_utc"] = utc_now()
        (out_dir / "summary.json").write_text(
            json.dumps(summary, indent=1, ensure_ascii=False, default=str) + "\n",
            encoding="utf-8",
        )
        _report(out_dir, summary, expansion.to_metadata(), result.to_metadata())
        return 0
    except Exception as error:
        summary["status"] = "FAILED"
        summary["error"] = f"{type(error).__name__}: {error}"
        summary["finished_utc"] = utc_now()
        (out_dir / "summary.json").write_text(
            json.dumps(summary, indent=1, ensure_ascii=False, default=str) + "\n",
            encoding="utf-8",
        )
        return 5


def _counts(values) -> dict[str, int]:
    counts: dict[str, int] = {}
    for value in values:
        key = str(value)
        counts[key] = counts.get(key, 0) + 1
    return dict(sorted(counts.items()))


def _report(out_dir: Path, summary: dict, expansion: dict, route: dict) -> None:
    lines = [
        f"# {TASK_ID} — Expanded Scene Discovery & Production Routes",
        "",
        f"- status: `{summary.get('status')}`",
        f"- snapshot: `{summary.get('ego_source', {}).get('snapshot_id')}`",
        f"- canonical scene: `{summary.get('discovery', {}).get('canonical_scene_id')}`",
        "",
        "## Expansion",
        "",
        f"- expanded candidates: {summary.get('expanded_geometry', {}).get('candidate_count')}",
        f"- {summary.get('expanded_geometry', {}).get('candidate_status_counts')}",
        "",
        "## Discovery",
        "",
        f"- {summary.get('discovery')}",
        "",
        "## New target route results",
        "",
    ]
    for item in route.get("results") or ():
        lines.append(
            f"### `{item['target_id']}`\n\n"
            f"- binding: `{item['binding_status']}`\n"
            f"- feasible: `{item['route_feasible']}`\n"
            f"- termination: `{item['termination']}`\n"
            f"- selected: `{item['selected_candidate_id']}`\n"
            f"- validator ok: `{item['validation_ok']}`\n"
            f"- reasons: `{item['rejection_reasons']}`\n"
        )
    (out_dir / "REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    raise SystemExit(main())