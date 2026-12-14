#!/usr/bin/env python3
"""CAP-18.03-02-04: restore the verified CAP-18.03-02-02 search breadth.

The three CAP-18.03-02-03 eligible targets are re-searched through the same
production chain with the CAP-18.03-02-02 verified search configuration:

* ``topology_search=True`` for the round-0 production joint planner,
* ``max_rounds=2`` rejection-driven regeneration (strategy-driven round 2),
* ``max_candidates=24`` and ``max_endpoints=3`` as in the 02-02 run.

Target identity, archived real Ego, expanded scene model and merged occupancy
are reused unchanged from the accepted 02-03 artifacts. The only live CARLA
interaction is the production boundary verification ray-cast; no vehicle
motion, no transform change, no Kernel session or permit.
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
from vln.carla.scene_geometry import load_scene_geometry  # noqa: E402
from vln.carla.scene_route_discovery import (  # noqa: E402
    discover_and_search,
    _record_from_metadata,
)
from vln.carla.scene_snapshot import load_scene_snapshot  # noqa: E402

TASK_ID = "CAP-18.03-02-04"
SOURCE_DIR = REPO_ROOT / "artifacts/cap-18-03-02-02"
EXPANSION_DIR = REPO_ROOT / "artifacts/cap-18-03-02-03"
INVENTORY = (
    REPO_ROOT / "artifacts/cap-18-03-02-01/clusters/cluster-01/targets.json",
    REPO_ROOT / "artifacts/cap-18-03-02-01/clusters/cluster-02/targets.json",
)
TARGET_IDS = (
    "target:e43d223f7b0c4883f05e8edb",
    "target:1de381dfa4b83c9a74f1d105",
    "target:dd0cd6f4a7b676c5b6a2d783",
)
# CAP-18.03-02-02 verified production search configuration.
VERIFIED_PARAMETERS = {
    "topology_search": True,
    "max_rounds": 2,
    "max_candidates": 24,
    "max_endpoints": 3,
}


def utc_now() -> str:
    import datetime

    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def load_expansion_records(path: Path):
    payload = json.loads(path.read_text(encoding="utf-8"))
    records = payload.get("successor_inventory", {}).get("records") or ()
    return tuple(_record_from_metadata(item) for item in records)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", default=str(REPO_ROOT / "artifacts/cap-18-03-02-04"))
    parser.add_argument("--source-dir", default=str(SOURCE_DIR))
    parser.add_argument("--expansion-dir", default=str(EXPANSION_DIR))
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--topology-search",
        dest="topology_search",
        action="store_true",
        default=VERIFIED_PARAMETERS["topology_search"],
    )
    parser.add_argument(
        "--no-topology-search",
        dest="topology_search",
        action="store_false",
    )
    parser.add_argument("--max-rounds", type=int, default=VERIFIED_PARAMETERS["max_rounds"])
    parser.add_argument(
        "--max-candidates", type=int, default=VERIFIED_PARAMETERS["max_candidates"]
    )
    parser.add_argument(
        "--max-endpoints", type=int, default=VERIFIED_PARAMETERS["max_endpoints"]
    )
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    source_dir = Path(args.source_dir)
    expansion_dir = Path(args.expansion_dir)
    summary = {
        "task_id": TASK_ID,
        "started_utc": utc_now(),
        "status": "STARTED",
        "error": None,
        "safety": {
            "vehicle_control": "NONE",
            "apply_control": False,
            "vehicle_motion": "NONE",
            "ego_transform_modification": False,
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
        "search_parameters": {
            "topology_search": bool(args.topology_search),
            "max_rounds": int(args.max_rounds),
            "max_candidates": int(args.max_candidates),
            "max_endpoints": int(args.max_endpoints),
            "source": "CAP-18.03-02-02 verified configuration",
        },
    }
    try:
        snapshot = load_scene_snapshot(source_dir / "scene_snapshot.json")
        ego = route_runner._ego_observation(snapshot, snapshot.timestamp_utc)
        if ego.speed_mps > 0.05:
            raise RuntimeError(f"archived ego is not stationary: {ego.speed_mps}")
        occupancy = route_runner._load_occupancy(source_dir / "occupancy_merged.json")

        model = load_scene_geometry(expansion_dir / "expanded_geometry_model.json")
        canonical = scene_identity_for_model(model)
        occupancy = replace(occupancy, scene_id=canonical.scene_id)
        summary["inputs"] = {
            "snapshot_id": snapshot.snapshot_id,
            "model_id": model.model_id,
            "canonical_scene_id": canonical.scene_id,
            "archived_ego": {
                "actor_id": ego.actor_id,
                "pose": {"x": ego.x, "y": ego.y, "yaw_deg": ego.yaw_deg},
                "speed_mps": ego.speed_mps,
                "kind": "archived_real_capture",
            },
        }

        import carla

        client = carla.Client(args.host, args.port)
        client.set_timeout(30.0)
        world = client.get_world()
        live_map = world.get_map().name
        summary["carla"] = {
            "endpoint": f"{args.host}:{args.port}",
            "map_name": live_map,
            "server_version": client.get_server_version(),
        }
        archived_map = model.world_identity.get("map_name")
        if archived_map and live_map != archived_map:
            raise RuntimeError(
                f"live world map {live_map!r} does not match archived scene map "
                f"{archived_map!r}; refusing to verify boundaries"
            )

        records = tuple(
            item
            for item in load_expansion_records(expansion_dir / "expanded_inventory.json")
            if item.target_id in TARGET_IDS
        )
        missing = tuple(
            target_id
            for target_id in TARGET_IDS
            if target_id not in {item.target_id for item in records}
        )
        if missing:
            raise RuntimeError(f"targets missing from archived inventory: {missing}")
        summary["targets"] = [
            {
                "target_id": item.target_id,
                "target_status": item.target_status,
                "occupancy_status": item.occupancy.get("status"),
                "center_xy_m": item.geometry.get("center_xy_m"),
                "heading_deg": item.geometry.get("heading_deg"),
                "source": str(
                    (expansion_dir / "expanded_inventory.json").relative_to(REPO_ROOT)
                ),
            }
            for item in records
        ]

        result = discover_and_search(
            records=records,
            model=model,
            ego=ego,
            occupancy=occupancy,
            scene_id=canonical.scene_id,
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
        summary["status"] = "COMPLETE"
        summary["finished_utc"] = utc_now()
        (out_dir / "summary.json").write_text(
            json.dumps(summary, indent=1, ensure_ascii=False, default=str) + "\n",
            encoding="utf-8",
        )
        _report(out_dir, summary)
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


def _report(out_dir: Path, summary: dict) -> None:
    payload = json.loads((out_dir / "route_discovery.json").read_text(encoding="utf-8"))
    lines = [
        f"# {TASK_ID} — Verified-Breadth Production Route Search",
        "",
        f"- status: `{summary.get('status')}`",
        f"- search parameters: `{summary.get('search_parameters')}`",
        f"- canonical scene: `{summary.get('inputs', {}).get('canonical_scene_id')}`",
        f"- archived ego: `{summary.get('inputs', {}).get('archived_ego')}`",
        "",
        "## Targets",
        "",
    ]
    for item in payload.get("results") or ():
        lines.append(
            f"### `{item['target_id']}`\n\n"
            f"- binding: `{item['binding_status']}`\n"
            f"- feasible: `{item['route_feasible']}`\n"
            f"- termination: `{item['termination']}`\n"
            f"- selected: `{item['selected_candidate_id']}`\n"
            f"- validator ok: `{item['validation_ok']}`\n"
            f"- reasons: `{item['rejection_reasons']}`\n"
        )
        for round_ in item.get("rounds") or ():
            lines.append(
                f"- round {round_.get('round')}: status `{round_.get('plan_status')}`, "
                f"candidates {round_.get('candidate_count')}, "
                f"feasible {round_.get('feasible_count')}, "
                f"strategy `{(round_.get('strategy') or {}).get('strategy_id')}`\n"
            )
    (out_dir / "REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    raise SystemExit(main())
