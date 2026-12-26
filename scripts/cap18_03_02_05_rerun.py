#!/usr/bin/env python3
"""CAP-18.03-02-05: re-evaluate the three 02-04 targets after reconciliation.

Same production chain, same three target identities, same verified search
breadth (topology_search=True, max_rounds=2, max_candidates=24,
max_endpoints=3).  The only differences from CAP-18.03-02-04 are:

* the regenerated scene model with the CAP-18.03-02-05 raised-fixture fix;
* the scene-semantic occupancy reconciliation audit (and, only if a cell is
  genuinely proven non-blocking, a corrected occupancy grid);
* the bounded-search termination telemetry.

Read-only CARLA use is limited to the production boundary verification.
No vehicle motion, spawn, Kernel session or permit.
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
from vln.carla.parking_target_discovery import scene_identity_for_model  # noqa: E402
from vln.carla.scene_geometry import load_scene_geometry  # noqa: E402
from vln.carla.scene_route_discovery import (  # noqa: E402
    _record_from_metadata,
    discover_and_search,
)
from vln.carla.scene_snapshot import load_scene_snapshot  # noqa: E402

TASK_ID = "CAP-18.03-02-05"
SOURCE_DIR = REPO_ROOT / "artifacts/cap-18-03-02-02"
INVENTORY = (
    REPO_ROOT / "artifacts/cap-18-03-02-01/clusters/cluster-01/targets.json",
    REPO_ROOT / "artifacts/cap-18-03-02-01/clusters/cluster-02/targets.json",
)
EXPANDED_INVENTORY = (
    REPO_ROOT / "artifacts/cap-18-03-02-03/expanded_inventory.json"
)
MODEL_PATH = REPO_ROOT / "artifacts/cap-18-03-02-03/expanded_geometry_model.json"
CAPTURE_PATH = REPO_ROOT / "artifacts/cap-18-03-02-05/baseline_capture.json"
OUT_DIR = REPO_ROOT / "artifacts/cap-18-03-02-05"
TARGET_IDS = (
    "target:e43d223f7b0c4883f05e8edb",
    "target:1de381dfa4b83c9a74f1d105",
    "target:dd0cd6f4a7b676c5b6a2d783",
)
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
    parser.add_argument("--out-dir", default=str(OUT_DIR))
    parser.add_argument("--source-dir", default=str(SOURCE_DIR))
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--max-rounds", type=int, default=VERIFIED_PARAMETERS["max_rounds"])
    parser.add_argument(
        "--max-candidates", type=int, default=VERIFIED_PARAMETERS["max_candidates"]
    )
    parser.add_argument(
        "--max-endpoints", type=int, default=VERIFIED_PARAMETERS["max_endpoints"]
    )
    parser.add_argument(
        "--no-topology-search", dest="topology_search", action="store_false"
    )
    parser.set_defaults(topology_search=VERIFIED_PARAMETERS["topology_search"])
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
            "vehicle_spawn": "NONE",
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
        reconciled = out_dir / "occupancy_reconciled.json"
        occupancy_path = (
            reconciled if reconciled.is_file() else source_dir / "occupancy_merged.json"
        )
        occupancy = route_runner._load_occupancy(occupancy_path)
        model = load_scene_geometry(MODEL_PATH)
        canonical = scene_identity_for_model(model)
        occupancy = replace(occupancy, scene_id=canonical.scene_id)

        capture = json.loads(CAPTURE_PATH.read_text(encoding="utf-8"))
        spec = capture.get("spec") or {}
        body_model = {
            "ground_top_m": float(spec["ground_top_m"]),
            "body_bottom_m": float(spec["body_band_m"][0]),
            "body_top_m": float(spec["body_band_m"][1]),
        }
        cell_evidence = list(capture.get("cell_evidence") or ())

        summary["inputs"] = {
            "snapshot_id": snapshot.snapshot_id,
            "model_id": model.model_id,
            "canonical_scene_id": canonical.scene_id,
            "occupancy_path": str(occupancy_path.relative_to(REPO_ROOT)),
            "occupancy_digest": occupancy.to_metadata(include_cells=False)[
                "status_digest_sha256"
            ],
            "archived_ego": {
                "actor_id": ego.actor_id,
                "pose": {"x": ego.x, "y": ego.y, "yaw_deg": ego.yaw_deg},
                "speed_mps": ego.speed_mps,
                "kind": "archived_real_capture",
            },
            "cell_evidence_count": len(cell_evidence),
            "body_model": body_model,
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
            for item in load_expansion_records(EXPANDED_INVENTORY)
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
                "source": str(EXPANDED_INVENTORY.relative_to(REPO_ROOT)),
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
            occupancy_cell_evidence=cell_evidence,
            body_vertical_model=body_model,
            occupancy_evidence_frame=capture.get("frame_after"),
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
        f"# {TASK_ID} — Reconciled Occupancy Production Route Re-evaluation",
        "",
        f"- status: `{summary.get('status')}`",
        f"- search parameters: `{summary.get('search_parameters')}`",
        f"- canonical scene: `{summary.get('inputs', {}).get('canonical_scene_id')}`",
        f"- occupancy: `{summary.get('inputs', {}).get('occupancy_path')}`",
        f"- occupancy digest: `{summary.get('inputs', {}).get('occupancy_digest')}`",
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
            telemetry = round_.get("search_telemetry") or {}
            lines.append(
                f"- round {round_.get('round')}: status `{round_.get('plan_status')}`, "
                f"candidates {round_.get('candidate_count')}, "
                f"feasible {round_.get('feasible_count')}, "
                f"strategy `{(round_.get('strategy') or {}).get('strategy_id')}`, "
                f"searches {telemetry.get('invocation_count')}, "
                f"terminations {telemetry.get('termination_counts')}\n"
            )
    reconciliation = payload.get("occupancy_reconciliation") or {}
    lines.extend(
        [
            "## Occupancy reconciliation",
            "",
            f"- digest before: `{reconciliation.get('status_digest_before')}`",
            f"- digest after: `{reconciliation.get('status_digest_after')}`",
            f"- changed cells: `{reconciliation.get('changed_cell_count')}`",
            f"- conflicts: `{reconciliation.get('conflicts')}`",
            "",
        ]
    )
    (out_dir / "REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    raise SystemExit(main())