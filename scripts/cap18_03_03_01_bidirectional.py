#!/usr/bin/env python3
"""CAP-18.03-03-01: forward-only vs bidirectional production route discovery.

Reuses the exact CAP-18.03-02-05 scene identity, occupancy, scene model and
three target identities.  The only search difference is
``ConnectorSearchConfig.allow_reverse``.

Read-only CARLA use is limited to the production boundary verification.  No
vehicle motion, spawn, Kernel session, permit or parking.move.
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

TASK_ID = "CAP-18.03-03-01"
SOURCE_DIR = REPO_ROOT / "artifacts/cap-18-03-02-02"
EXPANDED_INVENTORY = (
    REPO_ROOT / "artifacts/cap-18-03-02-03/expanded_inventory.json"
)
MODEL_PATH = REPO_ROOT / "artifacts/cap-18-03-02-03/expanded_geometry_model.json"
CAPTURE_PATH = REPO_ROOT / "artifacts/cap-18-03-02-05/baseline_capture.json"
OUT_ROOT = REPO_ROOT / "artifacts/cap-18-03-03-01"
TARGET_IDS = (
    "target:e43d223f7b0c4883f05e8edb",
    "target:1de381dfa4b83c9a74f1d105",
    "target:dd0cd6f4a7b676c5b6a2d783",
)
PARAMETERS = {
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
    parser.add_argument("--mode", choices=("forward", "bidirectional"), required=True)
    parser.add_argument("--target-id", default="")
    parser.add_argument("--out-dir", default="")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--max-rounds", type=int, default=PARAMETERS["max_rounds"]
    )
    parser.add_argument(
        "--max-candidates", type=int, default=PARAMETERS["max_candidates"]
    )
    parser.add_argument(
        "--max-endpoints", type=int, default=PARAMETERS["max_endpoints"]
    )
    args = parser.parse_args()

    out_dir = Path(args.out_dir) if args.out_dir else OUT_ROOT / args.mode
    if args.target_id:
        out_dir = out_dir / args.target_id.rsplit(":", 1)[-1]
    out_dir.mkdir(parents=True, exist_ok=True)
    summary = {
        "task_id": TASK_ID,
        "mode": args.mode,
        "bidirectional": args.mode == "bidirectional",
        "target_filter": args.target_id,
        "started_utc": utc_now(),
        "status": "STARTED",
        "error": None,
        "safety": {
            "vehicle_control": "NONE",
            "apply_control": False,
            "vehicle_motion": "NONE",
            "vehicle_spawn": "NONE",
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
        "search_parameters": {
            "topology_search": True,
            "max_rounds": args.max_rounds,
            "max_candidates": args.max_candidates,
            "max_endpoints": args.max_endpoints,
            "allow_reverse": args.mode == "bidirectional",
        },
    }
    try:
        snapshot = load_scene_snapshot(SOURCE_DIR / "scene_snapshot.json")
        ego = route_runner._ego_observation(snapshot, snapshot.timestamp_utc)
        if ego.speed_mps > 0.05:
            raise RuntimeError(f"archived ego is not stationary: {ego.speed_mps}")
        occupancy = route_runner._load_occupancy(
            SOURCE_DIR / "occupancy_merged.json"
        )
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

        import carla

        client = carla.Client(args.host, args.port)
        client.set_timeout(30.0)
        world = client.get_world()
        live_map = world.get_map().name
        archived_map = model.world_identity.get("map_name")
        if archived_map and live_map != archived_map:
            raise RuntimeError(
                f"live world map {live_map!r} does not match archived scene map "
                f"{archived_map!r}; refusing to verify boundaries"
            )
        summary["carla"] = {
            "endpoint": f"{args.host}:{args.port}",
            "map_name": live_map,
            "server_version": client.get_server_version(),
        }

        records = tuple(
            item
            for item in load_expansion_records(EXPANDED_INVENTORY)
            if (
                item.target_id == args.target_id
                if args.target_id
                else item.target_id in TARGET_IDS
            )
        )
        if not records:
            raise RuntimeError("no matching target records")
        summary["targets"] = [
            {
                "target_id": item.target_id,
                "center_xy_m": item.geometry.get("center_xy_m"),
                "heading_deg": item.geometry.get("heading_deg"),
            }
            for item in records
        ]
        summary["inputs"] = {
            "snapshot_id": snapshot.snapshot_id,
            "canonical_scene_id": canonical.scene_id,
            "occupancy_path": "artifacts/cap-18-03-02-02/occupancy_merged.json",
            "occupancy_digest": occupancy.to_metadata(include_cells=False)[
                "status_digest_sha256"
            ],
            "archived_ego": {
                "actor_id": ego.actor_id,
                "pose": {"x": ego.x, "y": ego.y, "yaw_deg": ego.yaw_deg},
                "speed_mps": ego.speed_mps,
            },
            "body_model": body_model,
        }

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
            task_id=f"{TASK_ID}:{args.mode}",
            max_rounds=args.max_rounds,
            max_candidates=args.max_candidates,
            max_endpoints=args.max_endpoints,
            topology_search=True,
            occupancy_cell_evidence=cell_evidence,
            body_vertical_model=body_model,
            occupancy_evidence_frame=capture.get("frame_after"),
            bidirectional=args.mode == "bidirectional",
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
        f"# {TASK_ID} — {summary['mode']} production route discovery",
        "",
        f"- status: `{summary.get('status')}`",
        f"- allow_reverse: `{summary['search_parameters']['allow_reverse']}`",
        f"- occupancy digest: `{summary.get('inputs', {}).get('occupancy_digest')}`",
        "",
    ]
    for item in payload.get("results") or ():
        lines.append(f"## `{item['target_id']}`")
        lines.append(f"- binding: `{item['binding_status']}`")
        lines.append(f"- feasible: `{item['route_feasible']}`")
        lines.append(f"- termination: `{item['termination']}`")
        lines.append(f"- validator ok: `{item['validation_ok']}`")
        for round_ in item.get("rounds") or ():
            telemetry = round_.get("search_telemetry") or {}
            lines.append(
                f"- round {round_.get('round')}: candidates {round_.get('candidate_count')}, "
                f"feasible {round_.get('feasible_count')}, searches "
                f"{telemetry.get('invocation_count')}, terms "
                f"{telemetry.get('termination_counts')}, gear transitions "
                f"{telemetry.get('gear_transitions_total')}, reverse segments "
                f"{telemetry.get('reverse_segments_total')}"
            )
        lines.append("")
    (out_dir / "REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    raise SystemExit(main())