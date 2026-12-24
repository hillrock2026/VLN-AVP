#!/usr/bin/env python3
"""CAP-SIM-LOOP-13-C1-R9-03: fresh boundary verification (read-only).

Runs the production ``verify_boundary_support`` for every VALID target of the
fresh in-run inventory against the live world.  It spawns no actor, applies no
control and creates no Kernel session.  The scene identity and frame are
recorded with every result.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from vln.carla.boundary_verification import verify_boundary_support  # noqa: E402
from vln.carla.scene_geometry import load_scene_geometry  # noqa: E402


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _scene_module():
    path = REPO_ROOT / "scripts/cap18_03_06_scene_expansion.py"
    spec = importlib.util.spec_from_file_location("cap18_03_06_scene_expansion", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--route-dir", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()

    route_dir = Path(args.route_dir).resolve()
    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    inventory = json.loads(
        (route_dir / "discovered_target_inventory.json").read_text("utf-8")
    )
    model = load_scene_geometry(route_dir / "scene_geometry_model.json")
    levels = {level.level_id: level.z_m for level in model.floor_levels}
    scene_module = _scene_module()

    import carla  # noqa: PLC0415

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()

    results = []
    for record in inventory.get("records") or ():
        if record.get("target_status") != "VALID":
            continue
        geometry = record.get("geometry") or {}
        polygon = geometry.get("polygon_xy_m") or ()
        if len(polygon) < 3:
            results.append(
                {"target_id": record["target_id"], "boundary_status": "NO_POLYGON"}
            )
            continue
        entry = scene_module.entry_xy_for_record(record)
        verification = verify_boundary_support(
            world,
            carla,
            bay_id=record["target_id"],
            slot_node_id="scene_discovered",
            polygon=polygon,
            entry_xy=entry,
            floor_z_m=float(levels.get(record.get("level_id"), 5.785)),
            timestamp_utc=utc_now(),
            frame=int(world.get_snapshot().frame),
        )
        payload = verification.to_metadata()
        name = record["target_id"].replace(":", "_")
        (out_dir / f"{name}.json").write_text(
            json.dumps(payload, indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        results.append(
            {
                "target_id": record["target_id"],
                "center_xy_m": geometry.get("center_xy_m"),
                "boundary_status": verification.status,
                "boundary_verified": verification.boundary_verified,
                "entry_status": verification.entry_status,
                "frame": int(world.get_snapshot().frame),
            }
        )

    summary = {
        "schema": "vln.cap_sim_loop_13_c1_r9_03.boundary_fresh.v1",
        "captured_at_utc": utc_now(),
        "route_dir": str(route_dir),
        "scene_id": inventory.get("scene", {}).get("scene_id"),
        "targets": results,
        "verified_target_ids": [
            item["target_id"] for item in results if item.get("boundary_verified")
        ],
    }
    (out_dir / "boundary_verification.json").write_text(
        json.dumps(summary, indent=1, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    print(json.dumps(summary, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
