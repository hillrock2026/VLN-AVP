#!/usr/bin/env python3
"""CAP-SIM-LOOP-13-C1-R9-02: read-only probe-placement sweep for one object.

Checks whether a *legal* targeted-probe placement exists whose real CARLA hits
are all attributable and that leaves ``_targeted_unresolved`` false, without
changing any threshold or rule.  Used to decide the minimal next action for
``StaticMeshActor_1649_SM_0``.

No actor is spawned, no control is applied, no Kernel session is created.
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from vln.carla.north_corridor_inventory import (  # noqa: E402
    Vec3,
    cast_ray_query,
    collect_environment_objects,
)
import vln.carla.north_w6_required_region_capture as nw  # noqa: E402

MARGIN_M = 0.8
FLOOR_TOP_M = 5.82


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--object-name", default="StaticMeshActor_1649_SM_0")
    parser.add_argument("--out", required=True)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()

    import carla  # noqa: PLC0415

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    objects = collect_environment_objects(world, carla)
    target = next(
        (item for item in objects if item.name == args.object_name), None
    )
    if target is None:
        raise SystemExit(f"object {args.object_name!r} not found")
    box = target.world_box

    def probe(axis: str, through: float, z: float, sign: float) -> dict:
        if axis == "x":
            origin = Vec3(box.x_span[0] - MARGIN_M, through, z)
            endpoint = Vec3(box.x_span[1] + MARGIN_M, through, z)
        else:
            origin = Vec3(through, box.y_span[0] - MARGIN_M, z)
            endpoint = Vec3(through, box.y_span[1] + MARGIN_M, z)
        if sign < 0:
            origin, endpoint = endpoint, origin
        query = cast_ray_query(
            world,
            carla,
            query_id=f"sweep_{axis}_{through}_{z}_{sign}",
            purpose="targeted_object",
            origin=origin,
            endpoint=endpoint,
            z_m=z,
            floor_z_m=FLOOR_TOP_M,
            timestamp_utc="sweep",
            objects=objects,
        )
        hits = []
        confirmed = False
        for hit in query.hits:
            if hit.at_query_origin:
                continue
            inside = box.contains(
                hit.location, tolerance=nw.TARGETED_BBOX_TOLERANCE_M
            )
            confirmed = confirmed or inside
            hits.append(
                {
                    "location_m": hit.location.as_list(),
                    "attribution": hit.attribution,
                    "candidate_object_ids": list(hit.candidate_object_ids),
                    "inside_target_bbox": inside,
                }
            )
        record = {"ray_confirmed": confirmed, "hits": hits, "error": query.error}
        unresolved = nw._targeted_unresolved(
            target.object_id, confirmed, [record], box=box
        )
        return {
            "origin_m": origin.as_list(),
            "endpoint_m": endpoint.as_list(),
            "origin_inside_geometry": query.origin_inside_geometry,
            "error": query.error,
            "ray_confirmed": confirmed,
            "unresolved": unresolved,
            "hits": hits,
        }

    sweeps = []
    clean = []
    for axis in ("x", "y"):
        if axis == "x":
            throughs = [round(-19.25 + 0.05 * i, 3) for i in range(11)]
            zs = [round(6.88 + 0.06 * i, 3) for i in range(13)]
        else:
            throughs = [round(0.685 + 0.008 * i, 4) for i in range(9)]
            zs = [round(6.88 + 0.08 * i, 3) for i in range(10)]
        for through in throughs:
            for z in zs:
                forward = probe(axis, through, z, 1.0)
                backward = probe(axis, through, z, -1.0)
                usable_forward = (
                    not forward["unresolved"]
                    and not forward["origin_inside_geometry"]
                    and forward["error"] is None
                )
                usable_backward = (
                    not backward["unresolved"]
                    and not backward["origin_inside_geometry"]
                    and backward["error"] is None
                )
                entry = {
                    "axis": axis,
                    "through_m": through,
                    "z_m": z,
                    "usable": usable_forward or usable_backward,
                    "forward": forward,
                    "backward": backward,
                }
                sweeps.append(entry)
                if entry["usable"]:
                    clean.append(
                        {
                            "axis": axis,
                            "through_m": through,
                            "z_m": z,
                            "forward_usable": usable_forward,
                            "backward_usable": usable_backward,
                        }
                    )

    payload = {
        "schema": "vln.cap_sim_loop_13_c1_r9_02.probe_sweep.v1",
        "captured_at_utc": utc_now(),
        "object": {
            "object_id": target.object_id,
            "name": target.name,
            "x_span": list(box.x_span),
            "y_span": list(box.y_span),
            "z_span": list(box.z_span),
        },
        "thresholds_unchanged": {
            "attribution_tolerance_m": 0.01,
            "targeted_bbox_tolerance_m": nw.TARGETED_BBOX_TOLERANCE_M,
        },
        "tested_placements": len(sweeps),
        "clean_placement_count": len(clean),
        "clean_placements": clean,
        "placements": sweeps,
        "safety": {
            "actor_spawned": False,
            "vehicle_control": False,
            "kernel_session": "ABSENT_BY_DESIGN",
        },
    }
    out = Path(args.out).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    print(
        json.dumps(
            {
                "out": str(out),
                "tested": payload["tested_placements"],
                "clean": payload["clean_placement_count"],
                "examples": clean[:8],
            },
            indent=1,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
