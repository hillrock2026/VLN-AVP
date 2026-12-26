#!/usr/bin/env python3
"""CAP-18.03-04-03: revalidate the cee8 reverse route from its primitives."""

from __future__ import annotations

import json
import math
import sys
from dataclasses import replace
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

import carla  # noqa: E402

import cap18_03_02_02_route_discovery as rr  # noqa: E402
from vln.carla.parking_target_discovery import scene_identity_for_model  # noqa: E402
from vln.carla.reverse_motion import validate_reverse_route  # noqa: E402
from vln.carla.scene_derived_planning import (  # noqa: E402
    _approach_scene_from_input,
    build_scene_derived_planning_input,
)
from vln.carla.scene_geometry import load_scene_geometry  # noqa: E402
from vln.carla.scene_route_discovery import (  # noqa: E402
    _record_from_metadata,
    bind_discovered_target,
)
from vln.carla.scene_snapshot import load_scene_snapshot  # noqa: E402
from vln.carla.north_w6_connector_search import Primitive, Pose2D  # noqa: E402

TARGET_ID = "target:cee87e8c7a1ba6b5bb4374a8"
ROUTE_PATH = (
    REPO_ROOT
    / "artifacts/cap-18-03-03-02/alternative_route/route_candidate_bidirectional.json"
)
OUT_PATH = REPO_ROOT / "artifacts/cap-18-03-04/reverse_preflight.json"


def _pose(value: dict) -> Pose2D:
    return Pose2D(
        float(value["x_m"]), float(value["y_m"]), math.radians(float(value["yaw_deg"]))
    )


def _primitive(value: dict) -> Primitive:
    kind = str(value["kind"])
    length = float(value["length_m"])
    radius = None if value.get("radius_m") is None else float(value["radius_m"])
    delta = math.radians(float(value["delta_psi_deg"]))
    if kind == "ARC" and radius:
        # Reconstruct the unrounded heading change from the stored length and
        # radius; the artifact stores 6-decimal degrees.
        delta = math.copysign(length / radius, delta if delta else 1.0)
    return Primitive(
        kind=kind,
        start=_pose(value["start"]),
        end=_pose(value["end"]),
        length_m=length,
        signed_curvature_1pm=float(value["signed_curvature_1pm"]),
        radius_m=radius,
        delta_psi_rad=delta,
        gear=str(value["gear"]),
    )


def main() -> int:
    route = json.loads(ROUTE_PATH.read_text(encoding="utf-8"))
    primitives = tuple(_primitive(item) for item in route["primitive_sequence"])
    snapshot = load_scene_snapshot(
        REPO_ROOT / "artifacts/cap-18-03-02-02/scene_snapshot.json"
    )
    ego = rr._ego_observation(snapshot, snapshot.timestamp_utc)
    occupancy = rr._load_occupancy(
        REPO_ROOT / "artifacts/cap-18-03-02-02/occupancy_merged.json"
    )
    model = load_scene_geometry(
        REPO_ROOT / "artifacts/cap-18-03-02-03/expanded_geometry_model.json"
    )
    canonical = scene_identity_for_model(model)
    occupancy = replace(occupancy, scene_id=canonical.scene_id)
    records = [
        _record_from_metadata(item)
        for item in json.loads(
            (REPO_ROOT / "artifacts/cap-18-03-02-03/expanded_inventory.json").read_text(
                encoding="utf-8"
            )
        )["successor_inventory"]["records"]
    ]
    record = next(item for item in records if item.target_id == TARGET_ID)
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(30.0)
    binding = bind_discovered_target(
        record=record,
        model=model,
        occupancy=occupancy.to_runtime_snapshot(),
        world=client.get_world(),
        carla_module=carla,
        scene_id=canonical.scene_id,
        observation_id=occupancy.source_run_id,
        frame=occupancy.frame_after,
        timestamp_utc=occupancy.captured_at_utc,
        floor_z_m=float(model.floor_levels[0].z_m),
    )
    planning_input = build_scene_derived_planning_input(
        binding.geometry_result,
        ego.to_vehicle_start(),
        occupancy.to_cell_grid(),
        evidence_dir="live",
        scene_id=canonical.scene_id,
    )
    scene = _approach_scene_from_input(planning_input)
    # The connector route terminates at the staging endpoint; the separate
    # Entry audit validates the bay terminal pose (1.020171, -16.5, 0.0).
    validation = validate_reverse_route(
        primitives,
        footprint=scene.footprint,
        wheelbase_m=float(scene.wheelbase_m),
        max_steer_deg=math.degrees(float(scene.max_steer_rad)),
        min_radius_m=float(scene.min_radius_m),
        inputs=planning_input.inputs,
        expected_terminal=None,
    )
    payload = {
        "task_id": "CAP-18.03-04-03",
        "target_id": TARGET_ID,
        "route_candidate_id": route["candidate_id"],
        "route_source": str(ROUTE_PATH.relative_to(REPO_ROOT)),
        "validation": validation.to_metadata(),
        "scene_id": canonical.scene_id,
        "occupancy_digest": occupancy.to_metadata(include_cells=False)[
            "status_digest_sha256"
        ],
        "safety": {
            "vehicle_motion": "NONE",
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
    }
    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUT_PATH.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    print(json.dumps(payload, indent=1, ensure_ascii=False)[:4000])
    return 0 if validation.ok else 5


if __name__ == "__main__":
    raise SystemExit(main())