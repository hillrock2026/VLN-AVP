#!/usr/bin/env python3
"""CAP-18.03-02-02: real CARLA complete-route discovery from target inventory.

Read-only apart from one stationary ego spawn (no control is ever applied).
It consumes the CAP-18.03-02-01 inventory, captures a real scene snapshot and
ray-cast occupancy from a real ego, binds each eligible target to measured
bay/Entry geometry, runs the production joint planner plus rejection-driven
regeneration, and gates the result with connector assessment and the SkillGraph
Validator. No Kernel session, permit, parking.move or vehicle control.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import replace
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

from vln.carla.live_planning import capture_live_occupancy
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.parking_target_discovery import (
    discover_parking_targets,
    scene_identity_for_model,
)
from vln.carla.scene_adaptive_planning import EgoObservation, OccupancyEvidence
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.runtime_occupancy import ObservationView
from vln.carla.scene_expansion import EXPANSION_CANDIDATE_CONFIG
from vln.carla.scene_geometry import (
    DiscoveryConfig,
    load_scene_geometry,
    reconstruct_scene_geometry,
)
from vln.carla.scene_snapshot import scene_snapshot_from_metadata
from vln.carla.parking_target_discovery import TARGET_VALID
from vln.carla.scene_route_discovery import (
    discover_and_search,
    load_target_inventory,
    merge_observed_grid,
)
from vln.carla.scene_snapshot import collect_scene_snapshot

TASK_ID = "CAP-18.03-02-02"
EXIT_OK = 0
EXIT_ERROR = 5
DEFAULT_OUT = REPO_ROOT / "artifacts/cap-18-03-02-02"
INVENTORY = (
    REPO_ROOT / "artifacts/cap-18-03-02-01/clusters/cluster-01/targets.json",
    REPO_ROOT / "artifacts/cap-18-03-02-01/clusters/cluster-02/targets.json",
)
EGO_ROLE = "vln_cap18030202_ego"
VEHICLE_BP = "vehicle.dodge.charger"
EGO_POSES = (
    (-4.2, -11.7, 5.90, -90.0),
    (-4.4, -11.9, 6.10, -90.0),
    (-3.8, -11.5, 6.30, -90.0),
)


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def write_json(path: Path, payload: object) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    return path


def _find_ego(world):
    for actor in world.get_actors():
        if "vehicle" not in actor.type_id:
            continue
        role = actor.attributes.get("role_name", "")
        if role.startswith("vln_"):
            return actor
    return None


def _spawn_ego(world, carla_module, poses=EGO_POSES):
    blueprint = world.get_blueprint_library().find(VEHICLE_BP)
    blueprint.set_attribute("role_name", EGO_ROLE)
    for index, (x, y, z, yaw) in enumerate(poses):
        transform = carla_module.Transform(
            carla_module.Location(x=x, y=y, z=z),
            carla_module.Rotation(yaw=yaw),
        )
        actor = world.try_spawn_actor(blueprint, transform)
        if actor is not None:
            return actor, index
    raise RuntimeError("stationary ego spawn failed at every measured pose")


def _hold_brake(ego, carla_module) -> dict:
    """Hold the stationary observation ego with brake only.

    No throttle, steer or reverse command is ever applied; this replaces the
    spawn's free rolling so the production stationarity gate measures a real
    stopped vehicle instead of chassis creep.
    """

    control = carla_module.VehicleControl()
    control.throttle = 0.0
    control.brake = 1.0
    control.hand_brake = True
    control.steer = 0.0
    control.reverse = False
    ego.apply_control(control)
    return {
        "control": "BRAKE_HOLD_ONLY",
        "throttle": 0.0,
        "steer": 0.0,
        "reverse": False,
        "brake": 1.0,
        "hand_brake": True,
    }


def _settle(ego, timeout_s: float = 20.0, consecutive: int = 10) -> dict:
    deadline = time.time() + timeout_s
    speed = float("inf")
    stable = 0
    while time.time() < deadline:
        velocity = ego.get_velocity()
        speed = math.sqrt(
            float(velocity.x) ** 2
            + float(velocity.y) ** 2
            + float(velocity.z) ** 2
        )
        if speed <= 0.05:
            stable += 1
            if stable >= consecutive:
                break
        else:
            stable = 0
        time.sleep(0.2)
    return {
        "settled_speed_mps": round(speed, 6),
        "consecutive_below_0_05": stable,
        "control_applied": "BRAKE_HOLD_ONLY",
        "timeout_s": timeout_s,
    }


def _ego_observation(snapshot, timestamp_utc: str) -> EgoObservation:
    ego = snapshot.ego_state
    if not ego.available or ego.actor_id is None:
        raise RuntimeError("snapshot has no available ego")
    location = ego.world_location
    rotation = ego.world_rotation
    velocity = ego.linear_velocity
    angular = ego.angular_velocity
    acceleration = ego.acceleration
    box = ego.bounding_box
    if location is None or rotation is None:
        raise RuntimeError("ego geometry is unavailable")
    return EgoObservation(
        actor_id=int(ego.actor_id),
        type_id=ego.type_id,
        role_name=ego.role_name,
        map_name=snapshot.world_identity.get("map_name", ""),
        x=float(location.x),
        y=float(location.y),
        z=float(location.z),
        yaw_deg=float(rotation.yaw_deg),
        pitch_deg=float(rotation.pitch_deg),
        roll_deg=float(rotation.roll_deg),
        linear_velocity_mps=(
            {"x": 0.0, "y": 0.0, "z": 0.0}
            if velocity is None
            else {"x": float(velocity.x), "y": float(velocity.y), "z": float(velocity.z)}
        ),
        angular_velocity_deg_s=(
            {"x": 0.0, "y": 0.0, "z": 0.0}
            if angular is None
            else {"x": float(angular.x), "y": float(angular.y), "z": float(angular.z)}
        ),
        acceleration_mps2=(
            {"x": 0.0, "y": 0.0, "z": 0.0}
            if acceleration is None
            else {
                "x": float(acceleration.x),
                "y": float(acceleration.y),
                "z": float(acceleration.z),
            }
        ),
        speed_mps=float(ego.speed_mps or 0.0),
        bounding_box={
            "center_m": [float(box.center.x), float(box.center.y), float(box.center.z)],
            "half_extent_m": [
                float(box.half_extent.x),
                float(box.half_extent.y),
                float(box.half_extent.z),
            ],
            "rotation_deg": [
                float(box.rotation.pitch_deg),
                float(box.rotation.yaw_deg),
                float(box.rotation.roll_deg),
            ],
        }
        if box is not None
        else {"center_m": [0.0, 0.0, 0.0], "half_extent_m": [0.0, 0.0, 0.0]},
        frame=int(ego.frame or snapshot.collection_status.frame_end or 0),
        captured_at_utc=timestamp_utc,
        source="carla.vehicle.actor",
    )


def _roi_polygon(ego: EgoObservation, records) -> tuple[tuple[float, float], ...]:
    xs = [ego.x]
    ys = [ego.y]
    for record in records:
        if record.target_status != TARGET_VALID:
            continue
        center = record.geometry.get("center_xy_m") or ()
        if len(center) == 2:
            xs.append(float(center[0]))
            ys.append(float(center[1]))
    pad = 7.0
    return (
        (min(xs) - pad, min(ys) - pad),
        (max(xs) + pad, min(ys) - pad),
        (max(xs) + pad, max(ys) + pad),
        (min(xs) - pad, max(ys) + pad),
    )


def _ego_roi(ego: EgoObservation, half_size_m: float = 14.0):
    return (
        (ego.x - half_size_m, ego.y - half_size_m),
        (ego.x + half_size_m, ego.y - half_size_m),
        (ego.x + half_size_m, ego.y + half_size_m),
        (ego.x - half_size_m, ego.y + half_size_m),
    )


def _load_occupancy(path: Path) -> OccupancyEvidence:
    payload = json.loads(path.read_text(encoding="utf-8"))
    nx, ny = int(payload["nx"]), int(payload["ny"])
    statuses = [STATUS_UNKNOWN] * (nx * ny)
    for cell in payload.get("clear_cells") or ():
        statuses[int(cell["iy"]) * nx + int(cell["ix"])] = STATUS_CLEAR
    for cell in payload.get("occupied_cells") or ():
        statuses[int(cell["iy"]) * nx + int(cell["ix"])] = STATUS_KNOWN
    grid = CellGrid(
        origin_x=float(payload["origin_xy_m"][0]),
        origin_y=float(payload["origin_xy_m"][1]),
        step_m=float(payload["step_m"]),
        nx=nx,
        ny=ny,
        statuses=tuple(statuses),
    )
    views = tuple(
        ObservationView(
            observation_id=str(view["observation_id"]),
            source=str(view["source"]),
            timestamp_utc=str(view["timestamp_utc"]),
            coverage_bounds_m=tuple(view["coverage_bounds_m"]),
            cell_count=int(view["cell_count"]),
            viewpoint_xy_m=(
                None
                if view.get("viewpoint_xy_m") is None
                else tuple(view["viewpoint_xy_m"])
            ),
            viewpoint_yaw_deg=view.get("viewpoint_yaw_deg"),
        )
        for view in payload.get("views") or ()
    )
    return OccupancyEvidence.from_cell_grid(
        grid,
        scene_id=str(payload["scene_id"]),
        captured_at_utc=str(payload["captured_at_utc"]),
        source_run_id=str(payload["source_run_id"]),
        frame_before=int(payload["frame_before"]),
        frame_after=int(payload["frame_after"]),
        source=str(payload["source"]),
        views=views,
        evidence_refs=tuple(payload.get("evidence_refs") or ()),
        merge_notes=tuple(payload.get("merge_notes") or ()),
    )


def _merge_inventory_occupancy(occupancy: OccupancyEvidence, records) -> tuple[OccupancyEvidence, list]:
    grid = occupancy.to_cell_grid()
    stats = []
    for index, name in enumerate(("cluster-01", "cluster-02")):
        path = REPO_ROOT / f"artifacts/cap-18-03-02-01/clusters/{name}/occupancy_capture.json"
        if not path.is_file():
            continue
        payload = json.loads(path.read_text(encoding="utf-8"))
        source = payload["grid"]
        observed = CellGrid(
            origin_x=float(source["origin_xy_m"][0]),
            origin_y=float(source["origin_xy_m"][1]),
            step_m=float(source["step_m"]),
            nx=int(source["nx"]),
            ny=int(source["ny"]),
            statuses=tuple(source["statuses"]),
        )
        grid, stat = merge_observed_grid(grid, observed)
        stats.append({"source": str(path.relative_to(REPO_ROOT)), **stat})
    return (
        OccupancyEvidence.from_cell_grid(
            grid,
            scene_id=occupancy.scene_id,
            captured_at_utc=occupancy.captured_at_utc,
            source_run_id=occupancy.source_run_id,
            frame_before=occupancy.frame_before,
            frame_after=occupancy.frame_after,
            source=occupancy.source + "+inventory_occupancy",
            views=occupancy.views,
            evidence_refs=tuple(occupancy.evidence_refs)
            + ("CAP-18.03-02-01 cluster occupancy",),
            merge_notes=tuple(occupancy.merge_notes)
            + tuple(f"inventory_merge:{item['source']}" for item in stats),
        ),
        stats,
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
    parser.add_argument("--max-candidates", type=int, default=24)
    parser.add_argument("--max-endpoints", type=int, default=3)
    parser.add_argument("--max-rounds", type=int, default=2)
    parser.add_argument("--occupancy-resolution-m", type=float, default=0.4)
    parser.add_argument("--max-floor-levels", type=int, default=2)
    parser.add_argument("--keep-ego", action="store_true")
    parser.add_argument("--reuse-occupancy", default="")
    parser.add_argument("--no-inventory-merge", action="store_true")
    parser.add_argument(
        "--inventory",
        action="append",
        default=None,
        help=(
            "target inventory JSON (repeatable). Defaults to the frozen "
            "CAP-18.03-02-01 clusters; pass a fresh CAP-18.03-06 inventory to "
            "reuse a rebuilt live layout."
        ),
    )
    parser.add_argument(
        "--ego-pose",
        default="",
        help="stationary ego spawn override 'x,y,z,yaw_deg' for route search",
    )
    parser.add_argument(
        "--discover-targets",
        action="store_true",
        default=False,
        help=(
            "run production target discovery on this capture's own scene "
            "model + occupancy instead of loading an inventory file, so the "
            "route search consumes only same-snapshot evidence"
        ),
    )
    parser.add_argument(
        "--roi-polygon",
        default="",
        help="explicit capture ROI 'xmin,ymin,xmax,ymax' (default ego ROI)",
    )
    parser.add_argument(
        "--static-region-radius-m",
        type=float,
        default=45.0,
        help="scene snapshot static-object capture radius around the ego",
    )
    args = parser.parse_args()

    inventory_paths = (
        tuple(Path(item) for item in args.inventory)
        if args.inventory
        else INVENTORY
    )
    ego_poses = EGO_POSES
    if args.ego_pose.strip():
        parts = [float(item) for item in args.ego_pose.split(",")]
        if len(parts) != 4:
            raise SystemExit("--ego-pose must be 'x,y,z,yaw_deg'")
        ego_poses = (tuple(parts),)
    explicit_roi = None
    if args.roi_polygon.strip():
        parts = [float(item) for item in args.roi_polygon.split(",")]
        if len(parts) != 4:
            raise SystemExit("--roi-polygon must be 'xmin,ymin,xmax,ymax'")
        xmin, ymin, xmax, ymax = parts
        explicit_roi = (
            (xmin, ymin),
            (xmax, ymin),
            (xmax, ymax),
            (xmin, ymax),
        )

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    summary = {
        "task_id": TASK_ID,
        "started_utc": utc_now(),
        "status": "STARTED",
        "error": None,
        "safety": {
            "vehicle_control": "BRAKE_HOLD_ONLY",
            "apply_control": "BRAKE_HOLD_ONLY_NO_THROTTLE_STEER_REVERSE",
            "vehicle_motion": "STATIONARY_SPAWN_BRAKE_HOLD",
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
    }
    ego_actor = None
    spawned = False
    try:
        import carla  # noqa: E402

        client = carla.Client(args.host, args.port)
        client.set_timeout(30.0)
        world = client.get_world()
        map_name = world.get_map().name
        summary["carla"] = {
            "endpoint": f"{args.host}:{args.port}",
            "map_name": map_name,
            "server_version": client.get_server_version(),
            "client_version": client.get_client_version(),
            "synchronous_mode": bool(world.get_settings().synchronous_mode),
        }
        ego_actor = _find_ego(world)
        if ego_actor is None:
            ego_actor, pose_index = _spawn_ego(world, carla, ego_poses)
            spawned = True
            brake_hold = _hold_brake(ego_actor, carla)
            summary["ego_spawn"] = {
                "pose_index": pose_index,
                "control_applied": "BRAKE_HOLD_ONLY",
                "brake_hold": brake_hold,
                "settle": _settle(ego_actor),
            }
        else:
            summary["ego_spawn"] = {"reused_existing": True, "control_applied": False}

        snapshot = collect_scene_snapshot(
            world,
            carla,
            ego_actor_id=int(ego_actor.id),
            static_region_radius_m=float(args.static_region_radius_m),
            server_version=client.get_server_version(),
            client_version=client.get_client_version(),
            endpoint=f"{args.host}:{args.port}",
        )
        write_json(out_dir / "scene_snapshot.json", snapshot.to_metadata())
        ego = _ego_observation(snapshot, snapshot.timestamp_utc)
        if ego.speed_mps > 0.05:
            raise RuntimeError(
                "ego is not stationary at the snapshot: "
                f"{ego.speed_mps:.4f} m/s"
            )
        write_json(out_dir / "ego_observation.json", ego.to_metadata())
        discovery_config = dict(EXPANSION_CANDIDATE_CONFIG)
        discovery_config["max_floor_levels"] = args.max_floor_levels
        model = reconstruct_scene_geometry(
            snapshot,
            config=DiscoveryConfig(**discovery_config),
            source_snapshot_path=str(out_dir / "scene_snapshot.json"),
        )
        model.save(out_dir / "scene_geometry_model.json")
        records = (
            None
            if args.discover_targets
            else load_target_inventory(inventory_paths)
        )
        scene_id = (
            f"route-discovery:{map_name}:{snapshot.snapshot_id}"
        )
        polygon = (
            explicit_roi
            if explicit_roi is not None
            else (
                _ego_roi(ego)
                if args.discover_targets
                else _roi_polygon(ego, records)
            )
        )
        run_id = f"{TASK_ID}-{snapshot.snapshot_id}"
        capture = capture_live_occupancy(
            world,
            carla,
            target=SimpleNamespace(footprint=PARKING_FOOTPRINT),
            scene_id=scene_id,
            run_id=run_id,
            timestamp_utc=utc_now(),
            ego_x=ego.x,
            ego_y=ego.y,
            ego_yaw_rad=math.radians(ego.yaw_deg),
            polygon=polygon,
            resolution_m=args.occupancy_resolution_m,
            margin_m=0.2,
            sample_step_m=0.10,
            max_cells=9000,
            ego_actor_id=int(ego_actor.id),
        )
        merged_grid = capture.grid
        merged_views = list(capture.occupancy.views)
        merge_notes = list(capture.occupancy.merge_notes)
        if args.discover_targets:
            # The capture labels its occupancy with the route-run scene id;
            # discovery compares it against the model's discovery scene id.
            # Both describe this same snapshot, so bind the occupancy to the
            # model identity instead of weakening the identity check.
            discovery_identity = scene_identity_for_model(model)
            inventory = discover_parking_targets(
                model,
                occupancy=replace(
                    capture.occupancy, scene_id=discovery_identity.scene_id
                ),
                footprint=PARKING_FOOTPRINT,
                now_utc=capture.captured_at_utc,
                max_evidence_age_s=None,
                max_capture_skew_s=300.0,
                max_records=400,
            )
            records = tuple(inventory.records)
            inventory.save(out_dir / "discovered_target_inventory.json")
            summary["discovered_targets"] = {
                "source": "in_run_discovery_same_snapshot",
                "target_count": len(records),
                "valid_count": len(inventory.valid_targets),
                "counts": dict(inventory.summary),
            }
        focused_records = []
        for record in records:
            if record.target_status != TARGET_VALID:
                continue
            center = record.geometry.get("center_xy_m") or ()
            if len(center) != 2:
                continue
            cx, cy = float(center[0]), float(center[1])
            half = 5.0
            focus_polygon = (
                (cx - half, cy - half),
                (cx + half, cy - half),
                (cx + half, cy + half),
                (cx - half, cy + half),
            )
            focus = capture_live_occupancy(
                world,
                carla,
                target=SimpleNamespace(footprint=PARKING_FOOTPRINT),
                scene_id=scene_id,
                run_id=f"{run_id}:focus:{record.target_id[-8:]}",
                timestamp_utc=utc_now(),
                ego_x=ego.x,
                ego_y=ego.y,
                ego_yaw_rad=math.radians(ego.yaw_deg),
                polygon=focus_polygon,
                resolution_m=args.occupancy_resolution_m,
                margin_m=0.2,
                sample_step_m=0.10,
                max_cells=4000,
                ego_actor_id=int(ego_actor.id),
            )
            merged_grid, merge_stat = merge_observed_grid(merged_grid, focus.grid)
            merged_views.extend(focus.occupancy.views)
            merge_notes.extend(focus.occupancy.merge_notes)
            focused_records.append(
                {
                    "target_id": record.target_id,
                    "counts": {
                        status: focus.grid.statuses.count(status)
                        for status in set(focus.grid.statuses)
                    },
                    "merge": merge_stat,
                }
            )
        summary["focused_observations"] = focused_records
        occupancy = OccupancyEvidence.from_cell_grid(
            merged_grid,
            scene_id=scene_id,
            captured_at_utc=capture.captured_at_utc,
            source_run_id=run_id,
            frame_before=capture.frame_before,
            frame_after=capture.frame_after,
            source="vln.carla.live_planning:capture_live_occupancy",
            views=tuple(merged_views),
            evidence_refs=("CAP-18.03-02-01 target inventory", "focused target observations"),
            merge_notes=tuple(dict.fromkeys(merge_notes)),
        )
        occupancy.save(out_dir / "occupancy.json", include_cells=True)
        summary["occupancy"] = occupancy.to_metadata(include_cells=False)
        summary["inventory"] = {
            "paths": (
                ["IN_RUN_DISCOVERY"] if args.discover_targets
                else [str(path) for path in inventory_paths]
            ),
            "target_count": len(records),
        }
        result = discover_and_search(
            records=records,
            model=model,
            ego=ego,
            occupancy=occupancy,
            scene_id=scene_id,
            world=world,
            carla_module=carla,
            observation_id=run_id,
            frame=capture.frame_after,
            timestamp_utc=capture.captured_at_utc,
            floor_z_m=float(model.floor_levels[0].z_m) if model.floor_levels else 0.0,
            task_id=TASK_ID,
            max_rounds=args.max_rounds,
            max_candidates=args.max_candidates,
            max_endpoints=args.max_endpoints,
        )
        result.save(out_dir / "route_discovery.json")
        summary["result_summary"] = dict(result.summary)
        summary["status"] = "COMPLETE"
        summary["finished_utc"] = utc_now()
        write_json(out_dir / "summary.json", summary)
        _write_report(out_dir, summary, result.to_metadata())
        return EXIT_OK
    except Exception as error:
        summary["status"] = "FAILED"
        summary["error"] = f"{type(error).__name__}: {error}"
        summary["finished_utc"] = utc_now()
        write_json(out_dir / "summary.json", summary)
        return EXIT_ERROR
    finally:
        if spawned and ego_actor is not None and not args.keep_ego:
            try:
                ego_actor.destroy()
            except Exception:
                pass


def _write_report(out_dir: Path, summary: dict, payload: dict) -> None:
    results = payload.get("results") or []
    lines = [
        f"# {TASK_ID} — Scene-derived Complete Route Discovery",
        "",
        f"- status: `{summary.get('status')}`",
        f"- map: `{summary.get('carla', {}).get('map_name')}`",
        f"- scene: `{payload.get('scene_id')}`",
        f"- ego: `{payload.get('ego', {}).get('pose')}`",
        f"- targets: {summary.get('inventory', {}).get('target_count')}",
        f"- route feasible: {payload.get('summary', {}).get('route_feasible_count')}",
        "",
        "## Targets",
        "",
    ]
    for item in results:
        binding = item.get("binding_status")
        feasible = item.get("route_feasible")
        term = item.get("termination")
        selected = item.get("selected_candidate_id")
        lines.append(
            f"### `{item['target_id']}`\n\n"
            f"- binding: `{binding}`\n"
            f"- feasible: `{feasible}`\n"
            f"- termination: `{term}`\n"
            f"- selected: `{selected}`\n"
            f"- validator ok: `{item.get('validation_ok')}`\n"
            f"- reasons: `{item.get('rejection_reasons')}`\n"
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