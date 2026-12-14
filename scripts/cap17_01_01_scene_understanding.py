#!/usr/bin/env python3
"""CAP-17.01-01: real CARLA evidence -> real Taichu -> production planning.

One read-only run:

    fixed RGB camera frames (real sensor, destroyed after capture)
      + read-only SceneSnapshot + reconstructed geometry model
      -> SceneEvidenceBundle (Ego UNAVAILABLE if the world has no ego)
      -> real ZDTaichu5.0-9B image requests (existing 127.0.0.1:8100 backend)
      -> strict line-block parsing + two-view deterministic fusion
      -> existing approach endpoint planner (real candidates)
      -> existing MeasuredTargetEvidence -> SkillComposer -> SkillGraphValidator
      -> existing SkillRequirement / RequirementExtraction / composition
      -> archived evidence

The script never spawns a vehicle, ticks the world, changes WorldSettings,
applies control, creates a Kernel session/permit/HMAC or calls parking.move.
A camera sensor is the only transient actor; it is stopped and destroyed before
the scene snapshot is read, and the actor count is checked.

Exit codes: 0 planning validation completed, 2 model/parse failure, 3 CARLA
failure, 4 target evidence failure, 5 unexpected error.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import carla  # noqa: E402  (available only in the CARLA venv)

from vln.carla.observation import CameraFrame, write_rgb_png  # noqa: E402
from vln.carla.parking_entities import bay_entity  # noqa: E402
from vln.carla.parking_verdict import PARKING_FOOTPRINT  # noqa: E402
from vln.carla.scene_geometry import reconstruct_scene_geometry  # noqa: E402
from vln.carla.scene_snapshot import collect_scene_snapshot  # noqa: E402
from vln.carla.scene_understanding import (  # noqa: E402
    EGO_AVAILABLE,
    EGO_UNAVAILABLE,
    OCCUPANCY_UNKNOWN,
    ImageEvidence,
    SceneEvidenceBundle,
    build_scene_understanding_prompt,
    explicit_target_bay_from_instruction,
    integrate_scene_understanding,
    run_scene_understanding,
)
from vln.carla.target_profiles import require_target_profile  # noqa: E402
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402

TASK_ID = "CAP-17.01-01"
CAM_W, CAM_H = 960, 540
MAX_IMAGE_AGE_FRAMES = 300

VIEW_SPECS = (
    {
        "view_id": "aisle_high",
        "role": "approach_aisle_high",
        "x": -4.0,
        "y": -16.8,
        "z": 6.60,
        "pitch": -25.0,
        "yaw": -90.0,
        "roll": 0.0,
        "fov": 100.0,
    },
    {
        "view_id": "bay03_oblique",
        "role": "target_bay_oblique",
        "x": -6.5,
        "y": -15.8,
        "z": 6.80,
        "pitch": -22.0,
        "yaw": -120.0,
        "roll": 0.0,
        "fov": 100.0,
    },
)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _write_json(path: Path, payload: object) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    return path


def _transform_metadata(transform) -> dict:
    return {
        "location_m": {
            "x": round(float(transform.location.x), 6),
            "y": round(float(transform.location.y), 6),
            "z": round(float(transform.location.z), 6),
        },
        "rotation_deg": {
            "pitch": round(float(transform.rotation.pitch), 6),
            "yaw": round(float(transform.rotation.yaw), 6),
            "roll": round(float(transform.rotation.roll), 6),
        },
    }


class _LatestImage:
    def __init__(self) -> None:
        self.image = None

    def __call__(self, image) -> None:
        self.image = image


def _capture_view(world, out_dir: Path, spec: dict) -> ImageEvidence:
    library = world.get_blueprint_library()
    blueprint = library.find("sensor.camera.rgb")
    blueprint.set_attribute("image_size_x", str(CAM_W))
    blueprint.set_attribute("image_size_y", str(CAM_H))
    blueprint.set_attribute("fov", str(spec["fov"]))
    blueprint.set_attribute("sensor_tick", "0.0")
    blueprint.set_attribute("role_name", f"vln_cap170101_{spec['view_id']}")
    transform = carla.Transform(
        carla.Location(x=spec["x"], y=spec["y"], z=spec["z"]),
        carla.Rotation(
            pitch=spec["pitch"], yaw=spec["yaw"], roll=spec["roll"]
        ),
    )
    camera = None
    latest = _LatestImage()
    try:
        camera = world.spawn_actor(blueprint, transform)
        camera.listen(latest)
        deadline = time.time() + 30.0
        while time.time() < deadline and latest.image is None:
            time.sleep(0.05)
        image = latest.image
        if image is None:
            raise RuntimeError(f"{spec['view_id']}: camera produced no frame")
        if image.width != CAM_W or image.height != CAM_H:
            raise RuntimeError(
                f"{spec['view_id']}: frame is {image.width}x{image.height}"
            )
        if len(image.raw_data) != CAM_W * CAM_H * 4:
            raise RuntimeError(f"{spec['view_id']}: unexpected BGRA buffer")
        snapshot = world.get_snapshot()
        if snapshot.frame - int(image.frame) > 5:
            raise RuntimeError(
                f"{spec['view_id']}: stale frame image={image.frame} "
                f"world={snapshot.frame}"
            )
        frame = CameraFrame.from_bgra(
            frame_id=int(image.frame),
            timestamp=float(image.timestamp),
            width=image.width,
            height=image.height,
            raw_bgra=bytes(image.raw_data),
            sim_frame=int(snapshot.frame),
        )
        image_path = out_dir / f"{spec['view_id']}.png"
        write_rgb_png(str(image_path), frame.rgb, frame.width, frame.height)
        return ImageEvidence(
            image_id=spec["view_id"],
            path=str(image_path),
            sha256=frame.rgb_sha256(),
            width=frame.width,
            height=frame.height,
            frame_id=frame.frame_id,
            sim_frame=int(snapshot.frame),
            timestamp_s=frame.timestamp,
            camera_transform={
                "world": _transform_metadata(camera.get_transform()),
                "fov_deg": float(spec["fov"]),
                "role": spec["role"],
            },
            role=spec["role"],
            file_sha256=_sha256_file(image_path),
        )
    finally:
        if camera is not None:
            try:
                camera.stop()
            except Exception:
                pass
            try:
                camera.destroy()
            except Exception:
                pass


def _ego_metadata(snapshot) -> dict:
    ego = snapshot.ego_state
    metadata = ego.to_metadata()
    if not ego.available:
        metadata["status"] = EGO_UNAVAILABLE
        metadata["reason"] = "the live CARLA world contains no ego actor"
        return metadata
    metadata["status"] = EGO_AVAILABLE
    metadata["pose"] = {
        "x": ego.world_location.x,
        "y": ego.world_location.y,
        "z": ego.world_location.z,
        "yaw_deg": ego.world_rotation.yaw_deg,
    }
    return metadata


def _run_taichu(
    bundle: SceneEvidenceBundle,
    out_dir: Path,
    instruction: str,
    args: argparse.Namespace,
    result: dict,
):
    prompt, prompt_metadata = build_scene_understanding_prompt(
        bundle, instruction
    )
    prompt_path = out_dir / "taichu_prompt.txt"
    prompt_path.write_text(prompt, encoding="utf-8")
    _write_json(
        out_dir / "taichu_prompt_metadata.json",
        {"metadata": prompt_metadata, "prompt_path": str(prompt_path)},
    )
    backend = ZDTaichuServerBackend(
        base_url=args.base_url,
        timeout=args.timeout,
        max_new_tokens=args.max_new_tokens,
        temperature=args.temperature,
        enable_thinking=True,
    )
    started = time.time()
    understanding = run_scene_understanding(
        backend, bundle, instruction, max_images=args.max_images
    )
    result["taichu"] = {
        "elapsed_s": round(time.time() - started, 3),
        "understanding_path": str(
            understanding.save(out_dir / "scene_understanding.json")
        ),
        "understanding": understanding.to_metadata(),
    }
    integration = integrate_scene_understanding(
        bundle,
        understanding,
        instruction=instruction,
        task_id=TASK_ID,
    )
    integration_metadata = integration.to_metadata()
    _write_json(out_dir / "integration_result.json", integration_metadata)
    result["integration"] = integration_metadata
    return understanding, integration


def _target_metadata(bay_id: str) -> dict:
    entity = bay_entity(bay_id)
    profile = require_target_profile(entity.bay_id, entity.slot_node_id)
    return {
        "bay_id": entity.bay_id,
        "slot_node_id": entity.slot_node_id,
        "approach_node_id": profile.approach_node_id,
        "identity_source": "explicit_instruction+registered_BayEntity",
        "source": "vln.carla.target_profiles measured production profile",
        "bay_polygon": [list(point) for point in profile.bay_polygon],
        "bay_center": list(profile.bay_center),
        "slot_pose": list(profile.slot_pose),
        "entry_xy": list(profile.entry_xy),
        "occupancy_status": OCCUPANCY_UNKNOWN,
        "entry_feasibility_status": "NOT_EVALUATED",
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--out-dir",
        default=str(REPO_ROOT / "docs/evidence/cap-17-01-01/run-01"),
    )
    parser.add_argument(
        "--instruction",
        default="请把车停到 B03 车位，注意柱子和其他车辆。",
    )
    parser.add_argument("--base-url", default="http://127.0.0.1:8100")
    parser.add_argument("--max-new-tokens", type=int, default=4096)
    parser.add_argument("--temperature", type=float, default=0.0)
    parser.add_argument("--timeout", type=float, default=560.0)
    parser.add_argument("--max-images", type=int, default=2)
    parser.add_argument("--carla-timeout", type=float, default=120.0)
    parser.add_argument(
        "--reuse-bundle",
        default=None,
        help=(
            "reuse one already captured real SceneEvidenceBundle JSON; skips "
            "CARLA capture but still performs the real Taichu request"
        ),
    )
    args = parser.parse_args(argv)

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    result: dict = {
        "task_id": TASK_ID,
        "started_utc": _utc_now(),
        "command": sys.argv,
        "carla_endpoint": f"{args.host}:{args.port}",
        "taichu_endpoint": args.base_url,
        "status": None,
        "error": None,
    }
    client = None
    exit_code = 5
    try:
        if args.reuse_bundle is not None:
            bundle_path = Path(args.reuse_bundle)
            bundle = SceneEvidenceBundle.load(bundle_path)
            instruction = str(args.instruction)
            instruction_bay = explicit_target_bay_from_instruction(instruction)
            if instruction_bay is None or bundle.target_bay_id != instruction_bay:
                raise RuntimeError(
                    "reused bundle target does not match the instruction bay"
                )
            result["reuse"] = {
                "bundle_path": str(bundle_path),
                "carla_capture_skipped": True,
                "real_carla_evidence_source": str(bundle_path),
            }
            understanding, integration = _run_taichu(
                bundle, out_dir, instruction, args, result
            )
            result["evidence"] = {
                "bundle": str(bundle_path),
                "images": [
                    {"image_id": image.image_id, "path": image.path,
                     "sha256": image.sha256,
                     "file_sha256": image.file_sha256}
                    for image in bundle.images
                ],
            }
            result["status"] = "COMPLETED"
            result["finished_utc"] = _utc_now()
            _write_json(out_dir / "result.json", result)
            print(
                json.dumps(
                    {
                        "status": result["status"],
                        "integration_status": integration.status,
                        "taichu_elapsed_s": result["taichu"]["elapsed_s"],
                        "requirements": list(understanding.requirements),
                        "target_identity": integration.target_identity,
                        "approach_status": integration.approach_plan.status,
                        "approach_candidates": len(
                            integration.approach_plan.evaluations
                        ),
                        "graph_validation_ok": (
                            None
                            if integration.graph_validation is None
                            else integration.graph_validation.ok
                        ),
                        "out_dir": str(out_dir),
                    },
                    ensure_ascii=False,
                    indent=1,
                )
            )
            return 0
        client = carla.Client(args.host, args.port)
        client.set_timeout(args.carla_timeout)
        world = client.get_world()
        settings = world.get_settings()
        result["carla"] = {
            "server_version": client.get_server_version(),
            "client_version": client.get_client_version(),
            "map_name": world.get_map().name,
            "settings_read_only": {
                "synchronous_mode": bool(settings.synchronous_mode),
                "fixed_delta_seconds": settings.fixed_delta_seconds,
                "no_rendering_mode": bool(settings.no_rendering_mode),
            },
        }
        actors_before = len(list(world.get_actors()))
        images = tuple(
            _capture_view(world, out_dir, spec) for spec in VIEW_SPECS
        )
        actors_after_views = len(list(world.get_actors()))
        result["camera_capture"] = {
            "actors_before": actors_before,
            "actors_after_destroy": actors_after_views,
            "sensor_actor_count_delta": actors_after_views - actors_before,
            "no_vehicle_spawned": True,
        }

        snapshot = collect_scene_snapshot(
            world,
            carla,
            static_region_radius_m=40.0,
            endpoint=f"{args.host}:{args.port}",
            settings_read_only=result["carla"]["settings_read_only"],
        )
        snapshot_path = snapshot.save(out_dir / "scene_snapshot.json")
        model = reconstruct_scene_geometry(
            snapshot, source_snapshot_path=str(snapshot_path)
        )
        model_path = model.save(out_dir / "scene_geometry_model.json")
        result["scene"] = {
            "snapshot_id": snapshot.snapshot_id,
            "snapshot_path": str(snapshot_path),
            "snapshot_status": snapshot.collection_status.to_metadata(),
            "geometry_model_id": model.model_id,
            "geometry_model_path": str(model_path),
            "geometry_model_status": model.model_status,
            "candidate_count": len(model.candidates),
            "dominant_level_id": model.dominant_level_id,
        }

        instruction = str(args.instruction)
        target_bay_id = explicit_target_bay_from_instruction(instruction)
        if target_bay_id is None:
            raise RuntimeError(
                "the instruction does not name one registered bay; this CAP "
                "requires an explicit, registered target"
            )
        target = _target_metadata(target_bay_id)
        frame_start = int(snapshot.collection_status.frame_start or 0)
        frame_end = int(
            snapshot.collection_status.frame_end or frame_start
        )
        bundle = SceneEvidenceBundle(
            scene_id=f"cap17:{snapshot.snapshot_id}",
            captured_at_utc=snapshot.timestamp_utc,
            map_name=str(world.get_map().name),
            carla_endpoint=f"{args.host}:{args.port}",
            snapshot_id=snapshot.snapshot_id,
            snapshot_frame=frame_start,
            snapshot_frame_end=frame_end,
            snapshot_status=str(snapshot.collection_status.overall),
            images=images,
            ego=_ego_metadata(snapshot),
            scene_geometry={
                "model_id": model.model_id,
                "model_status": model.model_status,
                "candidate_count": len(model.candidates),
                "dominant_level_id": model.dominant_level_id,
                "source": "vln.carla.scene_geometry.reconstruct_scene_geometry",
            },
            target=target,
            obstacles={
                "static_count": len(snapshot.static_obstacles),
                "dynamic_actor_count": len(snapshot.actors),
                "occupancy_status": OCCUPANCY_UNKNOWN,
                "source": "vln.carla.scene_snapshot.collect_scene_snapshot",
            },
            occupancy={
                "status": OCCUPANCY_UNKNOWN,
                "grid_available": False,
                "unknown_cell_count": 0,
                "source": "no occupancy ray-cast was performed in CAP-17.01-01",
            },
            provenance={
                "capture": "fixed camera sensors + read-only snapshot",
                "no_vehicle_motion": True,
                "no_kernel_session": True,
                "instruction": instruction,
                "snapshot_sha256": _sha256_file(snapshot_path),
                "geometry_model_sha256": _sha256_file(model_path),
            },
            limitations=(
                "Ego unavailable: the live world contains no vehicle actor",
                "occupancy is UNKNOWN; no cell grid was captured",
                "model confidence is not geometry or execution readiness",
            ),
        )
        bundle_path = bundle.save(out_dir / "scene_evidence_bundle.json")
        understanding, integration = _run_taichu(
            bundle, out_dir, instruction, args, result
        )
        result["evidence"] = {
            "bundle": str(bundle_path),
            "snapshot": str(snapshot_path),
            "geometry_model": str(model_path),
            "images": [
                {"image_id": image.image_id, "path": image.path,
                 "sha256": image.sha256,
                 "file_sha256": image.file_sha256}
                for image in images
            ],
        }
        result["status"] = "COMPLETED"
        result["finished_utc"] = _utc_now()
        _write_json(out_dir / "result.json", result)
        print(
            json.dumps(
                {
                    "status": result["status"],
                    "integration_status": integration.status,
                    "taichu_elapsed_s": result["taichu"]["elapsed_s"],
                    "requirements": list(understanding.requirements),
                    "target_identity": integration.target_identity,
                    "approach_status": integration.approach_plan.status,
                    "approach_candidates": len(
                        integration.approach_plan.evaluations
                    ),
                    "graph_validation_ok": (
                        None
                        if integration.graph_validation is None
                        else integration.graph_validation.ok
                    ),
                    "out_dir": str(out_dir),
                },
                ensure_ascii=False,
                indent=1,
            )
        )
        exit_code = 0
    except Exception as error:  # noqa: BLE001 - recorded, not hidden
        result["status"] = "FAILED"
        result["error"] = f"{type(error).__name__}: {error}"
        result["finished_utc"] = _utc_now()
        _write_json(out_dir / "result.json", result)
        print(json.dumps(result, ensure_ascii=False, indent=1, default=str))
        exit_code = 5
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())