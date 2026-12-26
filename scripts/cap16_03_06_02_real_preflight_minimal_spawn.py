#!/usr/bin/env python3
"""CAP-16.03.06-02-REAL: minimal-world-modification Alignment preflight.

Authorized by the user: spawn one fixed-pose ego with physics disabled, switch
to synchronous mode, perform only registration/stabilization ticks, capture
read-only evidence, assess an open reference region, then destroy the ego and
restore the original world settings.

Strictly not performed:
- apply_control
- driving or repositioning the ego after spawn
- transform or physics-parameter modification (physics is only disabled)
- Kernel Host / Session / Permit / HMAC / parking.move
"""

from __future__ import annotations

import hashlib
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import carla  # noqa: E402

from vln.carla import alignment_control  # noqa: E402
from vln.carla import alignment_scene_preflight as preflight  # noqa: E402
from vln.carla.parking_verdict import PARKING_FOOTPRINT  # noqa: E402
from vln.parking.alignment import AlignmentTolerances  # noqa: E402

ENDPOINT = "127.0.0.1:2000"
OUTPUT_ROOT = REPO_ROOT / "docs" / "evidence" / "cap-16-03-06-02-real"
EGO_BLUEPRINT = "vehicle.dodge.charger"
SPAWN_POINT_INDEX = 0  # first map-provided vehicle spawn point, not a bay target
FIXED_DT = 0.05
REGISTRATION_TICKS = 2

_SETTINGS_FIELDS = (
    "synchronous_mode",
    "no_rendering_mode",
    "fixed_delta_seconds",
    "substepping",
    "max_substeps",
    "max_substep_delta_time",
)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _write_json(path: Path, payload: Any) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, sort_keys=False) + "\n",
        encoding="utf-8",
    )
    return path


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _settings_payload(settings: Any) -> dict:
    return {name: getattr(settings, name) for name in _SETTINGS_FIELDS}


def _pose_payload(transform: Any) -> dict:
    return {
        "x_m": round(float(transform.location.x), 6),
        "y_m": round(float(transform.location.y), 6),
        "z_m": round(float(transform.location.z), 6),
        "yaw_deg": round(float(transform.rotation.yaw), 6),
        "pitch_deg": round(float(transform.rotation.pitch), 6),
        "roll_deg": round(float(transform.rotation.roll), 6),
    }


def _pose_delta(first: dict, second: dict) -> dict:
    return {
        "dx_m": round(second["x_m"] - first["x_m"], 9),
        "dy_m": round(second["y_m"] - first["y_m"], 9),
        "dz_m": round(second["z_m"] - first["z_m"], 9),
        "dyaw_deg": round(second["yaw_deg"] - first["yaw_deg"], 9),
    }


def _proposed_controller_parameters() -> dict:
    return {
        "law": "alignment_phase_command",
        "heading_gain": alignment_control.ALIGNMENT_HEADING_GAIN,
        "steer_clamp": alignment_control.ALIGNMENT_STEER_CLAMP,
        "forward_speed_cap_mps": alignment_control.ALIGNMENT_FORWARD_SPEED_CAP_MPS,
        "reverse_speed_cap_mps": alignment_control.ALIGNMENT_REVERSE_SPEED_CAP_MPS,
        "forward_throttle": alignment_control.ALIGNMENT_FORWARD_THROTTLE,
        "reverse_throttle": alignment_control.ALIGNMENT_REVERSE_THROTTLE,
        "speed_brake": alignment_control.ALIGNMENT_SPEED_BRAKE,
        "source": "vln.carla.alignment_control production constants",
    }


def main() -> int:
    run_id = datetime.now(timezone.utc).strftime("run-%Y%m%dT%H%M%SZ-minimal-spawn")
    out_dir = OUTPUT_ROOT / run_id
    out_dir.mkdir(parents=True, exist_ok=True)
    captured_at = _utc_now()

    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(30.0)
    world = client.get_world()
    carla_map = world.get_map()
    map_name = carla_map.name

    original_settings_obj = world.get_settings()
    original_settings = _settings_payload(original_settings_obj)
    actor = None
    actor_id = None
    applied_sync_settings = None
    tick_frames: list[int] = []
    cleanup: dict[str, Any] = {}
    spawn_pose = None
    pose_after_ticks = None
    movement_delta = None
    snapshot_path = None
    capture_path = None
    assessment_path = None
    decision_path = None

    try:
        # 1. Save and apply synchronous settings (authorized minimal change).
        sync_settings = world.get_settings()
        sync_settings.synchronous_mode = True
        sync_settings.fixed_delta_seconds = FIXED_DT
        world.apply_settings(sync_settings)
        applied_sync_settings = _settings_payload(world.get_settings())

        # 2. Spawn one fixed-pose ego from a map-provided spawn point.
        spawn_points = list(carla_map.get_spawn_points())
        if not spawn_points:
            raise RuntimeError("map exposes no vehicle spawn points")
        spawn_transform = spawn_points[SPAWN_POINT_INDEX]
        spawn_pose = _pose_payload(spawn_transform)
        blueprint = world.get_blueprint_library().find(EGO_BLUEPRINT)
        actor = world.spawn_actor(blueprint, spawn_transform)
        actor.set_simulate_physics(False)
        actor_id = getattr(actor, "id", None)
        spawned_pose = _pose_payload(actor.get_transform())

        # 3. Minimum registration/stabilization ticks. No control is applied.
        for _ in range(REGISTRATION_TICKS):
            world.tick()
            tick_frames.append(int(world.get_snapshot().frame))
        pose_after_ticks = _pose_payload(actor.get_transform())
        movement_delta = _pose_delta(spawned_pose, pose_after_ticks)

        snapshot = world.get_snapshot()
        capture = preflight.capture_alignment_scene(
            world,
            carla,
            ego=actor,
            expected_frame=int(snapshot.frame),
            expected_map_name=map_name,
            captured_at_utc=captured_at,
            static_region_radius_m=40.0,
            fixed_dt=FIXED_DT,
            controller_parameters=_proposed_controller_parameters(),
            run_id=run_id,
            association_context={
                "car_endpoint": ENDPOINT,
                "ego_selection": "explicit_spawned_actor_id",
                "spawn_point_index": SPAWN_POINT_INDEX,
                "acquisition_utc": captured_at,
                "minimal_world_modification_authorized": True,
            },
        )

        ego_location = capture.ego.world_location
        if ego_location is None:
            raise RuntimeError("captured ego location is unavailable")
        half_region = 2.0
        region = {
            "x_min": float(ego_location.x) - half_region,
            "x_max": float(ego_location.x) + half_region,
            "y_min": float(ego_location.y) - half_region,
            "y_max": float(ego_location.y) + half_region,
            "half_extent_m": half_region,
            "source": "declared local open region around the captured ego",
        }

        tolerances = AlignmentTolerances()
        config = preflight.AlignmentPreflightConfig(
            positive_envelope=preflight.SteeringEnvelope(
                direction=preflight.ENVELOPE_POSITIVE,
                yaw_delta_deg=3.0,
                forward_m=0.4,
                samples=5,
            ),
            negative_envelope=preflight.SteeringEnvelope(
                direction=preflight.ENVELOPE_NEGATIVE,
                yaw_delta_deg=3.0,
                forward_m=0.4,
                samples=5,
            ),
            # No verified deceleration or measured speed limit is established.
            # Production controller caps are recorded separately as proposals.
            stopping_decel_mps2=None,
            max_speed_mps=None,
            trackability_assumption=(
                preflight.TRACKABILITY_UNVERIFIED_BOUND_ONLY
            ),
            required_obstacle_clearance_m=tolerances.obstacle_clearance_m,
            dynamic_uncertainty_m=0.5,
            dynamic_obstacle_clearance_m=0.3,
            max_forward_scan_m=8.0,
            forward_scan_step_m=0.25,
            source=(
                "production AlignmentTolerances for obstacle clearance; "
                "stopping decel/speed intentionally UNKNOWN"
            ),
        )
        assessment = preflight.assess_open_region(
            capture,
            x_min=region["x_min"],
            x_max=region["x_max"],
            y_min=region["y_min"],
            y_max=region["y_max"],
            footprint=PARKING_FOOTPRINT,
            config=config,
            expected_frame=int(snapshot.frame),
            expected_map_name=map_name,
        )

        # 4. Evidence package.
        snapshot_path = _write_json(
            out_dir / "01_scene_snapshot.json", capture.snapshot.to_metadata()
        )
        _write_json(
            out_dir / "02_ego_identity_and_state.json",
            {
                "selection_status": "EXPLICIT_SPAWNED_ACTOR_ID",
                "spawn_point_index": SPAWN_POINT_INDEX,
                "spawn_blueprint": EGO_BLUEPRINT,
                "spawned_actor_id": actor_id,
                "spawn_pose_requested": spawn_pose,
                "spawned_pose_after_spawn": spawned_pose,
                "pose_after_registration_ticks": pose_after_ticks,
                "pose_delta_after_ticks": movement_delta,
                "ego": capture.snapshot.ego_state.to_metadata(),
                "spawn_source": (
                    "CARLA map.get_spawn_points()[%d]; not a bay assumption"
                    % SPAWN_POINT_INDEX
                ),
            },
        )
        config_path = _write_json(
            out_dir / "03_vehicle_configuration.json",
            capture.vehicle_configuration,
        )
        inventory = {
            "snapshot_actor_count": len(capture.snapshot.actors),
            "snapshot_dynamic_obstacle_count": len(
                capture.snapshot.dynamic_obstacles
            ),
            "snapshot_static_obstacle_count": len(
                capture.snapshot.static_obstacles
            ),
            "actors": [a.to_metadata() for a in capture.snapshot.actors],
            "dynamic_obstacles": [
                a.to_metadata() for a in capture.snapshot.dynamic_obstacles
            ],
            "static_obstacles": [
                s.to_metadata() for s in capture.snapshot.static_obstacles
            ],
        }
        _write_json(out_dir / "04_actor_and_obstacle_inventory.json", inventory)
        _write_json(
            out_dir / "05_frame_map_association.json",
            {
                "capture_association": dict(capture.association),
                "world_identity": dict(capture.snapshot.world_identity),
                "collection_status": (
                    capture.snapshot.collection_status.to_metadata()
                ),
                "settings_original": original_settings,
                "settings_applied_sync": applied_sync_settings,
            },
        )
        capture_path = _write_json(
            out_dir / "06_alignment_scene_capture.json", capture.to_metadata()
        )
        _write_json(
            out_dir / "07_envelopes.json",
            {
                "positive": config.positive_envelope.to_metadata(),
                "negative": config.negative_envelope.to_metadata(),
                "proposed_production_controller": (
                    _proposed_controller_parameters()
                ),
                "note": (
                    "declared geometric bounds only; not steering response, "
                    "yaw rate or trackability proof"
                ),
            },
        )
        _write_json(
            out_dir / "08_preflight_checks.json",
            [check.to_metadata() for check in assessment.checks],
        )
        assessment_path = _write_json(
            out_dir / "09_assessment.json", assessment.to_metadata()
        )
        decision_path = _write_json(
            out_dir / "10_final_decision.json",
            {
                "outcome": assessment.outcome,
                "reasons": list(assessment.reasons),
                "interpretation": (
                    "PREFLIGHT_PASS would certify only the declared geometric "
                    "envelopes against captured static evidence; it would not "
                    "certify steering response or trackability. UNKNOWN/BLOCKED "
                    "is retained whenever required evidence is missing."
                ),
            },
        )
        _write_json(
            out_dir / "11_unknowns_and_limitations.json",
            {
                "unknowns": [
                    "stopping deceleration not measured/verified",
                    "experiment speed limit not measured/verified",
                    "steering response and yaw rate not measured",
                    "trackability not established",
                    "region is a declared local open region, not a validated bay",
                ],
                "limitations": [
                    "ego was spawned at a map-provided spawn point with physics "
                    "disabled; it was not driven",
                    "the world was switched to synchronous mode only for stable "
                    "capture and restored afterwards",
                    "no apply_control was called",
                ],
            },
        )

        print(json.dumps({
            "run_id": run_id,
            "out_dir": str(out_dir),
            "map_name": map_name,
            "ego_actor_id": actor_id,
            "ego_blueprint": capture.ego.type_id,
            "ego_pose": {
                "x_m": capture.ego.world_location.x,
                "y_m": capture.ego.world_location.y,
                "z_m": capture.ego.world_location.z,
                "yaw_deg": capture.ego.world_rotation.yaw_deg,
            },
            "ego_speed_mps": capture.ego.speed_mps,
            "capture_status": capture.capture_status,
            "frame_consistency": capture.frame_consistency,
            "map_identity_status": capture.map_identity_status,
            "region": region,
            "outcome": assessment.outcome,
            "reasons": list(assessment.reasons),
            "pose_delta_after_ticks": movement_delta,
            "tick_frames": tick_frames,
            "assessment_path": str(assessment_path.relative_to(REPO_ROOT)),
            "snapshot_path": str(snapshot_path.relative_to(REPO_ROOT)),
            "capture_path": str(capture_path.relative_to(REPO_ROOT)),
            "config_path": str(config_path.relative_to(REPO_ROOT)),
            "decision_path": str(decision_path.relative_to(REPO_ROOT)),
        }, indent=2))
    except Exception as error:
        _write_json(
            out_dir / "99_error.json",
            {
                "error_type": type(error).__name__,
                "error": str(error),
                "map_name": map_name,
                "original_settings": original_settings,
                "applied_sync_settings": applied_sync_settings,
                "spawn_point_index": SPAWN_POINT_INDEX,
                "ego_blueprint": EGO_BLUEPRINT,
                "spawned_actor_id": actor_id,
                "tick_frames": tick_frames,
            },
        )
        raise
    finally:
        # 5. Cleanup: destroy the spawned ego and restore original settings.
        cleanup["pose_after_registration_ticks"] = pose_after_ticks
        cleanup["pose_delta_after_ticks"] = movement_delta
        if actor is not None:
            try:
                alive = bool(getattr(actor, "is_alive", False))
            except Exception:
                alive = False
            cleanup["actor_was_alive_before_destroy"] = alive
            try:
                actor.destroy()
                cleanup["actor_destroyed"] = True
            except Exception as error:
                cleanup["actor_destroyed"] = False
                cleanup["actor_destroy_error"] = (
                    f"{type(error).__name__}: {error}"
                )
        try:
            world.tick()
            cleanup["cleanup_tick_frame"] = int(world.get_snapshot().frame)
        except Exception as error:
            cleanup["cleanup_tick_error"] = f"{type(error).__name__}: {error}"

        try:
            restore = world.get_settings()
            for name, value in original_settings.items():
                setattr(restore, name, value)
            world.apply_settings(restore)
            cleanup["settings_after_restore"] = _settings_payload(
                world.get_settings()
            )
            cleanup["settings_restored"] = (
                cleanup["settings_after_restore"] == original_settings
            )
        except Exception as error:
            cleanup["settings_restore_error"] = (
                f"{type(error).__name__}: {error}"
            )

        try:
            cleanup["final_actor_ids"] = [
                getattr(item, "id", None) for item in world.get_actors()
            ]
            cleanup["spawned_actor_absent"] = (
                actor is None
                or getattr(actor, "id", None) not in cleanup["final_actor_ids"]
            )
        except Exception as error:
            cleanup["final_actor_check_error"] = (
                f"{type(error).__name__}: {error}"
            )

        cleanup_path = _write_json(
            out_dir / "12_world_modification_and_cleanup.json",
            {
                "authorization": (
                    "user explicitly authorized minimal world modification: "
                    "spawn fixed-pose ego with physics disabled, synchronous "
                    "mode, registration/stabilization ticks only"
                ),
                "original_settings": original_settings,
                "applied_sync_settings": applied_sync_settings,
                "spawn_point_index": SPAWN_POINT_INDEX,
                "ego_blueprint": EGO_BLUEPRINT,
                "spawned_actor_id": actor_id,
                "physics_disabled": True,
                "registration_ticks": REGISTRATION_TICKS,
                "tick_frames": tick_frames,
                "spawn_pose_requested": spawn_pose,
                "pose_after_registration_ticks": pose_after_ticks,
                "pose_delta_after_ticks": movement_delta,
                "cleanup": cleanup,
                "no_motion_confirmation": {
                    "apply_control_called": False,
                    "transform_setter_called": False,
                    "physics_parameters_modified": False,
                    "physics_disabled_only": True,
                    "vehicle_driven": False,
                    "vehicle_repositioned_after_spawn": False,
                    "ego_pose_delta_after_registration_ticks": movement_delta,
                    "kernel_session_permit_hmac_created": False,
                    "parking_move_called": False,
                    "agent_kernel_modified": False,
                },
                "evidence_hashes": {
                    "scene_snapshot_sha256": (
                        None if snapshot_path is None else _sha256(snapshot_path)
                    ),
                    "alignment_scene_capture_sha256": (
                        None if capture_path is None else _sha256(capture_path)
                    ),
                    "assessment_sha256": (
                        None
                        if assessment_path is None
                        else _sha256(assessment_path)
                    ),
                    "decision_sha256": (
                        None if decision_path is None else _sha256(decision_path)
                    ),
                },
            },
        )
        print(json.dumps({
            "cleanup_path": str(cleanup_path.relative_to(REPO_ROOT)),
            "cleanup": cleanup,
        }, indent=2, default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())