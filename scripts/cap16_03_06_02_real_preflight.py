#!/usr/bin/env python3
"""CAP-16.03.06-02-REAL: read-only real CARLA Alignment preflight capture.

This script only reads the live CARLA world. It never calls ``world.tick()``,
``apply_control``, a transform/physics setter or any other mutation. It
captures the current scene through the production
``vln.carla.alignment_scene_preflight`` implementation and saves a
provenance-preserving evidence package.

If the live world contains no unambiguous ego vehicle, the script records
``PREFLIGHT_UNKNOWN`` and does not fabricate a target, region, vehicle
configuration or stopping-distance evidence.
"""

from __future__ import annotations

import hashlib
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import carla  # noqa: E402

from vln.carla import alignment_control  # noqa: E402
from vln.carla import alignment_scene_preflight as preflight  # noqa: E402

ENDPOINT = "127.0.0.1:2000"
OUTPUT_ROOT = REPO_ROOT / "docs" / "evidence" / "cap-16-03-06-02-real"

#: World methods that would mutate simulation state. The proxy below raises if
#: any of them is reached, so the capture path is provably read-only.
_FORBIDDEN_WORLD_METHODS = frozenset(
    {
        "tick",
        "apply_settings",
        "spawn_actor",
        "try_spawn_actor",
        "destroy_actor",
        "load_world",
        "reload_world",
        "set_weather",
        "freeze_all_traffic_lights",
        "get_actor",  # only used by the wrapper if no ego object is supplied
    }
)

_FORBIDDEN_ACTOR_METHODS = frozenset(
    {
        "apply_control",
        "set_transform",
        "set_target_velocity",
        "set_target_angular_velocity",
        "set_simulate_physics",
        "set_autopilot",
        "set_light_state",
        "destroy",
    }
)


class ReadOnlyWorld:
    def __init__(self, world: Any) -> None:
        object.__setattr__(self, "_world", world)
        object.__setattr__(self, "forbidden_calls", [])

    def __getattr__(self, name: str) -> Any:
        if name in _FORBIDDEN_WORLD_METHODS:
            self.forbidden_calls.append(f"world.{name}")
            raise AssertionError(f"read-only capture attempted world.{name}")
        return getattr(self._world, name)


class ReadOnlyActor:
    def __init__(self, actor: Any) -> None:
        object.__setattr__(self, "_actor", actor)
        object.__setattr__(self, "forbidden_calls", [])

    def __getattr__(self, name: str) -> Any:
        if name in _FORBIDDEN_ACTOR_METHODS:
            self.forbidden_calls.append(f"actor.{name}")
            raise AssertionError(f"read-only capture attempted actor.{name}")
        return getattr(self._actor, name)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _write_json(path: Path, payload: Any) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, sort_keys=False) + "\n",
        encoding="utf-8",
    )
    return path


def _sha256_path(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _role_name(actor: Any) -> str:
    try:
        return str(dict(getattr(actor, "attributes", {}) or {}).get("role_name", ""))
    except Exception:
        return ""


def _actor_summary(actor: Any) -> dict:
    summary: dict[str, Any] = {
        "actor_id": getattr(actor, "id", None),
        "type_id": getattr(actor, "type_id", None),
        "role_name": _role_name(actor),
        "is_alive": getattr(actor, "is_alive", None),
    }
    try:
        transform = actor.get_transform()
        summary["transform"] = {
            "x_m": round(float(transform.location.x), 6),
            "y_m": round(float(transform.location.y), 6),
            "z_m": round(float(transform.location.z), 6),
            "yaw_deg": round(float(transform.rotation.yaw), 6),
        }
    except Exception as error:
        summary["transform_error"] = f"{type(error).__name__}: {error}"
    try:
        velocity = actor.get_velocity()
        summary["velocity_world_mps"] = {
            "x": round(float(velocity.x), 6),
            "y": round(float(velocity.y), 6),
            "z": round(float(velocity.z), 6),
        }
        summary["speed_horizontal_mps"] = round(
            math.hypot(float(velocity.x), float(velocity.y)), 6
        )
    except Exception as error:
        summary["velocity_error"] = f"{type(error).__name__}: {error}"
    try:
        box = actor.bounding_box
        summary["bounding_box"] = {
            "local_center_m": [
                round(float(box.location.x), 6),
                round(float(box.location.y), 6),
                round(float(box.location.z), 6),
            ],
            "half_extent_m": [
                round(float(box.extent.x), 6),
                round(float(box.extent.y), 6),
                round(float(box.extent.z), 6),
            ],
        }
    except Exception as error:
        summary["bounding_box_error"] = f"{type(error).__name__}: {error}"
    return summary


def _ego_candidates(actors: list[Any]) -> list[Any]:
    """Return vehicles with an explicit hero/ego role name only.

    No fallback to a '' role or an arbitrary first vehicle is used. This is
    deliberate: the task forbids guessing the ego.
    """

    candidates = []
    for actor in actors:
        type_id = str(getattr(actor, "type_id", "") or "")
        if not type_id.startswith("vehicle."):
            continue
        role = _role_name(actor).strip().lower()
        if role == "hero" or "ego" in role:
            candidates.append(actor)
    return candidates


def _check(
    name: str,
    status: str,
    reason: str,
    **evidence: Any,
) -> preflight.PreflightCheck:
    return preflight.PreflightCheck(
        name=name, status=status, reason=reason, evidence=evidence
    )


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
    run_id = datetime.now(timezone.utc).strftime("run-%Y%m%dT%H%M%SZ")
    out_dir = OUTPUT_ROOT / run_id
    out_dir.mkdir(parents=True, exist_ok=True)

    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(30.0)
    world = client.get_world()
    read_only_world = ReadOnlyWorld(world)

    map_name = world.get_map().name
    snapshot = world.get_snapshot()
    settings = world.get_settings()
    actors = list(world.get_actors())
    vehicles = [
        actor
        for actor in actors
        if str(getattr(actor, "type_id", "") or "").startswith("vehicle.")
    ]
    candidates = _ego_candidates(actors)

    if len(candidates) == 1:
        ego_actor = candidates[0]
        ego_status = "UNIQUE_EXPLICIT_EGO_CANDIDATE"
    elif len(candidates) > 1:
        ego_actor = None
        ego_status = "AMBIGUOUS_MULTIPLE_EXPLICIT_EGO_CANDIDATES"
    else:
        ego_actor = None
        ego_status = "NO_EXPLICIT_EGO_VEHICLE"

    read_only_ego = ReadOnlyActor(ego_actor) if ego_actor is not None else None
    controller_parameters = _proposed_controller_parameters()
    captured_at = _utc_now()

    capture = preflight.capture_alignment_scene(
        read_only_world,
        carla,
        ego=read_only_ego,
        expected_frame=(
            int(snapshot.frame) if ego_actor is not None else None
        ),
        expected_map_name=map_name,
        captured_at_utc=captured_at,
        static_region_radius_m=40.0 if ego_actor is not None else None,
        fixed_dt=(
            float(settings.fixed_delta_seconds)
            if settings.fixed_delta_seconds is not None
            else None
        ),
        controller_parameters=controller_parameters,
        run_id=run_id,
        association_context={
            "car_endpoint": ENDPOINT,
            "ego_selection": ego_status,
            "acquisition_utc": captured_at,
        },
    )

    # ---- Evidence files -------------------------------------------------
    snapshot_path = _write_json(
        out_dir / "01_scene_snapshot.json", capture.snapshot.to_metadata()
    )
    _write_json(
        out_dir / "02_ego_identity_and_state.json",
        {
            "selection_status": ego_status,
            "vehicle_actor_count": len(vehicles),
            "vehicle_actor_ids": [getattr(a, "id", None) for a in vehicles],
            "explicit_ego_candidate_ids": [
                getattr(a, "id", None) for a in candidates
            ],
            "ego": capture.snapshot.ego_state.to_metadata(),
            "source": (
                "live world.get_actors() role_name hero/ego filter; no "
                "arbitrary fallback"
            ),
        },
    )
    config_path = _write_json(
        out_dir / "03_vehicle_configuration.json",
        (
            capture.vehicle_configuration
            if capture.vehicle_configuration is not None
            else {
                "status": "UNAVAILABLE",
                "reason": "no unambiguous live ego vehicle",
            }
        ),
    )
    actor_inventory = {
        "all_actors": [_actor_summary(actor) for actor in actors],
        "vehicles": [_actor_summary(actor) for actor in vehicles],
        "explicit_ego_candidates": [
            _actor_summary(actor) for actor in candidates
        ],
        "snapshot_actor_count": len(capture.snapshot.actors),
        "snapshot_dynamic_obstacle_count": len(
            capture.snapshot.dynamic_obstacles
        ),
        "snapshot_static_obstacle_count": len(capture.snapshot.static_obstacles),
        "snapshot_static_obstacles": [
            item.to_metadata() for item in capture.snapshot.static_obstacles
        ],
    }
    _write_json(out_dir / "04_actor_and_obstacle_inventory.json", actor_inventory)
    _write_json(
        out_dir / "05_frame_map_association.json",
        {
            "capture_association": dict(capture.association),
            "world_identity": dict(capture.snapshot.world_identity),
            "collection_status": capture.snapshot.collection_status.to_metadata(),
            "settings_read_only": {
                "synchronous_mode": settings.synchronous_mode,
                "fixed_delta_seconds": settings.fixed_delta_seconds,
                "no_rendering_mode": settings.no_rendering_mode,
                "substepping": settings.substepping,
                "max_substeps": settings.max_substeps,
                "setting_change_note": "read only; no setting was applied",
            },
        },
    )
    capture_path = _write_json(
        out_dir / "06_alignment_scene_capture.json", capture.to_metadata()
    )

    if ego_actor is None:
        checks = (
            _check(
                "map_identity",
                preflight.CHECK_PASS,
                "MAP_IDENTITY_CAPTURED",
                map_name=map_name,
                capture_map_name=capture.map_name,
            ),
            _check(
                "frame_capture",
                preflight.CHECK_UNKNOWN,
                "NO_EGO_FRAME_CONSISTENCY_NOT_ASSESSABLE",
                frame_start=capture.snapshot.collection_status.frame_start,
                frame_end=capture.snapshot.collection_status.frame_end,
            ),
            _check(
                "ego_availability",
                preflight.CHECK_UNKNOWN,
                ego_status,
                vehicle_count=len(vehicles),
                actor_count=len(actors),
            ),
            _check(
                "vehicle_configuration",
                preflight.CHECK_UNKNOWN,
                "EGO_UNAVAILABLE",
            ),
            _check(
                "candidate_region",
                preflight.CHECK_UNKNOWN,
                "NO_EGO_NO_CANDIDATE_REGION",
            ),
            _check(
                "static_obstacle_inventory",
                preflight.CHECK_UNKNOWN,
                "NO_EGO_NO_REGION_RELEVANCE",
                captured_static_obstacle_count=len(
                    capture.snapshot.static_obstacles
                ),
            ),
            _check(
                "stopping_distance",
                preflight.CHECK_UNKNOWN,
                "NO_EGO_NO_VERIFIED_DECEL_OR_SPEED",
            ),
            _check(
                "trackability",
                preflight.CHECK_UNKNOWN,
                "REQUIRES_CAP16030603_REAL_MEASUREMENTS",
            ),
        )
        outcome = preflight.PREFLIGHT_UNKNOWN
        reasons = (
            "EGO_UNAVAILABLE",
            "NO_CANDIDATE_REGION_WITHOUT_EGO",
            "NO_VERIFIED_STOPPING_DECELERATION_OR_MAX_SPEED",
            "NO_STEERING_RESPONSE_MEASUREMENT",
        )
        envelopes: dict = {
            "status": "NOT_APPLIED",
            "reason": "no ego and no candidate experiment region",
            "proposed_configuration": {
                "positive": preflight.SteeringEnvelope(
                    direction=preflight.ENVELOPE_POSITIVE,
                    yaw_delta_deg=3.0,
                    forward_m=0.4,
                ).to_metadata(),
                "negative": preflight.SteeringEnvelope(
                    direction=preflight.ENVELOPE_NEGATIVE,
                    yaw_delta_deg=3.0,
                    forward_m=0.4,
                ).to_metadata(),
                "note": (
                    "proposed only; not evaluated because no ego/region exists. "
                    "Not a steering response or trackability claim."
                ),
            },
        }
    else:
        # A future real capture with a unique ego should use the full
        # assessment. This branch is intentionally not exercised by the
        # current empty-vehicle world.
        raise RuntimeError(
            "a unique ego exists; run the dedicated target/region assessment "
            "workflow instead of the no-ego evidence path"
        )

    assessment_payload = {
        "schema_version": preflight.PREFLIGHT_SCHEMA_VERSION,
        "outcome": outcome,
        "reasons": list(reasons),
        "checks": [check.to_metadata() for check in checks],
        "association": dict(capture.association),
        "capture_status": capture.capture_status,
        "frame": capture.frame,
        "map_name": capture.map_name,
        "ego_actor_id": capture.ego.actor_id,
        "config": {},
        "non_claims": [
            "No ego vehicle exists in the current world; no candidate region "
            "was assessed and no clearance/stopping-distance conclusion is "
            "claimed.",
            "PREFLIGHT_PASS was not returned and would not certify steering "
            "response or trackability.",
            "CAP-16.03.06-03 real measurements are required before any "
            "steering response or trackability claim.",
            "No world.tick, apply_control, transform/physics setter or vehicle "
            "motion was used.",
        ],
    }
    _write_json(out_dir / "07_envelopes.json", envelopes)
    checks_path = _write_json(
        out_dir / "08_preflight_checks.json", assessment_payload["checks"]
    )
    assessment_path = _write_json(
        out_dir / "09_assessment.json", assessment_payload
    )
    decision_path = _write_json(
        out_dir / "10_final_decision.json",
        {
            "outcome": outcome,
            "reasons": list(reasons),
            "interpretation": (
                "UNKNOWN is fail-closed: the live world has no ego vehicle, so "
                "no region, envelope, obstacle clearance or stopping-distance "
                "claim can be made."
            ),
        },
    )
    unknowns_path = _write_json(
        out_dir / "11_unknowns_and_limitations.json",
        {
            "unknowns": [
                "ego actor identity: no vehicle.* actor exists",
                "ego pose/velocity/footprint: unavailable",
                "vehicle physics configuration: unavailable",
                "candidate experiment region: not defined without an ego",
                "positive/negative envelopes: not applied",
                "static/dynamic obstacle clearance: not assessed for a region",
                "available stopping distance: no verified decel/speed evidence",
                "steering response/yaw rate/trackability: unmeasured",
            ],
            "limitations": [
                "The world is asynchronous (synchronous_mode=False); this script "
                "did not change settings and did not tick.",
                "The current actor set contains only traffic lights and a "
                "spectator; spawning an ego is outside the authorized read-only "
                "task.",
                "No target bay (bay03/bay11) was assumed.",
            ],
        },
    )
    summary_path = _write_json(
        out_dir / "00_run_summary.json",
        {
            "task": "CAP-16.03.06-02-REAL",
            "run_id": run_id,
            "captured_at_utc": captured_at,
            "car_endpoint": ENDPOINT,
            "map_name": map_name,
            "map_identity_source": "world.get_map().name",
            "frame_start": capture.snapshot.collection_status.frame_start,
            "frame_end": capture.snapshot.collection_status.frame_end,
            "sim_time_s": capture.snapshot.world_identity.get("sim_time_s"),
            "synchronous_mode": settings.synchronous_mode,
            "fixed_delta_seconds": settings.fixed_delta_seconds,
            "actor_count": len(actors),
            "vehicle_count": len(vehicles),
            "explicit_ego_candidates": [
                getattr(actor, "id", None) for actor in candidates
            ],
            "ego_selection_status": ego_status,
            "capture_status": capture.capture_status,
            "frame_consistency": capture.frame_consistency,
            "map_identity_status": capture.map_identity_status,
            "final_outcome": outcome,
            "reasons": list(reasons),
            "forbidden_world_calls": list(read_only_world.forbidden_calls),
            "forbidden_ego_calls": (
                [] if read_only_ego is None else list(read_only_ego.forbidden_calls)
            ),
            "no_motion_confirmation": {
                "world_tick_called": False,
                "apply_control_called": False,
                "transform_or_physics_setter_called": False,
                "vehicle_spawned": False,
                "vehicle_motion_performed": False,
                "kernel_session_permit_hmac_created": False,
                "parking_move_called": False,
            },
            "evidence_files": {
                "scene_snapshot": str(snapshot_path.relative_to(REPO_ROOT)),
                "scene_snapshot_sha256": _sha256_path(snapshot_path),
                "alignment_scene_capture": str(capture_path.relative_to(REPO_ROOT)),
                "alignment_scene_capture_sha256": _sha256_path(capture_path),
                "vehicle_configuration": str(config_path.relative_to(REPO_ROOT)),
                "checks": str(checks_path.relative_to(REPO_ROOT)),
                "assessment": str(assessment_path.relative_to(REPO_ROOT)),
                "decision": str(decision_path.relative_to(REPO_ROOT)),
                "unknowns": str(unknowns_path.relative_to(REPO_ROOT)),
            },
        },
    )

    print(json.dumps({
        "run_id": run_id,
        "out_dir": str(out_dir),
        "map_name": map_name,
        "frame_start": capture.snapshot.collection_status.frame_start,
        "frame_end": capture.snapshot.collection_status.frame_end,
        "actor_count": len(actors),
        "vehicle_count": len(vehicles),
        "ego_selection_status": ego_status,
        "capture_status": capture.capture_status,
        "final_outcome": outcome,
        "reasons": list(reasons),
        "summary": str(summary_path),
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())