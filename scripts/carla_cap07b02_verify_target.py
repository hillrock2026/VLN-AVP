#!/usr/bin/env python3
"""CAP-07B-02: close-range verification of the CAP-07A bound bay.

The run restores the completed CAP-07B-01 approach state, reads the actual
CARLA pose, takes two fresh close-range RGB views (different camera mounts and
orientations, vehicle stationary), asks the real Taichu model to verify the
highlighted bound bay, and emits a deterministic entry-permission artifact.

It never drives, never enters the bay and never bypasses route
arbitration/safety/Kernel. No movement is needed for the two views, so no
Capability execution is requested; the vehicle remains stopped.

Exit codes: 0 ENTRY_AUTHORIZED, 2 UNVERIFIED/REJECTED, 3 SAFE_STOP/ setup stop,
4 setup error.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import subprocess
import sys
from dataclasses import replace
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import carla  # noqa: E402

import carla_parking_nav as nav01b  # noqa: E402
import carla_vln_bind_target as binder  # noqa: E402
from vln.carla.goal import GoalSpec, evaluate_goal  # noqa: E402
from vln.carla.image_annotate import annotate_candidates  # noqa: E402
from vln.carla.observation import write_rgb_png  # noqa: E402
from vln.carla.parking_entities import (  # noqa: E402
    assign_labels,
    bay_entity,
    project_bay,
)
from vln.carla.parking_verdict import BAY03_ID  # noqa: E402
from vln.carla.session import cleanup_session, leftover_actors  # noqa: E402
from vln.nav import VehiclePose  # noqa: E402
from vln.nav.binding_runtime import load_binding_artifact  # noqa: E402
from vln.nav.target_verification import (  # noqa: E402
    VerificationDecisionParseError,
    parse_verification_decision,
)
from vln.parking.autonomous import (  # noqa: E402
    ApproachState,
    VerificationObservation,
    approach_state_from_result,
    authorize_entry,
    refusal_authorization,
    verify_target,
)
from vln.vlm.model_client import ModelCallError  # noqa: E402
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402
from vln.vlm.verification_prompt import build_target_verification_prompt  # noqa: E402

TASK_ID = "cap07b-02"
SKILL_ID = "vln.parking.autonomous"
EGO_ROLE = "vln_cap07b02_ego"
COLLISION_ROLE = "vln_cap07b02_collision"

DEFAULT_VIEWS = (
    # name, camera offset (x,y,z), pitch, yaw, fov
    ("view_a", (-5.0, -1.0, 1.6), -12.0, -25.0, 110.0),
    ("view_b", (-5.0, -0.2, 2.0), -20.0, -55.0, 110.0),
)

STOP_SPEED_MPS = 0.25


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _sha256_file(path: str | Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False),
        encoding="utf-8",
    )


def _finite_or_none(value: float):
    return round(float(value), 3) if math.isfinite(value) else None


def _projection_metadata(projected) -> dict:
    return {
        "bay_id": projected.entity.bay_id,
        "slot_node_id": projected.entity.slot_node_id,
        "visible_corners": projected.visible_corners,
        "all_in_frame": projected.all_in_frame,
        "side": projected.side,
        "bearing_deg": round(projected.bearing_deg, 3),
        "distance_m": round(projected.distance_m, 3),
        "corners": [
            [_finite_or_none(u), _finite_or_none(v)] for u, v in projected.corners
        ],
        "center_image": [
            _finite_or_none(projected.center_image[0]),
            _finite_or_none(projected.center_image[1]),
        ],
    }


def _attach_verifier(record: dict, observation: VerificationObservation) -> None:
    record["verifier"] = {
        "occupancy": observation.occupancy,
        "boundary_clear": observation.boundary_clear,
        "occluded": observation.occluded,
        "evidence_sufficient": observation.evidence_sufficient,
        "identity_verified": observation.identity_verified,
        "identity_mismatch": observation.identity_mismatch,
        "parse_ok": observation.parse_ok,
        "request_ok": observation.request_ok,
        "reasons": list(observation.reasons),
    }


def _ego_state(ego) -> dict:
    transform = ego.get_transform()
    velocity = ego.get_velocity()
    return {
        "x": round(transform.location.x, 4),
        "y": round(transform.location.y, 4),
        "z": round(transform.location.z, 4),
        "yaw": round(transform.rotation.yaw, 4),
        "pitch": round(transform.rotation.pitch, 4),
        "roll": round(transform.rotation.roll, 4),
        "speed": round(math.hypot(velocity.x, velocity.y), 4),
        "frame": int(ego.get_world().get_snapshot().frame),
    }


def _git_state() -> dict:
    try:
        head = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=REPO_ROOT, text=True, timeout=10
        ).strip()
        branch = subprocess.check_output(
            ["git", "rev-parse", "--abbrev-ref", "HEAD"],
            cwd=REPO_ROOT,
            text=True,
            timeout=10,
        ).strip()
        status = subprocess.check_output(
            ["git", "status", "--short"], cwd=REPO_ROOT, text=True, timeout=10
        )
        lines = status.splitlines()
        return {
            "head": head,
            "branch": branch,
            "worktree_clean": not lines,
            "status_short_count": len(lines),
            "status_short": lines[:200],
        }
    except Exception as error:  # evidence must not fail the run
        return {"error": f"{type(error).__name__}: {error}"}


def _approach_gate(
    approach_result: dict,
    binding,
    goal_spec: dict,
) -> tuple[ApproachState, dict]:
    historical = approach_state_from_result(approach_result)
    if not historical.matches_binding(binding):
        raise ValueError("approach identity does not match the binding artifact")
    historical_pose = dict(historical.pose)
    return replace(
        historical,
        task_id=TASK_ID,
        source="cap07b-01 restored",
    ), {
        "source_task_id": historical.task_id,
        "requested_pose": historical_pose,
        "approach_node_id": historical.approach_node_id,
        "goal_spec": goal_spec,
    }


def _refusal_result(
    approach: ApproachState,
    decision: str,
    reason: str,
    out_dir: Path,
    base: dict,
    *,
    exit_code: int,
) -> int:
    authorization = refusal_authorization(approach, decision, reason)
    base.update(
        {
            "approach": approach.to_metadata(),
            "status": "SAFE_STOP" if decision == "SAFE_STOP" else decision,
            "verification_status": decision,
            "verification": None,
            "entry_authorization": authorization.to_metadata(),
            "error": reason,
            "finished_utc": _utc_now(),
        }
    )
    _write_json(out_dir / "entry_authorization.json", authorization.to_metadata())
    _write_json(out_dir / "result.json", base)
    print(json.dumps(base, ensure_ascii=False, indent=2)[:4000])
    return exit_code


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--approach-result",
        default=str(
            REPO_ROOT
            / "docs"
            / "evidence"
            / "cap07b-01-w4-4096"
            / "result.json"
        ),
    )
    parser.add_argument(
        "--binding-json",
        default=str(REPO_ROOT / "docs" / "evidence" / "cap07a" / "A" / "binding.json"),
    )
    parser.add_argument(
        "--output-dir",
        default=str(REPO_ROOT / "docs" / "evidence" / "vln-carla-cap-07b-02"),
    )
    parser.add_argument("--spawn-z", type=float, default=6.7)
    parser.add_argument("--max-new-tokens", type=int, default=1800)
    parser.add_argument("--timeout", type=float, default=240.0)
    parser.add_argument(
        "--enable-thinking",
        action=argparse.BooleanOptionalAction,
        default=True,
    )
    args = parser.parse_args(argv)

    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    started = _utc_now()

    try:
        approach_result = json.loads(
            Path(args.approach_result).read_text(encoding="utf-8")
        )
        binding = load_binding_artifact(args.binding_json)
        goal_spec = approach_result["goal_spec"]
        if goal_spec.get("node_id") != "park_entry":
            raise ValueError("approach goal_spec is not park_entry")
        approach, approach_meta = _approach_gate(
            approach_result, binding, goal_spec
        )
    except Exception as error:
        result = {
            "schema": "vln.cap07b02.result.v1",
            "skill": SKILL_ID,
            "task_id": TASK_ID,
            "started_utc": started,
            "finished_utc": _utc_now(),
            "status": "SAFE_STOP",
            "error": f"approach/binding setup failed: {type(error).__name__}: {error}",
            "parking_executed": False,
            "motion": None,
            "kernel_executions": 0,
        }
        _write_json(out_dir / "result.json", result)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 4

    session = None
    cleanup = None
    collision_events: list[dict] = []
    observations: list[VerificationObservation] = []
    observation_records: list[dict] = []
    model_error = None
    base = {
        "schema": "vln.cap07b02.result.v1",
        "skill": SKILL_ID,
        "task_id": TASK_ID,
        "started_utc": started,
        "git": _git_state(),
        "parking_executed": False,
        "motion": None,
        "kernel_executions": 0,
        "model": {
            "endpoint": "http://127.0.0.1:8100/v1/chat/completions",
            "max_new_tokens": args.max_new_tokens,
            "temperature": 0.0,
            "enable_thinking": bool(args.enable_thinking),
            "timeout_s": args.timeout,
        },
        "approach": approach.to_metadata(),
        "approach_source": approach_meta,
        "observations": observation_records,
        "verification": None,
        "entry_authorization": None,
    }
    try:
        session = nav01b.Session(args.host, args.port, str(out_dir), map_name=binder.MAP_NAME)
        base["carla"] = {
            "server_version": session.client.get_server_version(),
            "map": session.world.get_map().name,
            "sync": session.world.get_settings().synchronous_mode,
        }
        leftovers = leftover_actors(session.world)
        if leftovers:
            raise RuntimeError(
                "world already contains vln_ actors; refusing to verify on an "
                "unknown scene"
            )
        requested = approach.pose
        ego = session.spawn_vehicle(
            EGO_ROLE,
            float(requested["x"]),
            float(requested["y"]),
            args.spawn_z,
            float(requested["yaw"]),
        )
        session.tick(40)
        ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
        session.tick(10)
        actual = _ego_state(ego)
        # The actual pose, not the historical reference, is the verification input.
        approach = replace(
            approach,
            pose={
                "x": actual["x"],
                "y": actual["y"],
                "z": actual["z"],
                "yaw": actual["yaw"],
            },
            speed_mps=actual["speed"],
        )
        base["approach"] = approach.to_metadata()
        base["approach_source"]["actual_pose"] = actual

        spec = GoalSpec(
            node_id=approach.approach_node_id,
            x=float(goal_spec["x"]),
            y=float(goal_spec["y"]),
            heading_rad=float(goal_spec["heading_rad"]),
            distance_tolerance_m=1.5,
            heading_tolerance_rad=math.radians(30.0),
            stop_speed_mps=STOP_SPEED_MPS,
        )
        goal_eval = evaluate_goal(
            spec,
            VehiclePose(
                x=actual["x"],
                y=actual["y"],
                heading=math.radians(actual["yaw"]),
            ),
            speed_mps=actual["speed"],
            stopped=actual["speed"] < STOP_SPEED_MPS,
        )
        base["approach_gate"] = goal_eval.to_metadata()
        if not goal_eval.ok:
            return _refusal_result(
                approach,
                "SAFE_STOP",
                "approach_pose_not_confirmed: " + ", ".join(goal_eval.reasons),
                out_dir,
                base,
                exit_code=3,
            )

        collision_bp = session.world.get_blueprint_library().find(
            "sensor.other.collision"
        )
        collision_bp.set_attribute("role_name", COLLISION_ROLE)
        collision_sensor = session.world.spawn_actor(
            collision_bp, carla.Transform(), attach_to=ego
        )
        session.actors.append(collision_sensor)

        def _on_collision(event):
            try:
                collision_events.append(
                    {
                        "frame": int(session.world.get_snapshot().frame),
                        "other_actor_id": int(event.other_actor.id),
                        "other_actor_type": event.other_actor.type_id,
                        "normal_impulse": {
                            "x": round(float(event.normal_impulse.x), 4),
                            "y": round(float(event.normal_impulse.y), 4),
                            "z": round(float(event.normal_impulse.z), 4),
                        },
                    }
                )
            except Exception as error:  # evidence callback must not crash the run
                collision_events.append({"error": f"{type(error).__name__}: {error}"})

        collision_sensor.listen(_on_collision)
        backend = ZDTaichuServerBackend(
            max_new_tokens=args.max_new_tokens,
            temperature=0.0,
            timeout=args.timeout,
            enable_thinking=bool(args.enable_thinking),
        )

        for view_index, (name, offset, pitch, yaw, fov) in enumerate(
            DEFAULT_VIEWS, start=1
        ):
            obs_id = f"obs_{view_index:02d}_{name}"
            captured_at = _utc_now()
            (
                frame,
                raw_path,
                camera_meta,
                ego_meta,
                camera_pose,
                ego_pose,
            ) = binder.capture_binding_frame(
                session,
                ego,
                out_dir,
                name=obs_id,
                fov=fov,
                camera_offset=offset,
                camera_pitch=pitch,
                camera_yaw=yaw,
            )
            projected = project_bay(
                bay_entity(BAY03_ID),
                camera_pose,
                fov_deg=fov,
                width=binder.CAM_W,
                height=binder.CAM_H,
                floor_z=binder.FLOOR_Z,
                ego=ego_pose,
            )
            view_signature = json.dumps(
                {
                    "x": round(camera_pose.x, 3),
                    "y": round(camera_pose.y, 3),
                    "z": round(camera_pose.z, 3),
                    "yaw": round(camera_pose.yaw_deg, 3),
                    "pitch": round(camera_pose.pitch_deg, 3),
                    "offset": list(offset),
                },
                sort_keys=True,
            )
            record = {
                "observation_id": obs_id,
                "view": name,
                "camera_offset": list(offset),
                "camera_pitch": pitch,
                "camera_yaw": yaw,
                "fov": fov,
                "captured_at": captured_at,
                "raw_image": raw_path,
                "raw_image_sha256": _sha256_file(raw_path),
                "projection": _projection_metadata(projected),
                "camera": camera_meta,
                "ego": ego_meta,
                "view_signature": view_signature,
                "prompt": None,
                "model_called": False,
                "model_response": None,
                "parse": None,
                "verifier": None,
            }
            if not projected.all_in_frame:
                reason = "target_not_fully_visible"
                observation = VerificationObservation(
                    observation_id=obs_id,
                    entity_bay_id=projected.entity.bay_id,
                    image_path=raw_path,
                    image_sha256=record["raw_image_sha256"],
                    raw_image_path=raw_path,
                    raw_image_sha256=record["raw_image_sha256"],
                    frame_id=frame.frame_id,
                    captured_at=captured_at,
                    pose=ego_meta,
                    camera=camera_meta,
                    view_signature=view_signature,
                    model_request_id=f"{TASK_ID}-{obs_id}",
                    server_response_id=None,
                    model_text="",
                    occupancy="unknown",
                    boundary_clear=False,
                    occluded=True,
                    evidence_sufficient=False,
                    identity_verified=False,
                    identity_mismatch=False,
                    parse_ok=False,
                    request_ok=False,
                    request_attempted=False,
                    model_called=False,
                    skip_reason=reason,
                    view_name=name,
                    reasons=(reason,),
                )
                record["model_text"] = ""
                _attach_verifier(record, observation)
                observations.append(observation)
                observation_records.append(record)
                _write_json(out_dir / f"{obs_id}.json", record)
                continue

            labelled = assign_labels([projected])
            buffer = bytearray(frame.rgb)
            annotate_candidates(buffer, frame.width, frame.height, labelled)
            overlay_path = out_dir / f"{obs_id}_overlay_{frame.frame_id}.png"
            write_rgb_png(
                str(overlay_path), bytes(buffer), frame.width, frame.height
            )
            overlay_sha = _sha256_file(overlay_path)
            record["overlay_image"] = str(overlay_path)
            record["overlay_image_sha256"] = overlay_sha
            prompt = build_target_verification_prompt("A")
            record["prompt"] = prompt
            record["prompt_sha256"] = hashlib.sha256(prompt.encode("utf-8")).hexdigest()
            record["model_called"] = True
            try:
                model_text, model_metadata = backend.generate_image_with_metadata(
                    str(overlay_path), prompt
                )
            except ModelCallError as error:
                model_error = f"{type(error).__name__}: {error}"
                record["model_response"] = {"error": model_error}
                observation = VerificationObservation(
                    observation_id=obs_id,
                    entity_bay_id=projected.entity.bay_id,
                    image_path=str(overlay_path),
                    image_sha256=overlay_sha,
                    raw_image_path=raw_path,
                    raw_image_sha256=record["raw_image_sha256"],
                    frame_id=frame.frame_id,
                    captured_at=captured_at,
                    pose=ego_meta,
                    camera=camera_meta,
                    view_signature=view_signature,
                    model_request_id=f"{TASK_ID}-{obs_id}",
                    server_response_id=None,
                    model_text="",
                    occupancy="unknown",
                    boundary_clear=False,
                    occluded=True,
                    evidence_sufficient=False,
                    identity_verified=False,
                    identity_mismatch=False,
                    parse_ok=False,
                    request_ok=False,
                    reasons=(f"model_request_failed: {model_error}",),
                )
                record["model_text"] = ""
                _attach_verifier(record, observation)
                observations.append(observation)
                observation_records.append(record)
                _write_json(out_dir / f"{obs_id}.json", record)
                break

            request_image_sha = (model_metadata.get("image") or {}).get("sha256")
            request_ok = request_image_sha == overlay_sha
            record["model_response"] = {
                "server_response_id": model_metadata.get("server_response_id"),
                "response_model": model_metadata.get("response_model"),
                "finish_reason": model_metadata.get("finish_reason"),
                "usage": model_metadata.get("usage"),
                "reasoning_content": model_metadata.get("reasoning_content"),
                "request_body_sha256": model_metadata.get("request_body_sha256"),
                "assistant_content_sha256": model_metadata.get(
                    "assistant_content_sha256"
                ),
                "request_image_sha256": request_image_sha,
                "request_image_matches_overlay": request_ok,
            }
            decision = None
            parse_error = None
            if request_ok:
                try:
                    decision = parse_verification_decision(model_text, "A")
                except VerificationDecisionParseError as error:
                    parse_error = str(error)
            else:
                parse_error = "request image SHA does not match the overlay"
            record["parse"] = {
                "ok": decision is not None,
                "error": parse_error,
                "decision": None if decision is None else decision.to_metadata(),
            }
            if decision is None:
                observation = VerificationObservation(
                    observation_id=obs_id,
                    entity_bay_id=projected.entity.bay_id,
                    image_path=str(overlay_path),
                    image_sha256=overlay_sha,
                    raw_image_path=raw_path,
                    raw_image_sha256=record["raw_image_sha256"],
                    frame_id=frame.frame_id,
                    captured_at=captured_at,
                    pose=ego_meta,
                    camera=camera_meta,
                    view_signature=view_signature,
                    model_request_id=f"{TASK_ID}-{obs_id}",
                    server_response_id=model_metadata.get("server_response_id"),
                    model_text=model_text,
                    occupancy="unknown",
                    boundary_clear=False,
                    occluded=True,
                    evidence_sufficient=False,
                    identity_verified=False,
                    identity_mismatch=False,
                    parse_ok=False,
                    request_ok=request_ok,
                    reasons=(parse_error or "parse failed",),
                    model_metadata=model_metadata,
                )
            else:
                boundary_clear = decision.boundary_clear and projected.all_in_frame
                occluded = decision.occluded
                evidence_sufficient = (
                    decision.evidence_sufficient
                    and boundary_clear
                    and not occluded
                )
                identity_verified = (
                    request_ok and decision.selected == "A" and projected.all_in_frame
                )
                observation = VerificationObservation(
                    observation_id=obs_id,
                    entity_bay_id=projected.entity.bay_id,
                    image_path=str(overlay_path),
                    image_sha256=overlay_sha,
                    raw_image_path=raw_path,
                    raw_image_sha256=record["raw_image_sha256"],
                    frame_id=frame.frame_id,
                    captured_at=captured_at,
                    pose=ego_meta,
                    camera=camera_meta,
                    view_signature=view_signature,
                    model_request_id=f"{TASK_ID}-{obs_id}",
                    server_response_id=model_metadata.get("server_response_id"),
                    model_text=model_text,
                    occupancy=decision.occupancy,
                    boundary_clear=boundary_clear,
                    occluded=occluded,
                    evidence_sufficient=evidence_sufficient,
                    identity_verified=identity_verified,
                    identity_mismatch=False,
                    parse_ok=True,
                    request_ok=True,
                    reasons=(),
                    model_metadata=model_metadata,
                )
            record["model_text"] = model_text
            _attach_verifier(record, observation)
            observations.append(observation)
            observation_records.append(record)
            _write_json(out_dir / f"{obs_id}.json", record)

        session.brake_to_stop(ego, max_ticks=80)
        final_state = _ego_state(ego)
        stopped = final_state["speed"] < STOP_SPEED_MPS
        base["final_state"] = final_state
        base["collision_events"] = list(collision_events)
        verification = verify_target(
            approach,
            observations,
            binding=binding,
            stopped=stopped,
            collision_count=len(collision_events),
        )
        authorization = authorize_entry(
            verification,
            stopped=stopped,
            collision_count=len(collision_events),
        )
        base["verification"] = verification.to_metadata()
        base["entry_authorization"] = authorization.to_metadata()
        base["status"] = (
            "PASS"
            if authorization.permits_entry
            else authorization.decision
        )
        base["verification_status"] = authorization.decision
        base["model_error"] = model_error
        base["finished_utc"] = _utc_now()
        _write_json(out_dir / "approach_state.json", approach.to_metadata())
        _write_json(out_dir / "verification.json", verification.to_metadata())
        _write_json(
            out_dir / "entry_authorization.json", authorization.to_metadata()
        )
        _write_json(out_dir / "result.json", base)
        print(
            json.dumps(
                {
                    "status": base["status"],
                    "verification_status": authorization.decision,
                    "bay_id": authorization.bay_id,
                    "slot_node_id": authorization.slot_node_id,
                    "observation_ids": list(authorization.observation_ids),
                    "permits_entry": authorization.permits_entry,
                    "final_speed": final_state["speed"],
                    "collisions": len(collision_events),
                    "reason": authorization.reason,
                },
                ensure_ascii=False,
                indent=2,
            )
        )
        if authorization.permits_entry:
            return 0
        if authorization.decision == "SAFE_STOP":
            return 3
        return 2
    except Exception as error:
        base["status"] = "SAFE_STOP"
        base["error"] = f"{type(error).__name__}: {error}"
        base["finished_utc"] = _utc_now()
        try:
            base["entry_authorization"] = refusal_authorization(
                approach, "SAFE_STOP", base["error"]
            ).to_metadata()
        except Exception:
            pass
        _write_json(out_dir / "result.json", base)
        print(json.dumps(base, ensure_ascii=False, indent=2)[:4000])
        return 4
    finally:
        if session is not None and cleanup is None:
            try:
                cleanup = cleanup_session(
                    session.world, session.actors, session.original
                )
                session.actors = []
                base["cleanup"] = {
                    "destroy_errors": cleanup["destroy_errors"],
                    "leftover_vln_actors": cleanup["leftover_vln_actors"],
                }
                base["settings"] = {
                    "before": session.original,
                    "after": cleanup["settings_after"],
                    "restored": cleanup["settings_restored"],
                }
                _write_json(out_dir / "result.json", base)
            except Exception as error:
                print(f"cleanup error: {type(error).__name__}: {error}", file=sys.stderr)


if __name__ == "__main__":
    sys.exit(main())
