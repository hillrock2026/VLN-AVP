#!/usr/bin/env python3
"""CAP-SIM-LOOP-11-WP1: first real CARLA Reverse calibration run.

The script reuses the existing execution boundary, telemetry recorder and R2
reverse-calibration pipeline:

* read-only preflight: map identity, no leftover actors, static test-area
  swept-hull clearance from the live CARLA scene, vehicle configuration;
* explicit single-run authorization gate (``--execute`` and
  ``--explicit-user-authorization`` are both required for any vehicle motion);
* every motion is one single-use ``simulation.motion`` permit through
  :class:`vln.simulation_motion.SimulationMotionGateway` (session + context
  revision + permit + explicit simulation provenance); no Agent-Kernel file or
  production ``parking.move`` path is touched;
* command/feedback pairing uses
  :func:`vln.carla.steering_telemetry.attach_production_step` with real
  maneuver_id / request_id / intent_id / session_id transaction provenance;
* the resulting gateway transactions are passed unchanged to
  :func:`vln.carla.reverse_calibration.reverse_evidence_from_transactions`,
  :func:`vln.carla.reverse_response_analysis.analyze_reverse_evidence` and
  :func:`vln.carla.reverse_qualification.evaluate_reverse_qualification`.

Modes:

    preflight-only   read-only static check; no spawn, tick, settings change
    execute          one authorized controlled run (requires both flags)
    analyze-only     reproduce extraction/analysis/qualification from saved
                     ``raw_transactions.json`` without CARLA
"""

from __future__ import annotations

import argparse
import importlib
import json
import math
import signal
import sys
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from vln.carla import reverse_calibration_execution as exec_mod  # noqa: E402
from vln.carla import steering_telemetry  # noqa: E402
from vln.carla.operator_abort import (  # noqa: E402
    OperatorAbortChannel,
    read_operator_abort,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT  # noqa: E402
from vln.carla.reverse_calibration import ReverseCalibrationConfig  # noqa: E402
from vln.carla.reverse_calibration_protocol import (  # noqa: E402
    DEFAULT_DT_S,
    build_default_reverse_calibration_protocol,
    check_vehicle_stopped,
    evaluate_reverse_calibration_start_preconditions,
)
from vln.carla.reverse_qualification import (  # noqa: E402
    REVERSE_QUALIFIED,
    ReverseQualificationPolicy,
)
from vln.carla.scene_snapshot import collect_scene_snapshot  # noqa: E402
from vln.intent import AgentIntent, Target  # noqa: E402
from vln.ipc.envelope import Request  # noqa: E402
from vln.runtime_mode import (  # noqa: E402
    RunMode,
    runtime_policy_for_mode,
)
from vln.simulation_motion import (  # noqa: E402
    SimulationMotionGateway,
    build_simulation_motion_request,
)

TASK_ID = "cap-sim-loop-11-wp1"
SCHEMA = "vln.carla.reverse_calibration.run.v1"
RUNNER_SCHEMA = "vln.carla.reverse_calibration.runner.v1"

MAP_NAME = "UndergroundCarPark"
EGO_BLUEPRINT = "vehicle.dodge.charger"
EGO_ROLE = "vln_revcal_ego"
COLLISION_ROLE = "vln_revcal_collision"
FIXED_DT = DEFAULT_DT_S

DEFAULT_SPAWN = (-4.2, -11.7, 6.7, -90.0)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _write_json(path: Path, payload: Any) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(
            payload,
            indent=1,
            ensure_ascii=False,
            allow_nan=False,
            default=str,
        )
        + "\n",
        encoding="utf-8",
    )
    return path


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _git_head() -> Optional[str]:
    try:
        return (
            __import__("subprocess")
            .check_output(["git", "rev-parse", "HEAD"], cwd=REPO_ROOT)
            .decode()
            .strip()
        )
    except Exception:
        return None


def _prepare_fresh_output(path: Path) -> None:
    if path.exists():
        if not path.is_dir():
            raise RuntimeError(f"output path exists and is not a directory: {path}")
        if any(path.iterdir()):
            raise RuntimeError(
                f"evidence root already exists and is not empty; refusing to "
                f"overwrite or reuse it: {path}"
            )
    else:
        path.mkdir(parents=True, exist_ok=True)


def _actor_rows(world: Any) -> list[dict]:
    rows = []
    for actor in world.get_actors():
        attributes = getattr(actor, "attributes", None) or {}
        role = attributes.get("role_name") if isinstance(attributes, Mapping) else None
        rows.append(
            {
                "id": getattr(actor, "id", None),
                "type_id": getattr(actor, "type_id", None),
                "role_name": role,
            }
        )
    return rows


def _actor_check(rows: list[dict], *, allow_vln_ego: bool = False) -> dict:
    dynamic = [
        row
        for row in rows
        if str(row.get("type_id") or "").startswith(("vehicle.", "walker."))
    ]
    vln = [
        row
        for row in rows
        if str(row.get("role_name") or "").startswith("vln_")
    ]
    unexpected_vln = [
        row
        for row in vln
        if not (
            allow_vln_ego
            and row.get("role_name") in (EGO_ROLE, COLLISION_ROLE)
        )
    ]
    return {
        "actors": rows,
        "actor_count": len(rows),
        "dynamic_actors": dynamic,
        "vln_actors": vln,
        "unexpected_vln_actors": unexpected_vln,
        "clear": not dynamic and not unexpected_vln,
    }


def _connect(host: str, port: int, carla_module: Any) -> tuple[Any, Any, dict]:
    client = carla_module.Client(host, port)
    client.set_timeout(30.0)
    world = client.get_world()
    info = {
        "endpoint": f"{host}:{port}",
        "server_version": client.get_server_version(),
        "client_version": client.get_client_version(),
        "map_name": str(world.get_map().name),
        "synchronous_mode": bool(world.get_settings().synchronous_mode),
        "fixed_delta_seconds": world.get_settings().fixed_delta_seconds,
    }
    return client, world, info


def _collect_snapshot(
    client: Any,
    world: Any,
    carla_module: Any,
    *,
    host: str,
    port: int,
    ego_actor_id: Optional[int] = None,
) -> Any:
    return collect_scene_snapshot(
        world,
        carla_module,
        captured_at_utc=_utc_now(),
        ego_actor_id=ego_actor_id,
        static_region_radius_m=25.0,
        server_version=client.get_server_version(),
        client_version=client.get_client_version(),
        endpoint=f"{host}:{port}",
    )


def _area_payload(area: Mapping[str, Any], *, approved: bool) -> dict:
    return {
        "checked": bool(area.get("checked")),
        "approved": bool(approved),
        "swept_area_clear": bool(area.get("swept_area_clear")),
        "boundary_clear": bool(area.get("boundary_clear")),
        "obstacle_clear": bool(area.get("obstacle_clear")),
        "source": str(area.get("source") or "unknown"),
        "observed_at_utc": area.get("observed_at_utc"),
        "verified_extent_m": area.get("verified_extent_m"),
    }


def _preflight_payload(
    *,
    args: argparse.Namespace,
    info: Mapping[str, Any],
    actors: Mapping[str, Any],
    protocol: Any,
    area: Mapping[str, Any],
) -> dict:
    return {
        "schema": RUNNER_SCHEMA + ".preflight",
        "task_id": TASK_ID,
        "mode": "preflight_only" if args.preflight_only else "execute",
        "carla": dict(info),
        "spawn_pose": {
            "x_m": args.spawn_x,
            "y_m": args.spawn_y,
            "z_m": args.spawn_z,
            "yaw_deg": args.spawn_yaw_deg,
        },
        "actors": dict(actors),
        "protocol": protocol.to_metadata(),
        "test_area": dict(area),
        "no_motion_confirmation": {
            "vehicle_spawned": False,
            "world_tick_called": False,
            "apply_control_called": False,
            "world_settings_changed": False,
            "kernel_session_created": False,
            "vehicle_motion_performed": False,
        },
    }


def run_preflight_only(args: argparse.Namespace) -> int:
    output = Path(args.output_dir).resolve()
    _prepare_fresh_output(output)
    carla_module = importlib.import_module("carla")
    client, world, info = _connect(args.host, args.port, carla_module)
    map_ok = str(info.get("map_name") or "").endswith(MAP_NAME)
    rows = _actor_rows(world)
    actors = _actor_check(rows)
    protocol = build_default_reverse_calibration_protocol()
    snapshot = _collect_snapshot(
        client, world, carla_module, host=args.host, port=args.port
    )
    area = exec_mod.analyze_static_test_area(
        snapshot,
        spawn_x_m=args.spawn_x,
        spawn_y_m=args.spawn_y,
        spawn_z_m=args.spawn_z,
        spawn_yaw_deg=args.spawn_yaw_deg,
        total_distance_m=protocol.total_distance_m,
        half_length_m=PARKING_FOOTPRINT.half_length,
        half_width_m=PARKING_FOOTPRINT.half_width,
        front_margin_m=PARKING_FOOTPRINT.front_margin,
        observed_at_utc=_utc_now(),
    )
    payload = _preflight_payload(
        args=args,
        info={**info, "map_identity_ok": map_ok},
        actors=actors,
        protocol=protocol,
        area=area,
    )
    _write_json(output / "preflight.json", payload)
    print(
        json.dumps(
            {
                "mode": "preflight_only",
                "map_identity_ok": map_ok,
                "actors_clear": actors["clear"],
                "swept_area_clear": area["swept_area_clear"],
                "min_clearance_m": area["min_body_band_clearance_m"],
                "verified_extent_m": area["verified_extent_m"],
                "output": str(output / "preflight.json"),
            },
            indent=1,
            ensure_ascii=False,
        )
    )
    return 0 if (map_ok and actors["clear"] and area["swept_area_clear"]) else 3


def _settle_and_stop(
    session: Any,
    ego: Any,
    carla_module: Any,
    *,
    free_ticks: int = 40,
    brake_ticks: int = 10,
) -> dict:
    session.tick(free_ticks)
    for _ in range(brake_ticks):
        ego.apply_control(
            carla_module.VehicleControl(
                throttle=0.0, brake=1.0, steer=0.0, reverse=False
            )
        )
        session.tick()
    state = exec_mod.read_live_state(session.world, ego)
    return state


def _install_signal_abort(channel: OperatorAbortChannel) -> dict:
    previous = {}

    def _handler(signum, _frame):
        channel.request(f"signal:{signum}", source="os_signal")

    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            previous[sig] = signal.getsignal(sig)
            signal.signal(sig, _handler)
        except Exception:
            pass
    return previous


def _restore_signal_handlers(previous: Mapping[Any, Any]) -> None:
    for sig, handler in previous.items():
        try:
            signal.signal(sig, handler)
        except Exception:
            pass


def _response_summary(response: Any) -> dict:
    output = None
    if isinstance(getattr(response, "output", None), str):
        try:
            output = json.loads(response.output)
        except (TypeError, ValueError):
            output = {"raw_excerpt": response.output[:500]}
    return {
        "request_id": getattr(response, "request_id", None),
        "accepted": getattr(response, "accepted", None),
        "submission_status": getattr(response, "submission_status", None),
        "observation_status": getattr(response, "observation_status", None),
        "execution_status": getattr(response, "execution_status", None),
        "error": getattr(response, "error", None),
        "session_state": getattr(response, "session_state", None),
        "context_revision": getattr(response, "context_revision", None),
        "turn": getattr(response, "turn", None),
        "output": output,
    }


def _qualification_status(analysis_result: Mapping[str, Any]) -> str:
    qualification = analysis_result.get("qualification")
    if isinstance(qualification, Mapping):
        return str(qualification.get("status") or "UNKNOWN")
    return "UNKNOWN"


def run_execute(args: argparse.Namespace) -> int:
    if not args.explicit_user_authorization:
        print(
            "REFUSED: --execute requires explicit --explicit-user-authorization",
            file=sys.stderr,
        )
        return 2
    output = Path(args.output_dir).resolve()
    _prepare_fresh_output(output)
    run_id = args.run_id
    session_id = args.session_id or f"{run_id}-session"
    calibration_id_prefix = f"{run_id}:reverse_calibration"
    started_utc = _utc_now()
    carla_module = importlib.import_module("carla")
    import carla_parking_nav as nav01b

    client, world, info = _connect(args.host, args.port, carla_module)
    map_ok = str(info.get("map_name") or "").endswith(MAP_NAME)
    actors_before = _actor_check(_actor_rows(world))
    if not map_ok or not actors_before["clear"]:
        payload = {
            "schema": SCHEMA,
            "task_id": TASK_ID,
            "run_id": run_id,
            "status": "SAFE_STOP_PRECONDITIONS_REFUSED",
            "error": "map mismatch or pre-existing dynamic/vln actors",
            "carla": info,
            "map_identity_ok": map_ok,
            "actors_before": actors_before,
            "started_utc": started_utc,
            "finished_utc": _utc_now(),
            "motion_executed": False,
            "real_reverse_calibration": "NOT_PERFORMED",
        }
        _write_json(output / "run_summary.json", payload)
        print(json.dumps(payload, indent=1, ensure_ascii=False))
        return 3

    exec_cfg = exec_mod.ReverseCalibrationExecutionConfig(dt_s=FIXED_DT)
    protocol = build_default_reverse_calibration_protocol(
        provenance={
            "source": "cap_sim_loop_11_wp1_live_reverse_calibration",
            "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
            "simulation_development": True,
            "production_evidence_allowed": False,
            "executed": False,
        }
    )
    steps = list(protocol.steps)
    steps_by_id = {step.step_id: step for step in steps}
    step_index_by_id = {step.step_id: index for index, step in enumerate(steps)}
    abort_channel = OperatorAbortChannel(
        source="cap-sim-loop-11-wp1_operator_signal"
    )
    previous_handlers = _install_signal_abort(abort_channel)
    session = None
    ego = None
    collision_sensor = None
    collision_events: list[dict] = []
    collision_lock = threading.Lock()
    transactions: list[dict] = []
    step_results: list[dict] = []
    response_summaries: list[dict] = []
    preflight: dict[str, Any] = {}
    vehicle_configuration: Optional[dict] = None
    preconditions: Optional[dict] = None
    initial_payload: Optional[dict] = None
    final_state: Optional[dict] = None
    cleanup_info: dict[str, Any] = {}
    protocol_status = "NOT_STARTED"
    run_error: Optional[str] = None
    session_close_summary: Optional[dict] = None
    motion_executed = False
    try:
        session = nav01b.Session(
            args.host, args.port, str(output), map_name=MAP_NAME
        )
        leftovers = _actor_check(_actor_rows(session.world))
        if not leftovers["clear"]:
            raise RuntimeError(
                "world contains unexpected actors after session setup"
            )
        ego = session.spawn_vehicle(
            EGO_ROLE,
            args.spawn_x,
            args.spawn_y,
            args.spawn_z,
            args.spawn_yaw_deg,
        )
        _settle_and_stop(session, ego, carla_module)
        collision_bp = session.world.get_blueprint_library().find(
            "sensor.other.collision"
        )
        collision_bp.set_attribute("role_name", COLLISION_ROLE)
        collision_sensor = session.world.spawn_actor(
            collision_bp, carla_module.Transform(), attach_to=ego
        )
        session.actors.append(collision_sensor)

        def _on_collision(event):
            try:
                record = {
                    "frame": int(session.world.get_snapshot().frame),
                    "other_actor_id": int(event.other_actor.id),
                    "other_actor_type": event.other_actor.type_id,
                    "normal_impulse": {
                        "x": round(float(event.normal_impulse.x), 4),
                        "y": round(float(event.normal_impulse.y), 4),
                        "z": round(float(event.normal_impulse.z), 4),
                    },
                }
            except Exception as error:
                record = {"error": f"{type(error).__name__}: {error}"}
            with collision_lock:
                collision_events.append(record)

        collision_sensor.listen(_on_collision)
        vehicle_configuration = steering_telemetry.capture_vehicle_configuration(
            session=session,
            ego=ego,
            carla_module=carla_module,
            fixed_dt=FIXED_DT,
            controller_parameters={
                "name": "reverse_calibration_low_speed",
                **exec_cfg.to_metadata(),
            },
            run_id=run_id,
        )
        snapshot = _collect_snapshot(
            client,
            session.world,
            carla_module,
            host=args.host,
            port=args.port,
            ego_actor_id=int(ego.id),
        )
        area = exec_mod.analyze_static_test_area(
            snapshot,
            spawn_x_m=args.spawn_x,
            spawn_y_m=args.spawn_y,
            spawn_z_m=args.spawn_z,
            spawn_yaw_deg=args.spawn_yaw_deg,
            total_distance_m=protocol.total_distance_m,
            half_length_m=PARKING_FOOTPRINT.half_length,
            half_width_m=PARKING_FOOTPRINT.half_width,
            front_margin_m=PARKING_FOOTPRINT.front_margin,
            observed_at_utc=_utc_now(),
        )
        probe_pre = exec_mod.read_live_state(session.world, ego)
        probe_command = exec_mod.stop_control_command()
        probe_control = exec_mod.make_vehicle_control(
            carla_module, probe_command
        )
        probe_ns = time.monotonic_ns()
        ego.apply_control(probe_control)
        session.tick()
        probe_record: dict = {"record_kind": "stationary_feedback_probe"}
        probe_tx = exec_mod.build_record_transaction(
            run_id=run_id,
            calibration_id=f"{calibration_id_prefix}:probe",
            session_id=session_id,
            request_id=f"{run_id}:probe",
            intent_id=f"{run_id}:probe",
            maneuver_id=f"{run_id}:probe",
            step_id="stationary_feedback_probe",
            actor_id=int(ego.id),
            vehicle_type_id=getattr(ego, "type_id", None),
        )
        steering_telemetry.attach_production_step(
            probe_record,
            carla_module=carla_module,
            world=session.world,
            ego=ego,
            pre_state=probe_pre,
            command=probe_command,
            transaction=probe_tx,
            stage="reverse_calibration_probe",
            command_submission_monotonic_ns=probe_ns,
            captured_utc=_utc_now(),
        )
        probe_monotonic = time.monotonic()
        probe_health = steering_telemetry.evaluate_step_telemetry_health(
            probe_record, experiment_required=False
        )
        response = probe_record.get("response_state")
        response = response if isinstance(response, Mapping) else {}
        feedback_available = response.get("status") == steering_telemetry.STATUS_COMPLETE
        feedback_recording = bool(feedback_available and probe_health.healthy)
        feedback_age = time.monotonic() - probe_monotonic
        feedback_state = {
            "available": feedback_available,
            "recording": feedback_recording,
            "feedback_loss": not feedback_recording,
            "last_feedback_age_s": max(0.0, feedback_age),
            "probe_health": probe_health.to_metadata(),
        }
        live_after_probe = exec_mod.read_live_state(session.world, ego)
        with collision_lock:
            collision_count = len(collision_events)
        now_iso = _utc_now()
        initial_payload = {
            "observed": True,
            "speed_mps": float(live_after_probe["speed"]),
            "x_m": float(live_after_probe["x"]),
            "y_m": float(live_after_probe["y"]),
            "z_m": float(live_after_probe["z"]),
            "yaw_deg": float(live_after_probe["yaw_deg"]),
            "vehicle_actor_id": int(ego.id),
            "collision_free": collision_count == 0,
            "observed_at_utc": now_iso,
            "frame": int(live_after_probe["frame"]),
            "sim_time_s": float(live_after_probe["sim_time"]),
        }
        test_area_payload = _area_payload(
            area, approved=bool(args.explicit_user_authorization)
        )
        preconditions = evaluate_reverse_calibration_start_preconditions(
            spec=protocol,
            run_mode=RunMode.SIMULATION_DEVELOPMENT,
            explicit_user_authorization=bool(
                args.explicit_user_authorization
            ),
            test_area=test_area_payload,
            initial_state=initial_payload,
            feedback_state=feedback_state,
            operator_channel=abort_channel,
            now_utc=datetime.now(timezone.utc),
        )
        preflight = {
            "schema": RUNNER_SCHEMA + ".live_preflight",
            "task_id": TASK_ID,
            "run_id": run_id,
            "started_utc": started_utc,
            "carla": {**info, "map_identity_ok": map_ok},
            "spawn_pose": {
                "x_m": args.spawn_x,
                "y_m": args.spawn_y,
                "z_m": args.spawn_z,
                "yaw_deg": args.spawn_yaw_deg,
            },
            "actors_before": actors_before,
            "test_area": area,
            "test_area_precondition_payload": test_area_payload,
            "initial_state": initial_payload,
            "feedback_state": feedback_state,
            "feedback_probe_record": probe_record,
            "vehicle_configuration_summary": {
                "configuration_hash": vehicle_configuration.get(
                    "configuration_hash"
                ),
                "missing_fields": vehicle_configuration.get("missing_fields"),
                "vehicle_actor_id": vehicle_configuration.get(
                    "vehicle_actor_id"
                ),
                "vehicle_type_id": vehicle_configuration.get("vehicle_blueprint_id"),
            },
            "authorization": {
                "explicit_user_authorization": bool(
                    args.explicit_user_authorization
                ),
                "authorization_scope": "one controlled reverse calibration run",
                "evidence_root_was_fresh": True,
            },
            "start_preconditions": preconditions,
        }
        if not preconditions.get("allowed"):
            protocol_status = "PRECONDITIONS_REFUSED"
            run_error = "start_preconditions_refused: " + "; ".join(
                preconditions.get("reasons") or ()
            )
        else:
            policy = runtime_policy_for_mode(RunMode.SIMULATION_DEVELOPMENT)
            gateway = SimulationMotionGateway(
                policy,
                simulation_motion_enabled=True,
                run_id=run_id,
                session_id=session_id,
            )
            gateway.create_session(session_id)
            bridge = gateway.bridge
            host_client = gateway.host_client
            baseline_collisions = len(collision_events)

            def _handler(permit):
                context = (
                    permit.context
                    if isinstance(getattr(permit, "context", None), Mapping)
                    else {}
                )
                step = steps_by_id.get(context.get("step_id"))
                if step is None:
                    raise RuntimeError(
                        "permit context has no known protocol step_id"
                    )
                return exec_mod.execute_reverse_calibration_motion(
                    permit=permit,
                    world=session.world,
                    ego=ego,
                    carla_module=carla_module,
                    step=step,
                    step_index=step_index_by_id[step.step_id],
                    run_id=run_id,
                    session_id=session_id,
                    calibration_id_prefix=calibration_id_prefix,
                    operator_channel=abort_channel,
                    collision_events=collision_events,
                    collision_baseline_count=baseline_collisions,
                    config=exec_cfg,
                )

            bridge.set_handler(_handler)
            protocol_status = "COMPLETED"
            total_distance = 0.0
            session_sim_start = float(live_after_probe["sim_time"])
            for index, step in enumerate(steps):
                abort = read_operator_abort(abort_channel)
                if abort.get("abort_requested") is True:
                    protocol_status = "SAFE_STOP_OPERATOR_ABORT"
                    run_error = "operator_abort_before_step"
                    break
                current = exec_mod.read_live_state(session.world, ego)
                current_stop = check_vehicle_stopped(
                    {**current, "observed": True},
                    speed_tolerance_mps=exec_cfg.stop_speed_tolerance_mps,
                )
                if not current_stop["confirmed"]:
                    protocol_status = "SAFE_STOP_NOT_STOPPED"
                    run_error = "vehicle_not_stopped_before_step:" + ",".join(
                        current_stop["reasons"]
                    )
                    break
                elapsed_total = float(current["sim_time"]) - session_sim_start
                if (
                    total_distance >= protocol.total_distance_m
                    or elapsed_total >= protocol.total_sim_seconds
                ):
                    protocol_status = "SAFE_STOP_TOTAL_LIMIT"
                    run_error = (
                        f"protocol total limit reached before step {step.step_id}: "
                        f"distance={total_distance:.6f}, elapsed={elapsed_total:.6f}"
                    )
                    break
                maneuver_id = f"{run_id}:{step.step_id}"
                request_id = f"{run_id}:{step.step_id}:motion"
                intent_id = f"revcal-{run_id}-{step.step_id}"
                yaw_rad = math.radians(float(current["yaw_deg"]))
                target = Target(
                    x=float(current["x"])
                    - math.cos(yaw_rad) * float(step.max_distance_m),
                    y=float(current["y"])
                    - math.sin(yaw_rad) * float(step.max_distance_m),
                    heading=yaw_rad,
                )
                intent = AgentIntent(intent_id=intent_id, target=target)
                request = build_simulation_motion_request(
                    intent,
                    request_id=request_id,
                    session_id=session_id,
                    expected_context_revision=gateway.current_revision(),
                    domain={
                        "maneuver_id": maneuver_id,
                        "calibration_id": calibration_id_prefix,
                        "step_id": step.step_id,
                        "stage": "reverse_calibration",
                        "protocol_spec_id": protocol.spec_id,
                    },
                    provenance=gateway.provenance,
                )
                permit_context = {
                    "maneuver_id": maneuver_id,
                    "calibration_id": calibration_id_prefix,
                    "step_id": step.step_id,
                    "step_index": index,
                    "protocol_step": step.to_metadata(),
                }
                bridge.register_permit(
                    request_id=request_id,
                    intent_id=intent_id,
                    target=intent.target.to_object(),
                    payload=request.payload,
                    context=permit_context,
                    session_id=session_id,
                    context_revision=gateway.current_revision(),
                )
                response = host_client.send(request)
                response_summary = _response_summary(response)
                response_summaries.append(
                    {"step_id": step.step_id, **response_summary}
                )
                transaction = bridge.get_transaction(request_id)
                if not isinstance(transaction, Mapping):
                    protocol_status = "SAFE_STOP_NO_TRANSACTION"
                    run_error = (
                        f"no gateway transaction recorded for {request_id}"
                    )
                    break
                transactions.append(dict(transaction))
                vehicle = transaction.get("vehicle")
                vehicle = vehicle if isinstance(vehicle, Mapping) else {}
                moved = float(vehicle.get("moved_m") or 0.0)
                path_len = float(vehicle.get("path_length_m") or moved)
                if moved > 0.002 or path_len > 0.002:
                    motion_executed = True
                total_distance += path_len
                tx_status = transaction.get("status")
                tx_stop_reason = vehicle.get("stop_reason")
                step_results.append(
                    {
                        "step_index": index,
                        "step_id": step.step_id,
                        "maneuver_id": maneuver_id,
                        "request_id": request_id,
                        "intent_id": intent_id,
                        "transaction_status": tx_status,
                        "stop_reason": tx_stop_reason,
                        "moved_m": moved,
                        "path_length_m": path_len,
                        "stopped": vehicle.get("stopped"),
                        "records_total": len(vehicle.get("records") or ()),
                        "raw_ticks": vehicle.get("raw_tick_count"),
                        "measurement_window": vehicle.get("measurement_window"),
                        "guard_event_count": len(vehicle.get("guard_events") or ()),
                    }
                )
                if tx_status != "completed":
                    protocol_status = "SAFE_STOP_STEP_INCOMPLETE"
                    run_error = (
                        f"step {step.step_id} ended with status={tx_status} "
                        f"stop_reason={tx_stop_reason}"
                    )
                    break
            close_request = Request(
                request_id=f"{run_id}:session-close",
                capability_id="session.close",
                payload="{}",
                session_id=session_id,
            )
            session_close_summary = _response_summary(
                host_client.send(close_request)
            )
            gateway.close()
            if protocol_status == "COMPLETED":
                protocol_status = "ALL_STEPS_COMPLETED"
        final_state = exec_mod.read_live_state(session.world, ego)
        cleanup_before = _actor_rows(session.world)
        with collision_lock:
            collision_events_snapshot = list(collision_events)
    except Exception as error:  # noqa: BLE001 - preserve evidence and clean up
        run_error = f"{type(error).__name__}: {error}"
        protocol_status = "FAILED_RUNTIME_EXCEPTION"
        collision_events_snapshot = list(collision_events)
    finally:
        try:
            if session is not None:
                if ego is not None:
                    try:
                        ego.apply_control(
                            carla_module.VehicleControl(
                                throttle=0.0,
                                brake=1.0,
                                steer=0.0,
                                reverse=False,
                            )
                        )
                        session.tick()
                    except Exception as error:
                        cleanup_info.setdefault("stop_errors", []).append(
                            f"{type(error).__name__}: {error}"
                        )
                session.close()
                cleanup_info["leftover_vln_actors"] = session.leftover_count()
                cleanup_info["actor_count_after_cleanup"] = len(
                    _actor_rows(session.world)
                )
            elif collision_sensor is not None:
                try:
                    collision_sensor.destroy()
                except Exception:
                    pass
        except Exception as error:
            cleanup_info["cleanup_error"] = f"{type(error).__name__}: {error}"
        abort_channel.close("run_finished")
        _restore_signal_handlers(previous_handlers)

    finished_utc = _utc_now()
    # R2 analysis on the real gateway transactions (unchanged modules).
    analysis_payload: Optional[dict] = None
    if transactions:
        try:
            analysis_payload = exec_mod.analyze_reverse_calibration_transactions(
                transactions,
                simulation_run_id=run_id,
                now_utc=datetime.now(timezone.utc),
                config=ReverseCalibrationConfig(),
                policy=ReverseQualificationPolicy(),
                execution_config=exec_cfg,
            )
        except Exception as error:
            run_error = (
                f"{run_error + '; ' if run_error else ''}"
                f"analysis_error:{type(error).__name__}: {error}"
            )
    qualification_status = (
        _qualification_status(analysis_payload)
        if isinstance(analysis_payload, Mapping)
        else "NOT_RUN"
    )
    ledger = (
        analysis_payload.get("motion_ledger")
        if isinstance(analysis_payload, Mapping)
        else None
    )
    ledger_supports = bool(
        isinstance(ledger, Mapping)
        and ledger.get("ledger_supports_all_verified_samples") is True
    )
    all_steps_completed = protocol_status == "ALL_STEPS_COMPLETED"
    qualified = (
        all_steps_completed
        and qualification_status == REVERSE_QUALIFIED
        and ledger_supports
        and motion_executed
    )
    if not motion_executed:
        final_status = "SAFE_STOP_NOT_PERFORMED"
        real_reverse_calibration = "NOT_PERFORMED"
    elif qualified:
        final_status = "REVERSE_QUALIFICATION_PASSED"
        real_reverse_calibration = "PERFORMED"
    else:
        final_status = "REVERSE_QUALIFICATION_NOT_PASSED"
        real_reverse_calibration = "PERFORMED_INCOMPLETE"

    run_summary = {
        "schema": SCHEMA,
        "task_id": TASK_ID,
        "run_id": run_id,
        "session_id": session_id,
        "started_utc": started_utc,
        "finished_utc": finished_utc,
        "git_head": _git_head(),
        "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
        "protocol_status": protocol_status,
        "status": final_status,
        "real_reverse_calibration": real_reverse_calibration,
        "error": run_error,
        "motion_executed": bool(motion_executed),
        "qualification_status": qualification_status,
        "motion_ledger_supports_verified_samples": ledger_supports,
        "steps_total": len(steps),
        "steps_executed": len(step_results),
        "transactions": len(transactions),
        "step_results": step_results,
        "response_summaries": response_summaries,
        "session_close": session_close_summary,
        "final_state": final_state,
        "collision_events_snapshot": collision_events_snapshot
        if "collision_events_snapshot" in locals()
        else [],
        "cleanup": cleanup_info,
        "authorization": {
            "explicit_user_authorization": bool(
                args.explicit_user_authorization
            ),
            "scope": "one controlled reverse calibration run",
        },
        "non_claims": [
            "Simulation-development calibration only; no production authorization or production evidence.",
            "Agent-Kernel and production parking.move were not modified or called.",
            "Reverse qualification does not authorize staging or Entry execution.",
            "Unmeasured steering ranges and sides remain UNKNOWN.",
            "test area clearance is static scene geometry for the declared protocol only.",
        ],
    }
    _write_json(output / "run_meta.json", {
        "schema": SCHEMA + ".meta",
        "task_id": TASK_ID,
        "run_id": run_id,
        "session_id": session_id,
        "started_utc": started_utc,
        "finished_utc": finished_utc,
        "git_head": _git_head(),
        "carla": info,
        "spawn_pose": {
            "x_m": args.spawn_x,
            "y_m": args.spawn_y,
            "z_m": args.spawn_z,
            "yaw_deg": args.spawn_yaw_deg,
        },
        "execution_config": exec_cfg.to_metadata(),
        "protocol": protocol.to_metadata(),
        "vehicle_configuration": vehicle_configuration,
        "authorization": run_summary["authorization"],
    })
    _write_json(output / "protocol.json", protocol.to_metadata())
    if preflight:
        _write_json(output / "preflight.json", preflight)
    elif initial_payload:
        # preconditions evaluate refused/failed before preflight assembly
        _write_json(output / "preflight.json", {
            "schema": RUNNER_SCHEMA + ".live_preflight",
            "task_id": TASK_ID,
            "run_id": run_id,
            "started_utc": started_utc,
            "carla": info,
            "initial_state": initial_payload,
            "error": run_error,
        })
    _write_json(output / "vehicle_configuration.json", vehicle_configuration)
    _write_json(output / "raw_transactions.json", transactions)
    raw_records = []
    for transaction in transactions:
        vehicle = transaction.get("vehicle") if isinstance(transaction, Mapping) else None
        if isinstance(vehicle, Mapping):
            raw_records.extend(vehicle.get("records") or ())
    _write_json(output / "raw_records.json", raw_records)
    if analysis_payload is not None:
        _write_json(output / "reverse_evidence.json", {
            "schema": exec_mod.REVERSE_CALIBRATION_ANALYSIS_SCHEMA + ".samples",
            "simulation_run_id": run_id,
            "evaluated_at_utc": analysis_payload.get("evaluated_at_utc"),
            "samples": analysis_payload.get("samples"),
            "extraction_audit": analysis_payload.get("extraction_audit"),
        })
        _write_json(output / "reverse_analysis.json", analysis_payload.get("analysis"))
        _write_json(
            output / "reverse_qualification.json",
            analysis_payload.get("qualification"),
        )
        _write_json(output / "motion_ledger.json", analysis_payload.get("motion_ledger"))
    _write_json(output / "run_summary.json", run_summary)
    print(
        json.dumps(
            {
                "status": final_status,
                "real_reverse_calibration": real_reverse_calibration,
                "protocol_status": protocol_status,
                "qualification_status": qualification_status,
                "steps_executed": len(step_results),
                "transactions": len(transactions),
                "motion_ledger_supports_verified_samples": ledger_supports,
                "error": run_error,
                "output": str(output),
            },
            indent=1,
            ensure_ascii=False,
        )
    )
    if qualified:
        return 0
    if not motion_executed:
        return 3
    return 4


def run_analyze_only(args: argparse.Namespace) -> int:
    evidence_dir = Path(args.analyze_only).resolve()
    transactions = _read_json(evidence_dir / "raw_transactions.json")
    meta_path = evidence_dir / "run_meta.json"
    meta = _read_json(meta_path) if meta_path.exists() else {}
    run_id = str(
        args.run_id
        or meta.get("run_id")
        or (evidence_dir.name)
    )
    if args.now_utc:
        now_text = str(args.now_utc).strip()
        if now_text.endswith("Z"):
            now_text = now_text[:-1] + "+00:00"
        now_utc = datetime.fromisoformat(now_text)
        if now_utc.tzinfo is None:
            now_utc = now_utc.replace(tzinfo=timezone.utc)
        now_utc = now_utc.astimezone(timezone.utc)
    else:
        default_now = meta.get("finished_utc") or _utc_now()
        text = str(default_now)
        if text.endswith("Z"):
            text = text[:-1] + "+00:00"
        now_utc = datetime.fromisoformat(text)
        if now_utc.tzinfo is None:
            now_utc = now_utc.replace(tzinfo=timezone.utc)
        now_utc = now_utc.astimezone(timezone.utc)
    result = exec_mod.analyze_reverse_calibration_transactions(
        transactions,
        simulation_run_id=run_id,
        now_utc=now_utc,
        config=ReverseCalibrationConfig(),
        policy=ReverseQualificationPolicy(),
    )
    output = (
        Path(args.output_dir).resolve()
        if args.output_dir
        else evidence_dir / "reproduced_analysis"
    )
    _prepare_fresh_output(output)
    _write_json(output / "reverse_evidence.json", {
        "schema": exec_mod.REVERSE_CALIBRATION_ANALYSIS_SCHEMA + ".samples",
        "simulation_run_id": run_id,
        "evaluated_at_utc": result.get("evaluated_at_utc"),
        "samples": result.get("samples"),
        "extraction_audit": result.get("extraction_audit"),
    })
    _write_json(output / "reverse_analysis.json", result.get("analysis"))
    _write_json(output / "reverse_qualification.json", result.get("qualification"))
    _write_json(output / "motion_ledger.json", result.get("motion_ledger"))
    status = _qualification_status(result)
    print(
        json.dumps(
            {
                "status": status,
                "evaluated_at_utc": result.get("evaluated_at_utc"),
                "qualified": status == REVERSE_QUALIFIED,
                "output": str(output),
            },
            indent=1,
            ensure_ascii=False,
        )
    )
    return 0 if status == REVERSE_QUALIFIED else 4


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--run-id", default=None)
    parser.add_argument("--session-id", default=None)
    parser.add_argument("--output-dir", default=None)
    parser.add_argument("--spawn-x", type=float, default=DEFAULT_SPAWN[0])
    parser.add_argument("--spawn-y", type=float, default=DEFAULT_SPAWN[1])
    parser.add_argument("--spawn-z", type=float, default=DEFAULT_SPAWN[2])
    parser.add_argument("--spawn-yaw-deg", type=float, default=DEFAULT_SPAWN[3])
    parser.add_argument(
        "--preflight-only",
        action="store_true",
        help="read-only static preflight; no spawn, tick or settings change",
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="run the controlled reverse calibration motions",
    )
    parser.add_argument(
        "--explicit-user-authorization",
        action="store_true",
        help=(
            "explicit single-run user authorization; required together with "
            "--execute before any vehicle motion"
        ),
    )
    parser.add_argument(
        "--analyze-only",
        default=None,
        metavar="EVIDENCE_DIR",
        help="reproduce R2 analysis from saved raw_transactions.json",
    )
    parser.add_argument("--now-utc", default=None)
    return parser


def main(argv: Optional[list[str]] = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    if args.analyze_only:
        return run_analyze_only(args)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S")
    if args.output_dir is None:
        args.output_dir = str(
            REPO_ROOT
            / "docs"
            / "evidence"
            / f"cap-sim-loop-11-wp1-{stamp}"
        )
    if args.run_id is None:
        args.run_id = f"cap-sim-loop-11-{stamp}"
    if args.preflight_only:
        if args.execute:
            parser.error("--preflight-only and --execute are mutually exclusive")
        return run_preflight_only(args)
    if not args.execute:
        parser.error("choose --preflight-only, --execute or --analyze-only")
    args.explicit_user_authorization = bool(args.explicit_user_authorization)
    return run_execute(args)


if __name__ == "__main__":
    raise SystemExit(main())
