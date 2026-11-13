#!/usr/bin/env python3
"""CAP-07A experiments A-D on one live CARLA session.

The four cases exercise the binding layer, not parking execution:

A. unique target    - two visible left bays, the near one really occupied, the
                      far one vacant -> one system-valid candidate -> bound.
B. ambiguous        - both visible left bays vacant -> ambiguous -> refusal.
C. temporarily lost - bind bay03, look away (no bay in frame), look back ->
                      temporarily_not_visible, then bound to the same bay.
D. identity/stability - bind bay03; change pose, lens and candidate letters;
                      still bound to bay03; then really occupy bay03 ->
                      invalidated, and the system refuses.

Every frame is a real sensor.camera.rgb frame captured at the current pose.
Occupancy changes are made by spawning/destroying a real vehicle in the bay.
Ground truth is recorded for scoring only; it is never passed to the binder or
the model.

This script does not drive the ego and does not execute parking. It teleports
the ego between observation poses so each case is deterministic.

Usage:
    python scripts/carla_cap07a_experiments.py --output-dir docs/evidence/cap07a
"""

from __future__ import annotations

import argparse
import json
import sys
import time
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
from vln.carla.session import leftover_actors  # noqa: E402
from vln.nav.parking_request import parse_parking_instruction  # noqa: E402
from vln.nav.target_binding import BindingStatus  # noqa: E402
from vln.stm import NavigationTaskMemory  # noqa: E402
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402

INSTRUCTION = "请将车辆停入左侧靠近出口的空闲车位"

W6 = (-5.1, -9.9, 6.7, -75.0)
W7ish = (-5.1, -10.5, 6.7, -78.0)
W4_LOOK_AWAY = (-7.6, -7.6, 6.7, 90.0)


def _now() -> str:
    return datetime.now(timezone.utc).isoformat()


def teleport_ego(session, ego, pose, *, settle_ticks: int = 30) -> dict:
    x, y, z, yaw = pose
    ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0))
    ego.set_target_velocity(carla.Vector3D(0.0, 0.0, 0.0))
    ego.set_target_angular_velocity(carla.Vector3D(0.0, 0.0, 0.0))
    ego.set_transform(
        carla.Transform(carla.Location(x=x, y=y, z=z), carla.Rotation(yaw=yaw))
    )
    session.tick(settle_ticks)
    transform = ego.get_transform()
    return {
        "requested": {"x": x, "y": y, "z": z, "yaw": yaw},
        "actual": {
            "x": round(transform.location.x, 4),
            "y": round(transform.location.y, 4),
            "z": round(transform.location.z, 4),
            "yaw": round(transform.rotation.yaw, 4),
        },
    }


def _truth_occupancy(occupied_bays: set[str]) -> dict:
    return {
        bay: ("occupied" if bay in occupied_bays else "vacant")
        for bay in ("bay03", "bay11")
    }


def _model_recognition(record: dict, truth: dict) -> dict:
    result = {"per_bay": {}, "correct": 0, "wrong": 0, "unknown": 0}
    parse = record.get("parse") or {}
    occupancies = parse.get("occupancies") or {}
    for item in record.get("projected", []):
        bay = item["bay_id"]
        label = item.get("label") or ""
        if not label:
            result["per_bay"][bay] = {
                "visible": False,
                "model": None,
                "truth": truth[bay],
                "score": "not-offered",
            }
            continue
        model_occupancy = occupancies.get(label)
        expected = truth[bay]
        if model_occupancy in (None, "unknown"):
            score = "unknown"
            result["unknown"] += 1
        elif model_occupancy == expected:
            score = "correct"
            result["correct"] += 1
        else:
            score = "wrong"
            result["wrong"] += 1
        result["per_bay"][bay] = {
            "visible": True,
            "label": label,
            "model": model_occupancy,
            "truth": expected,
            "score": score,
        }
    return result


def _write_json(path: Path, payload: dict) -> None:
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False),
        encoding="utf-8",
    )


def _round_specs(case: str) -> list[dict]:
    if case == "A":
        return [
            {
                "scene": {"bay11"},
                "pose": W6,
                "fov": binder.DEFAULT_FOV,
                "label_order": "near_to_far",
                "purpose": "unique vacant candidate after the near bay is really occupied",
            }
        ]
    if case == "B":
        return [
            {
                "scene": set(),
                "pose": W6,
                "fov": binder.DEFAULT_FOV,
                "label_order": "near_to_far",
                "purpose": "two vacant visible candidates",
            }
        ]
    if case == "C":
        return [
            {
                "scene": {"bay11"},
                "pose": W6,
                "fov": binder.DEFAULT_FOV,
                "label_order": "near_to_far",
                "purpose": "bind bay03 with bay11 really occupied",
            },
            {
                "scene": {"bay11"},
                "pose": W4_LOOK_AWAY,
                "fov": binder.DEFAULT_FOV,
                "label_order": "near_to_far",
                "purpose": "look away: no known bay in frame",
            },
            {
                "scene": {"bay11"},
                "pose": W6,
                "fov": binder.DEFAULT_FOV,
                "label_order": "near_to_far",
                "purpose": "look back: the same bay must be recovered",
            },
        ]
    if case == "D":
        return [
            {
                "scene": {"bay11"},
                "pose": W6,
                "fov": binder.DEFAULT_FOV,
                "label_order": "near_to_far",
                "purpose": "bind bay03 (label B)",
            },
            {
                "scene": {"bay11"},
                "pose": W7ish,
                "fov": 130.0,
                "label_order": "far_to_near",
                "purpose": "new pose/lens and swapped letters: identity must follow bay03",
            },
            {
                "scene": {"bay11", "bay03"},
                "pose": W7ish,
                "fov": 130.0,
                "label_order": "far_to_near",
                "purpose": "bay03 really becomes occupied: invalidate, no rebinding",
            },
        ]
    raise ValueError(case)


def _case_verdict(case: str, rounds: list[dict]) -> tuple[str, str]:
    statuses = [item["binding"]["status"] for item in rounds if item.get("binding")]
    bays = [item["binding"]["bay_id"] for item in rounds if item.get("binding")]
    if any(item.get("model_error") for item in rounds):
        return "BLOCKED", "a real model call failed"
    if any(item.get("parse_error") for item in rounds):
        return "PARTIAL", "at least one model answer was not parseable"
    if case == "A":
        ok = statuses == [BindingStatus.BOUND] and bays == ["bay03"]
        return ("PASS" if ok else "FAIL"), f"statuses={statuses} bays={bays}"
    if case == "B":
        ok = statuses == [BindingStatus.AMBIGUOUS]
        return ("PASS" if ok else "FAIL"), f"statuses={statuses}"
    if case == "C":
        ok = (
            statuses
            == [
                BindingStatus.BOUND,
                BindingStatus.TEMPORARILY_NOT_VISIBLE,
                BindingStatus.BOUND,
            ]
            and bays == ["bay03", "bay03", "bay03"]
        )
        return ("PASS" if ok else "FAIL"), f"statuses={statuses} bays={bays}"
    if case == "D":
        ok = (
            statuses
            == [
                BindingStatus.BOUND,
                BindingStatus.BOUND,
                BindingStatus.INVALIDATED,
            ]
            and bays == ["bay03", "bay03", "bay03"]
        )
        return ("PASS" if ok else "FAIL"), f"statuses={statuses} bays={bays}"
    return "FAIL", "unknown case"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--output-dir", default=None)
    parser.add_argument("--cases", default="A,B,C,D")
    parser.add_argument("--max-new-tokens", type=int, default=512)
    parser.add_argument("--timeout", type=float, default=300.0)
    parser.add_argument(
        "--enable-thinking",
        action=argparse.BooleanOptionalAction,
        default=False,
    )
    args = parser.parse_args(argv)
    cases = [item.strip().upper() for item in args.cases.split(",") if item.strip()]
    if not cases or any(case not in {"A", "B", "C", "D"} for case in cases):
        parser.error("--cases must be a subset of A,B,C,D")

    out_root = (
        Path(args.output_dir)
        if args.output_dir
        else REPO_ROOT / "docs" / "evidence" / "cap07a"
    )
    out_root.mkdir(parents=True, exist_ok=True)
    try:
        request = parse_parking_instruction(INSTRUCTION)
    except ValueError as error:
        parser.error(str(error))

    session = None
    summary = {
        "schema": "vln.cap07a.experiments.v1",
        "started_utc": _now(),
        "instruction": INSTRUCTION,
        "request": request.to_metadata(),
        "parking_executed": False,
        "cases": {},
    }
    exit_code = 0
    try:
        session = nav01b.Session(args.host, args.port, str(out_root), map_name=binder.MAP_NAME)
        leftovers = leftover_actors(session.world)
        if leftovers:
            raise SystemExit(
                "world already contains vln_ actors; refusing to run CAP-07A"
            )
        ego = session.spawn_vehicle(
            binder.EGO_ROLE, W6[0], W6[1], W6[2], W6[3]
        )
        session.tick(30)
        backend = ZDTaichuServerBackend(
            max_new_tokens=args.max_new_tokens,
            timeout=args.timeout,
            enable_thinking=bool(args.enable_thinking),
        )
        parked_actors: dict[str, object] = {}

        def set_scene(occupied_bays: set[str]) -> dict:
            for bay in list(parked_actors):
                if bay not in occupied_bays:
                    binder.destroy_actor(session, parked_actors.pop(bay))
            for bay in sorted(occupied_bays):
                if bay not in parked_actors:
                    parked_actors[bay] = binder.spawn_parked_vehicle(session, bay)
            return _truth_occupancy(occupied_bays)

        for case in cases:
            case_dir = out_root / case
            case_dir.mkdir(parents=True, exist_ok=True)
            memory = NavigationTaskMemory(f"cap07a-{case}")
            rounds = []
            prior = None
            specs = _round_specs(case)
            for round_index, spec in enumerate(specs):
                truth = set_scene(spec["scene"])
                pose_meta = teleport_ego(session, ego, spec["pose"])
                round_started = time.monotonic()
                model_error = None
                try:
                    binding, record = binder.run_binding_round(
                        session,
                        ego,
                        request=request,
                        round_index=round_index,
                        prior=prior,
                        backend=backend,
                        out_dir=case_dir,
                        fov=spec["fov"],
                        camera_offset=binder.DEFAULT_CAMERA_OFFSET,
                        camera_pitch=binder.DEFAULT_CAMERA_PITCH,
                        camera_yaw=binder.DEFAULT_CAMERA_YAW,
                        label_order=spec["label_order"],
                        name=f"round_{round_index:02d}",
                    )
                except binder.BindingModelError as error:
                    model_error = str(error)
                    binding = None
                    record = {
                        "round_index": round_index,
                        "model_error": model_error,
                        "binding": None,
                        "parse": None,
                    }
                    _write_json(
                        case_dir / f"round_{round_index:02d}.json", record
                    )
                duration = time.monotonic() - round_started
                item = {
                    "round_index": round_index,
                    "purpose": spec["purpose"],
                    "pose": pose_meta,
                    "scene_truth": truth,
                    "fov": spec["fov"],
                    "label_order": spec["label_order"],
                    "duration_s": round(duration, 3),
                    "model_error": model_error,
                    "parse_error": bool(record.get("parse") and not record["parse"].get("ok")),
                    "binding": None if binding is None else binding.to_metadata(),
                    "recognition": _model_recognition(record, truth),
                }
                rounds.append(item)
                if binding is not None:
                    memory.record_target_binding(binding)
                    prior = binding
                if model_error is not None:
                    break
            verdict, reason = _case_verdict(case, rounds)
            if rounds and rounds[-1].get("binding") is not None:
                _write_json(case_dir / "binding.json", rounds[-1]["binding"])
            if verdict == "BLOCKED":
                exit_code = max(exit_code, 3)
            elif verdict in ("FAIL", "PARTIAL"):
                exit_code = max(exit_code, 2)
            case_record = {
                "case": case,
                "verdict": verdict,
                "reason": reason,
                "rounds": rounds,
                "stm": json.loads(memory.render_context()),
            }
            _write_json(case_dir / "case.json", case_record)
            summary["cases"][case] = {
                "verdict": verdict,
                "reason": reason,
                "statuses": [
                    None if item["binding"] is None else item["binding"]["status"]
                    for item in rounds
                ],
                "bays": [
                    None if item["binding"] is None else item["binding"]["bay_id"]
                    for item in rounds
                ],
                "recognition": [item["recognition"] for item in rounds],
                "duration_s": round(
                    sum(item["duration_s"] for item in rounds), 3
                ),
            }
            print(f"{case}: {verdict} ({reason})", flush=True)
        summary["finished_utc"] = _now()
        _write_json(out_root / "summary.json", summary)
        _write_summary_markdown(out_root / "summary.md", summary)
        return exit_code
    except SystemExit:
        raise
    except Exception as error:  # noqa: BLE001 - report, never hide a setup failure
        summary["fatal_error"] = f"{type(error).__name__}: {error}"
        summary["finished_utc"] = _now()
        _write_json(out_root / "summary.json", summary)
        print(f"FATAL: {summary['fatal_error']}", file=sys.stderr)
        return 4
    finally:
        if session is not None:
            try:
                session.close()
            finally:
                remaining = leftover_actors(session.world)
                if remaining:
                    print(
                        "WARNING: leftover vln_ actors after cleanup: "
                        + ", ".join(str(actor.id) for actor in remaining),
                        file=sys.stderr,
                    )


def _write_summary_markdown(path: Path, summary: dict) -> None:
    lines = [
        "# CAP-07A target-binding experiments",
        "",
        f"- instruction: {summary['instruction']}",
        f"- parking executed: {summary['parking_executed']}",
        f"- started: {summary['started_utc']}",
        f"- finished: {summary.get('finished_utc')}",
        "",
        "| case | verdict | statuses | bays |",
        "|---|---|---|---|",
    ]
    for case, item in summary["cases"].items():
        lines.append(
            f"| {case} | {item['verdict']} | {item['statuses']} | {item['bays']} |"
        )
    lines.append("")
    path.write_text("\n".join(lines), encoding="utf-8")


if __name__ == "__main__":
    sys.exit(main())
