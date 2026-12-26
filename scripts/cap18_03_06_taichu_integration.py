#!/usr/bin/env python3
"""CAP-18.03-06: real Taichu task understanding on the constructed scene.

Consumes the saved Phase 2 runtime inputs (real snapshot/model/occupancy/
RuntimeSceneState), sends the production task-understanding prompt to the
already-running Taichu service, applies the deterministic decision guard and
performs the real observation the model requested.

Model output never creates a pose, route, gear sequence, Kernel session or
motion.  The only side effects are real, read-only camera frames.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import threading
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from vln.carla.auto_task_understanding import (  # noqa: E402
    build_task_understanding_prompt,
    taichu_text_generator,
    understand_parking_task,
)
from vln.carla.runtime_scene_state import runtime_scene_state_from_metadata  # noqa: E402
from vln.carla.scene_constraints import extract_scene_constraints  # noqa: E402
from vln.carla.scene_geometry import scene_geometry_from_metadata  # noqa: E402
from vln.carla.task_decision_guard import (  # noqa: E402
    production_decision,
    unprompted_floor_selection,
)
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402

TASK_ID = "CAP-18.03-06-TAICHU"
DEFAULT_INPUTS = REPO_ROOT / "artifacts/cap-18-03-06/phase2/runtime_inputs.json"
DEFAULT_OUT = REPO_ROOT / "artifacts/cap-18-03-06/phase2"
INSTRUCTION = "请把车停到东侧这排靠近后墙的空车位，避免选择占用情况不明的车位。"
VIEW_SPECS = (
    ("bay_front", (-6.0, -17.0, 7.3), (-10.0, 0.0, 0.0), "rgb"),
    ("bay_high", (-3.5, -17.0, 7.6), (-30.0, 0.0, 0.0), "rgb"),
    ("bay_front_depth", (-6.0, -17.0, 7.3), (-10.0, 0.0, 0.0), "depth"),
    ("bay_high_semantic", (-3.5, -17.0, 7.6), (-30.0, 0.0, 0.0), "semantic"),
)


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def capture(world, carla_module, blueprint_id: str, location, rotation, path: Path):
    bp = world.get_blueprint_library().find(blueprint_id)
    if blueprint_id.endswith(("rgb", "depth", "semantic_segmentation")):
        bp.set_attribute("image_size_x", "960")
        bp.set_attribute("image_size_y", "540")
        bp.set_attribute("fov", "95")
    camera = world.spawn_actor(
        bp,
        carla_module.Transform(
            carla_module.Location(*location), carla_module.Rotation(*rotation)
        ),
    )
    holder: dict = {}
    event = threading.Event()

    def on_image(image):
        if holder:
            return
        holder["image"] = image
        event.set()

    try:
        camera.listen(on_image)
        if not event.wait(timeout=15.0):
            raise RuntimeError(f"no frame for {blueprint_id}")
        image = holder["image"]
        image.save_to_disk(str(path))
        return {
            "sensor": blueprint_id,
            "file": str(path.relative_to(REPO_ROOT)),
            "sha256": sha256(path),
            "frame": int(image.frame),
            "width": int(image.width),
            "height": int(image.height),
            "camera": {"location_m": list(location), "rotation_deg": list(rotation)},
        }
    finally:
        try:
            camera.stop()
        except Exception:
            pass
        try:
            camera.destroy()
        except Exception:
            pass


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inputs", default=str(DEFAULT_INPUTS))
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
    parser.add_argument("--instruction", default=INSTRUCTION)
    parser.add_argument("--base-url", default="http://127.0.0.1:8100")
    parser.add_argument("--skip-reobserve", action="store_true")
    args = parser.parse_args()

    out_dir = Path(args.out_dir).resolve()
    inputs = json.loads(Path(args.inputs).read_text(encoding="utf-8"))
    model = scene_geometry_from_metadata(inputs["model"])
    runtime = runtime_scene_state_from_metadata(inputs["runtime"])
    constraints = extract_scene_constraints(
        model, scene_id=runtime.runtime_scene_id
    )
    backend = ZDTaichuServerBackend(
        base_url=args.base_url,
        timeout=300.0,
        max_new_tokens=2048,
        temperature=0.0,
        enable_thinking=False,
    )
    prompt, prompt_meta = build_task_understanding_prompt(
        args.instruction,
        constraints,
        runtime,
        vehicle_dimensions_m=(5.006, 1.881),
        max_candidates=48,
    )
    (out_dir / "prompt.txt").write_text(prompt, encoding="utf-8")
    started = utc_now()
    task = understand_parking_task(
        args.instruction,
        constraints,
        runtime,
        generate=taichu_text_generator(backend),
        vehicle_dimensions_m=(5.006, 1.881),
        max_prompt_candidates=48,
        task_id=f"{TASK_ID}-{int(time.time())}",
        source_paths={"prompt": "prompt.txt", "runtime_inputs": args.inputs},
    )
    raw = task.raw_model_output or ""
    (out_dir / "raw_response.txt").write_text(raw, encoding="utf-8")
    task.save(out_dir / "parking_task.json")

    floor_conflict = unprompted_floor_selection(args.instruction, task)
    conflicts = [floor_conflict] if floor_conflict else []
    decision = production_decision(task, conflicts)
    understanding = task.model_understanding
    guard = {
        "instruction": args.instruction,
        "model_decision": None if understanding is None else understanding.decision,
        "model_target_selection": task.filters.target_selection,
        "model_floor_requirement": task.filters.floor_requirement,
        "model_area_intent": None if understanding is None else understanding.area_intent,
        "conflicts": conflicts,
        "production_decision": decision,
        "runtime_valid": runtime.is_valid_runtime_state,
        "runtime_status": runtime.association_status,
        "grounding_status": task.grounding_status,
        "grounding_readiness": task.grounding_readiness,
        "planning_readiness": task.planning_readiness,
        "eligible_candidate_count": len(task.eligible_candidate_keys),
        "candidate_eligibility_counts": task.to_metadata().get("candidate_eligibility_counts"),
        "missing_evidence": list(task.missing_evidence),
        "taichu_called": task.taichu_called,
        "model_duration_ms": task.model_duration_ms,
    }
    write_json(out_dir / "guard.json", guard)

    reobservation = None
    if decision == "REQUEST_OBSERVATION" and not args.skip_reobserve:
        import carla  # noqa: PLC0415

        client = carla.Client("127.0.0.1", 2000)
        client.set_timeout(30.0)
        world = client.get_world()
        before = len(world.get_actors())
        records = []
        try:
            for name, location, rotation, kind in VIEW_SPECS:
                path = out_dir / "reobservation" / f"{name}.png"
                path.parent.mkdir(parents=True, exist_ok=True)
                blueprint = {
                    "rgb": "sensor.camera.rgb",
                    "depth": "sensor.camera.depth",
                    "semantic": "sensor.camera.semantic_segmentation",
                }[kind]
                record = capture(
                    world, carla, blueprint, location, rotation, path
                )
                record["view_id"] = name
                records.append(record)
        finally:
            try:
                world.wait_for_tick(2.0)
            except Exception:
                pass
        reobservation = {
            "requested_by_model": True,
            "reason": "model decision REQUEST_OBSERVATION",
            "views": records,
            "actors_before": before,
            "actors_after": len(world.get_actors()),
            "note": (
                "read-only camera frames; no ego, throttle, steer, brake, "
                "Kernel session, permit or parking.move"
            ),
        }
        write_json(out_dir / "reobservation.json", reobservation)

    result = {
        "task_id": TASK_ID,
        "started_utc": started,
        "finished_utc": utc_now(),
        "scene_id": runtime.runtime_scene_id,
        "instruction": args.instruction,
        "prompt_chars": len(prompt),
        "prompt_sha256": prompt_meta["prompt_sha256"],
        "raw_response_sha256": hashlib.sha256(raw.encode("utf-8")).hexdigest(),
        "guard": guard,
        "reobservation": reobservation,
        "status": {
            "TAICHU_PRODUCTION_INTEGRATED": True,
            "MODEL_DECISION": guard["model_decision"],
            "PRODUCTION_DECISION": decision,
            "REOBSERVATION_PERFORMED": bool(reobservation),
            "TARGET_BINDING": "NONE",
            "ROUTE_FEASIBLE": "NOT_EVALUATED",
            "SKILLGRAPH_VALIDATED": "NO",
            "EXECUTION_READY": "NO",
            "REAL_CARLA_EXECUTED": "NO",
            "PARKING_COMPLETED": "NO",
        },
        "safety": {
            "vehicle_motion": "NONE",
            "ego_spawned": False,
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
    }
    write_json(out_dir / "result.json", result)
    _write_report(out_dir, result)
    print(json.dumps(result["status"], indent=1, ensure_ascii=False))
    return 0


def _write_report(out_dir: Path, result: dict) -> None:
    guard = result["guard"]
    lines = [
        "# CAP-18.03-06 — Taichu production task understanding",
        "",
        f"- scene: `{result['scene_id']}`",
        f"- instruction: `{result['instruction']}`",
        f"- runtime valid: `{guard['runtime_valid']}` (`{guard['runtime_status']}`)",
        "",
        "## Model output",
        "",
        f"- decision: `{guard['model_decision']}`",
        f"- target selection: `{guard['model_target_selection']}`",
        f"- floor requirement: `{guard['model_floor_requirement']}`",
        f"- area intent: `{guard['model_area_intent']}`",
        f"- raw response: `raw_response.txt`",
        "",
        "## Deterministic guard",
        "",
        f"- conflicts: `{guard['conflicts']}`",
        f"- production decision: `{guard['production_decision']}`",
        f"- grounding: `{guard['grounding_status']}` / `{guard['grounding_readiness']}`",
        f"- planning: `{guard['planning_readiness']}`",
        f"- eligible candidates: `{guard['eligible_candidate_count']}`",
        f"- missing evidence: `{guard['missing_evidence']}`",
        "",
        "## Reobservation",
        "",
    ]
    if result["reobservation"]:
        for view in result["reobservation"]["views"]:
            lines.append(
                f"- `{view['view_id']}`: `{view['file']}` frame {view['frame']} "
                f"sha256 `{view['sha256']}`"
            )
    else:
        lines.append("- none")
    lines += [
        "",
        "## Safety",
        "",
        "- no ego spawn, throttle, steer, brake, Kernel session, permit or",
        "  `parking.move`; the reobservation is read-only camera capture.",
        "",
    ]
    (out_dir / "REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    raise SystemExit(main())