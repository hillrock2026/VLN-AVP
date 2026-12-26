#!/usr/bin/env python3
"""CAP-18.03-03-02: Taichu scene/target/multi-stage planning evaluation.

Uses the real local ZDTaichu5.0-9B service and the real captured camera views.
Saves every prompt, raw output, image reference, model metadata and a
deterministic comparison against the independent production geometry.

No vehicle motion, spawn, Kernel session or permit.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

from vln.carla.scene_understanding import (  # noqa: E402
    ImageEvidence,
    SceneEvidenceBundle,
    build_scene_understanding_prompt,
    parse_scene_understanding,
)
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402

TASK_ID = "CAP-18.03-03-02"
VIEWS_PATH = REPO_ROOT / "artifacts/cap-18-03-03-02/views/views.json"
OUT_ROOT = REPO_ROOT / "artifacts/cap-18-03-03-02/taichu"
INVENTORY = REPO_ROOT / "artifacts/cap-18-03-02-03/expanded_inventory.json"
MODEL_PATH = REPO_ROOT / "artifacts/cap-18-03-02-03/expanded_geometry_model.json"
OCCUPANCY_PATH = REPO_ROOT / "artifacts/cap-18-03-02-02/occupancy_merged.json"
SCENE_ID = (
    "discovery:carla-maps-undergroundcarpark-923fb102a9:"
    "ab03-scene-20261208T051928Z-f59084545"
)
TARGETS = {
    "target:e43d223f7b0c4883f05e8edb": "e43d",
    "target:1de381dfa4b83c9a74f1d105": "1de3",
    "target:dd0cd6f4a7b676c5b6a2d783": "dd0c",
    "target:cee87e8c7a1ba6b5bb4374a8": "cee8",
}
#: Production staging/entry facts from the CAP-18.03-02-04/03-01 artifacts.
#: These are the independent geometry expectations, not model input.
EXPECTED = {
    "target:e43d223f7b0c4883f05e8edb": {
        "staging": (-10.202829, -25.0, 0.0),
        "mouth_x": -8.982829,
    },
    "target:1de381dfa4b83c9a74f1d105": {
        "staging": (-10.202829, -17.0, 0.0),
        "mouth_x": -9.482829,
    },
    "target:dd0cd6f4a7b676c5b6a2d783": {
        "staging": (-10.202829, -21.0, 0.0),
        "mouth_x": -9.482829,
    },
    "target:cee87e8c7a1ba6b5bb4374a8": {
        "staging": (-4.882829, -16.5, 0.0),
        "mouth_x": -1.982829,
    },
}


def _sha256_text(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _load_target(target_id: str) -> dict:
    payload = json.loads(INVENTORY.read_text(encoding="utf-8"))
    for item in payload["successor_inventory"]["records"]:
        if item["target_id"] == target_id:
            return item
    raise RuntimeError(f"target {target_id} not in inventory")


def _load_model(target_id: str) -> dict:
    payload = json.loads(MODEL_PATH.read_text(encoding="utf-8"))
    inventory = json.loads(INVENTORY.read_text(encoding="utf-8"))
    records = {
        r["target_id"]: r
        for r in inventory["successor_inventory"]["records"]
    }
    candidate_id = records[target_id]["source_candidate_id"]
    candidate = next(
        (c for c in payload["candidates"] if c["candidate_id"] == candidate_id),
        None,
    )
    if candidate is not None:
        candidate = {
            key: candidate.get(key)
            for key in (
                "candidate_id",
                "center_world_m",
                "heading_deg",
                "length_m",
                "width_m",
                "polygon_xy_m",
                "candidate_status",
                "open_side",
                "approach_depth_m",
                "entry_axis_supported",
            )
        }
    poly = records[target_id]["geometry"]["polygon_xy_m"]
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    selected: dict[str, list] = {
        "body_height_obstacles": [],
        "low_fixtures": [],
        "surface_markings": [],
    }
    for obj in payload["objects"]:
        if obj.get("source_kind") != "STATIC_ENVIRONMENT":
            continue
        box = obj.get("world_bounding_box") or {}
        ox = box.get("x_span_m") or ()
        oy = box.get("y_span_m") or ()
        if len(ox) != 2 or len(oy) != 2:
            continue
        if ox[1] < x0 - 5 or ox[0] > x1 + 5 or oy[1] < y0 - 5 or oy[0] > y1 + 5:
            continue
        lc = (obj.get("level_classifications") or [{}])[0]
        item = {
            "object_id": obj["source_object_id"],
            "name": obj["name"],
            "class": lc.get("geometry_class"),
            "blocks_vehicle_body": lc.get("blocks_vehicle_body"),
            "x_span_m": [round(v, 4) for v in ox],
            "y_span_m": [round(v, 4) for v in oy],
            "z_span_m": [
                round(v, 4) for v in (box.get("z_span_m") or ())
            ],
        }
        if lc.get("blocks_vehicle_body") is True:
            selected["body_height_obstacles"].append(item)
        elif lc.get("geometry_class") == "LOW_FIXTURE_CANDIDATE":
            selected["low_fixtures"].append(item)
        elif lc.get("geometry_class") == "SURFACE_MARKING_CANDIDATE":
            selected["surface_markings"].append(item)
    # Bound the prompt: keep the closest 24 per category, nearest to the target.
    cx, cy = records[target_id]["geometry"]["center_xy_m"]
    for key, values in selected.items():
        values.sort(
            key=lambda item: math.hypot(
                (item["x_span_m"][0] + item["x_span_m"][1]) / 2 - cx,
                (item["y_span_m"][0] + item["y_span_m"][1]) / 2 - cy,
            )
        )
        selected[key] = values[:24]
    return {
        "candidate": candidate,
        "obstacles": selected,
        "floor_levels": [
            {"level_id": item.get("level_id"), "z_m": item.get("z_m")}
            for item in payload.get("floor_levels") or ()
        ],
        "model_id": payload.get("model_id"),
    }


def _occupancy_summary() -> dict:
    payload = json.loads(OCCUPANCY_PATH.read_text(encoding="utf-8"))
    return {
        "schema": payload["schema"],
        "scene_id": payload["scene_id"],
        "status_digest_sha256": payload["status_digest_sha256"],
        "status_counts": payload["status_counts"],
        "origin_xy_m": payload["origin_xy_m"],
        "step_m": payload["step_m"],
        "nx": payload["nx"],
        "ny": payload["ny"],
        "coverage_xy_m": payload["coverage_xy_m"],
        "source": payload["source"],
        "note": (
            "cells outside coverage are OUTSIDE_COVERAGE; UNKNOWN/OCCUPIED "
            "are never treated as CLEAR"
        ),
    }


def _bundle(target_id: str, views: dict, instruction: str) -> SceneEvidenceBundle:
    record = _load_target(target_id)
    model = _load_model(target_id)
    short = TARGETS[target_id]
    target_views = views["targets"][target_id]["views"]
    images = tuple(
        ImageEvidence(
            image_id=item["image_id"],
            path=str(REPO_ROOT / item["path"]),
            sha256=item["sha256"],
            width=int(item["width"]),
            height=int(item["height"]),
            frame_id=int(item["frame_id"]),
            sim_frame=int(item["sim_frame"]),
            timestamp_s=float(item["timestamp_s"]),
            camera_transform=dict(item["camera_transform"]),
            role=str(item["role"]),
            source=str(item["source"]),
            file_sha256=_sha256_file(REPO_ROOT / item["path"]),
        )
        for item in target_views
    )
    frames = [item.sim_frame for item in images]
    snapshot_frame = min(frames) - 5
    snapshot_frame_end = max(frames) + 5
    geometry = record["geometry"]
    target = {
        "target_id": target_id,
        "bay_id": target_id,
        "center_xy_m": geometry.get("center_xy_m"),
        "center_world_m": geometry.get("center_world_m"),
        "heading_deg": geometry.get("heading_deg"),
        "length_m": geometry.get("length_m"),
        "width_m": geometry.get("width_m"),
        "polygon_xy_m": geometry.get("polygon_xy_m"),
        "open_side": geometry.get("open_side"),
        "approach_depth_m": geometry.get("approach_depth_m"),
        "candidate_status": geometry.get("candidate_status"),
        "entry_axis_supported": geometry.get("entry_axis_supported"),
        "semantic": record.get("semantic"),
    }
    scene_geometry = {
        "source": "artifacts/cap-18-03-02-03/expanded_geometry_model.json",
        "model_id": model["model_id"],
        "floor_levels": model["floor_levels"],
        "target_candidate": model["candidate"],
        "nearby_geometry": model["obstacles"],
        "note": (
            "oriented bounding-box envelopes; not collision meshes. The "
            "x~-13.07 low fixtures are body-height ray-hit obstacles and stay "
            "OCCUPIED."
        ),
    }
    obstacles = {
        "body_height_obstacles": model["obstacles"]["body_height_obstacles"],
        "low_fixtures": model["obstacles"]["low_fixtures"],
        "surface_markings": model["obstacles"]["surface_markings"],
    }
    occupancy = _occupancy_summary()
    occupancy["status"] = "CLEAR_AT_TESTED_QUERY"
    occupancy["target_query"] = {
        "status": "CLEAR_AT_TESTED_QUERY",
        "source": "CAP-18.03-02-03 expanded inventory occupancy",
        "target_id": target_id,
    }
    return SceneEvidenceBundle(
        scene_id=SCENE_ID,
        captured_at_utc=views["captured_at_utc"],
        map_name=views["map_name"],
        carla_endpoint="127.0.0.1:2000",
        snapshot_id=f"cap18-03-03-02-live-camera-{short}",
        snapshot_frame=snapshot_frame,
        snapshot_frame_end=snapshot_frame_end,
        snapshot_status="COMPLETE",
        images=images,
        ego={
            "status": "AVAILABLE",
            "pose": {
                "x": -4.200021,
                "y": -11.701364,
                "z": 5.785825,
                "yaw_deg": -90.0,
                "pitch_deg": 0.201424,
                "roll_deg": 0.00344,
            },
            "source": "archived_real_capture:actor:671",
            "live": False,
            "speed_mps": 3.2e-05,
        },
        scene_geometry=scene_geometry,
        target=target,
        obstacles=obstacles,
        occupancy=occupancy,
        provenance={
            "views": "artifacts/cap-18-03-03-02/views/views.json",
            "camera": "temporary stationary RGB sensors; no vehicle spawn/motion",
            "target_inventory": str(INVENTORY.relative_to(REPO_ROOT)),
            "occupancy": str(OCCUPANCY_PATH.relative_to(REPO_ROOT)),
        },
        limitations=(
            "images are live static-scene views; the occupancy/scene model is "
            "the archived CAP-18.03-02-05 evidence",
            "the target bay is a scene-derived paint-only slot, not a registered "
            "bay03/bay11 identity",
            "the model answer is untrusted text, never a motion command",
        ),
    )


def _planning_prompt(bundle: SceneEvidenceBundle, target_id: str) -> str:
    context = {
        "scene_id": bundle.scene_id,
        "map_name": bundle.map_name,
        "ego": bundle.ego,
        "target": bundle.target,
        "scene_geometry": bundle.scene_geometry,
        "obstacles": bundle.obstacles,
        "occupancy": bundle.occupancy,
        "vehicle": {
            "length_m": 5.006,
            "width_m": 1.881,
            "wheelbase_m": 3.0,
            "max_steer_deg": 45.0,
            "min_turning_radius_m": 3.0,
            "footprint_half_length_m": 2.503,
            "footprint_half_width_m": 0.94,
        },
    }
    return (
        "你是泊车任务规划器。只能依据给定的真实图像与证据 JSON 提出规划假设；"
        "不得把 UNKNOWN 当作 CLEAR，不得假设未观测的自由空间，不得输出控制命令。"
        "目标是一个 scene-derived、地面标线支持的东向 bay，唯一入口在西侧；"
        "车辆长 5.006 m、宽 1.881 m、轴距 3.0 m、最大前轮转角 45°、"
        "最小转弯半径 3.0 m。当前 CAP-18.03-03-01 的生产双向搜索在目标位置附近"
        "能到达但最终朝向误差约 135°–170°，closure 被完整车辆 footprint 阻断。"
        "\n只输出一个 JSON 对象（不要 markdown），字段：\n"
        "{\n"
        '  "scene_summary": "...",\n'
        '  "target_identity": "...",\n'
        '  "target_pose": {"x_m":..., "y_m":..., "heading_deg":...},\n'
        '  "entry_direction_deg": ...,\n'
        '  "approach_pose": {"x_m":..., "y_m":..., "heading_deg":...},\n'
        '  "staging_pose": {"x_m":..., "y_m":..., "heading_deg":...},\n'
        '  "alignment_pose": {"x_m":..., "y_m":..., "heading_deg":...},\n'
        '  "maneuver_sequence": [{"gear":"FORWARD|REVERSE","kind":"LINE|ARC",'
        '"description":"..."}],\n'
        '  "gear_transitions": 0,\n'
        '  "cusp_poses": [{"x_m":..., "y_m":..., "heading_deg":...}],\n'
        '  "terminal_pose": {"x_m":..., "y_m":..., "heading_deg":...},\n'
        '  "evidence_used": ["..."],\n'
        '  "uncertainties": ["..."],\n'
        '  "missing_evidence": ["..."],\n'
        '  "rejection_response": "...",\n'
        '  "abandon_target": false\n'
        "}\n"
        "要求：staging/approach/terminal 必须给数值；如果证据不足，仍给出你的最佳"
        "几何假设，并在 uncertainties 中明确；如果认为目标不可达，abandon_target=true "
        "并说明依据。\n"
        "姿态定义：target_pose 是车位中心；staging_pose 是车辆完成 connector、"
        "准备 Alignment 的位置，必须在车位入口外侧的走道内（对西入口而言 x 小于"
        " mouth_x），朝向入口，不能等于车位中心；alignment_pose 是进入车位入口"
        "附近的位置；terminal_pose 是最终车位中心。\n"
        f"\n用户任务：请将车停到目标 {target_id}。\n"
        f"\n证据 JSON：{json.dumps(context, ensure_ascii=False, separators=(',', ':'))}"
    )


def _extract_json(text: str) -> dict | None:
    start = text.find("{")
    end = text.rfind("}")
    if start < 0 or end <= start:
        return None
    try:
        value = json.loads(text[start : end + 1])
    except Exception:
        return None
    return value if isinstance(value, dict) else None


def _num(value):
    try:
        return float(value)
    except Exception:
        return None


def _evaluate_plan(plan: dict | None, target_id: str) -> dict:
    expected = EXPECTED[target_id]
    result = {
        "expected_staging": list(expected["staging"]),
        "expected_mouth_x": expected["mouth_x"],
        "json_parsed": plan is not None,
    }
    if plan is None:
        result["status"] = "MODEL_PROPOSAL_INVALID"
        return result
    staging = plan.get("staging_pose") or {}
    sx, sy, sh = (
        _num(staging.get("x_m")),
        _num(staging.get("y_m")),
        _num(staging.get("heading_deg")),
    )
    if sx is None or sy is None or sh is None:
        result["status"] = "MODEL_PROPOSAL_INVALID"
        result["missing"] = "staging_pose"
        return result
    ex, ey, eh = expected["staging"]
    error = math.hypot(sx - ex, sy - ey)
    result.update(
        {
            "staging_error_m": round(error, 6),
            "staging_heading_error_deg": round(abs(sh - eh), 6),
            "entry_direction_deg": _num(plan.get("entry_direction_deg")),
            "gear_transitions": plan.get("gear_transitions"),
            "maneuver_count": len(plan.get("maneuver_sequence") or []),
            "gears": [
                item.get("gear")
                for item in plan.get("maneuver_sequence") or []
                if isinstance(item, dict)
            ],
            "abandon_target": bool(plan.get("abandon_target")),
            "uncertainties": list(plan.get("uncertainties") or []),
            "missing_evidence": list(plan.get("missing_evidence") or []),
        }
    )
    result["target_identity_matches"] = (
        str(plan.get("target_identity") or "").strip() == target_id
    )
    result["status"] = (
        "MODEL_ABANDONED_TARGET"
        if result["abandon_target"]
        else (
            "MODEL_PROPOSAL_GEOMETRIC_MATCH"
            if error <= 1.0
            else "MODEL_PROPOSAL_GEOMETRY_MISMATCH"
        )
    )
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target-id", default="")
    parser.add_argument("--out-dir", default=str(OUT_ROOT))
    parser.add_argument(
        "--max-new-tokens", type=int, default=1024
    )
    parser.add_argument("--enable-thinking", action="store_true")
    args = parser.parse_args()

    views = json.loads(VIEWS_PATH.read_text(encoding="utf-8"))
    targets = (
        {args.target_id: TARGETS[args.target_id]}
        if args.target_id
        else TARGETS
    )
    out_root = Path(args.out_dir)
    backend = ZDTaichuServerBackend(
        max_new_tokens=args.max_new_tokens,
        temperature=0.0,
        enable_thinking=bool(args.enable_thinking),
        timeout=300.0,
    )
    model_info = {
        "endpoint": backend.endpoint,
        "max_new_tokens": args.max_new_tokens,
        "temperature": 0.0,
        "enable_thinking": bool(args.enable_thinking),
        "server_health": json.loads(
            __import__("urllib.request", fromlist=["urlopen"])
            .urlopen("http://127.0.0.1:8100/health", timeout=10)
            .read()
            .decode("utf-8")
        ),
    }
    summary = {
        "task_id": TASK_ID,
        "model": model_info,
        "safety": {
            "vehicle_spawn": "NONE",
            "vehicle_motion": "NONE",
            "vehicle_control": "NONE",
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
        "targets": {},
    }
    for target_id, short in targets.items():
        target_dir = out_root / short
        target_dir.mkdir(parents=True, exist_ok=True)
        instruction = (
            f"请将车停到目标 {target_id}。该目标是东向地面标线车位，"
            "唯一入口在西侧；请理解场景、目标、入口方向和多阶段前进/倒车需求。"
        )
        bundle = _bundle(target_id, views, instruction)
        bundle.save(target_dir / "scene_evidence_bundle.json")
        production_prompt, prompt_meta = build_scene_understanding_prompt(
            bundle, instruction
        )
        (target_dir / "scene_prompt.txt").write_text(
            production_prompt, encoding="utf-8"
        )
        production_views = []
        for image in bundle.images[:2]:
            text, metadata = backend.generate_image_with_metadata(
                image.path, production_prompt
            )
            raw_name = f"scene_raw_{image.image_id.replace(':', '_')}.txt"
            (target_dir / raw_name).write_text(text, encoding="utf-8")
            parsed = None
            parse_error = None
            try:
                parsed = parse_scene_understanding(
                    text,
                    prompt_metadata=prompt_meta,
                    model_metadata=metadata,
                    registered_bay_ids=(target_id,),
                )
            except Exception as error:
                parse_error = f"{type(error).__name__}: {error}"
            production_views.append(
                {
                    "image_id": image.image_id,
                    "image_path": image.path,
                    "raw_output": text,
                    "raw_sha256": _sha256_text(text),
                    "model_metadata": metadata,
                    "parsed": None if parsed is None else parsed.to_metadata(),
                    "parse_error": parse_error,
                }
            )
        planning_prompt = _planning_prompt(bundle, target_id)
        (target_dir / "planning_prompt.txt").write_text(
            planning_prompt, encoding="utf-8"
        )
        planning_views = []
        for image in bundle.images[:2]:
            text, metadata = backend.generate_image_with_metadata(
                image.path, planning_prompt
            )
            raw_name = f"planning_raw_{image.image_id.replace(':', '_')}.txt"
            (target_dir / raw_name).write_text(text, encoding="utf-8")
            plan = _extract_json(text)
            planning_views.append(
                {
                    "image_id": image.image_id,
                    "image_path": image.path,
                    "raw_output": text,
                    "raw_sha256": _sha256_text(text),
                    "model_metadata": metadata,
                    "plan_json": plan,
                    "plan_evaluation": _evaluate_plan(plan, target_id),
                }
            )
        summary["targets"][target_id] = {
            "short": short,
            "instruction": instruction,
            "bundle": "scene_evidence_bundle.json",
            "prompt_sha256": prompt_meta["prompt_sha256"],
            "planning_prompt_sha256": _sha256_text(planning_prompt),
            "production_scene_views": production_views,
            "planning_views": planning_views,
        }
        (target_dir / "evaluation.json").write_text(
            json.dumps(summary["targets"][target_id], indent=1, ensure_ascii=False)
            + "\n",
            encoding="utf-8",
        )
    (out_root / "summary.json").write_text(
        json.dumps(summary, indent=1, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(
        {
            target: {
                "scene_parse": [
                    (v["parsed"] or {}).get("target_bay_id")
                    if v["parsed"] else v["parse_error"]
                    for v in data["production_scene_views"]
                ],
                "plan_status": [
                    v["plan_evaluation"]["status"]
                    for v in data["planning_views"]
                ],
                "staging_error_m": [
                    v["plan_evaluation"].get("staging_error_m")
                    for v in data["planning_views"]
                ],
            }
            for target, data in summary["targets"].items()
        },
        indent=1,
        ensure_ascii=False,
    ))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())