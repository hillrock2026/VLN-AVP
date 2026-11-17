"""LEARN-03: build and validate the first Occupancy SFT dataset.

The canonical samples and their CARLA-derived labels already exist in
``docs/learning/learn-01-occupancy-v1``.  LEARN-02 adds the physical-scene
isolation roles in ``docs/learning/learn-02-occupancy-sft-r1``.  This module
turns those two read-only artifacts into a versioned LEARN-03 dataset:

* canonical records keep the complete LEARN-01 sample and add a ``learn03``
  block (split role, scene family, camera id, evidence references, exclusion);
* only ``OCCUPANCY_SFT`` samples with a reliable CARLA target label become
  model-ready examples;
* the LEARN-02 role assignment is mapped onto ``train`` / ``validation`` /
  ``test`` without adding or dropping samples;
* the model-ready target is a strict JSON object derived only from CARLA
  geometry, never from the historical model prediction.

No source dataset, evidence file or CARLA runtime is modified.
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
from collections import Counter, defaultdict
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence

from .occupancy_schema import OCCUPANCY_LABELS, validate_sample
from .r1_manifest import scene_group, sha256_file

DATASET_ID = "learn03-occupancy-sft-v1"
DATASET_SCHEMA = "vln.learn03.occupancy_sft.v1"
SOURCE_DATASET_ID = "learn01-occupancy-v1"
SPLIT_SOURCE_ID = "learn02-occupancy-sft-r1"
MODEL_RESPONSE_FORMAT = "occupancy_json_v1"

ROLE_TRAIN = "train"
ROLE_VALIDATION = "validation"
ROLE_SAME_SCENE_TEST = "same_scene_test"
ROLE_CROSS_SCENE_TEST = "cross_scene_test"
ROLE_ORDER = (
    ROLE_TRAIN,
    ROLE_VALIDATION,
    ROLE_SAME_SCENE_TEST,
    ROLE_CROSS_SCENE_TEST,
)
ROLE_TO_SPLIT = {
    ROLE_TRAIN: "train",
    ROLE_VALIDATION: "validation",
    ROLE_SAME_SCENE_TEST: "test",
    ROLE_CROSS_SCENE_TEST: "test",
}
SPLIT_ORDER = ("train", "validation", "test")

_REQUIRED_PROVENANCE = (
    "episode_id",
    "source_record_path",
    "source_frame_ids",
    "image_path",
    "image_sha256",
    "image_hash_status",
    "prompt",
)
_REQUIRED_OBSERVATION = (
    "camera_world_position",
    "camera_yaw_pitch_roll",
    "camera_fov_deg",
    "image_width",
    "image_height",
    "target_bay_id",
    "target_slot_node_id",
    "target_ground_polygon_world",
    "occlusion_information",
)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _load_jsonl(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    with path.open("r", encoding="utf-8") as handle:
        for line in handle:
            text = line.strip()
            if text:
                value = json.loads(text)
                if not isinstance(value, dict):
                    raise ValueError(f"{path}: non-object JSON line")
                rows.append(value)
    return rows


def _write_jsonl(path: Path, rows: Iterable[Mapping[str, Any]]) -> int:
    path.parent.mkdir(parents=True, exist_ok=True)
    count = 0
    with path.open("w", encoding="utf-8") as handle:
        for row in rows:
            handle.write(json.dumps(row, ensure_ascii=False, sort_keys=True) + "\n")
            count += 1
    return count


def _write_json(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(value, ensure_ascii=False, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _finite(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def _image_dimensions(path: Path) -> list[int] | None:
    try:
        from PIL import Image

        with Image.open(path) as image:
            image.load()
            return [int(image.width), int(image.height)]
    except Exception:
        return None


def _centered_crop_fits(bbox: Any, width: int, height: int) -> bool | None:
    if not (isinstance(bbox, (list, tuple)) and len(bbox) == 4):
        return None
    try:
        box_width = float(bbox[2]) - float(bbox[0])
        box_height = float(bbox[3]) - float(bbox[1])
    except (TypeError, ValueError):
        return None
    return box_width <= width and box_height <= height


def _collect_frame_ids(value: Any, *, key: str = "") -> set[int]:
    result: set[int] = set()
    if isinstance(value, Mapping):
        for name, item in value.items():
            lowered = str(name).lower()
            if "frame" in lowered and isinstance(item, (int, float)) and not isinstance(item, bool):
                result.add(int(item))
            result.update(_collect_frame_ids(item, key=lowered))
    elif isinstance(value, list):
        for item in value:
            result.update(_collect_frame_ids(item, key=key))
    return result


def _find_camera(value: Any) -> dict[str, Any] | None:
    if isinstance(value, Mapping):
        if "actor_id" in value and ("image_frame" in value or "world_transform" in value):
            return dict(value)
        for item in value.values():
            found = _find_camera(item)
            if found is not None:
                return found
    elif isinstance(value, list):
        for item in value:
            found = _find_camera(item)
            if found is not None:
                return found
    return None


def _source_record(repo_root: Path, sample: Mapping[str, Any]) -> tuple[dict[str, Any] | None, str]:
    rel = str(sample.get("provenance", {}).get("source_record_path") or "")
    if not rel:
        return None, "MISSING_PATH"
    path = repo_root / rel
    if not path.is_file():
        return None, "MISSING_FILE"
    try:
        value = _read_json(path)
    except (OSError, json.JSONDecodeError):
        return None, "UNREADABLE"
    if not isinstance(value, dict):
        return None, "NOT_OBJECT"
    return value, "OK"


def _camera_metadata(repo_root: Path, sample: Mapping[str, Any]) -> dict[str, Any]:
    record, status = _source_record(repo_root, sample)
    camera = _find_camera(record) if record is not None else None
    source_frames = {int(v) for v in sample.get("provenance", {}).get("source_frame_ids", [])}
    record_frames = _collect_frame_ids(record) if record is not None else set()
    frame_binding = (
        "MATCH"
        if source_frames and record_frames and source_frames & record_frames
        else ("UNKNOWN" if record is None else "MISMATCH")
    )
    return {
        "source_record_status": status,
        "source_record_frame_ids": sorted(record_frames),
        "frame_binding": frame_binding,
        "camera_id": None if camera is None else camera.get("actor_id"),
        "camera_role_name": None if camera is None else camera.get("role_name"),
        "camera_image_frame": None if camera is None else camera.get("image_frame"),
        "volume_bbox": None if record is None else record.get("volume_bbox"),
    }


def _target_entry(sample: Mapping[str, Any]) -> Mapping[str, Any] | None:
    targets = sample.get("targets") or []
    target_bay = sample.get("observation", {}).get("target_bay_id")
    for entry in targets:
        if entry.get("role") == "REQUESTED_TARGET" and entry.get("bay_id") == target_bay:
            return entry
    for entry in targets:
        if entry.get("role") == "REQUESTED_TARGET":
            return entry
    for entry in targets:
        if entry.get("bay_id") == target_bay:
            return entry
    return None


def _labelled_candidates(sample: Mapping[str, Any]) -> list[Mapping[str, Any]]:
    return [
        entry
        for entry in sample.get("targets") or []
        if entry.get("label")
    ]


def _occupancy_class(ratio: Any) -> str:
    if ratio is None or not _finite(ratio):
        return "UNKNOWN"
    if float(ratio) <= 0.0:
        return "NONE"
    return "PARTIAL"


def _visibility_class(gate: Any) -> str:
    if gate == "VISIBLE":
        return "VISIBLE"
    if gate in {"OCCLUDED", "NOT_OBSERVABLE", "NOT_FULLY_VISIBLE", "IMAGE_QUALITY_FAIL", "DEGRADED"}:
        return "OCCLUDED"
    return "UNKNOWN"


def _uncertainty(confidence: Any) -> str:
    return {"HIGH": "LOW", "MEDIUM": "MEDIUM", "LOW": "HIGH"}.get(
        str(confidence), "UNKNOWN"
    )


def build_structured_target(sample: Mapping[str, Any]) -> dict[str, Any] | None:
    entry = _target_entry(sample)
    if entry is None:
        return None
    gt = entry.get("gt") or {}
    occupancy = gt.get("gt_occupancy")
    if occupancy not in ("VACANT", "OCCUPIED"):
        return None
    observation = entry.get("observation") or {}
    top_gt = sample.get("carla_ground_truth") or {}
    observation_top = sample.get("observation") or {}
    bay_id = str(entry.get("bay_id") or observation_top.get("target_bay_id") or "")
    slot_id = str(entry.get("slot_node_id") or observation_top.get("target_slot_node_id") or "")
    frame_id = top_gt.get("gt_frame_id") or observation_top.get("camera_image_frame")
    intersections = gt.get("occupant_intersections") or []
    intrusion = gt.get("recorded_max_intrusion")
    if intrusion is None:
        intrusion = gt.get("reconstructed_max_intrusion")
    if occupancy == "VACANT":
        summary = (
            f"CARLA 在第 {frame_id} 帧记录的非自车 footprint 未与目标车位多边形相交；"
            "目标区域可见，可作为空闲证据。"
        )
    else:
        summary = (
            f"CARLA 在第 {frame_id} 帧记录到 {len(intersections)} 个非自车 footprint "
            "与目标车位多边形相交，目标车位被占用。"
        )
    visibility = _visibility_class(observation.get("visibility_gate"))
    occlusion = _occupancy_class(observation.get("critical_occluded_ratio"))
    confidence = str(gt.get("gt_label_confidence") or "NONE")
    candidate_states = []
    for candidate in _labelled_candidates(sample):
        candidate_gt = candidate.get("gt") or {}
        candidate_obs = candidate.get("observation") or {}
        candidate_states.append(
            {
                "label": candidate.get("label"),
                "bay_id": candidate.get("bay_id"),
                "slot_node_id": candidate.get("slot_node_id"),
                "occupancy_state": candidate_gt.get("gt_occupancy"),
                "visibility": _visibility_class(candidate_obs.get("visibility_gate")),
                "all_in_frame": candidate_obs.get("all_in_frame"),
                "critical_occluded_ratio": candidate_obs.get("critical_occluded_ratio"),
            }
        )
    return {
        "target_slot_identity": f"{bay_id}/{slot_id}",
        "target_bay_id": bay_id,
        "target_slot_node_id": slot_id,
        "occupancy_state": occupancy,
        "evidence_summary": summary,
        "confidence": confidence,
        "uncertainty": _uncertainty(confidence),
        "supporting_evidence": [
            {
                "kind": "carla_ground_truth",
                "frame_id": frame_id,
                "label_provenance": gt.get("gt_label_provenance")
                or top_gt.get("gt_label_provenance"),
                "obstacle_relation": gt.get("gt_obstacle_relation"),
                "occupant_actor_ids": gt.get("occupant_actor_ids") or [],
                "intersections": intersections,
                "recorded_max_intrusion": intrusion,
            },
            {
                "kind": "visibility",
                "gate": observation.get("visibility_gate"),
                "all_in_frame": observation.get("all_in_frame"),
                "critical_occluded_ratio": observation.get("critical_occluded_ratio"),
                "occluder_unknown": observation.get("occluder_unknown"),
            },
            {
                "kind": "production_evidence",
                "status": (sample.get("learning", {}).get("aux_labels") or {}).get(
                    "production_evidence_status"
                ),
                "reasons": (sample.get("learning", {}).get("aux_labels") or {}).get(
                    "production_evidence_reasons"
                )
                or [],
            },
            {
                "kind": "image",
                "path": sample["provenance"]["image_path"],
                "sha256": sample["provenance"]["image_sha256"],
            },
        ],
        "visibility": visibility,
        "occlusion": occlusion,
        "candidate_states": candidate_states,
        "annotation_source": "CARLA_GEOMETRY",
        "annotation_confidence": confidence,
    }


def _structured_prompt(sample: Mapping[str, Any]) -> str:
    observation = sample.get("observation") or {}
    provenance = sample.get("provenance") or {}
    instruction = str(
        (provenance.get("scenario_config") or {}).get("instruction")
        or "请将车辆停入空闲车位"
    )
    bay = str(observation.get("target_bay_id") or "")
    slot = str(observation.get("target_slot_node_id") or "")
    candidates = [
        f"{entry.get('label')}={entry.get('bay_id')}"
        for entry in _labelled_candidates(sample)
    ]
    candidate_text = "、".join(candidates) if candidates else "无"
    return (
        "请只依据这张停车场图像作答，不要推测画面之外的信息。\n"
        f"本次任务：{instruction}\n"
        f"目标车位：{bay}/{slot}\n"
        f"候选车位：{candidate_text}\n"
        "请输出一个 JSON 对象，且只输出 JSON，不要输出其他内容。字段必须为：\n"
        "target_slot_identity、target_bay_id、target_slot_node_id、occupancy_state、"
        "evidence_summary、confidence、uncertainty、supporting_evidence、visibility、"
        "occlusion、candidate_states。\n"
        "occupancy_state 只能是 VACANT、OCCUPIED、UNKNOWN、INVALID；"
        "confidence 只能是 HIGH、MEDIUM、LOW、NONE；"
        "visibility 只能是 VISIBLE、OCCLUDED、UNKNOWN；"
        "occlusion 只能是 NONE、PARTIAL、FULL、UNKNOWN。\n"
        "candidate_states 是对象数组，每项包含 label、bay_id、occupancy_state。\n"
        "不要输出坐标猜测、车位编号猜测或图像之外的结论。"
    )


def _production_block(sample: Mapping[str, Any]) -> dict[str, Any]:
    sft = (sample.get("learning") or {}).get("sft") or {}
    return {
        "format": sft.get("format"),
        "prompt": sft.get("prompt"),
        "target": sft.get("target"),
    }


def _model_messages(sample: Mapping[str, Any], prompt: str, target: Mapping[str, Any]) -> list[dict]:
    provenance = sample["provenance"]
    return [
        {
            "role": "user",
            "content": [
                {
                    "type": "image",
                    "image": provenance["image_path"],
                    "sha256": provenance["image_sha256"],
                },
                {"type": "text", "text": prompt},
            ],
        },
        {
            "role": "assistant",
            "content": [
                {
                    "type": "text",
                    "text": json.dumps(
                        target, ensure_ascii=False, sort_keys=True, separators=(",", ":")
                    ),
                }
            ],
        },
    ]


def _learn03_block(
    sample: Mapping[str, Any],
    *,
    role: str | None,
    group: str,
    start: str,
    camera: Mapping[str, Any],
    structured: Mapping[str, Any] | None,
    image_dimensions: list[int] | None,
) -> dict[str, Any]:
    learning = sample.get("learning") or {}
    provenance = sample.get("provenance") or {}
    observation = sample.get("observation") or {}
    gt = sample.get("carla_ground_truth") or {}
    entry = _target_entry(sample) or {}
    split = ROLE_TO_SPLIT.get(role or "", "unsplit")
    split_role = role or (
        "analysis" if learning.get("train_eligibility") != "EXCLUDED" else "excluded"
    )
    reasons = list(learning.get("exclusion_reason") or [])
    if not structured and not reasons:
        reasons = ["not_sft_eligible"]
    target_slot = (
        f"{observation.get('target_bay_id')}/{observation.get('target_slot_node_id')}"
        if observation.get("target_bay_id")
        else None
    )
    camera_dims = [observation.get("image_width"), observation.get("image_height")]
    actual_dims = image_dimensions or camera_dims
    derived_crop = actual_dims != camera_dims
    volume_bbox = camera.get("volume_bbox")
    crop_fits = (
        _centered_crop_fits(volume_bbox, actual_dims[0], actual_dims[1])
        if derived_crop and all(isinstance(v, int) for v in actual_dims)
        else None
    )
    return {
        "schema": DATASET_SCHEMA,
        "dataset_id": DATASET_ID,
        "source_dataset_id": SOURCE_DATASET_ID,
        "source_sample_id": sample.get("sample_id"),
        "split": split,
        "split_role": split_role,
        "source_split": learning.get("split"),
        "scene_family": learning.get("split_group_id"),
        "scene_group": group,
        "start_node": start,
        "camera_id": camera.get("camera_id"),
        "camera_role_name": camera.get("camera_role_name"),
        "camera_image_frame": camera.get("camera_image_frame"),
        "source_record_status": camera.get("source_record_status"),
        "frame_binding": camera.get("frame_binding"),
        "target_slot_identity": target_slot,
        "target_bay_id": observation.get("target_bay_id"),
        "target_slot_node_id": observation.get("target_slot_node_id"),
        "occupancy_ground_truth": gt.get("gt_occupancy"),
        "annotation_source": gt.get("gt_label_provenance"),
        "annotation_confidence": gt.get("gt_label_confidence"),
        "image_dimensions": actual_dims,
        "camera_frame_dimensions": camera_dims,
        "model_input_is_derived_crop": derived_crop,
        "image_space_alignment": (
            "DERIVED_CROP_CENTERED_ON_VOLUME_BBOX" if derived_crop else "FULL_FRAME"
        ),
        "volume_bbox": volume_bbox,
        "target_region_fits_crop_dimensions": crop_fits,
        "visibility": _visibility_class((entry.get("observation") or {}).get("visibility_gate")),
        "occlusion": _occupancy_class(
            (entry.get("observation") or {}).get("critical_occluded_ratio")
        ),
        "evidence_refs": {
            "source_record_path": provenance.get("source_record_path"),
            "image_path": provenance.get("image_path"),
            "image_sha256": provenance.get("image_sha256"),
            "raw_image_path": provenance.get("raw_image_path"),
            "raw_image_sha256": provenance.get("raw_image_sha256"),
            "overlay_image_path": provenance.get("overlay_image_path"),
            "overlay_image_sha256": provenance.get("overlay_image_sha256"),
            "source_frame_ids": provenance.get("source_frame_ids"),
        },
        "exclusion_reason": reasons,
        "model_ready": bool(role is not None and structured is not None),
        "provenance_complete": _provenance_complete(sample, camera),
        "structured_target": structured,
    }


def _provenance_complete(sample: Mapping[str, Any], camera: Mapping[str, Any]) -> bool:
    provenance = sample.get("provenance") or {}
    observation = sample.get("observation") or {}
    return bool(
        all(provenance.get(key) not in (None, "", []) for key in _REQUIRED_PROVENANCE)
        and all(observation.get(key) is not None for key in _REQUIRED_OBSERVATION)
        and camera.get("source_record_status") == "OK"
        and camera.get("frame_binding") == "MATCH"
    )


def _role_index(manifest: Mapping[str, Any]) -> dict[str, str]:
    roles = manifest.get("roles") or {}
    index: dict[str, str] = {}
    for role in ROLE_ORDER:
        for sample_id in roles.get(role) or []:
            if sample_id in index:
                raise ValueError(f"{sample_id}: assigned to multiple LEARN-02 roles")
            index[sample_id] = role
    return index


def _leakage_checks(rows: Sequence[Mapping[str, Any]]) -> dict[str, Any]:
    by_split: dict[str, list[Mapping[str, Any]]] = defaultdict(list)
    for row in rows:
        by_split[str(row["split"])].append(row)
    episodes = {
        split: {str(row["episode_id"]) for row in items}
        for split, items in by_split.items()
    }
    families = {
        split: {str(row["scene_family"]) for row in items}
        for split, items in by_split.items()
    }
    episode_overlap = {
        a: sorted(episodes.get(a, set()) & episodes.get(b, set()))
        for i, a in enumerate(SPLIT_ORDER)
        for b in SPLIT_ORDER[i + 1 :]
        if episodes.get(a, set()) & episodes.get(b, set())
    }
    family_overlap = {
        a: sorted(families.get(a, set()) & families.get(b, set()))
        for i, a in enumerate(SPLIT_ORDER)
        for b in SPLIT_ORDER[i + 1 :]
        if families.get(a, set()) & families.get(b, set())
    }
    cross = [row for row in rows if row["split_role"] == ROLE_CROSS_SCENE_TEST]
    cross_groups = {str(row["scene_group"]) for row in cross}
    train_val_groups = {
        str(row["scene_group"])
        for row in rows
        if row["split"] in ("train", "validation")
    }
    same_scene = [row for row in rows if row["split_role"] == ROLE_SAME_SCENE_TEST]
    return {
        "episode_overlap": episode_overlap,
        "family_overlap": family_overlap,
        "episodes_disjoint": not episode_overlap,
        "families_disjoint": not family_overlap,
        "cross_scene_test_samples": len(cross),
        "cross_scene_test_groups": sorted(cross_groups),
        "cross_scene_groups_disjoint_from_train_validation": not (
            cross_groups & train_val_groups
        ),
        "same_scene_test_samples": len(same_scene),
        "same_scene_test_shares_scene_group_with_train_validation": bool(
            same_scene
            and {str(row["scene_group"]) for row in same_scene} & train_val_groups
        ),
        "independent_test_available": bool(cross),
    }


def build_dataset(
    repo_root: Path,
    source_dir: Path,
    r1_dir: Path,
    output_dir: Path,
) -> dict[str, Any]:
    """Build all LEARN-03 files; refuse to overwrite an existing dataset."""

    if output_dir.exists() and any(output_dir.iterdir()):
        raise FileExistsError(
            f"LEARN-03 output directory already exists and is non-empty: {output_dir}"
        )
    output_dir.mkdir(parents=True, exist_ok=True)
    samples = _load_jsonl(source_dir / "occupancy_samples.jsonl")
    manifest_source = _read_json(r1_dir / "r1_manifest.json")
    role_index = _role_index(manifest_source)

    canonical_rows: list[dict[str, Any]] = []
    model_rows: dict[str, list[dict[str, Any]]] = {split: [] for split in SPLIT_ORDER}
    canonical_splits: dict[str, list[dict[str, Any]]] = {split: [] for split in SPLIT_ORDER}
    split_rows: list[dict[str, Any]] = []
    excluded_rows: list[dict[str, Any]] = []

    for sample in samples:
        group, start = scene_group(sample)
        camera = _camera_metadata(repo_root, sample)
        structured = build_structured_target(sample)
        role = role_index.get(str(sample.get("sample_id")))
        image_path = repo_root / str(sample.get("provenance", {}).get("image_path") or "")
        image_dimensions = _image_dimensions(image_path) if image_path.is_file() else None
        record = copy.deepcopy(sample)
        block = _learn03_block(
            sample,
            role=role,
            group=group,
            start=start,
            camera=camera,
            structured=structured if role is not None else None,
            image_dimensions=image_dimensions,
        )
        record["learn03"] = block
        canonical_rows.append(record)

        if role is not None:
            if structured is None:
                raise ValueError(
                    f"{sample.get('sample_id')}: LEARN-02 SFT role has no structured target"
                )
            split = ROLE_TO_SPLIT[role]
            prompt = _structured_prompt(sample)
            production = _production_block(sample)
            model_record = {
                "schema": DATASET_SCHEMA,
                "sample_id": sample["sample_id"],
                "split": split,
                "split_role": role,
                "episode_id": sample["provenance"]["episode_id"],
                "scene_family": sample["learning"]["split_group_id"],
                "scene_group": group,
                "target_slot_identity": structured["target_slot_identity"],
                "target_bay_id": structured["target_bay_id"],
                "target_slot_node_id": structured["target_slot_node_id"],
                "occupancy_state": structured["occupancy_state"],
                "confidence": structured["confidence"],
                "visibility": structured["visibility"],
                "occlusion": structured["occlusion"],
                "image_path": sample["provenance"]["image_path"],
                "image_sha256": sample["provenance"]["image_sha256"],
                "image_width": image_dimensions[0]
                if image_dimensions
                else sample["observation"]["image_width"],
                "image_height": image_dimensions[1]
                if image_dimensions
                else sample["observation"]["image_height"],
                "model_input_is_derived_crop": bool(
                    image_dimensions
                    and image_dimensions
                    != [
                        sample["observation"]["image_width"],
                        sample["observation"]["image_height"],
                    ]
                ),
                "image_space_alignment": record["learn03"]["image_space_alignment"],
                "camera_id": camera.get("camera_id"),
                "camera_pose": {
                    "position": sample["observation"]["camera_world_position"],
                    "yaw_pitch_roll": sample["observation"]["camera_yaw_pitch_roll"],
                    "fov_deg": sample["observation"]["camera_fov_deg"],
                },
                "source_frame_ids": sample["provenance"]["source_frame_ids"],
                "source_record_path": sample["provenance"]["source_record_path"],
                "prompt": prompt,
                "messages": _model_messages(sample, prompt, structured),
                "response_format": MODEL_RESPONSE_FORMAT,
                "response": json.dumps(
                    structured, ensure_ascii=False, sort_keys=True, separators=(",", ":")
                ),
                "structured_target": structured,
                "production": production,
            }
            model_rows[split].append(model_record)
            canonical_splits[split].append(record)
            split_rows.append(
                {
                    "sample_id": sample["sample_id"],
                    "split": split,
                    "split_role": role,
                    "episode_id": sample["provenance"]["episode_id"],
                    "scene_family": sample["learning"]["split_group_id"],
                    "scene_group": group,
                    "target_slot_identity": structured["target_slot_identity"],
                    "occupancy_state": structured["occupancy_state"],
                    "image_path": sample["provenance"]["image_path"],
                    "image_sha256": sample["provenance"]["image_sha256"],
                }
            )
        else:
            reasons = list(sample["learning"].get("exclusion_reason") or [])
            if not reasons:
                reasons = ["not_sft_eligible"]
            excluded_rows.append(
                {
                    "record_type": "canonical_sample",
                    "sample_id": sample["sample_id"],
                    "episode_id": sample["provenance"]["episode_id"],
                    "eligibility": sample["learning"]["train_eligibility"],
                    "supervision_status": sample["learning"]["supervision_status"],
                    "gt_occupancy": sample["carla_ground_truth"]["gt_occupancy"],
                    "exclusion_reason": reasons,
                    "source_record_path": sample["provenance"]["source_record_path"],
                    "image_path": sample["provenance"]["image_path"],
                }
            )

    # Preserve the three source records that never became canonical samples.
    source_excluded_path = source_dir / "excluded.jsonl"
    if source_excluded_path.is_file():
        for item in _load_jsonl(source_excluded_path):
            row = {"record_type": "source_excluded_record", **item}
            excluded_rows.append(row)

    all_sft_ids = set(role_index)
    assigned_ids = {row["sample_id"] for row in split_rows}
    if assigned_ids != all_sft_ids:
        raise ValueError(
            "LEARN-02 SFT ids were not assigned exactly once: "
            f"missing={sorted(all_sft_ids - assigned_ids)} extra={sorted(assigned_ids - all_sft_ids)}"
        )

    _write_jsonl(output_dir / "canonical_samples.jsonl", canonical_rows)
    for split in SPLIT_ORDER:
        _write_jsonl(output_dir / "canonical" / f"{split}.jsonl", canonical_splits[split])
        _write_jsonl(output_dir / "model_ready" / f"{split}.jsonl", model_rows[split])
        production_rows = []
        for row in model_rows[split]:
            production = row["production"]
            production_rows.append(
                {
                    "sample_id": row["sample_id"],
                    "split": split,
                    "split_role": row["split_role"],
                    "image_path": row["image_path"],
                    "image_sha256": row["image_sha256"],
                    "messages": [
                        {
                            "role": "user",
                            "content": [
                                {"type": "image", "image": row["image_path"]},
                                {
                                    "type": "text",
                                    "text": production.get("prompt") or "",
                                },
                            ],
                        },
                        {
                            "role": "assistant",
                            "content": [
                                {"type": "text", "text": production.get("target") or ""}
                            ],
                        },
                    ],
                    "production_format": production.get("format"),
                }
            )
        _write_jsonl(
            output_dir / "model_ready" / "production" / f"{split}.jsonl",
            production_rows,
        )
    _write_jsonl(
        output_dir / "model_ready" / "test_same_scene.jsonl",
        [row for row in model_rows["test"] if row["split_role"] == ROLE_SAME_SCENE_TEST],
    )
    _write_jsonl(
        output_dir / "model_ready" / "test_cross_scene.jsonl",
        [row for row in model_rows["test"] if row["split_role"] == ROLE_CROSS_SCENE_TEST],
    )
    _write_jsonl(output_dir / "exclusions.jsonl", excluded_rows)

    leakage = _leakage_checks(split_rows)
    role_counts = Counter(row["split_role"] for row in split_rows)
    split_counts = Counter(row["split"] for row in split_rows)
    split_manifest = {
        "schema": "vln.learn03.split_manifest.v1",
        "dataset_id": DATASET_ID,
        "generated_utc": _utc_now(),
        "source_dataset_id": SOURCE_DATASET_ID,
        "split_source_id": SPLIT_SOURCE_ID,
        "policy": {
            "episode_isolation": True,
            "scene_family_isolation": True,
            "role_mapping": ROLE_TO_SPLIT,
            "same_scene_test_is_diagnostic": True,
            "independent_test_role": ROLE_CROSS_SCENE_TEST,
        },
        "splits": {
            split: [row["sample_id"] for row in split_rows if row["split"] == split]
            for split in SPLIT_ORDER
        },
        "roles": {
            role: [row["sample_id"] for row in split_rows if row["split_role"] == role]
            for role in ROLE_ORDER
        },
        "role_counts": dict(sorted(role_counts.items())),
        "split_counts": dict(sorted(split_counts.items())),
        "samples": sorted(split_rows, key=lambda row: (row["split"], row["sample_id"])),
        "leakage": leakage,
        "checks": {
            "all_79_sft_assigned_once": len(split_rows) == len(all_sft_ids),
            "episode_isolation": leakage["episodes_disjoint"],
            "scene_family_isolation": leakage["families_disjoint"],
            "independent_test_subset_available": leakage["independent_test_available"],
            "cross_scene_test_groups_isolated": leakage[
                "cross_scene_groups_disjoint_from_train_validation"
            ],
        },
    }
    _write_json(output_dir / "split_manifest.json", split_manifest)

    _write_readme(output_dir)
    return {
        "canonical_rows": canonical_rows,
        "model_rows": model_rows,
        "split_rows": split_rows,
        "excluded_rows": excluded_rows,
        "split_manifest": split_manifest,
    }


def _image_check(
    repo_root: Path,
    sample: Mapping[str, Any],
    *,
    decode: bool,
) -> list[str]:
    issues: list[str] = []
    provenance = sample.get("provenance") or {}
    observation = sample.get("observation") or {}
    rel = str(provenance.get("image_path") or "")
    path = repo_root / rel
    if not rel or not path.is_file():
        issues.append(f"image missing: {rel}")
        return issues
    try:
        actual = sha256_file(path)
    except OSError as error:
        issues.append(f"image unreadable: {type(error).__name__}")
        return issues
    if actual != provenance.get("image_sha256"):
        issues.append("image sha256 mismatch")
    learn03 = sample.get("learn03") or {}
    evidence = learn03.get("evidence_refs") or {}
    if evidence.get("image_sha256") not in (None, actual):
        issues.append("learn03 image sha256 mismatch")
    if decode:
        try:
            from PIL import Image

            with Image.open(path) as image:
                image.load()
                width, height = image.size
            learn03 = sample.get("learn03") or {}
            recorded = learn03.get("image_dimensions")
            if recorded not in (None, [width, height]):
                issues.append(
                    f"image dimensions {width}x{height} disagree with learn03 "
                    f"{recorded}"
                )
            if not learn03.get("model_input_is_derived_crop") and (
                observation.get("image_width") not in (None, width)
                or observation.get("image_height") not in (None, height)
            ):
                issues.append(
                    f"image dimensions {width}x{height} disagree with observation "
                    f"{observation.get('image_width')}x{observation.get('image_height')}"
                )
        except ImportError:
            issues.append("Pillow unavailable; image decode not checked")
        except Exception as error:  # corrupt image
            issues.append(f"image decode failed: {type(error).__name__}")
    return issues


def _frame_check(
    repo_root: Path, sample: Mapping[str, Any]
) -> list[str]:
    issues: list[str] = []
    provenance = sample.get("provenance") or {}
    observation = sample.get("observation") or {}
    gt = sample.get("carla_ground_truth") or {}
    frames = [int(v) for v in provenance.get("source_frame_ids") or []]
    if not frames:
        issues.append("source_frame_ids empty")
    camera_frame = observation.get("camera_image_frame")
    if frames and camera_frame is not None and int(camera_frame) != frames[-1]:
        issues.append("camera image frame disagrees with source_frame_ids")
    gt_frame = gt.get("gt_frame_id")
    if frames and isinstance(gt_frame, int) and gt_frame != frames[-1]:
        issues.append("GT frame disagrees with source_frame_ids")
    record, status = _source_record(repo_root, sample)
    if status != "OK":
        issues.append(f"source record {status.lower()}")
    elif frames and not (_collect_frame_ids(record) & set(frames)):
        issues.append("source record does not contain the sample frame id")
    return issues


def _camera_check(sample: Mapping[str, Any]) -> list[str]:
    issues: list[str] = []
    observation = sample.get("observation") or {}
    position = observation.get("camera_world_position")
    rotation = observation.get("camera_yaw_pitch_roll")
    if not (
        isinstance(position, (list, tuple))
        and len(position) == 3
        and all(_finite(value) for value in position)
    ):
        issues.append("camera_world_position incomplete")
    if not (
        isinstance(rotation, (list, tuple))
        and len(rotation) == 3
        and all(_finite(value) for value in rotation)
    ):
        issues.append("camera_yaw_pitch_roll incomplete")
    if not _finite(observation.get("camera_fov_deg")):
        issues.append("camera_fov_deg missing")
    if not isinstance(observation.get("image_width"), int) or not isinstance(
        observation.get("image_height"), int
    ):
        issues.append("image dimensions missing")
    return issues


def _model_ready_check(
    repo_root: Path,
    record: Mapping[str, Any],
    canonical: Mapping[str, Any],
) -> list[str]:
    issues: list[str] = []
    for key in (
        "sample_id",
        "split",
        "split_role",
        "target_slot_identity",
        "occupancy_state",
        "image_path",
        "image_sha256",
        "prompt",
        "messages",
        "response",
        "structured_target",
        "production",
    ):
        if key not in record:
            issues.append(f"model record missing {key}")
    if record.get("sample_id") != canonical.get("sample_id"):
        issues.append("model sample_id mismatch")
    image = repo_root / str(record.get("image_path") or "")
    if not image.is_file():
        issues.append("model image missing")
    else:
        try:
            if sha256_file(image) != record.get("image_sha256"):
                issues.append("model image sha256 mismatch")
        except OSError:
            issues.append("model image unreadable")
    try:
        response = json.loads(str(record.get("response") or ""))
    except json.JSONDecodeError:
        issues.append("model response is not JSON")
        response = None
    if isinstance(response, dict):
        if response != record.get("structured_target"):
            issues.append("model response disagrees with structured_target")
        if response.get("occupancy_state") not in OCCUPANCY_LABELS:
            issues.append("model response has invalid occupancy_state")
        if not str(response.get("target_slot_identity") or "").strip():
            issues.append("model response has empty target_slot_identity")
    messages = record.get("messages")
    if not isinstance(messages, list) or len(messages) != 2:
        issues.append("model messages must contain user and assistant turns")
    else:
        user, assistant = messages
        content = user.get("content") if isinstance(user, dict) else None
        if not (
            isinstance(content, list)
            and any(isinstance(part, dict) and part.get("type") == "image" for part in content)
            and any(isinstance(part, dict) and part.get("type") == "text" for part in content)
        ):
            issues.append("model user message lacks image/text content")
        if not (
            isinstance(assistant, dict)
            and isinstance(assistant.get("content"), list)
            and assistant["content"]
            and isinstance(assistant["content"][0], dict)
            and assistant["content"][0].get("type") == "text"
        ):
            issues.append("model assistant message lacks text content")
    production = record.get("production") or {}
    if not str(production.get("prompt") or "").strip():
        issues.append("production prompt empty")
    if not str(production.get("target") or "").strip():
        issues.append("production target empty")
    return issues


def validate_dataset(
    output_dir: Path,
    repo_root: Path,
    *,
    sample_limit: int | None = None,
    decode_images: bool = True,
) -> dict[str, Any]:
    canonical_path = output_dir / "canonical_samples.jsonl"
    all_canonical = _load_jsonl(canonical_path)
    canonical = all_canonical
    manifest = _read_json(output_dir / "split_manifest.json")
    role_ids = {
        role: set(ids or []) for role, ids in (manifest.get("roles") or {}).items()
    }
    sft_ids = set().union(*role_ids.values()) if role_ids else set()
    split_by_id = {
        row["sample_id"]: row for row in manifest.get("samples") or []
    }
    if sample_limit is not None:
        canonical = canonical[:sample_limit]

    results: list[dict[str, Any]] = []
    fail_ids: set[str] = set()
    warning_ids: set[str] = set()
    excluded_ids: set[str] = set()
    image_hashes: dict[str, list[str]] = defaultdict(list)
    sample_ids: Counter[str] = Counter()
    for sample in canonical:
        sample_id = str(sample.get("sample_id") or "")
        sample_ids[sample_id] += 1
        is_sft = sample_id in sft_ids
        issues: list[str] = []
        warnings: list[str] = []
        schema_errors = validate_sample(sample)
        if schema_errors:
            issues.extend(f"schema: {error}" for error in schema_errors)
        learn03 = sample.get("learn03") or {}
        if not learn03:
            issues.append("learn03 block missing")
        if is_sft:
            expected = split_by_id.get(sample_id)
            if expected is None:
                issues.append("SFT sample missing from split manifest")
            else:
                if learn03.get("split") != expected.get("split"):
                    issues.append("learn03 split disagrees with split manifest")
                if learn03.get("split_role") != expected.get("split_role"):
                    issues.append("learn03 role disagrees with split manifest")
        elif sample_id in split_by_id:
            issues.append("non-SFT sample appears in split manifest")
        image_issues = _image_check(repo_root, sample, decode=decode_images)
        frame_issues = _frame_check(repo_root, sample)
        camera_issues = _camera_check(sample)
        if is_sft:
            issues.extend(image_issues)
            issues.extend(frame_issues)
            issues.extend(camera_issues)
        else:
            warnings.extend(image_issues)
            warnings.extend(frame_issues)
            warnings.extend(camera_issues)
        observations = sample.get("observation") or {}
        target_missing = not str(observations.get("target_bay_id") or "").strip() or not str(
            observations.get("target_slot_node_id") or ""
        ).strip()
        if target_missing:
            if is_sft:
                issues.append("target slot identity empty")
            else:
                warnings.append("target slot identity empty (analysis sample)")
        gt = sample.get("carla_ground_truth") or {}
        if gt.get("gt_occupancy") in ("VACANT", "OCCUPIED"):
            if not str(gt.get("gt_label_provenance") or "").strip():
                issues.append("labeled GT missing provenance")
            if gt.get("gt_label_confidence") not in ("HIGH", "MEDIUM"):
                issues.append("labeled GT confidence not HIGH/MEDIUM")
        provenance = sample.get("provenance") or {}
        image_hashes[str(provenance.get("image_sha256") or "")].append(sample_id)
        if not learn03.get("provenance_complete"):
            warnings.append("learn03 provenance_complete is false")
        if is_sft and learn03.get("model_input_is_derived_crop"):
            fits = learn03.get("target_region_fits_crop_dimensions")
            if fits is not True:
                issues.append("derived-crop target region does not fit image dimensions")
            else:
                warnings.append(
                    "derived crop input: full-frame polygon coordinates are not in crop space"
                )
        if learn03.get("camera_id") is None:
            warnings.append("camera_id unavailable")
        if issues:
            status = "FAIL"
            fail_ids.add(sample_id)
        elif not is_sft:
            status = "EXCLUDED"
            excluded_ids.add(sample_id)
        elif warnings:
            status = "WARNING"
            warning_ids.add(sample_id)
        else:
            status = "PASS"
        results.append(
            {
                "sample_id": sample_id,
                "status": status,
                "split": learn03.get("split"),
                "split_role": learn03.get("split_role"),
                "issues": issues,
                "warnings": warnings,
            }
        )

    model_results: list[dict[str, Any]] = []
    model_ids: set[str] = set()
    model_counts: Counter[str] = Counter()
    model_role_counts: Counter[str] = Counter()
    canonical_by_id = {str(sample.get("sample_id")): sample for sample in all_canonical}
    for split in SPLIT_ORDER:
        path = output_dir / "model_ready" / f"{split}.jsonl"
        if not path.is_file():
            model_results.append({"split": split, "status": "FAIL", "issues": ["file missing"]})
            continue
        rows = _load_jsonl(path)
        if sample_limit is not None:
            rows = rows[: max(1, sample_limit // 3)]
        for row in rows:
            sample_id = str(row.get("sample_id") or "")
            model_counts[split] += 1
            model_role_counts[str(row.get("split_role"))] += 1
            model_ids.add(sample_id)
            issues = _model_ready_check(repo_root, row, canonical_by_id.get(sample_id, {}))
            if sample_id not in sft_ids:
                issues.append("model-ready row is not a LEARN-02 SFT sample")
            if row.get("split") != split:
                issues.append("model-ready row split disagrees with file")
            if issues:
                fail_ids.add(sample_id)
                model_results.append(
                    {"sample_id": sample_id, "split": split, "status": "FAIL", "issues": issues}
                )
            else:
                model_results.append(
                    {"sample_id": sample_id, "split": split, "status": "PASS", "issues": []}
                )
    missing_model = sorted(sft_ids - model_ids)
    if missing_model and sample_limit is None:
        fail_ids.update(missing_model)
    extra_model = sorted(model_ids - sft_ids)
    if extra_model:
        fail_ids.update(extra_model)
    expected_roles = {
        ROLE_TRAIN: 48,
        ROLE_VALIDATION: 9,
        ROLE_SAME_SCENE_TEST: 10,
        ROLE_CROSS_SCENE_TEST: 12,
    }
    role_count_ok = all(
        model_role_counts.get(role, 0) == count
        for role, count in expected_roles.items()
    ) and sample_limit is None

    duplicates = [sample_id for sample_id, count in sample_ids.items() if count > 1]
    duplicate_images = {
        digest: ids for digest, ids in image_hashes.items() if digest and len(ids) > 1
    }
    leakage = manifest.get("leakage") or {}
    split_order = {split: index for index, split in enumerate(SPLIT_ORDER)}
    results_by_id = {row["sample_id"]: row for row in results}
    for sample_id in warning_ids:
        if sample_id in results_by_id:
            results_by_id[sample_id]["status"] = "WARNING"
    for sample_id in fail_ids:
        if sample_id in results_by_id:
            results_by_id[sample_id]["status"] = "FAIL"
            for issue in missing_model:
                if issue == sample_id:
                    results_by_id[sample_id]["issues"].append(
                        "SFT sample missing from model-ready files"
                    )
    status_counts = Counter(row["status"] for row in results)
    checks = {
        "all_samples_unique": not duplicates,
        "model_ready_missing": missing_model,
        "model_ready_extra": extra_model,
        "model_role_counts": dict(sorted(model_role_counts.items())),
        "model_role_counts_expected": expected_roles,
        "model_role_counts_ok": role_count_ok,
        "episode_isolation": bool(leakage.get("episodes_disjoint")),
        "scene_family_isolation": bool(leakage.get("families_disjoint")),
        "independent_test_subset_available": bool(
            leakage.get("independent_test_available")
        ),
        "cross_scene_test_groups_isolated": bool(
            leakage.get("cross_scene_groups_disjoint_from_train_validation")
        ),
        "same_scene_test_is_diagnostic": bool(
            leakage.get("same_scene_test_shares_scene_group_with_train_validation")
        ),
        "duplicate_image_hashes": duplicate_images,
    }
    global_fail = bool(
        duplicates
        or missing_model
        or extra_model
        or (sample_limit is None and not role_count_ok)
        or not checks["episode_isolation"]
        or not checks["scene_family_isolation"]
        or not checks["independent_test_subset_available"]
        or not checks["cross_scene_test_groups_isolated"]
        or bool(sample_limit is None and fail_ids)
    )
    report = {
        "schema": "vln.learn03.validation_report.v1",
        "dataset_id": DATASET_ID,
        "generated_utc": _utc_now(),
        "limited": sample_limit is not None,
        "sample_limit": sample_limit,
        "canonical_samples": len(canonical),
        "sft_samples": len(sft_ids),
        "model_ready_samples": len(model_ids),
        "status_counts": dict(sorted(status_counts.items())),
        "checks": checks,
        "failures": [row for row in results if row["status"] == "FAIL"],
        "warnings": [row for row in results if row["status"] == "WARNING"],
        "excluded": [row for row in results if row["status"] == "EXCLUDED"],
        "model_results": model_results,
        "ok": not global_fail and not any(row["status"] == "FAIL" for row in results),
    }
    return report


def compute_stats(
    build: Mapping[str, Any],
    validation: Mapping[str, Any],
    source_dir: Path,
    repo_root: Path,
) -> dict[str, Any]:
    canonical = build["canonical_rows"]
    model_rows = build["model_rows"]
    excluded = build["excluded_rows"]
    sft_rows = [row for split in SPLIT_ORDER for row in model_rows[split]]
    sft_ids = {row["sample_id"] for row in sft_rows}
    sft_canonical = [row for row in canonical if row["sample_id"] in sft_ids]
    target_gt = Counter(row["carla_ground_truth"]["gt_occupancy"] for row in canonical)
    candidate_gt = Counter(
        entry["gt"]["gt_occupancy"]
        for row in canonical
        for entry in row.get("targets") or []
        if entry.get("label")
    )
    sft_target_gt = Counter(row["occupancy_state"] for row in sft_rows)
    sft_candidate_gt = Counter(
        entry["gt"]["gt_occupancy"]
        for row in sft_canonical
        for entry in row.get("targets") or []
        if entry.get("label")
    )
    split_counts = Counter(row["split"] for row in sft_rows)
    role_counts = Counter(row["split_role"] for row in sft_rows)
    families = Counter(row["learn03"]["scene_family"] for row in canonical)
    sft_families = Counter(row["scene_family"] for row in sft_rows)
    scene_groups = Counter(row["learn03"]["scene_group"] for row in canonical)
    targets = Counter(str(row["learn03"]["target_slot_identity"] or "UNKNOWN") for row in canonical)
    sft_targets = Counter(str(row["target_slot_identity"] or "UNKNOWN") for row in sft_rows)
    image_roles = Counter(row["provenance"]["image_role"] for row in canonical)
    sft_image_roles = Counter(row["provenance"]["image_role"] for row in sft_canonical)
    def _reasons(row: Mapping[str, Any]) -> list[str]:
        value = row.get("exclusion_reason")
        if value is None:
            value = row.get("reason")
        if isinstance(value, str):
            return [value]
        if isinstance(value, (list, tuple)) and value:
            return [str(item) for item in value]
        return ["unknown"]

    exclusion_reasons = Counter(
        reason for row in excluded for reason in _reasons(row)
    )
    image_hashes = Counter(
        row["provenance"]["image_sha256"] for row in canonical if row["provenance"].get("image_sha256")
    )
    duplicates = {digest: count for digest, count in image_hashes.items() if count > 1}
    source_stats = {}
    source_stats_path = source_dir / "stats.json"
    if source_stats_path.is_file():
        source_stats = _read_json(source_stats_path)
    complete = sum(1 for row in canonical if row["learn03"]["provenance_complete"])
    sft_complete = sum(
        1 for row in sft_canonical if row["learn03"]["provenance_complete"]
    )
    return {
        "schema": "vln.learn03.dataset_stats.v1",
        "dataset_id": DATASET_ID,
        "generated_utc": _utc_now(),
        "source_dataset_id": SOURCE_DATASET_ID,
        "source_stats": {
            "episodes_scanned": source_stats.get("episodes_scanned"),
            "episodes_extracted": source_stats.get("episodes_extracted"),
            "occupancy_sft_samples": source_stats.get("occupancy_sft_samples"),
        },
        "raw_episodes": len({row["provenance"]["episode_id"] for row in canonical}),
        "raw_frames": len(
            {
                int(frame)
                for row in canonical
                for frame in row["provenance"].get("source_frame_ids") or []
            }
        ),
        "canonical_samples": len(canonical),
        "images_unique": len({row["provenance"]["image_path"] for row in canonical}),
        "available_images": sum(
            1
            for row in canonical
            if (repo_root / row["provenance"]["image_path"]).is_file()
        ),
        "gt_available_samples": sum(
            1 for row in canonical if row["carla_ground_truth"].get("gt_available")
        ),
        "formal_ground_truth_samples": sum(
            1
            for row in canonical
            if row["carla_ground_truth"].get("gt_occupancy") in ("VACANT", "OCCUPIED")
        ),
        "sft_samples": len(sft_rows),
        "target_gt_counts": dict(sorted(target_gt.items())),
        "candidate_gt_counts": dict(sorted(candidate_gt.items())),
        "sft_target_gt_counts": dict(sorted(sft_target_gt.items())),
        "sft_candidate_gt_counts": dict(sorted(sft_candidate_gt.items())),
        "split_counts": dict(sorted(split_counts.items())),
        "split_role_counts": dict(sorted(role_counts.items())),
        "scene_family_counts": dict(sorted(families.items())),
        "sft_scene_family_counts": dict(sorted(sft_families.items())),
        "scene_group_counts": dict(sorted(scene_groups.items())),
        "target_slot_counts": dict(sorted(targets.items())),
        "sft_target_slot_counts": dict(sorted(sft_targets.items())),
        "image_role_counts": dict(sorted(image_roles.items())),
        "sft_image_role_counts": dict(sorted(sft_image_roles.items())),
        "excluded_samples": len([row for row in excluded if row.get("record_type") == "canonical_sample"]),
        "source_excluded_records": len(
            [row for row in excluded if row.get("record_type") == "source_excluded_record"]
        ),
        "exclusion_reason_counts": dict(sorted(exclusion_reasons.items())),
        "duplicate_image_hashes": duplicates,
        "duplicate_image_count": sum(count - 1 for count in duplicates.values()),
        "provenance_complete_count": complete,
        "provenance_complete_rate": round(complete / len(canonical), 6) if canonical else 0.0,
        "sft_provenance_complete_count": sft_complete,
        "sft_provenance_complete_rate": round(sft_complete / len(sft_canonical), 6)
        if sft_canonical
        else 0.0,
        "validation_status_counts": validation.get("status_counts"),
        "validation_ok": validation.get("ok"),
        "validation_checks": validation.get("checks"),
    }


def write_stats(
    output_dir: Path,
    build: Mapping[str, Any],
    validation: Mapping[str, Any],
    source_dir: Path,
    repo_root: Path,
) -> dict[str, Any]:
    stats = compute_stats(build, validation, source_dir, repo_root)
    _write_json(output_dir / "stats.json", stats)
    return stats


def write_identity(output_dir: Path) -> dict[str, Any]:
    files = {}
    for path in sorted(output_dir.rglob("*")):
        if path.is_file() and path.name != "dataset_identity.json":
            files[str(path.relative_to(output_dir))] = sha256_file(path)
    identity = {
        "schema": "vln.learn03.dataset_identity.v1",
        "dataset_id": DATASET_ID,
        "source_dataset_id": SOURCE_DATASET_ID,
        "split_source_id": SPLIT_SOURCE_ID,
        "generated_utc": _utc_now(),
        "files_sha256": files,
    }
    _write_json(output_dir / "dataset_identity.json", identity)
    return identity


def _write_readme(output_dir: Path) -> None:
    text = """# LEARN-03 Occupancy SFT Dataset v1

本目录由 `scripts/learn03_build_occupancy_sft.py` 从 LEARN-01 canonical
样本和 LEARN-02 R1 物理场景隔离 manifest 构建。源数据只读，未修改任何
Episode evidence。

## 文件

- `canonical_samples.jsonl`：全部 canonical 样本，保留 LEARN-01 原始结构，
  并增加 `learn03` 块（split、scene family、camera id、证据引用、排除原因）。
- `canonical/{train,validation,test}.jsonl`：正式 SFT 样本的 canonical 视图。
- `model_ready/{train,validation,test}.jsonl`：主训练格式，assistant 目标为
  `occupancy_json_v1` 严格 JSON；图片为真实路径 + SHA-256。
- `model_ready/production/`：兼容 LEARN-02 生产 prompt/line target 的导出。
- `model_ready/test_same_scene.jsonl`：同物理场景诊断测试子集。
- `model_ready/test_cross_scene.jsonl`：独立场景测试子集。
- `split_manifest.json`：sample → split/role、Episode/Scene-family 隔离检查。
- `exclusions.jsonl`：未进入 SFT 的样本及原因。
- `validation_report.json`：图片、帧、GT、泄漏和 JSONL 解析检查。
- `stats.json`、`dataset_identity.json`。

## Split

- `train` = LEARN-02 `train` (48)
- `validation` = LEARN-02 `validation` (9)
- `test` = LEARN-02 `same_scene_test` (10, diagnostic) +
  `cross_scene_test` (12, independent)
- `same_scene_test` 与 train/validation 共享物理场景组，不能当作独立泛化测试；
  独立测试只看 `test_cross_scene.jsonl`。

## Label boundary

监督标签只来自 CARLA actor footprint / bay polygon 证据。历史模型预测
只作为模型输入记录保留，不进入 `structured_target`。当前 LEARN-02 SFT
目标样本均为 VACANT；OCCUPIED 目标样本因目标区域被遮挡而不满足视觉监督
条件，保留在 canonical/exclusion 中，不伪造 OCCUPIED SFT。

## 使用

图片路径相对于仓库根目录解析；训练前必须校验 `image_sha256`。主训练目标
是 assistant 的 JSON 文本；`structured_target` 与其完全一致。
"""
    (output_dir / "README.md").write_text(text, encoding="utf-8")
