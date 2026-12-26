"""Offline tests for the LEARN-01 occupancy dataset builder.

Fixtures are synthetic CARLA evidence written to ``tmp_path``; no CARLA client
and no VLM server is contacted. The REAL-03 test reads the historical evidence
files that already exist in the repository.
"""

from __future__ import annotations

import hashlib
import json
import struct
import zlib
from pathlib import Path

import pytest

from vln.carla.occlusion_geometry import OccluderBox
from vln.carla.parking_entities import (
    CameraPose,
    EgoPose2D,
    bay_entity,
    polygon_area,
    polygon_intersection_area,
    project_bay,
)
from vln.learning.occupancy_dataset import (
    build_dataset,
    compute_stats,
)
from vln.learning.occupancy_gt import (
    OCCUPIED_INTRUSION_RATIO_MIN,
    ActorRecord,
    TargetEvidence,
    actor_records_from_payload,
    annotate_target,
)
from vln.learning.occupancy_schema import (
    SCHEMA_VERSION,
    validate_sample,
)
from vln.parking import autonomous as production_autonomous

REPO_ROOT = Path(__file__).resolve().parents[2]
REAL03 = REPO_ROOT / "docs/evidence/vln-avp-cap-12-03-05-03a-gate-a-real-03"

FLOOR_Z = 5.78
CAMERA = {
    "x": -3.101,
    "y": -10.8935,
    "z": 7.7906,
    "yaw": -149.9226,
    "pitch": -19.9174,
    "roll": -0.2281,
}
EGO = {"x": -5.0998, "y": -9.9014, "z": 5.7854, "yaw": -90.0005, "pitch": 0.2269, "roll": -0.0358}
PARKED_BAY03 = {
    "actor_id": 1257,
    "role_name": "vln_cap07a_parked_bay03",
    "type_id": "vehicle.dodge.charger",
    "center": [-9.4923, -21.14, 6.5475],
    "half_extents": [2.503, 0.9405, 0.7702],
    "z_min": 5.7683,
    "z_max": 7.3267,
    "distance_m": 5.0,
}


def _png_bytes(color: tuple[int, int, int] = (10, 20, 30)) -> bytes:
    def chunk(tag: bytes, data: bytes) -> bytes:
        return (
            struct.pack(">I", len(data))
            + tag
            + data
            + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
        )

    raw = bytes(color) + b"\x00"
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", 1, 1, 8, 2, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(raw))
        + chunk(b"IEND", b"")
    )


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _write_image(path: Path, color=(10, 20, 30)) -> str:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(_png_bytes(color))
    return _sha(path)


def _projected_bays() -> list[dict]:
    pose = CameraPose(
        x=CAMERA["x"],
        y=CAMERA["y"],
        z=CAMERA["z"],
        yaw_deg=CAMERA["yaw"],
        pitch_deg=CAMERA["pitch"],
        roll_deg=CAMERA["roll"],
    )
    ego = EgoPose2D(x=EGO["x"], y=EGO["y"], yaw_deg=EGO["yaw"])
    result = []
    for bay_id, label in (("bay03", "B"), ("bay11", "A")):
        projected = project_bay(
            bay_entity(bay_id),
            pose,
            ego=ego,
            fov_deg=110.0,
            width=1280,
            height=720,
            floor_z=FLOOR_Z,
        )
        result.append(
            {
                "bay_id": bay_id,
                "slot_node_id": bay_entity(bay_id).slot_node_id,
                "label": label,
                "visible_corners": 4,
                "all_in_frame": bool(projected.all_in_frame),
                "in_frame_ratio": 1.0,
                "side": "AHEAD",
                "bearing_deg": 0.0,
                "distance_m": 8.0,
                "corners": [[round(x, 3), round(y, 3)] for x, y in projected.corners],
                "center_image": [640.0, 360.0],
            }
        )
    return result


def _intrusion(actor: dict, bay_id: str, yaw: float) -> float:
    box = OccluderBox.from_pose(
        actor_id=actor["actor_id"],
        role_name=actor["role_name"],
        type_id=actor["type_id"],
        center=tuple(actor["center"]),
        yaw_deg=yaw,
        half_extents=tuple(actor["half_extents"]),
        distance_m=actor["distance_m"],
    )
    polygon = bay_entity(bay_id).polygon
    return polygon_intersection_area(polygon, box.footprint) / polygon_area(polygon)


def _candidate_quality(bay_id: str, actors: list[dict]) -> dict:
    intrusions = []
    max_ratio = 0.0
    for actor in actors:
        ratio = _intrusion(actor, bay_id, 0.0)
        max_ratio = max(max_ratio, ratio)
        intrusions.append(
            {
                "actor_id": actor["actor_id"],
                "type_id": actor["type_id"],
                "role_name": actor["role_name"],
                "distance_m": actor["distance_m"],
                "z_overlap": True,
                "intrusion_3d_ratio": round(ratio, 6),
                "visual_overlap_2d_ratio": 0.1,
                "image_bbox": [500.0, 200.0, 800.0, 320.0],
                "projection_ok": True,
            }
        )
    critical = 0.6 if bay_id == "bay03" else 0.0
    return {
        "roi_bbox": [400.0, 250.0, 1100.0, 500.0],
        "target_quality": {"status": "PASS", "reason_codes": [], "score": 0.95, "metrics": {}},
        "full_quality": {"status": "PASS", "reason_codes": [], "score": 0.9, "metrics": {}},
        "quality_status": "PASS",
        "quality_reasons": [],
        "quality_score": 0.9,
        "intrusions": intrusions,
        "intrusion_3d_ratio": round(max_ratio, 6),
        "visual_overlap_2d_ratio": 0.1,
        "occluder_unknown": False,
        "occlusion": {
            "method": "geometric_line_of_sight_v1",
            "verified": True,
            "floor_z": FLOOR_Z,
            "volume_height_m": 2.2,
            "critical_occluded_ratio": critical,
            "boundary_occluded_ratio": critical,
            "surface_occluded_ratio": critical,
            "upper_occluded_ratio": critical,
            "occluder_unknown": False,
            "occluders": [dict(actor) for actor in actors],
        },
        "occlusion_verified": True,
        "occlusion_method": "geometric_line_of_sight_v1",
        "critical_occluded_ratio": critical,
        "boundary_occluded_ratio": critical,
        "surface_occluded_ratio": critical,
        "upper_occluded_ratio": critical,
    }


def _result_payload(session_id: str) -> dict:
    return {
        "schema": "vln.cap08c02.live_parking.v1",
        "session_id": session_id,
        "scenario_id": "learn01_fixture_scene",
        "scenario_config": {
            "scenario_id": "learn01_fixture_scene",
            "start_node": "w6",
            "target_bay": "bay11",
            "parked_obstacle_bay": "bay03",
            "start_yaw_deg": -90.0,
        },
        "scenario_config_hash": "fixture-hash",
        "git": {"head": "fixture-head"},
        "approach": {"result": {"model_health": {"model": "ZDTaichu5.0-9B"}}},
        "parked_obstacle": {
            "actor_id": PARKED_BAY03["actor_id"],
            "role_name": PARKED_BAY03["role_name"],
            "type_id": PARKED_BAY03["type_id"],
        },
    }


def _binding_record(
    directory: Path,
    *,
    model_text: str = "A: 空闲\nB: 占用\nSelected: A",
    occupancies: dict | None = None,
    actors: list[dict] | None = None,
    quality_override: dict | None = None,
    frame_id: int = 103896225,
    camera_override: dict | None = None,
) -> dict:
    actors = actors if actors is not None else [PARKED_BAY03]
    projected = _projected_bays()
    overlay = directory / "round_03_v_left_overlay.png"
    raw = directory / "round_03_v_left_raw.png"
    overlay_sha = _write_image(overlay)
    raw_sha = _write_image(raw, (1, 2, 3))
    quality = {
        item["bay_id"]: (
            _candidate_quality(item["bay_id"], actors)
            if quality_override is None
            else quality_override
        )
        for item in projected
    }
    camera = {
        "actor_id": 1261,
        "role_name": "vln_cap07a_bind_cam",
        "fov": 110.0,
        "width": 1280,
        "height": 720,
        "image_frame": frame_id,
        "local_offset": [1.0, 2.0, 2.0],
        "local_pitch": -20.0,
        "local_yaw": -60.0,
        "world_transform": dict(camera_override or CAMERA),
        "raw_png": str(raw),
        "raw_png_sha256": raw_sha,
    }
    return {
        "round_index": 1,
        "timestamp": "2026-11-13T07:48:47.257898+00:00",
        "instruction": "请将车辆停入左侧靠近出口的空闲车位",
        "request": {"raw": "请将车辆停入左侧靠近出口的空闲车位"},
        "camera": camera,
        "ego_pose": dict(EGO),
        "label_order": "near_to_far",
        "projected": projected,
        "visible_labels": ["A", "B"],
        "overlay_png": str(overlay),
        "overlay_png_sha256": overlay_sha,
        "prompt": "候选字母为：A、B。\n请逐个判断每个候选车位的占用情况并写 Selected。",
        "model_text": model_text,
        "parse": {
            "ok": True,
            "occupancies": occupancies or {"A": "vacant", "B": "occupied"},
            "selected": "A",
        },
        "binding": {
            "schema": "vln.parking_target_binding.v1",
            "status": "bound",
            "bay_id": "bay11",
            "slot_node_id": "bay11_slot",
            "selected_label": "A",
        },
        "model_error": None,
        "candidate_quality": quality,
    }


def _make_episode(tmp_path: Path, name: str = "episode_1", **record_kwargs) -> Path:
    directory = tmp_path / name
    binding_dir = directory / "target_binding"
    binding_dir.mkdir(parents=True, exist_ok=True)
    (directory / "result.json").write_text(
        json.dumps(_result_payload(f"session-{name}")), encoding="utf-8"
    )
    record = _binding_record(binding_dir, **record_kwargs)
    (binding_dir / "round_03_v_left.json").write_text(
        json.dumps(record), encoding="utf-8"
    )
    return directory


def _verification_record(
    directory: Path,
    *,
    frame_id: int = 103896592,
    camera_frame: int | None = None,
    model_occupancy: str = "occupied",
    evidence_status: str = "INVALID",
) -> dict:
    raw = directory / "obs_raw.png"
    overlay = directory / "obs_overlay.png"
    raw_sha = _write_image(raw, (4, 5, 6))
    overlay_sha = _write_image(overlay, (7, 8, 9))
    projected = _projected_bays()[1]
    ego_actor = {
        "actor_id": 1256,
        "role_name": "vln_ego_01e",
        "type_id": "vehicle.dodge.charger",
        "center": [-5.1372, -12.1164, 6.5489],
        "half_extents": [2.503, 0.9405, 0.7702],
        "z_min": 5.7718,
        "z_max": 7.326,
        "distance_m": 5.935,
    }
    return {
        "observation_id": "obs_invalid_occupied",
        "view": "recovery_485",
        "frame_id": frame_id,
        "raw_image": str(raw),
        "raw_image_sha256": raw_sha,
        "camera": {
            "fov": 110.0,
            "width": 1280,
            "height": 720,
            "image_frame": camera_frame if camera_frame is not None else frame_id,
            "world_transform": dict(CAMERA),
        },
        "ego": dict(EGO),
        "overlay_image": str(overlay),
        "overlay_image_sha256": overlay_sha,
        "projection": {
            "bay_id": "bay11",
            "slot_node_id": "bay11_slot",
            "all_in_frame": True,
            "in_frame_ratio": 1.0,
            "corners": projected["corners"],
        },
        "occlusion": {
            "method": "geometric_line_of_sight_v1",
            "verified": True,
            "floor_z": FLOOR_Z,
            "critical_occluded_ratio": 0.05,
            "occluder_unknown": False,
            "occluders": [PARKED_BAY03, ego_actor],
        },
        "occluder_hulls": [
            {
                "actor_id": 1257,
                "role_name": "vln_cap07a_parked_bay03",
                "hull": [[500, 190], [760, 190], [760, 280], [500, 280]],
            }
        ],
        "target_intrusion_ratio": 0.0,
        "occluder_unknown": False,
        "image_quality_status": "PASS",
        "model_called": True,
        "prompt": "判断高亮区域 A。",
        "model_text": (
            "Decision: PROPOSE_SAFE_STOP\nA: 占用\n边界: 清晰\n"
            "遮挡: 无\n证据: 充分\nSelected: 无法确定"
        ),
        "verification": {
            "occupancy": model_occupancy,
            "identity_verified": False,
            "identity_mismatch": False,
            "evidence_sufficient": True,
            "captured_at": "2026-11-13T07:52:39.001544+00:00",
        },
        "evidence_status": evidence_status,
        "evidence_reasons": ["identity_unverified"],
    }


def _make_verification_episode(tmp_path: Path, name: str = "episode_v", **kwargs) -> Path:
    directory = tmp_path / name
    verification_dir = directory / "target_verification/attempt_01"
    verification_dir.mkdir(parents=True, exist_ok=True)
    (directory / "result.json").write_text(
        json.dumps(_result_payload(f"session-{name}")), encoding="utf-8"
    )
    record = _verification_record(verification_dir, **kwargs)
    (verification_dir / "obs.json").write_text(json.dumps(record), encoding="utf-8")
    return directory


def _samples(result) -> list[dict]:
    return result.samples


def test_schema_valid_and_prediction_gt_are_separate(tmp_path: Path) -> None:
    episode = _make_episode(
        tmp_path,
        model_text="A: 占用\nB: 空闲\nSelected: 无法确定",
        occupancies={"A": "occupied", "B": "vacant"},
    )
    result = build_dataset(tmp_path)
    assert len(result.samples) == 1
    sample = result.samples[0]
    assert validate_sample(sample) == []
    assert sample["sample_id"].startswith("learn01-")
    assert sample["model_prediction"]["predicted_occupancy"] == "OCCUPIED"
    assert sample["carla_ground_truth"]["gt_occupancy"] == "VACANT"
    assert sample["model_prediction"]["raw_model_response"].startswith("A: 占用")

    broken = json.loads(json.dumps(sample))
    broken["carla_ground_truth"]["predicted_occupancy"] = "OCCUPIED"
    assert any(
        "must not contain model prediction fields" in error
        for error in validate_sample(broken)
    )


def test_sample_id_stable_and_duplicate_build_identical(tmp_path: Path) -> None:
    _make_episode(tmp_path)
    first = build_dataset(tmp_path)
    second = build_dataset(tmp_path)
    assert [sample["sample_id"] for sample in first.samples] == [
        sample["sample_id"] for sample in second.samples
    ]
    assert json.dumps(first.samples, sort_keys=True) == json.dumps(
        second.samples, sort_keys=True
    )
    stats = compute_stats(first)
    assert stats["samples_total"] == 1


def test_image_hash_is_computed_and_mismatch_blocks_sft(tmp_path: Path) -> None:
    episode = _make_episode(tmp_path)
    record_path = episode / "target_binding/round_03_v_left.json"
    record = json.loads(record_path.read_text(encoding="utf-8"))
    overlay = Path(record["overlay_png"])
    assert _sha(overlay) == record["overlay_png_sha256"]

    first = build_dataset(tmp_path)
    sample = first.samples[0]
    assert sample["provenance"]["image_sha256"] == _sha(overlay)
    assert sample["provenance"]["image_hash_status"] == "MATCH"
    assert sample["learning"]["train_eligibility"] == "OCCUPANCY_SFT"

    overlay.write_bytes(_png_bytes((99, 99, 99)))
    second = build_dataset(tmp_path)
    tampered = second.samples[0]
    assert tampered["provenance"]["image_hash_status"] == "MISMATCH"
    assert tampered["learning"]["train_eligibility"] == "EXCLUDED"
    assert any("image_hash" in reason for reason in tampered["learning"]["exclusion_reason"])


def test_missing_carla_gt_never_generates_a_label(tmp_path: Path) -> None:
    incomplete = {
        "occluder_unknown": True,
        "occlusion": None,
        "intrusions": [],
        "intrusion_3d_ratio": None,
        "quality_status": "PASS",
    }
    _make_episode(tmp_path, quality_override=incomplete)
    result = build_dataset(tmp_path)
    sample = result.samples[0]
    assert sample["carla_ground_truth"]["gt_occupancy"] == "UNKNOWN"
    assert sample["carla_ground_truth"]["gt_available"] is False
    assert sample["learning"]["supervision_status"] == "UNLABELED"
    assert sample["learning"]["train_eligibility"] != "OCCUPANCY_SFT"
    assert (
        "occlusion_measurement_missing"
        in sample["carla_ground_truth"]["gt_issues"]
    )


def test_unknown_samples_are_retained(tmp_path: Path) -> None:
    incomplete = {"occluder_unknown": True, "occlusion": None, "intrusions": []}
    _make_episode(tmp_path, quality_override=incomplete)
    result = build_dataset(tmp_path)
    stats = compute_stats(result)
    assert stats["samples_total"] == 1
    assert stats["gt_occupancy_counts"].get("UNKNOWN") == 1
    assert stats["train_eligibility_counts"].get("ANALYSIS_ONLY") == 1


def test_evidence_invalid_does_not_become_occupancy_gt(tmp_path: Path) -> None:
    # Build a verification-style record: the model says OCCUPIED, production
    # marks the evidence INVALID, but the measured actor geometry says VACANT.
    _make_verification_episode(tmp_path)
    result = build_dataset(tmp_path)
    sample = next(
        item for item in result.samples if item["provenance"]["record_kind"] == "target_verification"
    )
    assert sample["carla_ground_truth"]["gt_occupancy"] == "VACANT"
    assert sample["model_prediction"]["predicted_occupancy"] == "OCCUPIED"
    assert sample["learning"]["aux_labels"]["production_evidence_status"] == "INVALID"
    assert sample["learning"]["train_eligibility"] != "OCCUPANCY_SFT"


def test_no_episode_leaks_across_splits(tmp_path: Path) -> None:
    _make_episode(tmp_path, "episode_a")
    _make_episode(tmp_path, "episode_b")
    result = build_dataset(tmp_path)
    assert len(result.split_groups) == 1  # same scenario geometry family
    splits = {sample["learning"]["split"] for sample in result.samples}
    assert len(splits) == 1
    stats = compute_stats(result)
    assert stats["leaking_families"] == []
    for sample in result.samples:
        assert (
            result.split_groups[sample["learning"]["split_group_id"]]
            == sample["learning"]["split"]
        )


def test_provenance_is_traceable(tmp_path: Path) -> None:
    _make_episode(tmp_path)
    result = build_dataset(tmp_path)
    sample = result.samples[0]
    for relative in sample["provenance"]["source_files"]:
        assert Path(relative).exists()
    assert Path(sample["provenance"]["source_record_path"]).exists()
    assert Path(sample["provenance"]["image_path"]).exists()
    record = json.loads(
        Path(sample["provenance"]["source_record_path"]).read_text(encoding="utf-8")
    )
    assert sample["provenance"]["source_frame_ids"] == [record["camera"]["image_frame"]]
    assert sample["provenance"]["image_sha256"] == record["overlay_png_sha256"]


def test_geometry_or_time_mismatch_refuses_label(tmp_path: Path) -> None:
    # A corrupted camera pose must fail the projection reproduction check.
    moved = dict(CAMERA)
    moved["x"] += 1.0
    _make_episode(tmp_path / "bad_pose", "episode_bad_pose", camera_override=moved)
    # A frame-id disagreement must fail the temporal association check.
    _make_verification_episode(
        tmp_path / "bad_time",
        "episode_bad_time",
        frame_id=103896592,
        camera_frame=103896593,
    )
    result = build_dataset(tmp_path)
    by_episode = {
        sample["learning"]["episode_group_id"]: sample for sample in result.samples
    }
    bad_pose = by_episode["session-episode_bad_pose"]
    assert bad_pose["carla_ground_truth"]["gt_occupancy"] == "UNKNOWN"
    assert "projection_mismatch" in bad_pose["carla_ground_truth"]["gt_issues"]

    bad_time = by_episode["session-episode_bad_time"]
    assert bad_time["carla_ground_truth"]["gt_occupancy"] == "UNKNOWN"
    assert "frame_mismatch" in bad_time["carla_ground_truth"]["gt_issues"]


def test_gt_occupied_reconstruction_and_threshold_constant() -> None:
    assert OCCUPIED_INTRUSION_RATIO_MIN == production_autonomous._MIN_OCCUPIED_INTRUSION_RATIO
    actor = {
        "actor_id": 7,
        "role_name": "vln_cap07a_parked_bay11",
        "type_id": "vehicle.dodge.charger",
        "center": [-9.5, -16.14, 6.5475],
        "half_extents": [2.503, 0.9405, 0.7702],
        "z_min": 5.7683,
        "z_max": 7.3267,
        "distance_m": 0.01,
    }
    expected = _intrusion(actor, "bay11", 0.0)
    assert expected >= OCCUPIED_INTRUSION_RATIO_MIN
    records = actor_records_from_payload(
        [actor], recorded_ratios={7: {"intrusion_3d_ratio": expected}}
    )
    projected = _projected_bays()[1]
    evidence = TargetEvidence(
        target_bay_id="bay11",
        frame_id=103896225,
        timestamp="2026-11-13T07:48:47Z",
        camera=CameraPose(
            x=CAMERA["x"],
            y=CAMERA["y"],
            z=CAMERA["z"],
            yaw_deg=CAMERA["yaw"],
            pitch_deg=CAMERA["pitch"],
            roll_deg=CAMERA["roll"],
        ),
        fov_deg=110.0,
        width=1280,
        height=720,
        projected_corners=[tuple(point) for point in projected["corners"]],
        floor_z=FLOOR_Z,
        actors=records,
        recorded_max_intrusion=expected,
        recorded_includes_ego=False,
        occluder_unknown=False,
        occlusion_present=True,
        occlusion_method="geometric_line_of_sight_v1",
        ego_actor_id=1256,
        ego_pose=EGO,
    )
    gt = annotate_target(evidence)
    assert gt["gt_occupancy"] == "OCCUPIED"
    assert gt["gt_obstacle_relation"] in ("INSIDE_TARGET", "INTERSECTS_TARGET")
    assert gt["gt_label_confidence"] == "HIGH"
    assert gt["gt_geometry_consistency"]["ratio_check"] in ("MATCH", "PER_ACTOR_MATCH")


def test_sft_target_follows_prompt_label_order(tmp_path: Path) -> None:
    _make_episode(tmp_path)
    sample = build_dataset(tmp_path).samples[0]
    assert sample["learning"]["sft"]["eligible"] is True
    assert sample["learning"]["sft"]["target"] == "A: 空闲\nB: 占用\nSelected: A"
    assert sample["learning"]["sft"]["target_source"] == "CARLA_GEOMETRY"


def test_real03_three_verification_frames(tmp_path: Path) -> None:
    result = build_dataset(
        REPO_ROOT / "docs/evidence",
        episode_filter=["vln-avp-cap-12-03-05-03a-gate-a-real-03"],
    )
    verification = {
        sample["provenance"]["source_frame_ids"][0]: sample
        for sample in result.samples
        if sample["provenance"]["record_kind"] == "target_verification"
    }
    for frame in (103896592, 103896617, 103896642):
        assert frame in verification, f"missing REAL-03 frame {frame}"
        sample = verification[frame]
        assert sample["observation"]["target_bay_id"] == "bay11"
        assert sample["carla_ground_truth"]["gt_occupancy"] == "VACANT"
        assert sample["carla_ground_truth"]["gt_label_confidence"] == "HIGH"
        assert sample["model_prediction"]["predicted_occupancy"] == "OCCUPIED"
        assert sample["learning"]["aux_labels"]["production_evidence_status"] == "INVALID"
        assert sample["provenance"]["image_hash_status"] == "MATCH"
        assert (
            sample["observation"]["model_input_region"]["status"] == "MISMATCHED"
        )
        assert sample["learning"]["train_eligibility"] != "OCCUPANCY_SFT"

    binding = [
        sample
        for sample in result.samples
        if sample["provenance"]["record_kind"] == "binding_candidate_set"
        and sample["learning"]["sft"]["eligible"]
    ]
    assert len(binding) == 2
    for sample in binding:
        target = next(
            entry
            for entry in sample["targets"]
            if entry["role"] == "REQUESTED_TARGET"
        )
        assert target["bay_id"] == "bay11"
        assert target["gt"]["gt_occupancy"] == "VACANT"


def test_duplicate_build_does_not_duplicate_sample_ids(tmp_path: Path) -> None:
    _make_episode(tmp_path)
    first = build_dataset(tmp_path)
    second = build_dataset(tmp_path)
    ids = [sample["sample_id"] for sample in first.samples]
    assert len(ids) == len(set(ids))
    assert ids == [sample["sample_id"] for sample in second.samples]
