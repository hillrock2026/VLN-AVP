"""CAP-15-AUTO-SKILL-DEMO-01A observation identity and provenance tests.

Everything here is offline: synthetic snapshot metadata and real bytes on disk
exercise the same contract the live bootstrap archives. No CARLA import and no
model call is made.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import replace
from pathlib import Path

import pytest

from vln.carla.scene_bootstrap import (
    MAX_FRAME_DELTA,
    ObservationView,
    assert_no_predefined_target,
    assess_scene_novelty,
    build_model_call_record,
    build_observation_view,
    build_scene_identity,
    content_revision,
    load_w7_reference,
    render_scene_report,
    validate_model_calls,
    validate_scene_identity,
)

MAP = "Carla/Maps/UndergroundCarPark"
REPO_ROOT = Path(__file__).resolve().parents[2]


def _sha(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _snapshot_meta(
    *,
    snapshot_id: str = "snap-0001",
    ego_id: int = 42,
    frame: int = 1000,
    speed: float = 0.0,
    map_name: str = MAP,
    available: bool = True,
    ego_xy=(12.0, -23.0),
):
    return {
        "schema_version": "1",
        "snapshot_id": snapshot_id,
        "timestamp_utc": "2026-11-29T12:00:00+00:00",
        "world_identity": {"map_name": map_name, "map_available": True},
        "ego_state": {
            "available": available,
            "actor_id": ego_id,
            "role_name": "vln_autoskill01a_ego",
            "type_id": "vehicle.dodge.charger",
            "world_location_m": [ego_xy[0], ego_xy[1], 5.8],
            "world_rotation_deg": [0.0, -90.0, 0.0],
            "speed_mps": speed,
            "frame": frame,
            "captured_at_utc": "2026-11-29T12:00:00+00:00",
            "source": "live CARLA ego actor",
        },
        "actors": [],
        "dynamic_obstacles": [],
        "static_obstacles": [{"id": "env:1"}, {"id": "env:2"}],
        "road_topology": {"map_available": True},
        "occupancy_evidence": {"status": "UNKNOWN", "decision": None},
        "collection_status": {"overall": "COMPLETE"},
        "geometry_evidence": {},
        "coordinate_frame": "carla_world",
        "units": {},
        "source_provenance": {},
    }


def _view(tmp_path: Path, view_id: str = "front", sim_frame: int = 1000, body: bytes = b"png-bytes"):
    rel = f"observation_views/{view_id}.png"
    path = tmp_path / rel
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(body)
    return build_observation_view(
        view_id=view_id,
        file=rel,
        path=path,
        rgb_sha256=_sha(b"rgb-" + body),
        width=960,
        height=540,
        frame_id=sim_frame,
        sim_frame=sim_frame,
        timestamp_s=1.5,
        relative_transform={"translation": {"x": 0.1, "y": 0.0, "z": 1.55}},
        absolute_transform={"location": {"x": 12.0, "y": -23.0, "z": 7.35}},
    )


def _identity(tmp_path: Path, **meta_kwargs):
    meta = _snapshot_meta(**meta_kwargs)
    views = [_view(tmp_path, "front", sim_frame=meta["ego_state"]["frame"])]
    identity = build_scene_identity(
        map_name=MAP,
        snapshot_metadata=meta,
        ego_actor_id=meta["ego_state"]["actor_id"],
        ego_role_name="vln_autoskill01a_ego",
        views=views,
    )
    return identity, meta, views


def test_content_revision_is_deterministic_and_sensitive():
    a = content_revision("v1", MAP, "snap-1", 1000, [("front", "a" * 64)])
    b = content_revision("v1", MAP, "snap-1", 1000, [("front", "a" * 64)])
    c = content_revision("v1", MAP, "snap-1", 1001, [("front", "a" * 64)])
    d = content_revision("v1", MAP, "snap-1", 1000, [("front", "b" * 64)])
    assert a == b
    assert a != c
    assert a != d
    assert a >= 0


def test_scene_id_is_map_and_snapshot_and_revision_matches(tmp_path):
    identity, meta, views = _identity(tmp_path)
    assert identity.scene_id == f"{MAP}:snap-0001"
    expected = content_revision(
        "1",
        MAP,
        "snap-0001",
        1000,
        sorted((v.view_id, v.sha256) for v in views),
    )
    assert identity.observation_revision == expected


def test_build_identity_rejects_snapshot_ego_mismatch(tmp_path):
    meta = _snapshot_meta(ego_id=7)
    with pytest.raises(ValueError):
        build_scene_identity(
            map_name=MAP,
            snapshot_metadata=meta,
            ego_actor_id=99,
            ego_role_name="ego",
            views=[_view(tmp_path)],
        )


def test_validate_scene_identity_passes_on_consistent_bundle(tmp_path):
    identity, meta, _ = _identity(tmp_path)
    assert validate_scene_identity(identity, meta, tmp_path) == ()


def test_validate_scene_identity_detects_tampered_image(tmp_path):
    identity, meta, views = _identity(tmp_path)
    (tmp_path / views[0].file).write_bytes(b"tampered")
    problems = validate_scene_identity(identity, meta, tmp_path)
    assert any("image sha256 mismatch" in item for item in problems)


def test_validate_scene_identity_detects_nonstationary_ego(tmp_path):
    identity, meta, _ = _identity(tmp_path)
    meta = _snapshot_meta(speed=1.5)
    problems = validate_scene_identity(identity, meta, tmp_path)
    assert any("not stationary" in item for item in problems)


def test_validate_scene_identity_detects_revision_mismatch(tmp_path):
    identity, meta, _ = _identity(tmp_path)
    tampered = replace(
        identity, observation_revision=identity.observation_revision + 1
    )
    problems = validate_scene_identity(tampered, meta, tmp_path)
    assert any("observation_revision mismatch" in item for item in problems)


def test_validate_scene_identity_detects_stale_view(tmp_path):
    identity, meta, _ = _identity(tmp_path)
    stale_view = _view(tmp_path, "front", sim_frame=1000 - MAX_FRAME_DELTA - 5)
    tampered = replace(identity, views=(stale_view,))
    problems = validate_scene_identity(tampered, meta, tmp_path)
    assert any("frames from the snapshot" in item for item in problems)


def _model_call(identity, view, raw_text="模型说：我看到地面标线 15，可能是通道编号。", scene_id=None):
    return build_model_call_record(
        task_id="parking_space_recognition",
        prompt_id="cap15-demo01a/parking_space_recognition",
        instruction="请识别停车位。",
        view=view,
        identity=identity,
        raw_response=raw_text,
        response_metadata={
            "image": {"sha256": view.sha256, "media_type": "image/png"},
            "finish_reason": "stop",
            "usage": {"completion_tokens": 20},
        },
        request_config={"max_new_tokens": 512, "temperature": 0.0},
        started_utc="2026-11-29T12:00:01+00:00",
        finished_utc="2026-11-29T12:00:13+00:00",
        duration_s=12.0,
    )


def test_model_call_preserves_raw_uncertain_text(tmp_path):
    identity, _, views = _identity(tmp_path)
    raw = "模型说：15 可能是通道编号，我不确定；右侧编号看不清。"
    record = _model_call(identity, views[0], raw_text=raw)
    assert record["response"]["raw_text"] == raw
    assert record["scene_id"] == identity.scene_id
    assert record["observation_revision"] == identity.observation_revision
    assert validate_model_calls(
        [record], identity, {views[0].view_id: views[0]}, tmp_path
    ) == ()


def test_validate_model_calls_detects_cross_scene_and_empty(tmp_path):
    identity, _, views = _identity(tmp_path)
    good = _model_call(identity, views[0])
    cross = dict(good)
    cross["scene_id"] = "Carla/Maps/Other:snap-x"
    empty = _model_call(identity, views[0], raw_text="   ")
    problems = validate_model_calls(
        [cross, empty], identity, {views[0].view_id: views[0]}, tmp_path
    )
    assert any("scene_id does not match" in item for item in problems)
    assert any("empty response" in item for item in problems)


def test_no_predefined_target_keys_and_loader_drops_target(tmp_path):
    config = tmp_path / "w7.json"
    config.write_text(
        json.dumps(
            {
                "start_node": "w7",
                "spawn": {"x": -4.2, "y": -11.7, "z": 6.7, "yaw_deg": -90.0},
                "target_bay": "bay03",
            }
        ),
        encoding="utf-8",
    )
    reference = load_w7_reference(config)
    assert reference is not None
    assert "target_bay" not in reference
    assert set(reference) == {"config_path", "start_node", "spawn", "note"}
    assert assert_no_predefined_target({}) == ()
    assert "target_bay" in assert_no_predefined_target({"target_bay": "x"})


def test_novelty_distinguishes_area_and_map(tmp_path):
    identity, meta, _ = _identity(tmp_path)
    reference = {
        "config_path": "configs/cap12_w7_yaw90_scenario.json",
        "start_node": "w7",
        "spawn": {"x": -4.2, "y": -11.7, "z": 6.7, "yaw_deg": -90.0},
    }
    same_map = assess_scene_novelty(
        identity, meta, w7_reference=reference, w7_map_name=MAP
    )
    assert same_map["verdict"] == "DIFFERENT_PARKING_AREA_SAME_MAP"
    assert same_map["same_map_asset_as_w7"] is True
    assert same_map["depends_on_predefined_w7_target"] is False
    assert same_map["w7_baseline"]["ego_to_w7_spawn_distance_m"] > 10.0

    other_map = assess_scene_novelty(
        identity, meta, w7_reference=reference, w7_map_name="Carla/Maps/Town10HD"
    )
    assert other_map["verdict"] == "DIFFERENT_MAP"
    assert other_map["same_map_asset_as_w7"] is False


def test_novelty_flags_a_target_dependency(tmp_path):
    identity, meta, _ = _identity(tmp_path)
    novelty = assess_scene_novelty(
        identity, meta, w7_map_name=MAP, scene_config={"target_bay": "x"}
    )
    assert novelty["depends_on_predefined_w7_target"] is True
    assert novelty["predefined_target_keys_present"] == ["target_bay"]


def test_report_renders_provenance_and_boundaries(tmp_path):
    identity, meta, views = _identity(tmp_path)
    novelty = assess_scene_novelty(identity, meta, w7_map_name=MAP)
    report = render_scene_report(
        identity_metadata=identity.to_metadata(),
        snapshot_metadata=meta,
        novelty=novelty,
        model_calls=[_model_call(identity, views[0])],
        provenance={
            "carla_endpoint": "127.0.0.1:2000",
            "server_version": "0.10.0",
            "client_version": "0.10.0",
            "model_endpoint": "http://127.0.0.1:8100",
            "model_name": "ZDTaichu5.0-9B",
            "spawn_point_index": 16,
            "spawn_transform": {"location": {"x": 12.0, "y": -23.0, "z": 6.7}},
            "cleanup": {"leftover_vln_actors": 0, "settings_restored": True},
        },
        validation_problems=(),
        observation_problems=(),
    )
    assert "observation integrity: `PASS`" in report
    assert "no Agent-Kernel session and no vehicle motion" in report
    assert "Taichu raw inference archive" in report
    assert "Parking area geometry (observed)" in report
    assert "Observation limitations" in report
    assert "leftover `vln_` actors `0`" in report
    assert "settings restored `True`" in report


def test_bootstrap_script_has_no_parking_target_dependency():
    source = (
        REPO_ROOT / "scripts" / "cap15_auto_skill_demo01a_scene_bootstrap.py"
    ).read_text(encoding="utf-8")
    for forbidden in (
        "bay03",
        "bay11",
        "PARKING_SLOT_XY",
        "vln.carla.target_profiles",
        "vln.carla.underground_carpark_parking",
        "build_bay03_entry_route",
    ):
        assert forbidden not in source
    for required in (
        "collect_scene_snapshot",
        "ZDTaichuServerBackend",
        "scene_bootstrap",
        "cleanup_session",
    ):
        assert required in source