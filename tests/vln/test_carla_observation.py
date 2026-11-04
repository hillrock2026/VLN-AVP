"""Tests for the CARLA observation adapter and its cleanup helpers.

Nothing here imports ``carla`` or contacts the model service. The tests cover
the pure conversions and the existing NAV-09 decision chain with a fake model,
plus the settings/actor cleanup helpers used by the runnable script.
"""

from __future__ import annotations

import hashlib
import math
import struct
import zlib

import pytest

from vln.carla import (
    INTENT_REJECTED,
    MODEL_OUTPUT_INVALID,
    MODEL_REQUEST_FAILED,
    SUCCESS,
    CameraFrame,
    CarlaObservationError,
    CarlaVisualObservation,
    InvalidCameraFrame,
    bgra_to_rgb,
    generate_and_decide,
    write_rgb_png,
)
from vln.carla.observation import DecisionOutcome
from vln.carla.session import (
    SETTINGS_FIELDS,
    destroy_actors,
    leftover_actors,
    restore_settings,
    settings_snapshot,
)
from vln.nav import VehiclePose
from vln.vlm.model_client import ModelCallError


# ----------------------------------------------------------------------
# BGRA -> RGB
# ----------------------------------------------------------------------


def test_bgra_to_rgb_drops_alpha_and_swaps_channels() -> None:
    raw = bytes([10, 20, 30, 255, 40, 50, 60, 0])
    assert bgra_to_rgb(raw, 2, 1) == bytes([30, 20, 10, 60, 50, 40])


@pytest.mark.parametrize(
    "raw, width, height",
    [
        (b"", 1, 1),
        (b"\x00\x00\x00\xff", 2, 1),
        (b"\x00\x00\x00\xff", 0, 1),
        (b"\x00\x00\x00\xff", 1, 0),
        (b"\x00\x00\x00\xff", -1, 1),
        (b"\x00\x00\x00\xff", 1.0, 1),
    ],
)
def test_invalid_frames_are_rejected(raw: bytes, width: object, height: object) -> None:
    with pytest.raises(InvalidCameraFrame):
        bgra_to_rgb(raw, width, height)  # type: ignore[arg-type]


def test_non_bytes_buffer_is_rejected() -> None:
    with pytest.raises(InvalidCameraFrame, match="bytes or bytearray"):
        bgra_to_rgb([0, 0, 0, 0], 1, 1)  # type: ignore[arg-type]


def test_camera_frame_from_bgra_records_identity_and_delta() -> None:
    frame = CameraFrame.from_bgra(
        frame_id=17,
        timestamp=3.5,
        width=2,
        height=1,
        raw_bgra=bytes([10, 20, 30, 255, 40, 50, 60, 0]),
        sim_frame=19,
    )
    assert frame.rgb == bytes([30, 20, 10, 60, 50, 40])
    meta = frame.to_metadata()
    assert meta["frame_id"] == 17
    assert meta["sim_frame"] == 19
    assert meta["frame_delta"] == 2
    assert meta["rgb_sha256"] == hashlib.sha256(frame.rgb).hexdigest()


def test_camera_frame_rejects_inconsistent_rgb_and_timestamp() -> None:
    with pytest.raises(InvalidCameraFrame):
        CameraFrame(frame_id=1, timestamp=0.0, width=2, height=2, rgb=b"\x00" * 6)
    with pytest.raises(InvalidCameraFrame):
        CameraFrame(
            frame_id=1,
            timestamp=float("nan"),
            width=1,
            height=1,
            rgb=b"\x00" * 3,
        )
    with pytest.raises(InvalidCameraFrame):
        CameraFrame(frame_id=-1, timestamp=0.0, width=1, height=1, rgb=b"\x00" * 3)


# ----------------------------------------------------------------------
# PNG writer
# ----------------------------------------------------------------------


def _read_png_ihdr_and_pixels(path) -> tuple[int, int, bytes]:
    data = path.read_bytes()
    assert data.startswith(b"\x89PNG\r\n\x1a\n")
    pos = 8
    width = height = None
    idat = b""
    while pos < len(data):
        length = struct.unpack(">I", data[pos:pos + 4])[0]
        tag = data[pos + 4:pos + 8]
        body = data[pos + 8:pos + 8 + length]
        pos += 12 + length
        if tag == b"IHDR":
            width, height, depth, color = struct.unpack(">IIBB", body[:10])
            assert (depth, color) == (8, 2)
        elif tag == b"IDAT":
            idat += body
        elif tag == b"IEND":
            break
    assert width is not None and height is not None
    raw = zlib.decompress(idat)
    stride = width * 3
    pixels = bytearray()
    for y in range(height):
        assert raw[y * (stride + 1)] == 0
        pixels.extend(raw[y * (stride + 1) + 1:(y + 1) * (stride + 1)])
    return width, height, bytes(pixels)


def test_write_rgb_png_preserves_exact_pixels(tmp_path) -> None:
    rgb = bytes([255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255])
    path = tmp_path / "frame.png"
    write_rgb_png(str(path), rgb, 2, 2)
    width, height, decoded = _read_png_ihdr_and_pixels(path)
    assert (width, height) == (2, 2)
    assert decoded == rgb


def test_write_rgb_png_rejects_wrong_buffer(tmp_path) -> None:
    with pytest.raises(CarlaObservationError):
        write_rgb_png(str(tmp_path / "bad.png"), b"\x00" * 5, 2, 1)


# ----------------------------------------------------------------------
# Observation mapping
# ----------------------------------------------------------------------


def _make_observation(tmp_path) -> CarlaVisualObservation:
    raw = bytes([10, 20, 30, 255, 40, 50, 60, 0])
    path = tmp_path / "frame.png"
    write_rgb_png(str(path), bgra_to_rgb(raw, 2, 1), 2, 1)
    data = path.read_bytes()
    return CarlaVisualObservation(
        frame=CameraFrame.from_bgra(
            frame_id=42,
            timestamp=7.25,
            width=2,
            height=1,
            raw_bgra=raw,
            sim_frame=43,
        ),
        image_path=str(path),
        image_sha256=hashlib.sha256(data).hexdigest(),
        image_size_bytes=len(data),
        pose=VehiclePose(x=1.5, y=-2.0, heading=0.25),
        instruction="观察当前停车场并选择下一步方向。",
        prompt="PROMPT WITH REAL FRAME AND POSE",
    )


def test_observation_maps_image_path_and_metadata(tmp_path) -> None:
    observation = _make_observation(tmp_path)
    assert observation.model_observation() == observation.image_path
    meta = observation.to_metadata()
    assert meta["image_sha256"] == observation.image_sha256
    assert meta["frame"]["frame_id"] == 42
    assert meta["frame"]["frame_delta"] == 1
    assert meta["pose"] == {"x": 1.5, "y": -2.0, "heading": 0.25}
    assert meta["instruction"] == observation.instruction
    assert meta["prompt"] == observation.prompt


def test_observation_rejects_bad_hash_and_blank_instruction(tmp_path) -> None:
    observation = _make_observation(tmp_path)
    with pytest.raises(CarlaObservationError):
        CarlaVisualObservation(
            frame=observation.frame,
            image_path=observation.image_path,
            image_sha256="not-a-hash",
            image_size_bytes=observation.image_size_bytes,
            pose=observation.pose,
            instruction=observation.instruction,
            prompt=observation.prompt,
        )
    with pytest.raises(CarlaObservationError):
        CarlaVisualObservation(
            frame=observation.frame,
            image_path=observation.image_path,
            image_sha256=observation.image_sha256,
            image_size_bytes=observation.image_size_bytes,
            pose=observation.pose,
            instruction="   ",
            prompt=observation.prompt,
        )


# ----------------------------------------------------------------------
# Model call -> parse -> verify -> map
# ----------------------------------------------------------------------

_VALID_BLOCK = """Target: B1
Identified as: B1
Visible: 是
Relative position: RIGHT
Next direction: RIGHT
Evidence: 画面右侧墙面可见 B1 区域标识。
"""


class _FakeModel:
    def __init__(self, output=None, error=None) -> None:
        self.output = output
        self.error = error
        self.calls: list[tuple[object, str]] = []

    def generate(self, observation: object, instruction: str) -> str:
        self.calls.append((observation, instruction))
        if self.error is not None:
            raise self.error
        return self.output


def _decide(tmp_path, output=None, error=None) -> tuple[DecisionOutcome, _FakeModel, CarlaVisualObservation]:
    observation = _make_observation(tmp_path)
    model = _FakeModel(output=output, error=error)
    outcome = generate_and_decide(
        model, observation, expected_identity="B1", intent_id="carla-test-intent"
    )
    return outcome, model, observation


def test_valid_block_produces_a_valid_intent(tmp_path) -> None:
    outcome, model, observation = _decide(tmp_path, output=_VALID_BLOCK)
    assert outcome.status == SUCCESS
    assert outcome.decision is not None
    assert outcome.directive is not None
    assert outcome.directive.direction == "RIGHT"
    assert outcome.intent is not None
    assert outcome.intent.intent_id == "carla-test-intent"
    assert outcome.intent.target.x == observation.pose.x
    assert outcome.intent.target.y == observation.pose.y
    expected_heading = ((observation.pose.heading - math.pi / 2 + math.pi) % (2 * math.pi)) - math.pi
    assert outcome.intent.target.heading == pytest.approx(expected_heading)
    assert model.calls == [(observation.image_path, observation.prompt)]
    assert outcome.raw_model_output == _VALID_BLOCK


def test_identity_mismatch_is_rejected_without_an_intent(tmp_path) -> None:
    output = _VALID_BLOCK.replace("Identified as: B1", "Identified as: B2")
    outcome, _, _ = _decide(tmp_path, output=output)
    assert outcome.status == INTENT_REJECTED
    assert outcome.error_type == "TargetIdentityMismatchError"
    assert outcome.decision is not None
    assert outcome.directive is None
    assert outcome.intent is None


def test_invisible_target_is_rejected(tmp_path) -> None:
    output = _VALID_BLOCK.replace("Visible: 是", "Visible: 否").replace(
        "Relative position: RIGHT", "Relative position: 无法确定"
    ).replace("Next direction: RIGHT", "Next direction: 无法确定")
    outcome, _, _ = _decide(tmp_path, output=output)
    assert outcome.status == INTENT_REJECTED
    assert outcome.error_type == "TargetNotVisibleError"
    assert outcome.intent is None


def test_insufficient_evidence_is_rejected(tmp_path) -> None:
    output = _VALID_BLOCK.replace(
        "Evidence: 画面右侧墙面可见 B1 区域标识。", "Evidence: 无法确定"
    )
    outcome, _, _ = _decide(tmp_path, output=output)
    assert outcome.status == INTENT_REJECTED
    assert outcome.error_type == "EvidenceInsufficientError"
    assert outcome.intent is None


def test_missing_field_is_model_output_invalid(tmp_path) -> None:
    outcome, _, _ = _decide(tmp_path, output="Target: B1\nVisible: 是\n")
    assert outcome.status == MODEL_OUTPUT_INVALID
    assert outcome.error_type == "VisualDecisionParseError"
    assert outcome.intent is None


def test_duplicate_conclusion_block_is_rejected(tmp_path) -> None:
    """The real first-run shape: a reasoning block plus a repeated final block."""

    output = _VALID_BLOCK + "\n</think>\n" + _VALID_BLOCK
    outcome, _, _ = _decide(tmp_path, output=output)
    assert outcome.status == MODEL_OUTPUT_INVALID
    assert outcome.error_type == "VisualDecisionParseError"
    assert "duplicate field" in outcome.error_message
    assert outcome.intent is None


def test_json_instead_of_the_required_block_is_rejected(tmp_path) -> None:
    raw = '{"contract_version":"1","intent_id":"x","action":"parking.move","target":{"x":0,"y":0,"heading":0}}'
    outcome, _, _ = _decide(tmp_path, output=raw)
    assert outcome.status == MODEL_OUTPUT_INVALID
    assert outcome.error_type == "VisualDecisionParseError"
    assert outcome.intent is None


def test_off_vocabulary_direction_is_rejected(tmp_path) -> None:
    output = _VALID_BLOCK.replace("Next direction: RIGHT", "Next direction: 右转")
    outcome, _, _ = _decide(tmp_path, output=output)
    assert outcome.status == INTENT_REJECTED
    assert outcome.error_type == "VisualDecisionValidationError"
    assert outcome.intent is None


def test_model_transport_error_produces_no_intent(tmp_path) -> None:
    outcome, _, _ = _decide(tmp_path, error=ModelCallError("service down"))
    assert outcome.status == MODEL_REQUEST_FAILED
    assert outcome.error_type == "ModelCallError"
    assert outcome.raw_model_output is None
    assert outcome.intent is None


def test_non_string_model_output_is_a_request_failure(tmp_path) -> None:
    outcome, _, _ = _decide(tmp_path, output=123)
    assert outcome.status == MODEL_REQUEST_FAILED
    assert outcome.error_type == "ModelReturnTypeError"
    assert outcome.intent is None


# ----------------------------------------------------------------------
# World settings and actor cleanup helpers
# ----------------------------------------------------------------------


class _FakeSettings:
    def __init__(self, **values) -> None:
        for name in SETTINGS_FIELDS:
            setattr(self, name, values.get(name))


class _FakeWorld:
    def __init__(self, settings) -> None:
        self.settings = settings
        self.applied = []

    def get_settings(self):
        return self.settings

    def apply_settings(self, settings) -> None:
        self.applied.append(settings)
        self.settings = settings


def test_settings_snapshot_is_restored_exactly() -> None:
    original = _FakeSettings(
        synchronous_mode=False,
        no_rendering_mode=False,
        fixed_delta_seconds=None,
        substepping=True,
        max_substeps=10,
        max_substep_delta_time=0.01,
    )
    world = _FakeWorld(original)
    snapshot = settings_snapshot(world.get_settings())
    world.get_settings().synchronous_mode = True
    world.get_settings().fixed_delta_seconds = 0.05
    restored = restore_settings(world, snapshot)
    assert restored == snapshot
    assert world.settings.synchronous_mode is False
    assert world.settings.fixed_delta_seconds is None
    assert len(world.applied) == 1


def test_restore_rejects_an_incomplete_snapshot() -> None:
    world = _FakeWorld(_FakeSettings(synchronous_mode=False))
    with pytest.raises(ValueError):
        restore_settings(world, {"synchronous_mode": False})


class _FakeActor:
    def __init__(self, name: str, alive: bool = True, fail: bool = False) -> None:
        self.name = name
        self.is_alive = alive
        self.fail = fail
        self.destroyed = False

    def destroy(self) -> None:
        if self.fail:
            raise RuntimeError(f"cannot destroy {self.name}")
        self.destroyed = True
        self.is_alive = False


def test_destroy_actors_skips_dead_and_reports_failures() -> None:
    alive = _FakeActor("alive")
    dead = _FakeActor("dead", alive=False)
    failing = _FakeActor("failing", fail=True)
    errors = destroy_actors([alive, dead, failing])
    assert alive.destroyed is True
    assert dead.destroyed is False
    assert len(errors) == 1 and "cannot destroy failing" in errors[0]["message"]


class _FakeActorWithMethod:
    """Actor with is_alive() method (old CARLA style)."""
    def __init__(self, name: str, alive: bool = True) -> None:
        self.name = name
        self._alive = alive
        self.destroyed = False

    def is_alive(self) -> bool:
        return self._alive

    def destroy(self) -> None:
        self.destroyed = True
        self._alive = False


class _FakeActorWithProperty:
    """Actor with is_alive property (CARLA 0.10.0 style)."""
    def __init__(self, name: str, alive: bool = True) -> None:
        self.name = name
        self._alive = alive
        self.destroyed = False

    @property
    def is_alive(self) -> bool:
        return self._alive

    def destroy(self) -> None:
        self.destroyed = True
        self._alive = False


def test_destroy_actors_handles_is_alive_method_true() -> None:
    actor = _FakeActorWithMethod("test", alive=True)
    errors = destroy_actors([actor])
    assert actor.destroyed is True
    assert len(errors) == 0


def test_destroy_actors_handles_is_alive_method_false() -> None:
    actor = _FakeActorWithMethod("test", alive=False)
    errors = destroy_actors([actor])
    assert actor.destroyed is False
    assert len(errors) == 0


def test_destroy_actors_handles_is_alive_property_true() -> None:
    actor = _FakeActorWithProperty("test", alive=True)
    errors = destroy_actors([actor])
    assert actor.destroyed is True
    assert len(errors) == 0


def test_destroy_actors_handles_is_alive_property_false() -> None:
    actor = _FakeActorWithProperty("test", alive=False)
    errors = destroy_actors([actor])
    assert actor.destroyed is False
    assert len(errors) == 0


def test_destroy_actors_handles_missing_is_alive() -> None:
    """Actor without is_alive attribute should be treated as alive."""
    class MinimalActor:
        def __init__(self):
            self.destroyed = False
        def destroy(self):
            self.destroyed = True
    
    actor = MinimalActor()
    errors = destroy_actors([actor])
    assert actor.destroyed is True
    assert len(errors) == 0


def test_destroy_actors_handles_is_alive_read_exception() -> None:
    """If is_alive() call raises an exception, skip the actor and record error."""
    class BrokenActor:
        def __init__(self):
            self.id = 999
            self.destroyed = False
        
        def is_alive(self):
            raise RuntimeError("cannot check is_alive")
        
        def destroy(self):
            self.destroyed = True
    
    actor = BrokenActor()
    errors = destroy_actors([actor])
    assert actor.destroyed is False
    assert len(errors) == 1
    assert errors[0]["operation"] == "check_alive"
    assert errors[0]["actor_id"] == 999
    assert "cannot check is_alive" in errors[0]["message"]


def test_destroy_actors_handles_is_alive_property_read_exception() -> None:
    """If is_alive property read raises an exception, skip the actor and record error."""
    class BrokenPropertyActor:
        def __init__(self):
            self.id = 888
            self.destroyed = False
        
        @property
        def is_alive(self):
            raise RuntimeError("cannot read is_alive property")
        
        def destroy(self):
            self.destroyed = True
    
    actor = BrokenPropertyActor()
    errors = destroy_actors([actor])
    assert actor.destroyed is False
    assert len(errors) == 1
    assert errors[0]["operation"] == "check_alive"
    assert errors[0]["actor_id"] == 888
    assert "cannot read is_alive property" in errors[0]["message"]


class _FakeActorCollection(list):
    pass


class _FakeActorWorld:
    def __init__(self, actors) -> None:
        self._actors = actors

    def get_actors(self):
        return _FakeActorCollection(self._actors)


class _FakeRoleActor:
    def __init__(self, role: str) -> None:
        self.attributes = {"role_name": role}


def test_leftover_actors_filters_by_role_prefix() -> None:
    world = _FakeActorWorld([
        _FakeRoleActor("vln_ego"),
        _FakeRoleActor("vln_camera"),
        _FakeRoleActor("some_other"),
        _FakeRoleActor(""),
    ])
    found = leftover_actors(world)
    assert len(found) == 2
    assert all(a.attributes["role_name"].startswith("vln_") for a in found)
