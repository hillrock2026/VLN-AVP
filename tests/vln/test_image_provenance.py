"""Offline tests for image provenance on the model-request path.

Everything here is local: no CARLA, no model service and no socket. The fake
HTTP opener records the exact body the client would have sent, which is what
lets these tests check the *serialized* image digest independently.
"""

from __future__ import annotations

import base64
import hashlib
import importlib.util
import json
from pathlib import Path

import pytest
from PIL import Image

from vln.vlm import image_provenance as provenance
from vln.vlm import server_client as server_client_module
from vln.vlm.image_input import ImageInputError, load_image_part
from vln.vlm.server_client import (
    ServerClientError,
    ZDTaichuServerBackend,
    build_image_messages,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
_BRIDGE_PATH = REPO_ROOT / "scripts" / "taichu_planner_bridge.py"
_TOKEN = "provenance-test-token"
_INSTRUCTION = "判断高亮地面范围内是否有车辆"


# ----------------------------------------------------------------------
# Fixtures: a PNG on disk and a fake HTTP opener
# ----------------------------------------------------------------------


@pytest.fixture()
def png_file(tmp_path: Path) -> Path:
    path = tmp_path / "frame.png"
    Image.new("RGB", (4, 3), (10, 20, 30)).save(path, format="PNG")
    return path


@pytest.fixture()
def jpeg_file(tmp_path: Path) -> Path:
    path = tmp_path / "frame.jpg"
    Image.new("RGB", (4, 3), (10, 20, 30)).save(path, format="JPEG")
    return path


class _Response:
    def __init__(self, body: bytes) -> None:
        self._body = body
        self.status = 200

    def read(self, limit: int | None = None) -> bytes:
        return self._body if limit is None else self._body[:limit]

    def __enter__(self) -> "_Response":
        return self

    def __exit__(self, *exc: object) -> bool:
        return False


class _Urlopen:
    def __init__(self, result: object = None, error: Exception | None = None) -> None:
        self._result = result
        self._error = error
        self.calls: list = []

    def __call__(self, request, timeout=None):
        self.calls.append({"request": request, "timeout": timeout})
        if self._error is not None:
            raise self._error
        return self._result


def _chat_response(content: str = "Decision: REQUEST_NEW_OBSERVATION") -> bytes:
    return json.dumps(
        {
            "id": "chatcmpl-provenance",
            "object": "chat.completion",
            "model": "ZDTaichu5.0-9B",
            "choices": [
                {
                    "index": 0,
                    "message": {"role": "assistant", "content": content},
                    "finish_reason": "stop",
                }
            ],
            "usage": {"prompt_tokens": 10, "completion_tokens": 4},
        }
    ).encode("utf-8")


@pytest.fixture()
def fake_urlopen(monkeypatch):
    def _install(result: object = None, error: Exception | None = None) -> _Urlopen:
        opener = _Urlopen(result=result, error=error)
        monkeypatch.setattr(server_client_module._OPENER, "open", opener)
        return opener

    return _install


def _payload_image_bytes(opener: _Urlopen) -> bytes:
    (call,) = opener.calls
    payload = json.loads(call["request"].data.decode("utf-8"))
    uri = payload["messages"][0]["content"][0]["image_url"]["url"]
    return base64.b64decode(uri.split(",", 1)[1], validate=True)


# ----------------------------------------------------------------------
# Test A: the same PNG bytes always hash to the same digest
# ----------------------------------------------------------------------


def test_same_png_bytes_hash_stably(png_file: Path) -> None:
    data = png_file.read_bytes()
    digests = {provenance.sha256_bytes(data) for _ in range(5)}
    assert digests == {hashlib.sha256(data).hexdigest()}

    part = load_image_part(png_file)
    assert part.sha256 == provenance.sha256_bytes(data)
    assert (part.width, part.height) == (4, 3)


# ----------------------------------------------------------------------
# Test B: digest extracted from the final HTTP payload equals the record
# ----------------------------------------------------------------------


def test_final_http_payload_digest_matches_provenance(
    fake_urlopen, png_file: Path
) -> None:
    opener = fake_urlopen(result=_Response(_chat_response()))
    _, metadata = ZDTaichuServerBackend().generate_image_with_metadata(
        str(png_file), _INSTRUCTION
    )

    serialized_bytes = _payload_image_bytes(opener)
    record = metadata["image_provenance"]
    expected = hashlib.sha256(png_file.read_bytes()).hexdigest()

    assert serialized_bytes == png_file.read_bytes()
    assert record["serialized_image_sha256"] == provenance.sha256_bytes(
        serialized_bytes
    )
    assert record["source_image_sha256"] == expected
    assert record["backend_input_sha256"] == expected
    assert record["serialized_image_sha256"] == expected
    assert record["image_index"] == 0
    assert record["payload_image_count"] == 1
    assert (record["image_width"], record["image_height"]) == (4, 3)
    assert record["image_encoding"] == "image/png"
    assert record["derivation"] == "identity"
    assert record["provenance_status"] == "VERIFIED"
    assert record["evidence_level"] == "CLIENT_HTTP_REQUEST"
    assert record["request_timestamp"]

    body = opener.calls[0]["request"].data
    assert metadata["request_body_sha256"] == hashlib.sha256(body).hexdigest()
    assert metadata["response_body_sha256"] == hashlib.sha256(
        _chat_response()
    ).hexdigest()


# ----------------------------------------------------------------------
# Test C: a legitimate re-encode changes the digest but not the relation
# ----------------------------------------------------------------------


def test_transcoded_digest_is_recorded_as_a_relation_not_a_failure(
    png_file: Path, jpeg_file: Path
) -> None:
    source_sha = provenance.sha256_bytes(png_file.read_bytes())
    messages = build_image_messages(load_image_part(jpeg_file), _INSTRUCTION)
    body = json.dumps({"messages": messages}, ensure_ascii=False).encode("utf-8")

    extracted = provenance.extract_payload_images(body)
    assert extracted["status"] == "OK"
    serialized_sha = extracted["images"][0]["sha256"]
    assert serialized_sha == provenance.sha256_bytes(jpeg_file.read_bytes())
    assert serialized_sha != source_sha
    assert extracted["images"][0]["media_type"] == "image/jpeg"

    summary = provenance.summarize_image_provenance(
        backend_sha256=source_sha,
        serialized_sha256=serialized_sha,
        payload_status="OK",
        derivation="transcoded",
    )
    assert summary["checks"]["backend_matches_serialized"] is False
    assert summary["derivation"] == "transcoded"
    # Differing digests describe a conversion; they are not a provenance error.
    assert summary["provenance_status"] == "VERIFIED"


def test_changed_file_is_reported_as_a_mismatch() -> None:
    captured = "a" * 64
    read_later = "b" * 64
    summary = provenance.summarize_image_provenance(
        overlay_sha256=captured,
        bridge_sha256=read_later,
        backend_sha256=read_later,
        serialized_sha256=read_later,
        payload_status="OK",
    )
    assert summary["checks"]["overlay_matches_bridge"] is False
    assert summary["provenance_status"] == "MISMATCH"


# ----------------------------------------------------------------------
# Test D: multiple images keep independent indexes and digests
# ----------------------------------------------------------------------


def test_multiple_images_keep_independent_indexes(png_file: Path, jpeg_file: Path) -> None:
    parts = [load_image_part(png_file), load_image_part(jpeg_file)]
    messages = [
        {
            "role": "user",
            "content": [part.content_part() for part in parts]
            + [{"type": "text", "text": _INSTRUCTION}],
        }
    ]
    body = json.dumps({"messages": messages}, ensure_ascii=False).encode("utf-8")

    extracted = provenance.extract_payload_images(body)
    assert extracted["status"] == "OK"
    assert extracted["count"] == 2
    assert [item["image_index"] for item in extracted["images"]] == [0, 1]
    assert len({item["sha256"] for item in extracted["images"]}) == 2
    assert [item["media_type"] for item in extracted["images"]] == [
        "image/png",
        "image/jpeg",
    ]


# ----------------------------------------------------------------------
# Test E: one request_id links overlay, payload image and raw response
# ----------------------------------------------------------------------


def _load_bridge():
    spec = importlib.util.spec_from_file_location(
        "taichu_planner_bridge_provenance_test", _BRIDGE_PATH
    )
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class _FakeBackend:
    endpoint = "fake://zdt-taichu"
    max_new_tokens = 32
    temperature = 0.0
    enable_thinking = False
    model_name = "fake-taichu"

    def __init__(self, output: str, metadata: dict) -> None:
        self.output = output
        self.metadata = metadata

    def generate_image_with_metadata(self, image_path: str, instruction: str):
        return self.output, dict(self.metadata)


def _context() -> dict:
    return {
        "session_id": "S1",
        "turn": 2,
        "context_revision": 2,
        "phase": "planning",
        "status": "planned",
        "history": [
            {
                "kind": "planning",
                "turn": 1,
                "revision": 1,
                "status": "planned",
                "raw_output_preview": "Target: bay11",
                "domain": {"target": "bay11", "round": 1},
            },
            {
                "kind": "execution",
                "turn": 2,
                "revision": 2,
                "status": "completed",
                "moved_m": 0.0,
                "domain": {"target": "bay11", "round": 2},
            },
        ],
    }


def test_request_id_links_all_three_image_digests(png_file: Path) -> None:
    bridge = _load_bridge()
    image_sha = provenance.sha256_bytes(png_file.read_bytes())
    metadata = {
        "server_response_id": "resp-provenance-1",
        "image_provenance": {
            "source_image_sha256": image_sha,
            "backend_input_sha256": image_sha,
            "serialized_image_sha256": image_sha,
            "serialized_status": "OK",
            "derivation": "identity",
        },
    }
    request = {
        "protocol_version": "1",
        "request_id": "p-001",
        "planner_session_id": "7",
        "session_id": "S1",
        "context_revision": 2,
        "context": _context(),
        "image_path": str(png_file),
        "instruction": _INSTRUCTION,
        "domain": {"stage": "TARGET_VERIFICATION"},
        "token": _TOKEN,
    }
    response = bridge.process_request(
        request,
        expected_token=_TOKEN,
        backend=_FakeBackend("Decision: REQUEST_NEW_OBSERVATION", metadata),
    )

    assert response["status"] == "ok"
    record = response["image_provenance"]
    assert record["request_id"] == "p-001"
    assert record["session_id"] == "S1"
    assert record["bridge_image_sha256"] == image_sha
    assert response["image_sha256"] == image_sha
    assert record["backend_input_sha256"] == image_sha
    assert record["serialized_image_sha256"] == image_sha
    assert record["provenance_status"] == "VERIFIED"
    assert record["evidence_level"] == "CLIENT_HTTP_REQUEST"
    assert response["server_response"]["server_response_id"] == "resp-provenance-1"


def test_bridge_with_real_backend_links_payload_digest_to_request(
    fake_urlopen, png_file: Path
) -> None:
    """The whole client chain: bridge read -> backend read -> HTTP payload."""

    bridge = _load_bridge()
    opener = fake_urlopen(result=_Response(_chat_response()))
    request = {
        "protocol_version": "1",
        "request_id": "p-003",
        "planner_session_id": "9",
        "session_id": "S1",
        "context_revision": 2,
        "context": _context(),
        "image_path": str(png_file),
        "instruction": _INSTRUCTION,
        "domain": {"stage": "TARGET_VERIFICATION"},
        "token": _TOKEN,
    }
    response = bridge.process_request(
        request, expected_token=_TOKEN, backend=ZDTaichuServerBackend()
    )

    assert response["status"] == "ok"
    expected = provenance.sha256_bytes(png_file.read_bytes())
    sent_bytes = _payload_image_bytes(opener)
    record = response["image_provenance"]

    assert provenance.sha256_bytes(sent_bytes) == expected
    assert record["request_id"] == "p-003"
    assert record["bridge_image_sha256"] == expected
    assert record["backend_input_sha256"] == expected
    assert record["serialized_image_sha256"] == expected
    assert record["checks"] == {
        "bridge_matches_backend": True,
        "backend_matches_serialized": True,
    }
    assert record["provenance_status"] == "VERIFIED"
    assert response["server_response"]["image_provenance"][
        "serialized_image_sha256"
    ] == expected


def test_production_script_wires_overlay_and_request_provenance() -> None:
    source = (
        REPO_ROOT / "scripts" / "carla_cap08c01_session_parking.py"
    ).read_text(encoding="utf-8")
    assert "overlay_provenance" in source
    assert "image_provenance_check" in source
    assert "summarize_image_provenance" in source
    # The model still receives the overlay path; provenance does not swap it.
    assert 'client.generate(' in source
    assert 'record["overlay_image"], prompt' in source


# ----------------------------------------------------------------------
# Test F: failures never invent evidence or change the request
# ----------------------------------------------------------------------


def test_provenance_failure_keeps_the_request_and_marks_unavailable(
    fake_urlopen, png_file: Path, monkeypatch
) -> None:
    def _boom(body: bytes):
        raise RuntimeError("provenance extractor failed")

    monkeypatch.setattr(
        server_client_module, "extract_payload_images", _boom
    )
    opener = fake_urlopen(result=_Response(_chat_response()))
    content, metadata = ZDTaichuServerBackend().generate_image_with_metadata(
        str(png_file), _INSTRUCTION
    )

    assert content.startswith("Decision:")
    record = metadata["image_provenance"]
    assert record["provenance_status"] == "UNAVAILABLE"
    assert record["serialized_image_sha256"] is None
    assert record["source_image_sha256"] == provenance.sha256_bytes(
        png_file.read_bytes()
    )
    # The image actually sent is unchanged by the evidence failure.
    assert _payload_image_bytes(opener) == png_file.read_bytes()


def test_invalid_base64_in_payload_is_failed_not_fabricated(png_file: Path) -> None:
    body = json.dumps(
        {
            "messages": [
                {
                    "role": "user",
                    "content": [
                        {
                            "type": "image_url",
                            "image_url": {
                                "url": "data:image/png;base64,not-valid-base64!!"
                            },
                        }
                    ],
                }
            ]
        }
    ).encode("utf-8")

    extracted = provenance.extract_payload_images(body)
    assert extracted["status"] == "FAILED"
    assert extracted["images"][0]["status"] == "FAILED"
    assert extracted["images"][0]["sha256"] is None
    summary = provenance.summarize_image_provenance(
        backend_sha256=provenance.sha256_bytes(png_file.read_bytes()),
        serialized_sha256=None,
        payload_status=extracted["status"],
    )
    assert summary["provenance_status"] == "UNAVAILABLE"


def test_image_encoding_failure_sends_nothing(fake_urlopen, tmp_path: Path) -> None:
    opener = fake_urlopen(result=_Response(_chat_response()))
    with pytest.raises(ImageInputError):
        ZDTaichuServerBackend().generate_image_with_metadata(
            str(tmp_path / "missing.png"), _INSTRUCTION
        )
    assert opener.calls == []


def test_http_failure_and_malformed_response_return_no_success(
    fake_urlopen, png_file: Path
) -> None:
    import urllib.error as urlerror

    fake_urlopen(error=urlerror.URLError("connection refused"))
    with pytest.raises(ServerClientError):
        ZDTaichuServerBackend().generate_image_with_metadata(
            str(png_file), _INSTRUCTION
        )

    fake_urlopen(result=_Response(b"not-json"))
    with pytest.raises(ServerClientError):
        ZDTaichuServerBackend().generate_image_with_metadata(
            str(png_file), _INSTRUCTION
        )


def test_bridge_provenance_failure_never_fails_a_model_call(
    png_file: Path, monkeypatch
) -> None:
    bridge = _load_bridge()

    def _boom(*args, **kwargs):
        raise RuntimeError("bridge provenance failed")

    monkeypatch.setattr(bridge, "summarize_image_provenance", _boom)
    request = {
        "protocol_version": "1",
        "request_id": "p-002",
        "planner_session_id": "8",
        "session_id": "S1",
        "context_revision": 2,
        "context": _context(),
        "image_path": str(png_file),
        "instruction": _INSTRUCTION,
        "domain": {"stage": "TARGET_VERIFICATION"},
        "token": _TOKEN,
    }
    response = bridge.process_request(
        request,
        expected_token=_TOKEN,
        backend=_FakeBackend("RAW OUTPUT", {"server_response_id": "resp-2"}),
    )

    assert response["status"] == "ok"
    assert response["raw_output"] == "RAW OUTPUT"
    assert response["image_sha256"] == provenance.sha256_bytes(
        png_file.read_bytes()
    )
    assert response["server_response"]["image_provenance"][
        "provenance_status"
    ] == "UNAVAILABLE"
