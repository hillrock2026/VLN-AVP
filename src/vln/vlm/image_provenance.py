"""Evidence that the image a model request carried is the image that was read.

Three byte representations exist on the production path and they are **not**
interchangeable:

* ``source`` / ``backend_input``: the file bytes read by
  :func:`vln.vlm.image_input.load_image_part`.
* ``serialized``: the image bytes extracted from the final HTTP JSON body by
  decoding the ``data:`` URI in ``messages[*].content[*].image_url.url``.
* ``overlay``: the overlay PNG written to disk by the CARLA capture step.

Production sends the file bytes verbatim (no resize, colour conversion or
re-encoding), so the three digests are expected to be equal. This module records
each one separately and describes the relation instead of assuming equality:
a legitimate transcode is reported as ``transcoded``, not as a failure, while a
file that changed between capture and the request is reported as a mismatch.

Nothing here raises on a malformed payload: provenance is evidence, so a decode
failure becomes a typed status (``UNAVAILABLE``) and never a fabricated hash or
a second inference request.
"""

from __future__ import annotations

import base64
import binascii
import hashlib
import json
from typing import Any

__all__ = [
    "EVIDENCE_LEVEL",
    "PROVENANCE_SCHEMA",
    "extract_payload_images",
    "image_dimensions",
    "sha256_bytes",
    "summarize_image_provenance",
]

PROVENANCE_SCHEMA = "vln.vlm.image_provenance.v1"

#: The strongest evidence this repository can produce without touching the
#: Taichu service: the image is known to have been in the HTTP body the client
#: sent. Server-side receipt is not observable here and is never claimed.
EVIDENCE_LEVEL = "CLIENT_HTTP_REQUEST"


def sha256_bytes(data: bytes) -> str:
    """SHA-256 over the exact bytes supplied."""

    return hashlib.sha256(data).hexdigest()


def image_dimensions(data: bytes) -> tuple[int, int] | None:
    """Return ``(width, height)`` from a PNG/JPEG/GIF/WebP header, or ``None``.

    Only the header is read, so this adds no image decoder to the runtime
    dependency set. An unrecognised or truncated header yields ``None`` rather
    than an exception.
    """

    if data.startswith(b"\x89PNG\r\n\x1a\n") and len(data) >= 24:
        if data[12:16] == b"IHDR":
            return (
                int.from_bytes(data[16:20], "big"),
                int.from_bytes(data[20:24], "big"),
            )
        return None
    if data[:6] in (b"GIF87a", b"GIF89a") and len(data) >= 10:
        return (
            int.from_bytes(data[6:8], "little"),
            int.from_bytes(data[8:10], "little"),
        )
    if data.startswith(b"\xff\xd8\xff"):
        return _jpeg_dimensions(data)
    if data.startswith(b"RIFF") and data[8:12] == b"WEBP":
        return _webp_dimensions(data)
    return None


def _jpeg_dimensions(data: bytes) -> tuple[int, int] | None:
    index = 2
    length = len(data)
    while index + 4 <= length:
        if data[index] != 0xFF:
            return None
        marker = data[index + 1]
        if marker in (0xD8, 0xD9) or 0xD0 <= marker <= 0xD7:
            index += 2
            continue
        if index + 4 > length:
            return None
        segment = int.from_bytes(data[index + 2 : index + 4], "big")
        # Start-of-frame markers carry height then width after precision.
        if marker in {
            0xC0,
            0xC1,
            0xC2,
            0xC3,
            0xC5,
            0xC6,
            0xC7,
            0xC9,
            0xCA,
            0xCB,
            0xCD,
            0xCE,
            0xCF,
        }:
            if index + 9 > length:
                return None
            return (
                int.from_bytes(data[index + 7 : index + 9], "big"),
                int.from_bytes(data[index + 5 : index + 7], "big"),
            )
        if marker == 0xDA:  # start of scan: no frame header remains
            return None
        if segment < 2:
            return None
        index += 2 + segment
    return None


def _webp_dimensions(data: bytes) -> tuple[int, int] | None:
    chunk = data[12:16]
    if chunk == b"VP8X" and len(data) >= 30:
        width = 1 + int.from_bytes(data[24:27], "little")
        height = 1 + int.from_bytes(data[27:30], "little")
        return (width, height)
    if chunk == b"VP8L" and len(data) >= 25 and data[20] == 0x2F:
        bits = int.from_bytes(data[21:25], "little")
        return (
            1 + (bits & 0x3FFF),
            1 + ((bits >> 14) & 0x3FFF),
        )
    if chunk == b"VP8 " and len(data) >= 30 and data[23:26] == b"\x9d\x01\x2a":
        width = int.from_bytes(data[26:28], "little") & 0x3FFF
        height = int.from_bytes(data[28:30], "little") & 0x3FFF
        return (width, height)
    return None


def _decode_data_uri(uri: object) -> tuple[str, bytes] | None:
    if not isinstance(uri, str) or not uri.startswith("data:"):
        return None
    header, separator, payload = uri.partition(",")
    if not separator or ";base64" not in header:
        return None
    media_type = header[len("data:") :].split(";", 1)[0] or "application/octet-stream"
    return media_type, base64.b64decode(payload, validate=True)


def extract_payload_images(body: bytes) -> dict[str, Any]:
    """Extract every image carried by a serialized chat-completions body.

    The body is the exact byte string handed to the HTTP layer. Each image part
    gets its own ``image_index`` so a multi-image request can never collapse
    into one indistinguishable digest.
    """

    result: dict[str, Any] = {
        "schema": PROVENANCE_SCHEMA,
        "status": "OK",
        "reason": None,
        "images": [],
        "count": 0,
    }
    try:
        payload = json.loads(body.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        result["status"] = "FAILED"
        result["reason"] = f"payload_not_json:{type(error).__name__}"
        return result
    messages = payload.get("messages") if isinstance(payload, dict) else None
    if not isinstance(messages, list):
        result["status"] = "NOT_APPLICABLE"
        result["reason"] = "payload_has_no_messages"
        return result

    images: list[dict[str, Any]] = []
    for message in messages:
        content = message.get("content") if isinstance(message, dict) else None
        if not isinstance(content, list):
            continue
        for part in content:
            if not isinstance(part, dict) or part.get("type") != "image_url":
                continue
            image_url = part.get("image_url")
            uri = image_url.get("url") if isinstance(image_url, dict) else None
            entry: dict[str, Any] = {
                "image_index": len(images),
                "status": "OK",
                "media_type": None,
                "sha256": None,
                "bytes": None,
                "width": None,
                "height": None,
            }
            try:
                decoded = _decode_data_uri(uri)
            except (binascii.Error, ValueError) as error:
                decoded = None
                entry["status"] = "FAILED"
                entry["reason"] = f"invalid_base64:{type(error).__name__}"
            if decoded is None:
                entry["status"] = "FAILED"
                entry.setdefault("reason", "unsupported_image_url")
                images.append(entry)
                continue
            media_type, image_bytes = decoded
            width, height = image_dimensions(image_bytes) or (None, None)
            entry.update(
                media_type=media_type,
                sha256=sha256_bytes(image_bytes),
                bytes=len(image_bytes),
                width=width,
                height=height,
            )
            images.append(entry)

    result["images"] = images
    result["count"] = len(images)
    if not images:
        result["status"] = "NOT_APPLICABLE"
        result["reason"] = "payload_has_no_image_part"
    elif any(item["status"] != "OK" for item in images):
        result["status"] = "FAILED"
        result["reason"] = "one_or_more_image_parts_unreadable"
    return result


def summarize_image_provenance(
    *,
    overlay_sha256: str | None = None,
    bridge_sha256: str | None = None,
    backend_sha256: str | None = None,
    serialized_sha256: str | None = None,
    payload_status: str | None = "OK",
    derivation: str | None = None,
    image_index: int = 0,
) -> dict[str, Any]:
    """Describe how the known digests relate; never invent a missing one.

    ``backend`` vs ``serialized`` differing is a *relation* (``transcoded``),
    not a failure: the two stages are allowed to encode differently as long as
    both digests are recorded. A mismatch between ``overlay``/``bridge``/
    ``backend`` means the file itself changed and is reported as ``MISMATCH``.
    """

    checks: dict[str, bool | None] = {}
    if overlay_sha256 is not None and bridge_sha256 is not None:
        checks["overlay_matches_bridge"] = overlay_sha256 == bridge_sha256
    if bridge_sha256 is not None and backend_sha256 is not None:
        checks["bridge_matches_backend"] = bridge_sha256 == backend_sha256
    if backend_sha256 is not None and serialized_sha256 is not None:
        checks["backend_matches_serialized"] = backend_sha256 == serialized_sha256

    if derivation is None:
        if backend_sha256 is not None and serialized_sha256 is not None:
            derivation = (
                "identity" if backend_sha256 == serialized_sha256 else "transcoded"
            )
        else:
            derivation = "unknown"

    # backend != serialized is the transcoding relation, not an integrity
    # failure; overlay/bridge/backend differing means the file itself changed.
    integrity = [
        value
        for key, value in checks.items()
        if key != "backend_matches_serialized"
    ]
    if payload_status in ("FAILED", "MISSING", "UNAVAILABLE", "NOT_APPLICABLE"):
        status = "UNAVAILABLE"
    elif any(value is False for value in integrity):
        status = "MISMATCH"
    elif not checks:
        status = "UNAVAILABLE"
    elif any(value is None for value in checks.values()):
        status = "INCOMPLETE"
    elif payload_status == "OK" or serialized_sha256 is not None:
        status = "VERIFIED"
    else:
        status = "INCOMPLETE"

    return {
        "schema": PROVENANCE_SCHEMA,
        "evidence_level": EVIDENCE_LEVEL,
        "image_index": int(image_index),
        "derivation": derivation,
        "checks": checks,
        "provenance_status": status,
    }
